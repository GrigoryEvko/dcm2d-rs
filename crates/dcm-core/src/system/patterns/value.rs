//! The start value of a pattern node: `initialise_after_constraints` (slot 197), `initialise_value` (slot 373), and
//! `check_for_bad_user_value` (slot 371).

use dcm_frustum::app::Application;

use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::nodes::{DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::{Partition, System};

/// The largest number of values that `DCM2_best_pattern_init` (0x7a2910) sorts with an insertion sort (`cmp rax,
/// 118h` at 0x7a29d0). More values go to a random quicksort with the seed 1234.
const INSERTION_SORT_LIMIT: usize = 35;

/// `DCM2_best_pattern_init(n, values, tolerance)` (0x7a2910): the start value of a pattern from the values of its
/// patterned d nodes. The result is in `xmm0` (`xmm5` at 0x7a29ab). O(n²) in the values, for the insertion sort.
///
/// 1. No value gives +0.0 (`pxor xmm5` at 0x7a299b).
/// 2. An insertion sort (0x7a2db1) puts the values in increasing sequence. A value moves before the previous value
///    while the previous value is more than it (`comisd` with `ja`, thus a NaN stops the move). The original sorts
///    the vector of the caller, but no caller reads it again.
/// 3. The groups (0x7a2ac3): the first value starts the first group and is its leader. If the tolerance is more
///    than |x − leader| (`comisd` with `ja`, thus a NaN starts a group), x goes into the last group. Else x starts
///    and leads a new group.
/// 4. `D3U_sort3` (0xb72c40, a heapsort of Numerical Recipes) sorts the group counts with the group indices, and
///    the mean is the sum of the values from +0.0, in sequence, divided by n. The result is the leader of the last
///    group of the sort. Each previous group with the same count and a leader nearer to the mean (`cmpltsd`, with
///    `minsd` for the best distance) replaces it.
///
/// With one group, the result is the smallest value, and `D3U_sort3` of one entry does nothing.
///
/// # Panics
///
/// For more than 35 values (the random quicksort at 0x7a2e02): task B.4.
#[must_use]
pub fn best_pattern_init(values: &[f64], tolerance: f64) -> f64 {
    if values.is_empty() {
        return 0.0;
    }
    assert!(
        values.len() <= INSERTION_SORT_LIMIT,
        "the random quicksort of DCM2_best_pattern_init (0x7a2e02) for {} values comes with task B.4",
        values.len()
    );
    let mut sorted = values.to_vec();
    for i in 1..sorted.len() {
        let x = sorted[i];
        let mut j = i;
        while j > 0 && sorted[j - 1] > x {
            sorted[j] = sorted[j - 1];
            j -= 1;
        }
        sorted[j] = x;
    }
    // The leaders (the stack vector at -0xC8) and the counts (the int vector at -0x120) of the groups.
    let mut leaders = vec![sorted[0]];
    let mut counts = vec![1_i32];
    for &x in &sorted[1..] {
        let leader = leaders[leaders.len() - 1];
        if crate::branch::jbe(tolerance, (x - leader).abs()) {
            leaders.push(x);
            counts.push(1);
        } else if let Some(count) = counts.last_mut() {
            *count += 1;
        }
    }
    let groups = leaders.len();
    let mut indices: Vec<i32> = (0..).take(groups).collect();
    d3u::sort::sort3_i32(&mut indices, &mut counts);
    let sum = sorted.iter().fold(0.0, |s, &x| s + x);
    let n = i32::try_from(sorted.len()).expect("at most 35 values");
    let mean = sum / f64::from(n);
    let leader = |k: usize| leaders[usize::try_from(indices[k]).expect("a group index is not negative")];
    let last = groups - 1;
    let mut best = leader(last);
    let mut distance = (best - mean).abs();
    for k in (0..last).rev() {
        if counts[k] != counts[last] {
            break;
        }
        let value = leader(k);
        let d = (value - mean).abs();
        if d < distance {
            best = value;
        }
        distance = crate::branch::minsd(d, distance);
    }
    best
}

/// `lpattern_value(bond, &value)` (0x7b8f80, thunk `DCM2_lpattern_value` 0x7b9350): the step of a linear pattern from
/// the bond of a star d node of a pattern star. `None` is the result 0. O(1).
///
/// m is the multiplier of the bond (slot 22 of the dimension data with the partner and the geometry that moves). For
/// m = 0 the result is `None`. Else, with u = `pattern_direction(true, true)` (slot 94) of the third end (the pattern),
/// the value is `(d % u) / −m`, with `%` the dot product. For a bond of a point, d is F − M: F is `gm_value_f` and M
/// is `gm_value`. For a bond of a line (the alias +144 is 1), refer to `lpattern_line_difference`.
#[must_use]
pub fn lpattern_value(b: &BondData) -> Option<f64> {
    let m = b.pattern_multiplier;
    if m == 0 {
        return None;
    }
    let third = b.third.expect("the bond of a pattern star has its pattern at +48");
    let u = third.pattern_direction(&b.globals.view, true, true);
    let d = if b.moving_alias == GeometryKind::LINE {
        lpattern_line_difference(b, u)?
    } else {
        b.gm_value_f() - b.gm_value()
    };
    Some(d.dot(u) / f64::from(m.wrapping_neg()))
}

/// The line path of [`lpattern_value`] (0x7b90b0 thru 0x7b9340): the vector between the two lines of the bond along
/// the direction `u` of the pattern. `None` is the result 0. O(1).
///
/// 1. L is a temporary `DCM2_line(M, u)` (0x5c9c10) with identity transforms, M = `gm_value` (the base point of the
///    line that moves).
/// 2. `DCM2_lines_intersect(L, moving, &p1)` (0x5caa30) and then `DCM2_lines_intersect(L, partner, &p2)`
///    ([`crate::construct::midstar::lines_intersect`]). If the two are true, the result is p2 − p1.
/// 3. Else (L is parallel to one of the lines): if `DCM2_geometry::identical(moving, partner, Lg, E, false)`
///    (0x5c35e0, [`crate::construct::identical::identical`]) is true, the result is F − M, as for a point. Lg is the linear accuracy (g2 globals
///    +88) and E is 10 epsilon (manager globals +104), read through `globals_seed` at 0x7b9143. Else the result is
///    `None`.
///
/// Measured with `gdb` in `x2_comsol_pattern` at step 1219, with m = −1 and u = (0, 1): the horizontal lines c10 and
/// c60 give p1 = (2, 1.3) and p2 = (2, 2), and the vertical lines c11 and c61 give no first intersection and
/// `identical` true. The two values are 0x3fe6666666666666. The solves 7 to 10 give the same paths.
fn lpattern_line_difference(b: &BondData, u: d3u::geom::Vec2) -> Option<d3u::geom::Vec2> {
    use crate::construct::geometry::BondGeometry;
    use crate::construct::identical::identical;
    use crate::construct::midstar::lines_intersect;
    use crate::model::geometry::GeometryValue;
    let ctx = &b.globals.view;
    let line = BondGeometry::new(
        GeometryKind::LINE,
        GeometryValue::Line {
            point: b.gm_value(),
            direction: u,
        },
    );
    let moving = b
        .moving
        .as_ref()
        .expect("the bond of a pattern star has its geometry at +0");
    let partner = b
        .fixed
        .as_ref()
        .expect("the bond of a pattern star has its partner at +8");
    if let Some(p1) = lines_intersect(&line, moving, ctx)
        && let Some(p2) = lines_intersect(&line, partner, ctx)
    {
        return Some(p2 - p1);
    }
    identical(moving, partner, b.globals.accuracy, b.globals.epsilon, false, ctx).then(|| b.gm_value_f() - b.gm_value())
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_list::initialise_after_constraints()` (0x726c70) on the unknown list (+56) of `p`, from the head:
    /// slot 197 of each node, then the same function on its member list (slot 26), which only a set g node has.
    /// `initialise_nodes` (0x640540) calls it after `count_resolving_bias_data`. O(n) in the nodes.
    ///
    /// Slot 197 of `DCM2_g_node` (0x5e8270) is empty. Slot 197 of a set g node is
    /// [`Self::set_initialise_after_constraints`]. Slot 197 of a pattern node is
    /// `DCM2_pattern_node::initialise_after_constraints` (0x79d970): slot 373 (`initialise_value`), then slot 371
    /// (`check_for_bad_user_value`). The two slots of the linear pattern node are
    /// [`Self::linear_pattern_initialise_value`] and the empty `DCM2_pattern_node::check_for_bad_user_value`
    /// (0x7a5520). The two slots of the circular pattern node are `circular_pattern_initialise_value` (0x7a3fe0) and
    /// `circular_check_for_bad_user_value` (0x79e5e0). Slot 197 of a 2D pattern node is
    /// `pattern_2d_initialise_after_constraints` (0x7a7810).
    pub(crate) fn initialise_after_constraints(&mut self, p: Id<Partition>) {
        let unknown = self.partitions[p].unknown;
        for g in self.g_list_tree(unknown) {
            if self.is_app_set(g) {
                self.set_initialise_after_constraints(g);
                continue;
            }
            if self.g_nodes[g].pattern_2d.is_some() {
                self.pattern_2d_initialise_after_constraints(g);
                continue;
            }
            if self.g_nodes[g].t_node.is_some() {
                // Slot 197 of a t node (`DCM2_t_node::initialise_after_constraints`, 0xafe380).
                self.t_initialise_after_constraints(g);
                continue;
            }
            if self.g_nodes[g].pattern.is_none() {
                continue;
            }
            match self.geometry(g).kind {
                GeometryKind::LINEAR_PATTERN => self.linear_pattern_initialise_value(g),
                GeometryKind::CIRCULAR_PATTERN => {
                    self.circular_pattern_initialise_value(g);
                    self.circular_check_for_bad_user_value(g);
                }
                _ => {}
            }
        }
    }

    /// `DCM2_linear_pattern_node::initialise_value()` (slot 373, 0x7a32b0). O(n) in the bonds.
    ///
    /// 1. A value of the application (slot 105) gives no change.
    /// 2. With the byte +536: `then_offset_1(0.0 − pattern_value(true), false)`, and the function stops.
    /// 3. A node with no bond gives no change. Else `then_offset_1(0.0 − pattern_value(true), false)`.
    /// 4. Each bond of the list +168 from the head, the passive bonds also, whose d node has the type 42: the value
    ///    of `determine_value_from_bond` ([`Self::pattern_value_from_bond`]), if it has one.
    /// 5. With one value or more: slot 211 (`initialise_pattern_value`, 0x5b1430) with
    ///    [`best_pattern_init`] of the values and the linear resolution (manager globals +88), then slot 27
    ///    (`DCM2_geometry::reset_transform(false)`, 0x5b3300).
    ///
    /// Measured with `gdb` in `p4_linear_pattern`: the apply-transforms state is 1, and slot 211 gets 1.625 in the
    /// first solve and 1.5 in the second solve.
    pub(crate) fn linear_pattern_initialise_value(&mut self, g: Id<GNode>) {
        let data = self.geometry(g).pattern.expect("a pattern geometry");
        if data.app_supplies {
            return;
        }
        let byte_536 = self.g_nodes[g].pattern.as_ref().is_some_and(|node| node.byte_536);
        let list = self.g_nodes[g].bonds;
        let bonds = nodes_of(&self.bonds, &self.bond_lists, list);
        if !byte_536 && bonds.is_empty() {
            return;
        }
        let delta = 0.0 - self.pattern_value(g, true);
        self.then_offset_1(g, delta);
        if byte_536 {
            return;
        }
        let values: Vec<f64> = bonds
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
            .filter_map(|d| self.pattern_value_from_bond(d, g))
            .collect();
        if values.is_empty() {
            return;
        }
        let value = best_pattern_init(&values, self.globals.resolutions.linear);
        self.initialise_pattern_value(g, value);
        self.reset_transform(g, false);
    }

    /// `DCM2_pattern::initialise_pattern_value(v)` (slot 211, 0x5b1430): the value (+392) becomes v. The numeric
    /// geometry (+384) is null in the port, thus the rest of the function has no effect. O(1).
    pub(crate) fn initialise_pattern_value(&mut self, g: Id<GNode>, value: f64) {
        self.geometry_mut(g).pattern.as_mut().expect("a pattern geometry").value = value;
    }

    /// `determine_value_from_bond(d, pattern, &value)` (0x79e260) for a star d node `d` of a pattern star on the
    /// pattern node `g`. `None` is the result 0. O(1).
    ///
    /// Slot 323 (`from_directed`) of a pattern d node is the base `DCM2_d_node::from_directed`, thus the function
    /// loads a bond: slot 326 (`load_into_bond(b, h, null, false)`) of the first star d node of the star (+528) with
    /// its first bond (+120). Then [`lpattern_value`] for a linear pattern node, or `DCM2_cpattern_value` (0x7b6890)
    /// for a circular pattern node: refer to `determine_value_from_bond`, which also gives the value that the
    /// original writes with the result 0.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    pub(crate) fn pattern_value_from_bond(&self, d: Id<DNode>, g: Id<GNode>) -> Option<f64> {
        let mut value = 0.0;
        self.determine_value_from_bond(d, g, &mut value).then_some(value)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::best_pattern_init;
    use crate::model::view::ApplyState;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn the_best_start_of_one_value_is_that_value() {
        assert_eq!(best_pattern_init(&[1.625], 1.0e-8).to_bits(), 1.625_f64.to_bits());
    }

    #[test]
    fn the_best_start_of_groups_is_the_leader_of_the_largest_group_nearest_to_the_mean() {
        // Two groups of one value: the heap sort puts the group of 1.0 last, and 2.0 is not nearer to the mean 1.5.
        assert_eq!(best_pattern_init(&[2.0, 1.0], 1.0e-8).to_bits(), 1.0_f64.to_bits());
        // The group of 3.0 has two values.
        assert_eq!(best_pattern_init(&[3.0, 1.0, 3.0], 1.0e-8).to_bits(), 3.0_f64.to_bits());
        // Two groups of two values: the heap sort puts the group of 1.0 last, and 4.0 is not nearer to the mean 2.4.
        assert_eq!(
            best_pattern_init(&[1.0, 2.0, 4.0, 1.0, 4.0], 1.0e-8).to_bits(),
            1.0_f64.to_bits()
        );
        // Three groups of one value: the mean 2.0 selects the middle leader.
        assert_eq!(best_pattern_init(&[1.0, 2.0, 3.0], 1.0e-8).to_bits(), 2.0_f64.to_bits());
    }

    #[test]
    fn the_best_start_of_no_value_is_zero() {
        assert_eq!(best_pattern_init(&[], 1.0e-8).to_bits(), 0.0_f64.to_bits());
    }

    #[test]
    fn the_best_start_of_one_group_is_its_smallest_value() {
        let above = f64::from_bits(0.8_f64.to_bits() + 1);
        assert_eq!(
            best_pattern_init(&[above, 0.8, above, 0.8], 1.0e-8).to_bits(),
            0.8_f64.to_bits()
        );
        // The insertion sort does not move a value past an equal value, thus +0.0 stays before −0.0.
        assert_eq!(
            best_pattern_init(&[0.0, -0.0, 0.0, -0.0], 1.0e-8).to_bits(),
            0.0_f64.to_bits()
        );
        assert_eq!(best_pattern_init(&[-0.0, 0.0], 1.0e-8).to_bits(), (-0.0_f64).to_bits());
    }

    #[test]
    #[should_panic(expected = "the random quicksort of DCM2_best_pattern_init (0x7a2e02) for 36 values")]
    fn the_best_start_of_more_than_35_values_stops() {
        let _ = best_pattern_init(&[1.0; 36], 1.0e-8);
    }

    /// The value of the bond of the first star d node of a PATTERNED d node of the lines `a` and `b`, with the
    /// multiplier 1 and the linear pattern of the vertical line 1, as the lines of `x2_comsol_pattern`.
    fn line_value(a: Shape, b: Shape) -> Option<f64> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(2, a);
        s.app.shapes.insert(3, b);
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let g: Vec<_> = (1..=3).map(|x| s.add_g(AppPtr::from_addr(x)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.globals.linear_accuracy = f64::from_bits(0x3d5f_3fff_ffff_ffff);
        s.prepare_patterned_for_resolve(d, true);
        let d1 = s.star_d_nodes(s.d_nodes[d].star.expect("the star"))[0];
        s.pattern_value_from_bond(d1, pattern)
    }

    #[test]
    fn the_step_between_two_lines_of_a_linear_pattern_is_measured_along_the_pattern() {
        let horizontal = line_value(Shape::Line([2.0, 1.3], [0.2, 0.0]), Shape::Line([2.0, 2.0], [0.2, 0.0]));
        assert_eq!(
            horizontal.map(f64::to_bits),
            Some(0x3fe6_6666_6666_6666),
            "the two intersections with the line of the pattern, measured"
        );
        let vertical = line_value(Shape::Line([2.0, 1.3], [0.0, 0.2]), Shape::Line([2.0, 2.0], [0.0, 0.2]));
        assert_eq!(
            vertical.map(f64::to_bits),
            Some(0x3fe6_6666_6666_6666),
            "two identical lines parallel to the pattern give the difference of the base points, measured"
        );
        let apart = line_value(Shape::Line([2.0, 1.3], [0.0, 0.2]), Shape::Line([2.5, 2.0], [0.0, 0.2]));
        assert_eq!(apart, None, "two parallel lines that are not identical give no value");
    }

    #[test]
    fn the_start_value_of_a_linear_pattern_comes_from_the_points_as_in_the_record() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([3.25, 0.5]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        s.globals.apply_state = ApplyState(1);
        s.initialise_after_constraints(main);
        let value = s.geometry(pattern).pattern.map(|data| data.value);
        assert_eq!(value.map(f64::to_bits), Some(0x3ffa_0000_0000_0000), "1.625, measured");
        assert_eq!(s.pattern_value(pattern, true).to_bits(), 1.625_f64.to_bits());
    }
}
