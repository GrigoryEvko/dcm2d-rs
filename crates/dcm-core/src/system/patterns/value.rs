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
/// For more than 35 values (the random quicksort at 0x7a2e02), and for more than one group (`D3U_sort3` and the
/// selection at 0x7a2c70): task B.4.
#[must_use]
pub fn best_pattern_init(values: &[f64], tolerance: f64) -> f64 {
    let Some(&first) = values.first() else {
        return 0.0;
    };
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
    let mut leader = sorted[0];
    let mut groups = 1;
    for &x in &sorted[1..] {
        if crate::branch::jbe(tolerance, (x - leader).abs()) {
            leader = x;
            groups += 1;
        }
    }
    assert!(
        groups == 1,
        "D3U_sort3 (0xb72c40) of {groups} groups in DCM2_best_pattern_init (0x7a2910) comes with task B.4 (the \
         values start at {first})"
    );
    sorted[0]
}

/// `lpattern_value(bond, &value)` (0x7b8f80, thunk `DCM2_lpattern_value` 0x7b9350): the step of a linear pattern from
/// the bond of a star d node of a pattern star. `None` is the result 0. O(1).
///
/// m is the multiplier of the bond (slot 22 of the dimension data with the partner and the geometry that moves). For
/// m = 0 the result is `None`. Else, with u = `pattern_direction(true, true)` (slot 94) of the third end (the pattern),
/// the value is `((F − M) % u) / −m`: F is `gm_value_f`, M is `gm_value`, and `%` is the dot product.
///
/// # Panics
///
/// For a bond of a line (the alias +144 is 1): the path with `DCM2_lines_intersect` is not read (task B.4).
#[must_use]
pub fn lpattern_value(b: &BondData) -> Option<f64> {
    let m = b.pattern_multiplier;
    if m == 0 {
        return None;
    }
    let third = b.third.expect("the bond of a pattern star has its pattern at +48");
    let u = third.pattern_direction(&b.globals.view, true, true);
    assert!(
        b.moving_alias != GeometryKind::LINE,
        "lpattern_value (0x7b8f80) of a line comes with task B.4"
    );
    let d = b.gm_value_f() - b.gm_value();
    Some(d.dot(u) / f64::from(m.wrapping_neg()))
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_list::initialise_after_constraints()` (0x726c70) on the unknown list (+56) of `p`, from the head:
    /// slot 197 of each node, then the same function on its member list (slot 26), which no node of the port has.
    /// `initialise_nodes` (0x640540) calls it after `count_resolving_bias_data`. O(n) in the nodes.
    ///
    /// Slot 197 of `DCM2_g_node` (0x5e8270) is empty. Slot 197 of a pattern node is
    /// `DCM2_pattern_node::initialise_after_constraints` (0x79d970): slot 373 (`initialise_value`), then slot 371
    /// (`check_for_bad_user_value`). The two slots of the linear pattern node are
    /// [`Self::linear_pattern_initialise_value`] and the empty `DCM2_pattern_node::check_for_bad_user_value`
    /// (0x7a5520). The two slots of the circular pattern node are `circular_pattern_initialise_value` (0x7a3fe0) and
    /// `circular_check_for_bad_user_value` (0x79e5e0). Slot 197 of a 2D pattern node is
    /// `pattern_2d_initialise_after_constraints` (0x7a7810).
    pub(crate) fn initialise_after_constraints(&mut self, p: Id<Partition>) {
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.g_nodes[g].pattern_2d.is_some() {
                self.pattern_2d_initialise_after_constraints(g);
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
    #[should_panic(expected = "D3U_sort3 (0xb72c40) of 2 groups")]
    fn the_best_start_of_two_groups_stops() {
        let _ = best_pattern_init(&[1.0, 2.0], 1.0e-8);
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
