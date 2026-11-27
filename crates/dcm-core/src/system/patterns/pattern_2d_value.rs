//! The start values of a 2D pattern: slot 197 of a 2D pattern node (`initialise_after_constraints`, 0x7a7810), and
//! the multipliers of its PATTERNED_2D d nodes.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::prepare::minsd;

use super::value::best_pattern_init;

impl<F: Application> System<F> {
    /// `DCM2_patt2d_dimension_data::patt2d_multipliers(a, b, &m1, &m2)` (slot 26, 0x380950) of the PATTERNED_2D d
    /// node `e`: the cached multipliers (+144, +148), because the manager globals byte +146 is 0. O(1).
    ///
    /// The result is (m1, m2) if `(a, b)` are the geometries of the two ends (+32, +40), and (−m1, −m2) for the
    /// opposite sequence. Each other pair keeps (m1, m2), and the original then gives `false`, which no caller reads.
    ///
    /// # Panics
    ///
    /// If `e` is not a PATTERNED_2D d node.
    #[must_use]
    pub fn signed_pattern_2d_multipliers(&self, e: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> [i32; 2] {
        let [m1, m2] = self
            .patterned_2d_d(e)
            .unwrap_or_else(|| panic!("patt2d_multipliers (0x380950) of the d node {e:?}, which is not PATTERNED_2D"))
            .multipliers;
        let [h1, h2] = self.d_nodes[e].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if (a, b) != (g1, g2) && (a, b) == (g2, g1) {
            [m1.wrapping_neg(), m2.wrapping_neg()]
        } else {
            [m1, m2]
        }
    }

    /// Slot 197 of a 2D pattern node: `DCM2_patt2d_g_node::initialise_after_constraints()` (0x7a7810). O(n) in the
    /// bonds of the node.
    ///
    /// 1. A value of the application (slot 105, +408) gives no change.
    /// 2. Each bond of the list +168 from the head, the passive bonds also, whose d node is a star d node of a 2D
    ///    pattern star (slot 215): its PATTERNED_2D d node E (slot 144 of the star, then +560) goes on one of three
    ///    stacks. If the first end of E is a line, the multipliers of E (slot 26 of its data) give the stack: one
    ///    multiplier that is not 0 gives the stack A, else the stack B. Each other type of the first end gives the
    ///    stack C. A stack gives its newest entry first.
    /// 3. Three empty stacks give `patt2d_initialise_values(0.0, 0.0)` (slot 90, 0x5b12e0).
    /// 4. Else u1 and u2 are the directions of the two references (slot 172, `direction(true, true)`), in this
    ///    sequence, also if the stack C is empty.
    /// 5. The stack C ([`Self::pattern_2d_values_of_points`]), then the stack A, then the stack B
    ///    ([`Self::pattern_2d_values_of_lines`]) add to the first and the second values, in this sequence.
    /// 6. If a list of values is not empty, slot 90 gets `DCM2_best_pattern_init` (0x7a2910) of each list with the
    ///    linear resolution (manager globals +88). The function does not call `reset_transform`.
    ///
    /// Measured with `gdb` in `p4_pattern_2d`: the apply-transforms state is 1, and slot 90 gets 2.25 and 0.875.
    /// Measured with `gdb` in the six calls of `x2_comsol_pattern`: the stack A is empty, the stack B has 6 entries,
    /// and the stack C has 8. Each list has 8 values of the stack C and 4 of the stack B.
    ///
    /// # Panics
    ///
    /// For the stack A, for the stack C with A more than |c| (the order independent case), and for no value (the
    /// case at the decompiled line 805): task B.4.
    pub(crate) fn pattern_2d_initialise_after_constraints(&mut self, g: Id<GNode>) {
        let geometry = self
            .geometry(g)
            .pattern_2d
            .unwrap_or_else(|| panic!("initialise_after_constraints (0x7a7810) of the g node {g:?}, not a 2D pattern"));
        if geometry.app_supplies {
            return;
        }
        let (mut stack_a, mut stack_b, mut stack_c) = (Vec::new(), Vec::new(), Vec::new());
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            let Some(star) = self.pattern_2d_star_of_d(d) else {
                continue;
            };
            let e = self.g_nodes[star].star.as_ref().expect("the star has its data").origin;
            let [e1, e2] = self.patterned_ends(e);
            if self.geometry(e1).kind == GeometryKind::LINE {
                let [m1, m2] = self.signed_pattern_2d_multipliers(e, e1, e2);
                if (m1 != 0) != (m2 != 0) {
                    stack_a.push(e);
                } else {
                    stack_b.push(e);
                }
            } else {
                stack_c.push(e);
            }
        }
        // A stack of the original gives its newest entry first.
        for stack in [&mut stack_a, &mut stack_b, &mut stack_c] {
            stack.reverse();
        }
        if stack_a.is_empty() && stack_b.is_empty() && stack_c.is_empty() {
            self.patt2d_initialise_values(g, [0.0, 0.0]);
            return;
        }
        let references = self.g_nodes[g]
            .pattern_2d
            .as_ref()
            .expect("a 2D pattern node")
            .references;
        let view = self.bond_globals().view;
        let directions = references.map(|r| self.bond_geometry(r).direction(&view));
        let (mut first, mut second) = self.pattern_2d_values_of_points(&stack_c, directions);
        assert!(
            stack_a.is_empty(),
            "the stack of the PATTERNED_2D d nodes of lines with one multiplier in initialise_after_constraints \
             (0x7a7810) comes with task B.4"
        );
        self.pattern_2d_values_of_lines(&stack_b, directions, &mut first, &mut second);
        assert!(
            !(first.is_empty() && second.is_empty()),
            "the case with no value of initialise_after_constraints (0x7a7810, decompiled line 805) comes with task B.4"
        );
        let linear = self.globals.resolutions.linear;
        let values = [best_pattern_init(&first, linear), best_pattern_init(&second, linear)];
        self.patt2d_initialise_values(g, values);
    }

    /// The geometries of the two ends of the d node `e`: the g nodes of its two bonds (+120). O(1).
    pub(super) fn patterned_ends(&self, e: Id<DNode>) -> [Id<GNode>; 2] {
        self.d_nodes[e].bonds.map(|h| self.bonds[h].g_node)
    }

    /// The stack C of [`Self::pattern_2d_initialise_after_constraints`] (0x7a8180 thru 0x7a8310): the first and the
    /// second values of the PATTERNED_2D d nodes `stack` that are not on lines, with `[u1, u2]` the directions of the
    /// two references. O(n) in the stack.
    ///
    /// c is u1 × u2. If the angular resolution A (manager globals +96) is not more than |c| (`comisd` with `ja`, thus
    /// a NaN continues here), each E of the stack gives the multipliers (m1, m2) for its ends, then w = P2 − P1 of the
    /// positions of its ends (slot 169, `value(true)`, the first end first). A multiplier m1 that is not 0 adds
    /// (w × u2) / (m1 · c) to the first values, and m2 adds (u1 × w) / (m2 · c) to the second values.
    ///
    /// # Panics
    ///
    /// For the order independent case (A more than |c|): task B.4.
    fn pattern_2d_values_of_points(&self, stack: &[Id<DNode>], [u1, u2]: [Vec2; 2]) -> (Vec<f64>, Vec<f64>) {
        let (mut first, mut second) = (Vec::new(), Vec::new());
        if stack.is_empty() {
            return (first, second);
        }
        let view = self.bond_globals().view;
        let c = u1.cross(u2);
        assert!(
            crate::branch::jbe(self.globals.resolutions.angular, c.abs()),
            "the order independent case of initialise_after_constraints (0x7a8310) comes with task B.4"
        );
        for &e in stack {
            let [e1, e2] = self.patterned_ends(e);
            let [m1, m2] = self.signed_pattern_2d_multipliers(e, e1, e2);
            let p1 = self.bond_geometry(e1).value(&view);
            let p2 = self.bond_geometry(e2).value(&view);
            let w = p2 - p1;
            if m1 != 0 {
                first.push(w.cross(u2) / (f64::from(m1) * c));
            }
            if m2 != 0 {
                second.push(u1.cross(w) / (f64::from(m2) * c));
            }
        }
        (first, second)
    }

    /// The stack B of [`Self::pattern_2d_initialise_after_constraints`] (0x7a7a90 thru 0x7a7e73): the PATTERNED_2D d
    /// nodes `stack` on lines with two multipliers that are not 0, or two multipliers that are 0. `[u1, u2]` are the
    /// directions of the two references. The function adds a value to `first` and to `second` for each entry other
    /// than the reference entry. O(n) in the stack.
    ///
    /// 1. The reference entry R is the entry of [`Self::order_independent_index`]. An empty stack adds no value.
    /// 2. For R with the ends a and b: d is the direction of a (slot 52, `line_direction(true, true)`), then the base
    ///    points of a and b (slot 51, `line_base_point(true)`) give s = (B − A) × d. With the multipliers (m1, m2) of
    ///    R, p = (m1 · u1) × d and q = (m2 · u2) × d.
    /// 3. Each other entry J, from index 0, gives its direction dⱼ, its multipliers (n1, n2), pⱼ = (n1 · u1) × dⱼ,
    ///    qⱼ = (n2 · u2) × dⱼ, and t = (Bⱼ − Aⱼ) × dⱼ, in this sequence. With D = p · qⱼ − q · pⱼ: if the relative
    ///    tolerance (manager globals +104) is more than |D| (`comisd` with `ja`, thus a NaN continues), J adds no
    ///    value. Else the first values get (qⱼ · s − q · t) / D, and the second values get (t · p − pⱼ · s) / D.
    ///
    /// Thus the two lines R and J give the two values (v1, v2) of the translation v1 · m · u1 + v2 · m · u2 of each
    /// line to its copy.
    fn pattern_2d_values_of_lines(
        &self,
        stack: &[Id<DNode>],
        [u1, u2]: [Vec2; 2],
        first: &mut Vec<f64>,
        second: &mut Vec<f64>,
    ) {
        let Some(index) = self.order_independent_index(stack) else {
            return;
        };
        let view = self.bond_globals().view;
        let relative = self.globals.resolutions.relative;
        let reference = stack[index];
        let [a, b] = self.patterned_ends(reference);
        let d = self.bond_geometry(a).line_direction(&view, true, true);
        let pa = self.bond_geometry(a).line_base_point(&view);
        let pb = self.bond_geometry(b).line_base_point(&view);
        let s = (pb - pa).cross(d);
        let [m1, m2] = self.signed_pattern_2d_multipliers(reference, a, b);
        let p = (u1 * f64::from(m1)).cross(d);
        let q = (u2 * f64::from(m2)).cross(d);
        for (j, &e) in stack.iter().enumerate() {
            if j == index {
                continue;
            }
            let [a, b] = self.patterned_ends(e);
            let dj = self.bond_geometry(a).line_direction(&view, true, true);
            let [n1, n2] = self.signed_pattern_2d_multipliers(e, a, b);
            let pj = (u1 * f64::from(n1)).cross(dj);
            let qj = (u2 * f64::from(n2)).cross(dj);
            let pa = self.bond_geometry(a).line_base_point(&view);
            let pb = self.bond_geometry(b).line_base_point(&view);
            let t = (pb - pa).cross(dj);
            let det = p * qj - q * pj;
            if relative > det.abs() {
                continue;
            }
            first.push((qj * s - q * t) / det);
            second.push((t * p - pj * s) / det);
        }
    }

    /// `order_independent_index(stack)` (0x7a5d20): the index of the entry of `stack` with the smallest x of
    /// P1 + P2, the positions of its two ends (slot 169, `value(true)`, the first end first). `None` (−1 in the
    /// original) for an empty stack. O(n) in the stack.
    ///
    /// The entry 0 gives the first best value. For each next entry, a best value more than x (`comisd` with `cmova`,
    /// thus a NaN keeps the index) makes the entry the result, and the best value becomes `minsd(x, best)`. Thus the
    /// first of two equal values wins.
    fn order_independent_index(&self, stack: &[Id<DNode>]) -> Option<usize> {
        let view = self.bond_globals().view;
        let mut result = None;
        let mut best = 0.0;
        for (j, &e) in stack.iter().enumerate() {
            let [a, b] = self.patterned_ends(e);
            let x = (self.bond_geometry(a).value(&view) + self.bond_geometry(b).value(&view)).x;
            if j == 0 {
                result = Some(0);
                best = x;
            } else {
                if best > x {
                    result = Some(j);
                }
                best = minsd(x, best);
            }
        }
        result
    }

    /// `DCM2_patt2d::patt2d_initialise_values(v1, v2)` (slot 90, 0x5b12e0): the values (+392, +400) become `values`.
    /// The numeric geometry (+384) is null in the port, thus the rest of the function has no effect. O(1).
    pub(crate) fn patt2d_initialise_values(&mut self, g: Id<GNode>, values: [f64; 2]) {
        self.geometry_mut(g)
            .pattern_2d
            .as_mut()
            .expect("a 2D pattern geometry")
            .values = values;
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::patterns::pattern_2d::tests::{patterned, system};
    use crate::system::test_app::{Shape, TestApp};

    /// The system of [`system`] with the 2D pattern 10 of the lines 1 (along x) and 2 (along y). Return the system and
    /// the 2D pattern node.
    fn pattern_of_lines() -> (System<TestApp>, Id<GNode>) {
        let (mut s, g) = system();
        let node = s
            .add_pattern_2d(AppPtr::from_addr(10), g[0], g[1])
            .expect("a 2D pattern");
        (s, node)
    }

    /// Add the lines `a` and `a + 1` with the base points `bases` and the direction `direction`, and the active
    /// PATTERNED_2D d node `a + 100` of the 2D pattern `node` from the first line to the second line, with the
    /// multipliers (1, 1). Return the d node.
    fn add_lines(
        s: &mut System<TestApp>,
        node: Id<GNode>,
        a: usize,
        bases: [[f64; 2]; 2],
        direction: [f64; 2],
    ) -> Id<DNode> {
        let [l1, l2] = [0, 1].map(|i| {
            s.app.shapes.insert(a + i, Shape::Line(bases[i], direction));
            s.add_g(AppPtr::from_addr(a + i)).expect("a line")
        });
        s.app.dimensions.insert(a + 100, (DType::Patterned2d, 0.0));
        s.app.multipliers_2d.insert(a + 100, (1, 1));
        let d = s
            .add_d3(AppPtr::from_addr(a + 100), l1, l2, node)
            .expect("a PATTERNED_2D d node");
        s.activate(d);
        d
    }

    /// The horizontal lines 20 → 21 and the vertical lines 30 → 31 agree with the translation 2.0·(1, 0) + 0.5·(0, 1).
    fn two_pairs_of_lines() -> (System<TestApp>, Id<GNode>, [Id<DNode>; 2]) {
        let (mut s, node) = pattern_of_lines();
        let horizontal = add_lines(&mut s, node, 20, [[0.0, 1.0], [0.0, 1.5]], [1.0, 0.0]);
        let vertical = add_lines(&mut s, node, 30, [[1.0, 0.0], [3.0, 0.0]], [0.0, 1.0]);
        (s, node, [horizontal, vertical])
    }

    #[test]
    fn two_pairs_of_lines_give_the_two_values_of_the_translation() {
        let (mut s, node, _) = two_pairs_of_lines();
        s.pattern_2d_initialise_after_constraints(node);
        assert_eq!(
            s.geometry(node).pattern_2d.map(|data| data.values),
            Some([2.0, 0.5]),
            "the horizontal pair is the reference: s = −0.5, p = 0, q = −1; the vertical pair: pⱼ = 1, qⱼ = 0, t = 2"
        );
    }

    #[test]
    fn a_pair_of_lines_parallel_to_the_reference_gives_no_value() {
        let (mut s, node, _) = two_pairs_of_lines();
        // A horizontal pair that does not agree with the translation: D = 0, thus the pair adds no value.
        add_lines(&mut s, node, 40, [[5.0, 2.0], [5.0, 7.0]], [1.0, 0.0]);
        s.pattern_2d_initialise_after_constraints(node);
        assert_eq!(s.geometry(node).pattern_2d.map(|data| data.values), Some([2.0, 0.5]));
    }

    #[test]
    #[should_panic(expected = "the case with no value of initialise_after_constraints")]
    fn one_pair_of_lines_is_only_the_reference_and_gives_no_value() {
        let (mut s, node) = pattern_of_lines();
        add_lines(&mut s, node, 20, [[0.0, 1.0], [0.0, 1.5]], [1.0, 0.0]);
        s.pattern_2d_initialise_after_constraints(node);
    }

    #[test]
    fn the_order_independent_index_is_the_entry_with_the_smallest_x_of_the_two_positions() {
        let (s, _, [horizontal, vertical]) = two_pairs_of_lines();
        // x of P1 + P2: 0.0 for the horizontal pair, 4.0 for the vertical pair.
        assert_eq!(s.order_independent_index(&[vertical, horizontal]), Some(1));
        assert_eq!(s.order_independent_index(&[horizontal, vertical]), Some(0));
        assert_eq!(
            s.order_independent_index(&[vertical, vertical]),
            Some(0),
            "the first of two equal values"
        );
        assert_eq!(s.order_independent_index(&[]), None);
    }

    #[test]
    fn the_start_values_solve_the_offset_of_the_points_on_the_two_directions() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        s.pattern_2d_initialise_after_constraints(g[4]);
        let values = s.geometry(g[4]).pattern_2d.map(|data| data.values);
        assert_eq!(
            values,
            Some([2.25, 0.875]),
            "(2.25, 1.75) = 2.25·(1, 0) + 2·0.875·(0, 1)"
        );
        assert_eq!(s.signed_pattern_2d_multipliers(d, g[3], g[2]), [-1, -2]);
        assert_eq!(s.signed_pattern_2d_multipliers(d, g[2], g[3]), [1, 2]);
    }

    #[test]
    fn a_2d_pattern_with_no_star_gets_the_values_zero() {
        let (mut s, g, _) = patterned();
        s.patt2d_initialise_values(g[4], [1.0, 2.0]);
        s.pattern_2d_initialise_after_constraints(g[4]);
        assert_eq!(s.geometry(g[4]).pattern_2d.map(|data| data.values), Some([0.0, 0.0]));
    }
}
