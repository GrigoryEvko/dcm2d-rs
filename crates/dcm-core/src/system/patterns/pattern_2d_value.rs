//! The start values of a 2D pattern: slot 197 of a 2D pattern node (`initialise_after_constraints`, 0x7a7810), and
//! the multipliers of its PATTERNED_2D d nodes.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};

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
    /// 4. The stack C: u1 and u2 are the directions of the references (slot 172, `direction(true, true)`), and c is
    ///    u1 × u2. If the angular resolution A (manager globals +96) is not more than |c| (`comisd` with `ja`, thus a
    ///    NaN continues here), each E of the stack C gives the multipliers (m1, m2) for its ends, and w = P2 − P1 of
    ///    the positions of its ends (slot 169, `value(true)`). A multiplier m1 that is not 0 adds (w × u2) / (m1 · c)
    ///    to the first values, and m2 adds (u1 × w) / (m2 · c) to the second values.
    /// 5. Then the stack A, then the stack B with `order_independent_index` (0x7a5d20), which gives −1 for an empty
    ///    stack.
    /// 6. If a list of values is not empty, slot 90 gets `DCM2_best_pattern_init` (0x7a2910) of each list with the
    ///    linear resolution (manager globals +88). The function does not call `reset_transform`.
    ///
    /// Measured with `gdb` in `p4_pattern_2d`: the apply-transforms state is 1, and slot 90 gets 2.25 and 0.875.
    ///
    /// # Panics
    ///
    /// For the stacks A and B, for the stack C with A more than |c| (the order independent case), and for the stack
    /// C with no value: task B.4.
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
            let [h1, h2] = self.d_nodes[e].bonds;
            let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            if self.geometry(e1).kind == GeometryKind::LINE {
                let [m1, m2] = self.signed_pattern_2d_multipliers(e, e1, e2);
                if (m1 != 0) != (m2 != 0) {
                    stack_a.insert(0, e);
                } else {
                    stack_b.insert(0, e);
                }
            } else {
                stack_c.insert(0, e);
            }
        }
        if stack_a.is_empty() && stack_b.is_empty() && stack_c.is_empty() {
            self.patt2d_initialise_values(g, [0.0, 0.0]);
            return;
        }
        let (first, second) = self.pattern_2d_values_of_points(g, &stack_c);
        assert!(
            stack_a.is_empty(),
            "the stack of the PATTERNED_2D d nodes of lines with one multiplier in initialise_after_constraints \
             (0x7a7810) comes with task B.4"
        );
        assert!(
            stack_b.is_empty(),
            "the stack of the other PATTERNED_2D d nodes of lines in initialise_after_constraints (0x7a7810) comes \
             with task B.4"
        );
        assert!(
            !(first.is_empty() && second.is_empty()),
            "the case with no value of initialise_after_constraints (0x7a7810, decompiled line 805) comes with task B.4"
        );
        let linear = self.globals.resolutions.linear;
        let values = [best_pattern_init(&first, linear), best_pattern_init(&second, linear)];
        self.patt2d_initialise_values(g, values);
    }

    /// The stack C of [`Self::pattern_2d_initialise_after_constraints`] (0x7a8180 thru 0x7a8310): the first and the
    /// second values of the PATTERNED_2D d nodes `stack` of the 2D pattern node `g`. O(n) in the stack.
    ///
    /// # Panics
    ///
    /// For the order independent case (A more than |c|): task B.4.
    fn pattern_2d_values_of_points(&self, g: Id<GNode>, stack: &[Id<DNode>]) -> (Vec<f64>, Vec<f64>) {
        let (mut first, mut second) = (Vec::new(), Vec::new());
        if stack.is_empty() {
            return (first, second);
        }
        let references = self.g_nodes[g]
            .pattern_2d
            .as_ref()
            .expect("a 2D pattern node")
            .references;
        let view = self.bond_globals().view;
        let [u1, u2] = references.map(|r| self.bond_geometry(r).direction(&view));
        let c = u1.cross(u2);
        assert!(
            crate::branch::jbe(self.globals.resolutions.angular, c.abs()),
            "the order independent case of initialise_after_constraints (0x7a8310) comes with task B.4"
        );
        for &e in stack {
            let [h1, h2] = self.d_nodes[e].bonds;
            let (e1, e2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let [m1, m2] = self.signed_pattern_2d_multipliers(e, e1, e2);
            let w = self.bond_geometry(e2).value(&view) - self.bond_geometry(e1).value(&view);
            if m1 != 0 {
                first.push(w.cross(u2) / (f64::from(m1) * c));
            }
            if m2 != 0 {
                second.push(u1.cross(w) / (f64::from(m2) * c));
            }
        }
        (first, second)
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
    use crate::system::patterns::pattern_2d::tests::patterned;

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
