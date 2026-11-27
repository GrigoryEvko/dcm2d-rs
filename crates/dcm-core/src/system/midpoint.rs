//! MIDPOINT (14): the d node `DCM2_midpoint_d_node` of two geometries and a third point (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The third point g3 is at +320 (slot 175, `midpoint`), with a
//! `DCM2_hx_node`, not a bond. The base `set_root_number` (0x4013c0) of a MIDPOINT d node loads its first bond with
//! the loader of this module, and the root function is `DCM2_r_p_midpoint` (0x721d20).

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use crate::construct::bond::BondData;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

impl<F: Application> System<F> {
    /// `DCM2_midpoint_d_node::load_into_bond(b, h, g, with_value)` (slot 326, 0x682fc0). O(1).
    ///
    /// The bond is the empty bond of the solver constructor. The loader does these steps:
    ///
    /// 1. `load_geom(G, false)` with the geometry of the g node of `h`, and `load_geom_f(F)` with the geometry of the
    ///    g node of the other bond.
    /// 2. The third end (+48) becomes the geometry of g3 (slot 175, `midpoint`, gives +320).
    /// 3. The dimension data (+16) becomes slot 40 of the d node, with no other step. Thus the sign and the alignment
    ///    of the bond keep their empty values.
    /// 4. The type (+92) becomes 14.
    ///
    /// The loader does not read `with_value`, and its result is `true`.
    ///
    /// # Panics
    ///
    /// If the d node of `h` has no third point.
    pub(crate) fn load_midpoint_into_bond(&self, h: Id<Bond>) -> (BondData<'_>, bool) {
        let g = self.bonds[h].g_node;
        let f = self.partner(h);
        let d = self.bonds[h].d_node;
        let third = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        let mut b = BondData::new(None, None, None, false, 0.0, None, self.bond_globals());
        b.load_geom(self.bond_geometry(g), false);
        b.load_geom_f(self.bond_geometry(f));
        b.third = Some(self.bond_geometry(third));
        b.dimension = Some(self.d_nodes[d].data);
        b.kind = ConstraintKind::MIDPOINT;
        (b, true)
    }

    /// The part of `DCM2_midpoint_d_node::erase` (slot 21, 0x6e48c0) before the base `DCM2_d_node::erase`. O(n) in the
    /// application d nodes of g3.
    ///
    /// 1. `DCM2_g_node::remove_application_d_node(g3, this)` with g3 of slot 175 (`midpoint`, +320): the d node leaves
    ///    the list of application d nodes of g3.
    /// 2. If +328 is not null, +344 of that object becomes null. Only `replace_star` (0x6e6610) of the rule
    ///    `DCM2_replace_midpoints_with_symmetry` (0x6ef160) writes +328. The port has no such rule (task B.4), thus it
    ///    has no such object.
    ///
    /// # Panics
    ///
    /// If the d node is not a MIDPOINT d node with its third point.
    pub(crate) fn erase_midpoint_links(&mut self, d: Id<DNode>) {
        assert_eq!(
            self.d_nodes[d].kind,
            ConstraintKind::MIDPOINT,
            "the d node is a MIDPOINT d node"
        );
        let g3 = self.d_nodes[d].extra[0].expect("a MIDPOINT d node has its third point at +320");
        self.g_nodes[g3].app_d_nodes.retain(|&x| x != d);
    }

    /// `DCM2_d_node::correct_pruned_status()` (0x4155b0): the internal status of a pruned d node (the statuses 14 and
    /// 15) from the statuses of its two ends. `process_statuses` calls it for each d node of the dimension list. A
    /// passive MIDPOINT d node has the status 15. O(1).
    ///
    /// The manager globals byte +29 is 0 in the slice. `equivalence_chain` (0x415230) gives `false` for the types
    /// other than 2, 4, 5, and 6 with bit 0 of +296. With the status s1 of g1 (the first bond) and s2 of g2 (the
    /// second bond):
    ///
    /// 1. v = 16 if g1 is fixed (+140 is 0) with the status 1, else v = s1.
    /// 2. If g2 is fixed with the status 1: the result is 16 if v is 16, else v.
    /// 3. Else: s2 if v is 16, v if s2 is 16, else the larger of v and s2.
    /// 4. In the steps 2 and 3 (not for the result 16 of step 2), the statuses 12 and 13 become 11.
    ///
    /// Then slot 30 (`set_worse_status`, 0x9d65f0) with the result, and slot 33 (`copy_status_to_computing_slots`,
    /// 0x9d6590).
    ///
    /// # Panics
    ///
    /// For an equivalence chain (the types 2, 4, 5, and 6 with bit 0 of +296): `stack_d_nodes_on_path` is task K.2.
    pub(crate) fn correct_pruned_status(&mut self, d: Id<DNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let node = &self.d_nodes[d];
        if !matches!(node.s_status[k], 14 | 15) {
            return;
        }
        let chain = matches!(node.kind.0, 2 | 4 | 5) || (node.kind.0 == 6 && node.flags & 1 != 0);
        assert!(
            !chain,
            "the equivalence chain of correct_pruned_status (0x4155b0) comes with task K.2"
        );
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let fixed_one = |s: &Self, g: Id<GNode>| s.g_nodes[g].fixed.0 == 0 && s.g_status(g) == 1;
        let v = if fixed_one(self, g1) { 16 } else { self.g_status(g1) };
        let status = if fixed_one(self, g2) {
            v
        } else {
            let s2 = self.g_status(g2);
            match (v, s2) {
                (16, _) => s2,
                (_, 16) => v,
                _ if s2 < v => v,
                _ => s2,
            }
        };
        let status = if matches!(status, 12 | 13) { 11 } else { status };
        self.set_worse_d_status(d, status);
        let node = &mut self.d_nodes[d];
        node.s_status = [node.s_status[k]; 3];
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with a MIDPOINT d node of the geometries 1 and 2 and the point 3.
    fn system(first: Shape, second: Shape) -> (System<TestApp>, crate::model::arena::Id<crate::system::nodes::DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Point([1.0, 2.0]));
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        (s, d)
    }

    #[test]
    fn the_loader_gives_the_third_point_and_the_type_14() {
        let (s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let (b, ok) = s.load_into_bond(s.d_nodes[d].bonds[0], true);
        assert!(ok);
        assert_eq!(b.kind, ConstraintKind::MIDPOINT);
        assert!(b.third.is_some() && b.moving.is_some() && b.fixed.is_some());
        assert_eq!(b.dimension, Some(s.d_nodes[d].data));
    }

    #[test]
    fn the_pruned_midpoint_gets_the_status_of_its_free_end() {
        let (mut s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let [h1, h2] = s.d_nodes[d].bonds;
        let (g1, g2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        s.g_nodes[g1].fixed = crate::system::nodes::FixedState::FIXED;
        s.g_nodes[g1].s_status = [1; 3];
        s.g_nodes[g2].s_status = [12; 3];
        s.d_nodes[d].s_status = [15; 3];
        s.correct_pruned_status(d);
        assert_eq!(
            s.d_nodes[d].s_status, [11; 3],
            "the fixed end gives 16, and 12 becomes 11"
        );
        s.d_nodes[d].s_status = [11; 3];
        s.g_nodes[g2].s_status = [3; 3];
        s.correct_pruned_status(d);
        assert_eq!(
            s.d_nodes[d].s_status, [11; 3],
            "a status that is not 14 or 15 does not change"
        );
    }

    #[test]
    fn the_erase_of_a_midpoint_removes_it_from_the_third_point() {
        let (mut s, d) = system(Shape::Point([0.0, 0.0]), Shape::Point([4.0, 1.0]));
        let g3 = s.d_nodes[d].extra[0].expect("the third point");
        assert!(s.g_nodes[g3].app_d_nodes.contains(&d));
        s.erase_midpoint_links(d);
        assert!(!s.g_nodes[g3].app_d_nodes.contains(&d));
    }

    #[test]
    fn the_root_number_of_two_lines_with_the_point_on_one_side_of_them_is_one() {
        let (mut s, d) = system(Shape::Line([0.0, 0.0], [1.0, 0.0]), Shape::Line([0.0, 0.0], [0.6, 0.8]));
        s.set_root_number(d);
        assert_eq!(
            s.d_nodes[d].data.roots,
            [1, 1],
            "the point (1, 2) is on one side of the two lines"
        );
    }
}
