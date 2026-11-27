//! The p node rules of `DCM2_idimension_system::prune_overconstrained` (0x644410). The decompiled lines of the calls:
//!
//! | Line | Function | Port |
//! |---|---|---|
//! | 396 | `DCM2_equal_para_imply` (0x469780): the constructor keeps the unknown list and the system dimension list | no state |
//! | 1003 | `DCM2_equal_para_imply::imply` (0x46a320) | [`System::equal_para_imply`] |
//! | 1477, 2106 | `DCM2_add_offset_equal_parameters` (0x46b680) | [`System::add_offset_equal_parameters`] |
//! | 1915 | `DCM2_prune_part_symmetries` (0xa9b8d0), which calls `prune_fixed_p_node_symmetries` (0xa90120) | [`System::prune_part_symmetries`] |
//! | 2095 | `DCM2_equal_para_imply::prune_redundant_equal_d_nodes` (0x469840) | not read |
//! | 2110 | `mark_effectively_fixed_p_nodes` (0x855c00) | not ported |
//! | 2115 | `DCM2_process_equal_parameters` (0x46c5d0) | not read |
//! | 2168 | `DCM2_process_equal_para_fixed_norm` (0x46c510) | not read |
//!
//! `gdb` measured each call of the table in the solve of `e2_p_node_term` (step 23), in the sequence of the table.
//!
//! The reads of `mark_effectively_fixed_p_nodes` for the next task: each g node of the unknown list with
//! `an_alias_parametric` (0x591380) gets `mark_effectively_fixed_p_nodes_case_1` (0x8550a0) and `case_2`
//! (0x8555d0). The two cases first collect the active COINCIDENT (6) and TANGENT (7) bonds with `store_all_active`.
//! Case 1 returns for a node that is not fixed (+140 of its offset base) and for no TANGENT or no COINCIDENT bond.
//! Case 2 returns for no COINCIDENT or no TANGENT bond.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, FixedState, GNode};
use super::p_node::not_ported;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The d node type 41: a symmetry star (the SYMMETRIC constraint between two geometries and an axis).
const SYMMETRY_STAR: i32 = 41;
/// The d node type 40: a symmetry bond (a bond of a geometry to the star of a symmetry).
const SYMMETRY_BOND: i32 = 40;

impl<F: Application> System<F> {
    /// `DCM2_equal_para_imply::imply(global_data)` (0x46a320) of the partition `p` (decompiled line 1003 of
    /// `prune_overconstrained`): the result is `false` with no other step if the global data count +68 (the
    /// EQUAL_PARAMETER d nodes) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +68 is not 0: the walk of the internal equal parameter values of the system dimension list has no
    /// port.
    pub fn equal_para_imply(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_parameters != 0 {
            not_ported(
                "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes",
                0x46_a320,
            );
        }
        false
    }

    /// `DCM2_add_offset_equal_parameters(unknown_list, system_dimension_list, global_data)` (0x46b680) of the
    /// partition `p` (decompiled lines 1477 and 2106 of `prune_overconstrained`): the result is `false` with no other
    /// step if the global data count +36 (the offset curves) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +36 is not 0: `add_offset_equal_para_case_1` and `add_offset_equal_para_case_2` have no port.
    pub fn add_offset_equal_parameters(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets != 0 {
            not_ported(
                "DCM2_add_offset_equal_parameters of a partition with offset curves",
                0x46_b680,
            );
        }
        false
    }

    /// `DCM2_prune_part_symmetries(dimension_list, system_dimension_list, unknown_list, global_data)` (0xa9b8d0,
    /// decompiled line 1915 of `prune_overconstrained`) of the partition `p`. The caller ignores the result. O(n + d)
    /// in the nodes of the two lists.
    ///
    /// The function has nine walks of `system_dimension_list`. Eight walks act only on a d node of the type 41 (a
    /// symmetry star). The last walk (decompiled line 716) acts only on a d node of the type 40 (a symmetry bond), and
    /// only if the global data count +52 (the SYMMETRIC constraints) is more than 4. Each path through the walks calls
    /// `prune_fixed_p_node_symmetries` one time ([`Self::prune_fixed_p_node_symmetries`]), after the first seven
    /// walks. `gdb` measured `e2_p_node_term` (step 23) and `b3_comsol_spline` (step 19): no d node of the type 41 or
    /// 40, and the result 0 of `prune_fixed_p_node_symmetries`.
    ///
    /// Not ported: the rules of the symmetry stars (`prune_angle_parts`, `prune_angle_part_symmetries`,
    /// `DCM2_prune_centre_part_symmetries`, `DCM2_directions_across_axes`, `prune_bisecting_sym_a_2`, the double
    /// symmetry intersects, the symmetry triangles, the symmetries from a midpoint, and `prune_angle_centre_loop1`,
    /// task B.4). A partition with no p node keeps the silent pass of these rules. The measure of `b4_comsol` with
    /// `gdb` sees no change of the rules in the prune.
    ///
    /// # Panics
    ///
    /// In a partition with p nodes, for a d node of the type 41 in `system_dimension_list`, or for a d node of the type
    /// 40 with a count +52 of more than 4. Also for the panics of [`Self::prune_fixed_p_node_symmetries`].
    pub fn prune_part_symmetries(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let symmetric = q.global_data.symmetric;
        let stars = nodes_of(&self.d_nodes, &self.d_lists, q.system_dimensions)
            .into_iter()
            .any(|d| {
                let kind = self.d_nodes[d].kind.0;
                kind == SYMMETRY_STAR || (kind == SYMMETRY_BOND && symmetric > 4)
            });
        if stars {
            self.stop_at_p_nodes_in(
                p,
                "the rules of a symmetry star in DCM2_prune_part_symmetries (task B.4)",
                0xa9_b8d0,
            );
        }
        self.prune_fixed_p_node_symmetries(p)
    }

    /// `prune_fixed_p_node_symmetries(unknown_list, global_data)` (0xa90120) of the partition `p`. O(n + b) in the
    /// nodes of `unknown_list` and their bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. If the global data counts +16, +20, and +28 (the ellipses, the parametric curves, and the splines) are all
    ///    0, the result is `false` with no other step.
    /// 2. For each g node of `unknown_list` from the head: if `an_alias_parametric` (0x591380) of its offset base
    ///    (slot 13 of the node data) is true and the node has no flag, `set_flag_on_identicals` (0x5efc50) gives the
    ///    flag to the node and its identicals, and the node goes onto a stack.
    /// 3. The active TANGENT bonds of the node (`store_all_active(7)`, 0x5ea880). With no such bond, the walk goes to
    ///    the next node.
    /// 4. The COINCIDENT bonds of the node, also the passive ones (`store_all_bonds(6)`, 0x5ecc80). With no such bond,
    ///    the walk goes to the next node.
    /// 5. Else, for each TANGENT bond to a line (the geometry type 1) with a p node that `use_t_nodes` or
    ///    `has_fixed_parameter` accepts, the walk looks for a symmetry with the same equal parameter. Then
    ///    `DCM2_rigid_star_node::prune_centre_component` on the star of the symmetry bond.
    /// 6. At the end, `reset_flag_on_identicals` on each node of the stack. The result is `true` if step 5 found a
    ///    symmetry.
    ///
    /// `gdb` measured `e2_p_node_term` (step 23): the counts (1, 0, 0), two points and the ellipse in the list, and
    /// no TANGENT bond on the ellipse. `b3_comsol_spline` (step 19): the counts (0, 0, 1), the spline and four points
    /// in the list, and no TANGENT bond on the spline. The result is `false` in the two scenarios. The flags of step 2
    /// change nothing after the function.
    ///
    /// # Panics
    ///
    /// For the offset base of an offset curve (`DCM2_offset_g_node_data::offset_base`, 0x769730), and where step 5
    /// can act: a TANGENT bond to a line with a fixed p node, or a partition that uses t nodes.
    pub fn prune_fixed_p_node_symmetries(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let data = &q.global_data;
        if data.ellipses == 0 && data.parametrics == 0 && data.splines == 0 {
            return false;
        }
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, q.unknown) {
            if !self.an_alias_parametric(self.offset_base(g)) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut tangents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
            if tangents.is_empty() {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            if coincidents.is_empty() {
                continue;
            }
            let acts = tangents.iter().any(|&h| {
                let line = self.geometry(self.other_node(h)).kind == GeometryKind::LINE;
                line && (self.use_t_nodes(p) || self.has_fixed_parameter(h))
            });
            if acts {
                not_ported(
                    "the symmetry of a TANGENT to a line with a fixed parameter in prune_fixed_p_node_symmetries",
                    0xa9_0120,
                );
            }
        }
        false
    }

    /// `DCM2_g_node_data::offset_base()` (slot 13 of the node data, 0x2813f0) of the g node `g`: the g node of the
    /// node data (+8). O(1).
    ///
    /// # Panics
    ///
    /// For an offset curve (the geometry types 18 to 21): `DCM2_offset_g_node_data::offset_base` (0x769730) has no
    /// port.
    pub(crate) fn offset_base(&self, g: Id<GNode>) -> Id<GNode> {
        let kind = self.geometry(g).kind;
        if matches!(
            kind,
            GeometryKind::OFFSET_PARAMETRIC
                | GeometryKind::OFFSET_ELLIPSE
                | GeometryKind::OFFSET_CONIC
                | GeometryKind::OFFSET_SPLINE
        ) {
            not_ported("DCM2_offset_g_node_data::offset_base of an offset curve", 0x76_9730);
        }
        g
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the bond `h`. The original first reads the t node of the
    /// bond (+80): the port has no t node, thus the result is the test of the p node of the bond (+88). The result
    /// is `true` if the bond has a p node with the fixed state 0. O(1).
    #[must_use]
    pub fn has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        self.p_nodes
            .by_bond
            .get(&h)
            .is_some_and(|&pn| self.p_nodes.nodes[pn].fixed == FixedState::FIXED)
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A fixed ellipse 1 with the point 2 on it (the coincident 10) and the p node 20 of the coincident.
    fn system() -> (System<TestApp>, Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let _ = s.parameter_node(AppPtr::from_addr(20), ellipse, d).expect("a p node");
        let p = s.partition_of(ellipse);
        (s, p)
    }

    #[test]
    fn the_rules_with_a_count_of_0_give_false() {
        let (s, p) = system();
        assert!(!s.equal_para_imply(p));
        assert!(!s.add_offset_equal_parameters(p));
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes")]
    fn an_equal_parameter_count_stops_the_imply() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_parameters = 1;
        let _ = s.equal_para_imply(p);
    }

    #[test]
    #[should_panic(expected = "DCM2_add_offset_equal_parameters of a partition with offset curves")]
    fn an_offset_count_stops_the_offset_rule() {
        let (mut s, p) = system();
        s.partitions[p].global_data.offsets = 1;
        let _ = s.add_offset_equal_parameters(p);
    }

    /// Put each g node of the partition `p` into its unknown list, and give the global data one ellipse.
    fn unknown(s: &mut System<TestApp>, p: Id<Partition>) {
        let list = s.partitions[p].unknown;
        let nodes: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        for g in nodes {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
        }
        s.partitions[p].global_data.ellipses = 1;
    }

    #[test]
    fn an_ellipse_with_no_tangent_gives_no_p_node_symmetry() {
        let (mut s, p) = system();
        assert!(!s.prune_part_symmetries(p), "the counts are 0");
        unknown(&mut s, p);
        let ellipse = s.g_nodes.iter().map(|(g, _)| g).next().expect("the ellipse");
        assert!(s.an_alias_parametric(s.offset_base(ellipse)));
        assert!(!s.prune_part_symmetries(p), "no TANGENT bond (measured)");
    }

    /// The system of [`system`] with the point 4 on the ellipse (the coincident 12). The port cannot make a TANGENT
    /// between a line and an ellipse (`DCM2_r_l_pa`, task G.7). Thus the test gives the point 2 the geometry type of a
    /// line, and the d node 10 the type TANGENT. The p node 20 of the d node 10 is fixed if `fixed`.
    fn tangent_system(fixed: bool) -> (System<TestApp>, Id<Partition>) {
        let (mut s, p) = system();
        s.app.shapes.insert(4, Shape::Point([-2.9, 0.6]));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.help_parameters.borrow_mut().insert((12, 1), 0.4);
        let ids: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        let (ellipse, point) = (ids[0], ids[1]);
        let other = s.add_g(AppPtr::from_addr(4)).expect("a point");
        let _ = s.add_d(AppPtr::from_addr(12), other, ellipse).expect("a coincident");
        let d10 = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident 10");
        s.d_nodes[d10].kind = ConstraintKind::TANGENT;
        s.geometry_mut(point).kind = GeometryKind::LINE;
        let pn = s.p_nodes.nodes.iter().map(|(pn, _)| pn).next().expect("the p node 20");
        if fixed {
            s.fix_p_node(pn);
        }
        unknown(&mut s, p);
        (s, p)
    }

    #[test]
    fn a_tangent_with_a_free_p_node_gives_no_p_node_symmetry() {
        let (s, p) = tangent_system(false);
        assert!(!s.prune_fixed_p_node_symmetries(p));
    }

    #[test]
    #[should_panic(expected = "the symmetry of a TANGENT to a line with a fixed parameter")]
    fn a_tangent_with_a_fixed_p_node_stops_the_p_node_symmetries() {
        let (s, p) = tangent_system(true);
        let _ = s.prune_fixed_p_node_symmetries(p);
    }

    #[test]
    #[should_panic(expected = "the rules of a symmetry star in DCM2_prune_part_symmetries (task B.4)")]
    fn a_symmetry_star_in_a_partition_with_p_nodes_stops() {
        let (mut s, p) = system();
        let d = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident");
        let list = s.partitions[p].system_dimensions;
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
        s.d_nodes[d].kind = ConstraintKind(41);
        let _ = s.prune_part_symmetries(p);
    }
}
