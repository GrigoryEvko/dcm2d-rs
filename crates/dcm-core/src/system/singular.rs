//! The singular mode and the evaluate of the degree of singularity (task B.6).
//!
//! `DCM2_idim_sys_manager::degree_of_singularity` (0x697310) calls `degree_of_singularity_after_evaluate` (0x97c3a0)
//! for each partition of a satisfied model. That function sets the singular mode (the manager globals byte +251) and
//! option 10030 (`FSOLVE_NON_ALGEBRAIC`) with a `DCM2_temp_set_singular_block`, runs `autodim_evaluate` (0x2a5d00),
//! and puts the two values back. The result is the degree of singularity of the partition (+3088), which
//! `update_degree_of_singularity` (0x97d050) writes at the end of `resolve_geometries`.
//!
//! The readers of the byte +251:
//!
//! - `correct_s_indices_required` (0x635ab0, [`System::correct_s_indices`]) gives `true`.
//! - `resolve_singular_subsystems` (0x637b50, [`System::resolve_singular_subsystems`]) gives `false`.
//! - `resolve_level` (0x637bb0, `partition_resolve_level` in `system/resolve.rs`): a node with a low s index gets
//!   the flag of `resolve_more` and the level 0. A node with a singular s index, or with an s index of the case 0, gets
//!   the level 0.
//! - `seek_numerical` (0x648f90, `numeric/seek.rs`): the byte selects the numeric solve of a result 3.
//! - `resolvable_if_split` (0x903920, `system/split_off.rs`).

use dcm_frustum::app::Application;

use super::nodes::{GNode, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::numeric::subdiagram::VRecord;
use crate::options::keys;

/// The key of option 10240 (`FAUTODIM_V56`): `autodim_evaluate` calls `order_dcm` only if it is off.
const AUTODIM_V56: i32 = 10_240;

/// The saved values of a `DCM2_temp_set_singular_block` (0x97c1f0 and its destructor 0x97d120): the byte +251 (+0
/// of the block) and option 10030 (+1) before the block. `None` if the block does not put them back (+16 is 0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SingularBlock {
    /// The byte +251 and option 10030 before the block, if the destructor puts them back
    kept: Option<(bool, bool)>,
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::correct_s_indices_required()` (0x635ab0): `true` with the singular mode (manager
    /// globals byte +251), with a model box (+3280, null in the port), in the modes 4 and 5, or when the system solves
    /// for the first-order analysis ([`Self::solving_for_foa`]). Else the g2 globals byte +8
    /// ([`super::Globals::correct_s_indices_required`]). O(1).
    ///
    /// Only a part of the readers of the g2 byte +8 call this function: `calculate_s_index` (0x90fa80) reads the byte
    /// directly, except at its line 490.
    #[must_use]
    pub fn correct_s_indices(&self, p: Id<Partition>) -> bool {
        self.globals.singular_mode
            || matches!(self.partitions[p].mode, 4 | 5)
            || self.solving_for_foa(p)
            || self.globals.correct_s_indices_required
    }

    /// `DCM2_idimension_system::resolve_singular_subsystems()` (0x637b50): `false` with the singular mode (manager
    /// globals byte +251), with a model box (+3280, null in the port), and in the modes 4 and 5. Else "not
    /// `solving_for_foa`" ([`Self::solving_for_foa`]). O(1).
    #[must_use]
    pub fn resolve_singular_subsystems(&self, p: Id<Partition>) -> bool {
        !self.globals.singular_mode && !matches!(self.partitions[p].mode, 4 | 5) && !self.solving_for_foa(p)
    }

    /// `D3U_option<bool>::set_option_internal(value, true)` (0x97c150) of option 10030: a change of the value calls
    /// the post-change function of the option, `post_change_reset` (0x3363a0), which resets the manager with (false,
    /// false). O(n) in the partitions and the nodes for a reset, else O(1).
    fn set_solve_non_algebraic(&mut self, value: bool) {
        use dcm_types::enums::SetOptionReturn;
        let outcome = (self.globals.options).set_key(keys::SOLVE_NON_ALGEBRAIC, i32::from(value), || false);
        if outcome.code == SetOptionReturn::OkChange && outcome.reset {
            self.reset_manager(false, false);
        }
    }

    /// The constructor of `DCM2_temp_set_singular_block(sys, true)` (0x97d0f0 and 0x97c1f0). O(1), plus the reset of
    /// a change of option 10030.
    ///
    /// 1. If the byte +251 is set and option 10030 is on, the block does not put the values back (+16 = 0).
    /// 2. The block keeps the byte +251 and option 10030.
    /// 3. The byte +251 becomes 1, and option 10030 becomes on (`set_option_internal`, a change
    ///    resets the manager).
    pub fn set_singular_block(&mut self) -> SingularBlock {
        let option = self.globals.options.flag(keys::SOLVE_NON_ALGEBRAIC);
        let restore = !(self.globals.singular_mode && option);
        let kept = (self.globals.singular_mode, option);
        self.globals.singular_mode = true;
        self.set_solve_non_algebraic(true);
        SingularBlock {
            kept: restore.then_some(kept),
        }
    }

    /// The destructor of `DCM2_temp_set_singular_block` (0x97d120, inlined at 0x97c3e0 thru 0x97c43c): the byte +251
    /// and then option 10030 get their kept values. O(1), plus the reset of a change of option 10030.
    pub fn restore_singular_block(&mut self, block: SingularBlock) {
        if let Some((byte, option)) = block.kept {
            self.globals.singular_mode = byte;
            self.set_solve_non_algebraic(option);
        }
    }

    /// `DCM2_idimension_system::degree_of_singularity_after_evaluate()` (0x97c3a0): the singular block,
    /// [`Self::autodim_evaluate`], and the restore of the block. The result is the degree of singularity of the
    /// partition (+3088), also when the evaluate fails. O(n²) in the nodes, as the plan.
    ///
    /// # Panics
    ///
    /// Where [`Self::autodim_evaluate`] panics.
    pub fn degree_of_singularity_after_evaluate(&mut self, p: Id<Partition>) -> i32 {
        let block = self.set_singular_block();
        self.autodim_evaluate(p);
        let degree = self.partitions[p].singularity_degree;
        self.restore_singular_block(block);
        degree
    }

    /// `DCM2_idimension_system::autodim_evaluate()` (0x2a5d00): an evaluate with no output. The result is `false` if
    /// a step fails, and then `clean_up_abort` runs. O(n²) in the nodes, as the plan.
    ///
    /// 1. `reset(false, false, false, false)`, then the byte +2436 = 1 ([`Partition::compute_statuses`]).
    /// 2. `order_dcm` if option 10240 (`FAUTODIM_V56`) is off. Then the apply-transforms state 1.
    /// 3. `splines_and_conics_set_from_previous`, `initialise_nodes(false)`, and `regenerate_all_parametrics`.
    /// 4. `resolve_geometries(0, null, 0, false, false)` ([`Self::resolve_geometries`]).
    /// 5. The state 2, `reset_for_compute(false)`, `jiggle_nodes()` (the jiggle of the resolved and the unresolved list
    ///    with 1.0, then the dynamic root update of the d lists), and `compute_resolved(true, false, false)`.
    /// 6. The state 1, `reset_for_compute(false)`, `compute_resolved(false, false, false)`, and
    ///    `set_solved_statuses`.
    /// 7. The word +2805 = 0 ([`Partition::stale`] and [`Partition::evaluated`]), and `set_e_status(1)`.
    /// 8. `process_pruned_only_bonds` on the auto-dimension list (+2912), slot 344 (`set_output_status(dcm_status())`)
    ///    on the v nodes of the lists +2912 and +2920, `process_statuses(0, false, true, false)`, and
    ///    `reprocess_pruned_bonds` on the list +2912. The lists hold the candidate of the auto-dimension.
    /// 9. `splines_and_conics_set_from_previous` again. Then each spline of the resolved list that
    ///    `a_regenerated_parametric(false)` accepts gives `zero_transform(true)` to the geometry of its original (slot
    ///    62). Then `mark_angle_underdefined`.
    ///
    /// # Panics
    ///
    /// For a conic or a set in `splines_and_conics_set_from_previous`, for the stops of
    /// [`Self::regenerate_all_parametrics`], and for the panics of the steps.
    pub fn autodim_evaluate(&mut self, p: Id<Partition>) -> bool {
        self.use_g2(p);
        self.reset_with(p, false, false, false, false);
        self.partitions[p].compute_statuses = true;
        if !self.globals.options.flag(AUTODIM_V56) {
            self.order_dcm(p);
        }
        self.globals.apply_state = ApplyState(1);
        self.splines_and_conics_set_from_previous(p);
        self.initialise_nodes(p, false);
        self.regenerate_all_parametrics(p);
        if !self.autodim_solve(p) {
            self.clean_up_abort(p);
            return false;
        }
        let partition = &mut self.partitions[p];
        partition.stale = false;
        partition.evaluated = false;
        partition.e_status = 1;
        // `process_pruned_only_bonds(+2912)` (0x633d30): a d node with the internal status 14 gets
        // `correct_pruned_status`. Then slot 344 (`set_output_status(dcm_status(), false)`) of each v node of the
        // lists +2912 and +2920.
        let auto = self.partitions[p].auto_dimensions;
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, auto) {
            if self.d_nodes[d].s_status[k] == 14 {
                self.correct_pruned_status(d);
            }
        }
        for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, auto) {
            let s = self.d_dcm_status(d);
            self.set_d_output_status(d, s);
        }
        if let Some(list) = self.partitions[p].auto_radii {
            self.set_r_list_output_statuses(list);
        }
        self.process_statuses_with(p, 0, false, true, false);
        // `reprocess_pruned_bonds(+2912)` (0x633da0): `correct_pruned_output_status` of each d node.
        for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, auto) {
            self.correct_pruned_output_status(d);
        }
        self.set_from_previous_and_zero_spline_transforms(p);
        self.mark_angle_underdefined(p);
        true
    }

    /// The tail of `autodim_evaluate` (0x2a5d00) and of `autodim_re_evaluate` (0x2a5fa0):
    /// `splines_and_conics_set_from_previous`, then each spline of the resolved list that
    /// `a_regenerated_parametric(false)` accepts gives `zero_transform(true)` to the geometry of its original (slot
    /// 62). O(n) in the resolved nodes.
    ///
    /// # Panics
    ///
    /// For the panics of `splines_and_conics_set_from_previous`.
    pub(crate) fn set_from_previous_and_zero_spline_transforms(&mut self, p: Id<Partition>) {
        self.splines_and_conics_set_from_previous(p);
        let resolved = self.partitions[p].resolved;
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if self.geometry(g).kind == GeometryKind::SPLINE && self.a_regenerated_parametric(g, false) {
                let original = self.split_original(g);
                self.zero_geometry_transforms(original);
            }
        }
    }

    /// `DCM2_geometry::zero_transform(true)` (0x5b5620) of the geometry of `g`: the five transform slots (+56 thru
    /// +280), then the rigid concatenation (+336) and its copy (+344) if they exist, become the identity
    /// (`set_identity`, which keeps the kind of the scale). O(1).
    ///
    /// For a uni- or a bi-scalable set (the types 8 and 9), each transform becomes the directed identity
    /// (`set_directed_identity`, 0xb17d70) of the scale direction. The original reads the direction (slot 77 or 78
    /// with `(false, true)`) again for each transform: with no cached direction, each read asks the application.
    pub(crate) fn zero_geometry_transforms(&mut self, g: Id<GNode>) {
        let n = self.geometry(g).slots.slots.len();
        for i in 0..n {
            self.zero_one_transform(g, |slots| Some(&mut slots.slots[i]));
        }
        self.zero_one_transform(g, |slots| slots.rigid.as_mut());
        self.zero_one_transform(g, |slots| slots.rigid_copy.as_mut());
    }

    /// One transform of `DCM2_geometry::zero_transform` (0x5b5620): the transform that `pick` gives (if it exists)
    /// becomes the identity, or the directed identity of the scale direction for the types 8 and 9. The direction is
    /// read only for a transform that exists. O(1).
    pub(crate) fn zero_one_transform(
        &mut self,
        g: Id<GNode>,
        pick: impl Fn(&mut crate::model::view::TransformSlots) -> Option<&mut crate::model::transform::Transform2d>,
    ) {
        if pick(&mut self.geometry_mut(g).slots).is_none() {
            return;
        }
        let direction = matches!(self.geometry(g).kind.0, 8 | 9).then(|| self.aniso_set_direction(g, true));
        let t = pick(&mut self.geometry_mut(g).slots).expect("the transform exists");
        match direction {
            Some(e) => t.set_directed_identity(e),
            None => t.set_identity(),
        }
    }

    /// Steps 4 thru 6 of [`Self::autodim_evaluate`]. The result is `false` at the first step that fails. O(n²) in
    /// the nodes.
    fn autodim_solve(&mut self, p: Id<Partition>) -> bool {
        if !self.resolve_geometries(p) {
            return false;
        }
        self.globals.apply_state = ApplyState(2);
        if !self.reset_for_compute(p, false) {
            return false;
        }
        self.jiggle_resolved_list(p, 1.0);
        self.jiggle_unresolved_list(p, 1.0);
        self.dynamic_root_update_lists(p);
        if !self.compute_resolved(p, true, false, false) {
            return false;
        }
        self.globals.apply_state = ApplyState(1);
        self.reset_for_compute(p, false) && self.compute_resolved(p, false, false, false) && self.set_solved_statuses(p)
    }

    /// `DCM2_idimension_system::splines_and_conics_set_from_previous()` (0x63c730): if the global data counts a spline
    /// (+28) or a conic (+32), `DCM2_g_node_list::splines_and_conics_set_from_previous` (0x72cb40) on the unknown list
    /// (+56), the resolved list (+72), and the unresolved list (+80). O(n) in the g nodes, plus the control points of
    /// each spline.
    ///
    /// Each node of a list, from the head:
    ///
    /// - A spline that is its own original (slot 62): `DCM2_spline::set_from_previous` (0x5dd310), the copy of the
    ///   curve "previous" (+2816) into the curve (+520) with `DCM2_spl_2d::operator=`. The limits do not change.
    /// - A conic that is its own original: `DCM2_conic::set_from_previous` (0x306b60), `DCM2_con_2d::operator=` of
    ///   the cache "previous" (+1080) into the cache "app-con" (+544) ([`super::conic::Con2d::assign_from`]).
    /// - Each other node: the same walk on its member list (slot 26), if it has one ([`Self::list_set_from_previous`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::list_set_from_previous`].
    pub(crate) fn splines_and_conics_set_from_previous(&mut self, p: Id<Partition>) {
        if !self.splines_or_conics(p) {
            return;
        }
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.list_set_from_previous(list);
        }
    }

    /// `DCM2_g_node_list::splines_and_conics_set_from_previous()` (0x72cb40) of the list `list`, from the head. A node
    /// with a member list (slot 26) gets the same walk on that list. O(n) in the nodes and the members.
    ///
    /// # Panics
    ///
    /// For a node with the set type bits and no member list in the port (a relative transform node, task B.5).
    fn list_set_from_previous(&mut self, list: Id<crate::model::list::NodeList<super::nodes::GNode>>) {
        const SET_TYPE_BITS: u32 = 0x0400_0380;
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            let geometry = self.geometry(g);
            let (kind, type_bit) = (geometry.kind, geometry.type_bit);
            let own = self.split_original(g) == g;
            match kind {
                GeometryKind::SPLINE if own => {
                    let spline = self.spline_mut(g);
                    spline.curve = spline.previous.clone();
                }
                GeometryKind::CONIC if own => {
                    // `DCM2_con_2d::operator=` of "previous" (+1080) into "app-con" (+544).
                    let conic = self.conic_mut(g);
                    let previous = conic.copies[super::conic::PREVIOUS].clone();
                    conic.app.assign_from(&previous);
                }
                _ if self.is_app_set(g) => {
                    let members = self.set_members_list(g);
                    self.list_set_from_previous(members);
                }
                _ => assert!(
                    type_bit & SET_TYPE_BITS == 0,
                    "splines_and_conics_set_from_previous (0x72cb40) of the members of a node with no member list \
                     comes with task B.5"
                ),
            }
        }
    }

    /// `DCM2_idimension_system::update_degree_of_singularity()` (0x97d050): +3088 becomes 0, then each node of the
    /// resolved list with a numerical node (slot 124) adds the singular count of its subdiagram (+2608) and calls
    /// `DCM2_subdiagram::set_singular_vs` (0x97cfb0), which sets the bit 0x10 of +228 of each v node of the singular
    /// list (+3648) and the byte +3092 of its partition. O(1).
    ///
    /// Only `start_point_singularity_analysis` (0x97ec20, `numeric/singularity.rs`) writes the singular count and the
    /// singular list. The walk goes from the head of the resolved list (+72). A node with a subdiagram is a
    /// numerical node (slot 992, then slot 1000 `get_subdiagram`, +528). The sum wraps as the `add` of the original.
    /// O(n) in the resolved nodes and the singular lists.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_singular_vs`].
    pub fn update_degree_of_singularity(&mut self, p: Id<Partition>) {
        let mut degree = 0_i32;
        let resolved = self.partitions[p].resolved;
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            let Some(s) = self.g_nodes[g].subdiagram.as_deref() else {
                continue;
            };
            degree = degree.wrapping_add(s.singular_count);
            let list = s.singular_list.clone();
            self.set_singular_vs(&list);
        }
        self.partitions[p].singularity_degree = degree;
    }

    /// `DCM2_subdiagram::set_singular_vs()` (0x97cfb0): each v node of the singular list, from its front, gets the
    /// bit 0x10 of +228, and its partition (slot 224, `idim_sys`) gets the byte +3092. O(k) in the list and the
    /// singular nodes of the partition.
    ///
    /// A system node (slot 129, `system(false)`: `d_system` or [`Self::r_system`]) gives the bit to its
    /// application partner (slot 130, `application_partner`) in place of itself, and a system node with no partner
    /// changes nothing. The partner of an r node is null (`DCM2_v_node::application_partner`, 0x45be50). The partner of
    /// a d node (0x3ffe40) comes from the equal distance handler of its helper object (+288, slot 4): only
    /// `DCM2_equal_distance_handler` gives a handler, and each other helper and a d node with no helper give null.
    /// Measured with `gdb` in the CAD seeds 6701 and 33437: the system node is a CONCENTRIC (`DCM2_copy_d_node`) with
    /// no helper.
    ///
    /// An e node (`DCM2_e_node::system(false)`, 0x458210) is a system node if its list is not the `equation_list`
    /// (+184) or the `dormant_equation_list` (+192) of its partition. The port has no dormant equation list, thus a
    /// system e node is in the `system_equation_list` (+200). The partner of an e node is null
    /// (`DCM2_v_node::application_partner`).
    ///
    /// # Panics
    ///
    /// For an internal distance with an equal distance handler:
    /// `DCM2_equal_distance_handler::application_partner` (0x46f510) is not in the slice.
    pub fn set_singular_vs(&mut self, list: &[VRecord]) {
        for &record in list {
            let v = match record {
                VRecord::V(v) => v,
                VRecord::E(e) => {
                    let p = self.partition_of_e(e);
                    let partition = &mut self.partitions[p];
                    if self.e_nodes[e].links.list() != partition.equations {
                        continue;
                    }
                    if !partition.singular_vs.contains(&record) {
                        partition.singular_vs.push(record);
                    }
                    partition.singular_set = true;
                    continue;
                }
            };
            let system = match v {
                VNode::D(d) => self.d_system(d),
                VNode::R(r) => self.r_system(r),
            };
            if system {
                if let VNode::D(d) = v {
                    assert!(
                        !matches!(
                            self.d_nodes[d].equal,
                            Some(super::equal_distance::EqualLink::Handler { .. })
                        ),
                        "DCM2_equal_distance_handler::application_partner (0x46f510) of a system d node in \
                         set_singular_vs (0x97cfb0) is not in the slice"
                    );
                }
                continue;
            }
            // Slot 224 (`idim_sys`): the owner of the list of the node. An r node can be in the radius list (+160) or
            // in the system radius list of its partition.
            let p = match v {
                VNode::D(d) => self.partition_of_d(d),
                VNode::R(r) => {
                    let list = self.r_nodes[r].links.list_field();
                    self.partition_list
                        .iter()
                        .copied()
                        .find(|&p| {
                            let partition = &self.partitions[p];
                            list.is_some() && (partition.radii == list || partition.system_radii == list)
                        })
                        .expect("an r node of a singular list is in a radius list of a partition")
                }
            };
            let partition = &mut self.partitions[p];
            if !partition.singular_vs.contains(&record) {
                partition.singular_vs.push(record);
            }
            partition.singular_set = true;
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Make a system with two points and a distance between them.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.add_d(AppPtr::from_addr(3), g[0], g[1]).expect("a distance");
        s.app.take_log();
        s
    }

    #[test]
    fn the_block_sets_the_byte_and_the_option_and_puts_them_back() {
        let mut s = system();
        s.set_option2(keys::SOLVE_NON_ALGEBRAIC, 0);
        let main = s.main;
        let block = s.set_singular_block();
        assert!(s.globals.singular_mode && s.globals.options.flag(keys::SOLVE_NON_ALGEBRAIC));
        assert!(s.correct_s_indices(main) && !s.resolve_singular_subsystems(main));
        s.restore_singular_block(block);
        assert!(!s.globals.singular_mode && !s.globals.options.flag(keys::SOLVE_NON_ALGEBRAIC));
        assert!(!s.correct_s_indices(main) && s.resolve_singular_subsystems(main));
    }

    /// `set_singular_vs` (0x97cfb0): an application d node gets the bit and its partition the byte +3092. A system d
    /// node with no helper object has no application partner, thus it changes nothing.
    #[test]
    fn set_singular_vs_marks_the_application_nodes_only() {
        let mut s = system();
        let main = s.main;
        let d = crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].dimensions)[0];
        let system_list = s.partitions[main].system_dimensions;
        crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(system_list), None);
        assert!(s.d_system(d));
        let v = VRecord::V(VNode::D(d));
        s.set_singular_vs(&[v]);
        assert!(s.partitions[main].singular_vs.is_empty() && !s.partitions[main].singular_set);
        let dimensions = s.partitions[main].dimensions;
        crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(dimensions), None);
        assert!(!s.d_system(d));
        s.set_singular_vs(&[v]);
        assert_eq!(s.partitions[main].singular_vs, [v]);
        assert!(s.partitions[main].singular_set);
    }

    /// `set_singular_vs` (0x97cfb0) of an e node of the `equation_list` (+184): `DCM2_e_node::system(false)`
    /// (0x458210) is false, thus the e node gets the bit and its partition the byte +3092.
    #[test]
    fn set_singular_vs_marks_an_application_e_node() {
        let mut s = system();
        s.app.equations.insert(9, (0, 1.0));
        let e = s.add_e(AppPtr::from_addr(9)).expect("an equation");
        let p = s.partition_of_e(e);
        let v = VRecord::E(e);
        assert_eq!(s.e_nodes[e].links.list(), s.partitions[p].equations);
        s.set_singular_vs(&[v, v]);
        assert_eq!(s.partitions[p].singular_vs, [v]);
        assert!(s.partitions[p].singular_set);
    }

    #[test]
    fn a_block_in_the_singular_mode_with_the_option_on_keeps_the_values() {
        let mut s = system();
        s.globals.singular_mode = true;
        let block = s.set_singular_block();
        assert_eq!(block.kept, None);
        s.restore_singular_block(block);
        assert!(s.globals.singular_mode);
    }

    #[test]
    fn the_degree_of_a_satisfied_distance_is_0() {
        let mut s = system();
        assert_eq!(s.degree_of_singularity(), (0, 0));
        assert!(!s.globals.singular_mode);
        let main = s.main;
        assert_eq!(s.partitions[main].e_status, 1);
    }
}
