//! The test of a temporary d node in `DCM_check_type` (task CC.2): `DCM2_node_mover` (0x68a9c0 thru 0x688db0),
//! `DCM2_idimension_system::check(dimension, type, g1, g2, app, &changed)` (0x2dcf90), and
//! `DCM2_idimension_system::check_d_node(d)` (0x2db8a0) with its measures.
//!
//! The check makes a d node of the type in the system dimension list (+144) of the partition of g1, with no
//! application pointer and a plain `DCM2_dimension` (the value 0.0 and `DCM_DIMENSION_NON_RIGID`). The node is
//! passive. Then `check_d_node` measures the d node in the solved state, in the jiggled state 6, and (if the partition
//! has no byte +2806) in the second jiggled state 9. The check compares the measures: a measure that changes in a
//! jiggle shows a dimension that the model can take. Last, the d node goes.

use core::f64::consts::TAU;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode};
use super::{Partition, System};
use crate::measure::generate_dimensions::HelpEnd;
use crate::measure::residual::dm_measured_value;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::TStatus;
use crate::model::view::ApplyState;

/// The bit 0 of the d node flag word +296: the d node joins two identical geometries.
const D_IDENTITY: u32 = 1;
/// The bit 16 of the g node flag word +488 (the bit 0 of the byte +490), which the last test of `check_d_node` reads.
const G_FLAG_16: u32 = 0x1_0000;
/// The apply states whose jiggled state is 5 in `check_d_node` (the mask 0x2130 at 0x2dba01): 4, 5, 8, and 13.
const JIGGLE_5_STATES: u32 = 0x2130;

/// `DCM2_node_mover` (56 bytes): it moves a g node into a list for the check, and back to its position. For a set
/// member, the set moves and the member stays in the member list. Else the node moves, and then the offset base of
/// its node data, if that is a different node.
#[derive(Clone, Copy, Debug)]
pub(crate) struct NodeMover {
    /// The g node (+0)
    pub node: Id<GNode>,
    /// The list of the node (or of its set) before the move (+8)
    pub old_list: Option<Id<NodeList<GNode>>>,
    /// The next node of the node (or of its set) before the move, if it is not that node (+32): the move back puts
    /// the node before it
    pub old_next: Option<Id<GNode>>,
    /// The list of the offset base before the move (+16)
    pub base_old_list: Option<Id<NodeList<GNode>>>,
    /// The next node of the offset base before the move (+40). The original keeps it only if the next node of that
    /// next node is not the offset base (the test at 0x688d93), thus a list of two nodes keeps no next node.
    pub base_old_next: Option<Id<GNode>>,
    /// The list of the move (+24)
    pub target: Id<NodeList<GNode>>,
    /// The byte +48: the node is in the list of the move
    pub moved: bool,
}

impl NodeMover {
    /// The mover of `node` into `target`, as `DCM2_idim_sys_manager::check` (0x690530) makes it on the stack: no move.
    #[must_use]
    pub(crate) const fn new(node: Id<GNode>, target: Id<NodeList<GNode>>) -> Self {
        Self {
            node,
            old_list: None,
            old_next: None,
            base_old_list: None,
            base_old_next: None,
            target,
            moved: false,
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_node_mover::move()` (0x68ab60, its part 0x688cf0). O(1) plus the depth of the offset tree.
    ///
    /// If the node is not moved, +16 becomes null, and:
    /// - For a set member (`my_set(false)`): the mover keeps the list and the next node of the set, then
    ///   `DCM2_g_node::move_to_list(target, null)` (slot 20, 0x5fae20) puts the set at the head of the target. The
    ///   member stays in the member list.
    /// - Else the mover keeps the list and the next node of the node, and slot 20 moves the node. Then, if the offset
    ///   base of the node data (slot 13, `offset_base`) is a different node, the mover keeps its list and its next
    ///   node (refer to [`NodeMover::base_old_next`]), and slot 20 moves the base to the head of the target too.
    ///
    /// `gdb` measured the wide model of the seed 4984: the second `DCM_check_type(DISTANCE, 9, 6)` moves the internal
    /// set of the spline 7 (the point 6 is a member), and the point stays in the member list.
    pub(crate) fn mover_move(&mut self, mover: &mut NodeMover) {
        if mover.moved {
            return;
        }
        mover.base_old_list = None;
        let g = mover.node;
        if let Some(set) = self.my_set(g) {
            let links = &self.g_nodes[set].links;
            mover.old_list = links.list_field();
            mover.old_next = links.next().filter(|&n| n != set);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(mover.target), None);
            mover.moved = true;
            return;
        }
        let links = &self.g_nodes[g].links;
        mover.old_list = links.list_field();
        mover.old_next = links.next().filter(|&n| n != g);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(mover.target), None);
        let base = self.offset_base(g);
        if base != g {
            let links = &self.g_nodes[base].links;
            mover.base_old_list = links.list_field();
            let next = links.next();
            let next_of_next = next.and_then(|n| self.g_nodes[n].links.next());
            if next_of_next != Some(base) {
                mover.base_old_next = next;
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, base, Some(mover.target), None);
        }
        mover.moved = true;
    }

    /// `DCM2_node_mover::move_back()` (0x68ac30, its part 0x688db0): a moved node goes back to its list, before its
    /// old next node (or to the head, if it was alone). For a set member, the set goes back. Else the offset base goes
    /// back first (if it is a different node), and then the node. Then +16, +32, and +40 become null. O(1) plus the
    /// depth of the offset tree.
    pub(crate) fn mover_move_back(&mut self, mover: &mut NodeMover) {
        if !mover.moved {
            return;
        }
        let g = mover.node;
        if let Some(set) = self.my_set(g) {
            move_to_list(
                &mut self.g_nodes,
                &mut self.g_lists,
                set,
                mover.old_list,
                mover.old_next,
            );
        } else {
            let base = self.offset_base(g);
            if base != g {
                move_to_list(
                    &mut self.g_nodes,
                    &mut self.g_lists,
                    base,
                    mover.base_old_list,
                    mover.base_old_next,
                );
            }
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, mover.old_list, mover.old_next);
        }
        mover.moved = false;
        mover.base_old_list = None;
        mover.old_next = None;
        mover.base_old_next = None;
    }

    /// `DCM2_idimension_system::check(dimension, kind, g1, g2, null, &changed)` (0x2dcf90) in the partition `p`. The
    /// result is a `DCM_check_result` value. O(n) plus the measures.
    ///
    /// 1. The d node constructor (0x405980) with the plain dimension, the list +144 of `p`, and no application
    ///    pointer. `DCM2_encode_help_points` gives 0 with no callback: the application pointer is null and slot 19 of
    ///    the dimension (0x37f5c0) gives 0. `DCM_check_dimension` gives a null dimension and its application pointer:
    ///    the constructor is that of `add_d` (the callbacks of `DCM2_encode_help_points`), in the list +144.
    /// 2. Slot 39 (`just_constructed`), slot 52 (`activate(true)`), and `make_passive`.
    /// 3. Without `changed`, slot 50 (`update_cache(true)`). The plain dimension answers each read: refer to
    ///    `update_data_cache`. An application d node reads its callbacks.
    /// 4. [`Self::check_d_node`].
    /// 5. The dimension data loses its dimension (+136 of the data is null), and slot 21 (`erase`) deletes the d node.
    ///
    /// The `DCM2_directed_dimension` of `DCM_check_directed` has the value 0.0 and the rigidity 0 of its
    /// `DCM2_dimension` base too, and its slot 9 gives the type 1 and its vector to the read of step 3 (refer to
    /// [`crate::model::dimension::DimensionData::internal_direction`]).
    ///
    /// The type 18 makes a `DCM2_normal_d_node` (0x73ea00) in place of a plain d node: refer to
    /// [`Self::idim_check_with_value`].
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::check_d_node`].
    pub(crate) fn idim_check(
        &mut self,
        p: Id<Partition>,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
        changed: bool,
        dimension: super::check::CheckDimension,
    ) -> i32 {
        self.idim_check_with_value(p, kind, g1, g2, changed, dimension, 0.0, [None, None])
    }

    /// [`Self::idim_check`] with the value `value` of the dimension (+16 of the `DCM2_dimension`): the candidates of
    /// the auto-dimension (`check_and_add`, 0x2a4300) have the measured value of the model, and the checks of the
    /// manager the value 0.0. O(n) plus the measures.
    ///
    /// `help` gives the help points of a `DCM2_help_point_dimension` (a candidate of a curve, 0x2a4450) at the index
    /// of the end: refer to [`Self::set_help_sources`].
    ///
    /// # Panics
    ///
    /// As [`Self::idim_check`].
    #[expect(
        clippy::too_many_arguments,
        reason = "the arguments of the C++ method, the value and the help points of the dimension"
    )]
    pub(crate) fn idim_check_with_value(
        &mut self,
        p: Id<Partition>,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
        changed: bool,
        dimension: super::check::CheckDimension,
        value: f64,
        help: [Option<HelpEnd>; 2],
    ) -> i32 {
        let list = self.partitions[p].system_dimensions;
        let app = matches!(dimension, super::check::CheckDimension::App(_));
        let d = if let super::check::CheckDimension::App(ad) = dimension {
            // `DCM_check_dimension` gives a null dimension and the application pointer: the constructor makes the
            // dimension data of an application d node, with the callbacks of `DCM2_encode_help_points`.
            self.new_d_node_in(list, ad, g1, g2, kind)
        } else {
            let d = self.construct_plain_d_node(g1, g2, kind, list);
            // The `DCM2_dimension` of `DCM2_idim_sys_manager::check` (0x691b50): the value 0.0 at +16.
            self.d_nodes[d].data.internal_source = Some(value);
            d
        };
        if kind == ConstraintKind::NORMAL {
            // The constructor of `DCM2_normal_d_node` (0x73ea00) after the base constructor: +312 is null, and +320 is
            // the node itself. With a `DCM2_dimension`, the data +84 gets its slot 26, `DCM2_dimension::norm_alignment`
            // (0x388de0, also the slot of a `DCM2_help_point_dimension`, measured with `gdb` in the API seed 4824): 3.
            self.d_nodes[d].normal = Some(super::normal::NormalPart::Normal(Default::default()));
            if !app {
                self.d_nodes[d].data.alignments[3] = 3;
            }
        }
        if let super::check::CheckDimension::Directed(vector) = dimension {
            self.d_nodes[d].data.internal_direction = Some(vector);
        }
        self.set_help_sources(d, help);
        self.just_constructed(d);
        self.activate(d);
        self.make_passive(d);
        if !changed {
            self.update_d_cache(d, true);
        }
        let result = self.check_d_node(p, d);
        self.d_nodes[d].data.internal_source = None;
        self.d_nodes[d].data.internal_direction = None;
        self.erase_d_node(d);
        result
    }

    /// The help points of a `DCM2_help_point_dimension` (+136 of the data of `d`) for `DCM2_encode_help_points` of the
    /// d node constructor (0x405980): slot 19 of the dimension (`n_help_points`, 0x37f8c0) is not 0, and slot 20
    /// (`dimension_point(null, g)`, 0x380800) gives the help point on the geometry of each end. Each position in
    /// `help` makes a help point at that end, with the source of the dimension at the same position: the help point of
    /// a circle is a help vector, and the help point of an ellipse a help parameter (the end and the source get the
    /// parameter, as `make_help_coincident` does). O(1).
    pub(crate) fn set_help_sources(&mut self, d: Id<DNode>, help: [Option<HelpEnd>; 2]) {
        for (i, h) in help.into_iter().enumerate() {
            let Some(h) = h else { continue };
            if let Some(t) = h.parameter {
                let mut source = crate::model::help_parameter::HelpParameter::new(false);
                source.base = t;
                let mut end = crate::model::help_parameter::ParameterEnd::new(false);
                end.help = source;
                let data = &mut self.d_nodes[d].data;
                data.help_points[i] = true;
                data.parameters[i] = Some(end);
                data.help_point_source[i] = Some(source);
                continue;
            }
            let h = Vec2::new(h.point[0], h.point[1]);
            let g = self.bonds[self.d_nodes[d].bonds[i]].g_node;
            let kind = self.geometry(g).kind;
            let mut source =
                crate::model::help_vector::VectorEnd::new(kind).expect("a help point dimension has a help vector");
            source.new_vector(h);
            let data = &mut self.d_nodes[d].data;
            data.help_points[i] = true;
            data.vectors[i] = crate::model::help_vector::VectorEnd::new(kind);
            data.vector_source[i] = Some(source);
        }
    }

    /// `DCM2_idimension_system::check(dimension, type, g, null)` (0x2dd6c0) in the partition `p` for a dimension of the
    /// value `value` on one geometry (a radius of the auto-dimension). The result is a `DCM_check_result` value. O(1)
    /// plus the jiggle.
    ///
    /// 1. The r node constructor (0x9401d0) with the dimension, `g`, the system radius list (+152), and no application
    ///    pointer. `DCM2_v_node::make_readout` (0xb853f0) has no body. Then `DCM2_hr_node::passify` of its radius bond.
    /// 2. [`Self::check_r_node`].
    /// 3. The dimension data loses its dimension (+136 is null), and slot 21 (`erase`) deletes the r node. A system r
    ///    node sends no `erased_node`.
    pub(crate) fn idim_check_r(&mut self, p: Id<Partition>, kind: ConstraintKind, g: Id<GNode>, value: f64) -> i32 {
        self.idim_check_r_with(p, kind, g, dcm_types::AppPtr::NULL, Some(value))
    }

    /// The temporary r node of `check_r` (0x2dd760) and of [`Self::idim_check_r`]: the r node constructor with the
    /// application pointer `ad` and the value of the dimension (`None` for a null dimension), then the steps 2 and 3
    /// of [`Self::idim_check_r`]. The constructor reads no callback, and the erase of a system r node sends no
    /// `erased_node`. O(1) plus the jiggle.
    pub(crate) fn idim_check_r_with(
        &mut self,
        p: Id<Partition>,
        kind: ConstraintKind,
        g: Id<GNode>,
        ad: dcm_types::AppPtr,
        value: Option<f64>,
    ) -> i32 {
        let list = self.system_radius_list(p);
        let r = self.insert_r_node(list, ad, g, kind, value);
        let bond = self.r_nodes[r].bond;
        self.passify_radius_bond(bond);
        let result = self.check_r_node(p, r);
        self.r_nodes[r].data.internal_source = None;
        self.erase_r_node(r);
        result
    }

    /// `DCM2_idimension_system::check_r_node(r)` (0x2db6d0): a radius that does not change in a jiggle is not possible.
    /// The result is a `DCM_check_result` value. O(1) plus the jiggle.
    ///
    /// 1. The apply state 1 with the last command 9, else 0. `DCM2_dm_measured_radius` (0x38a9a0) of the type of `r` on
    ///    the geometry G of its radius bond gives m0. No measure gives 1.
    /// 2. The apply state 2: the state of the step 1 is not in the mask 0x2130 (4, 5, 8, and 13). With the stale byte
    ///    +2805: the byte becomes 0, the state 5, `jiggle_and_recompute(true, false, false, false)`, then the state 6.
    ///    Else the state 6 if the last command is not 9.
    /// 3. An internal status of G (in that state) of 11 or less gives the state 0 and 2.
    /// 4. Else the measure again gives m1, the state 0, and 2 if |m0 − m1| ≤ t (`comisd` with `setbe`: a NaN gives 2),
    ///    else 0. The tolerance t is 10 times the linear accuracy (g2 globals +88) if the t statuses +216, +224, and +228
    ///    of G are 2, else the linear resolution (manager globals +88).
    pub(crate) fn check_r_node(&mut self, p: Id<Partition>, r: Id<super::nodes::RNode>) -> i32 {
        let kind = self.r_nodes[r].kind;
        let g = self.radius_bonds[self.r_nodes[r].bond].g_node;
        let last_9 = self.partitions[p].last_command == 9;
        self.set_apply_transforms(p, ApplyState(i32::from(last_9)));
        let Some(m0) = self.dm_measured_radius(kind, g) else {
            return super::check::UNKNOWN;
        };
        let state = self.globals.apply_state.0;
        let mask_state = u32::try_from(state).is_ok_and(|s| s <= 13 && (JIGGLE_5_STATES >> s) & 1 != 0);
        self.set_apply_transforms(p, ApplyState(if mask_state { 5 } else { 2 }));
        if self.partitions[p].stale {
            self.partitions[p].stale = false;
            self.set_apply_transforms(p, ApplyState(5));
            self.jiggle_and_recompute(p, true, false, false, false);
            self.set_apply_transforms(p, ApplyState(6));
        } else if !last_9 {
            self.set_apply_transforms(p, ApplyState(6));
        }
        if self.s_status(g) <= 11 {
            self.set_apply_transforms(p, ApplyState(0));
            return super::check::NOT_POSSIBLE;
        }
        let m1 = self.dm_measured_radius(kind, g).unwrap_or(f64::NAN);
        self.set_apply_transforms(p, ApplyState(0));
        let t = &self.g_nodes[g].t_status;
        let tolerance = if [0, 2, 3].iter().all(|&i| t[i] == TStatus::Exact) {
            10.0 * self.globals.linear_accuracy
        } else {
            self.globals.resolutions.linear
        };
        let difference = (m0 - m1).abs();
        if difference.is_nan() || difference <= tolerance {
            super::check::NOT_POSSIBLE
        } else {
            super::check::POSSIBLE
        }
    }

    /// `DCM2_dm_measured_radius(type, &m, G)` (0x38a9a0) of the geometry of `g` in the present view: the radius of a
    /// circle (slot 54 with `true`) for RADIUS, the major or the minor radius of an ellipse (the slots 57 and 58 with
    /// `true`) for MAJOR_RADIUS and MINOR_RADIUS. `None` for the other cases. O(1).
    pub(crate) fn dm_measured_radius(&self, kind: ConstraintKind, g: Id<GNode>) -> Option<f64> {
        let geometry = self.geometry(g).kind;
        match kind {
            ConstraintKind::MAJOR_RADIUS if geometry == GeometryKind::ELLIPSE => {
                Some(self.ellipse_major_radius(g, true))
            }
            ConstraintKind::MINOR_RADIUS if geometry == GeometryKind::ELLIPSE => {
                Some(self.ellipse_minor_radius(g, true))
            }
            ConstraintKind::RADIUS => crate::measure::residual::measured_radius(kind, &self.value_in_view(g)),
            _ => None,
        }
    }

    /// The two ends of a d node: the g node of the bond +120 and of its pair (+64). O(1).
    fn check_ends(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        (self.bonds[h1].g_node, self.bonds[h2].g_node)
    }

    /// `measure_dimension(d, &m)` (0x2dabf0), the measure of `check_d_node` in the present state. `None` is the
    /// result `false`. O(1).
    ///
    /// A d node with no identity bit (+296 bit 0) gets slot 93 ([`Self::check_slot_93`]). An identity between two
    /// points gives the length of the difference of the two positions (geometry slot 50, `value(true)`), and between
    /// two lines `DCM2_dm_measured_value(ANGLE, g1, g2)` (0x38aaa0). Other identities get slot 93.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::check_slot_93`].
    pub(crate) fn check_measure(&self, d: Id<DNode>) -> Option<f64> {
        if self.d_nodes[d].flags & D_IDENTITY == 0 {
            return self.check_slot_93(d);
        }
        let (g1, g2) = self.check_ends(d);
        match self.geometry(g1).kind {
            GeometryKind::POINT => {
                let view = self.bond_globals().view;
                let v1 = self.bond_geometry(g1).value(&view);
                let v2 = self.bond_geometry(g2).value(&view);
                Some((v1 - v2).length())
            }
            GeometryKind::LINE => {
                let (v1, v2) = (self.view_value(g1), self.view_value(g2));
                dm_measured_value(ConstraintKind::ANGLE, &v1, &v2, self.globals.resolutions.angular)
            }
            _ => self.check_slot_93(d),
        }
    }

    /// `DCM2_d_node::measure_dimension(&m, false, false, false, null, null)` (slot 93, 0x415ac0) for the types of a
    /// check on two geometries. `None` is the result `false`. O(1).
    ///
    /// - DISTANCE: a directed distance gives `measure_directed_distance`. Else `measure_undirected_distance`
    ///   (0x40a310) calls `DCM2_dm_distance` with the target 0.0 and the root +244, which is the measure of slot 92
    ///   ([`Self::d_measured_value_in_present_state`]). Its last step negates m for two points with the bit 0 of the
    ///   data byte +122 in each state, thus the differences of `check_d_node` do not change, and the port does not
    ///   do it.
    /// - ANGLE: `DCM2_dm_measured_value(ANGLE)`, and the result is always true. A curve end gives the angle of the
    ///   directions of slot 172 ([`Self::dm_measured_angle`]).
    /// - CONCENTRIC: the length of the difference of the two centres (slot 169, `value(true)`).
    /// - RADIUS, IDENTICAL, SYMMETRIC, MAJOR_RADIUS, MINOR_RADIUS: `false`.
    /// - PARALLEL: |d1 × d2|. PERPENDICULAR: |d1 · d2|. The directions are slot 172 (`direction(true, true)`).
    /// - COINCIDENT: `DCM2_dm_distance` with the target 0.0, as slot 92. An identity gives 0.0 if
    ///   `DCM2_geometry::identical(g1, g2, L, A, false)` is true, else 2L.
    /// - TANGENT: with no directed chain (+272), `DCM2_dm_distance` with the target 0.0, as slot 92.
    /// - EQUAL_RADIUS: |r1 − r2| of the two radii (slot 54, `circle_radius(true)`).
    /// - NORMAL: |h1 − h2| of the help points of `get_help_points(h1, h2, null, false)` (0x73fa20,
    ///   [`Self::normal_get_help_points_with_result`]), with the result of that function.
    ///
    /// A d node of an offset tree (+296 bit 2) with an effective type (slot 155) that is not ANGLE gives
    /// `measure_offset_dimension` ([`Self::measure_offset_dimension`]) before the switch of the types (decompiled lines
    /// 52 thru 79 of 0x415ac0).
    ///
    /// # Panics
    ///
    /// For an ANGLE or a directed distance of an offset tree, for the other types (task CC.2), and for the panics of
    /// the measures.
    pub(crate) fn check_slot_93(&self, d: Id<DNode>) -> Option<f64> {
        let node = &self.d_nodes[d];
        let measured = |(ok, m): (bool, f64)| ok.then_some(m);
        if node.flags & 4 != 0 {
            assert!(
                crate::construct::bond::effective_type(node.data.kind) != ConstraintKind::ANGLE
                    && self.d_directed_distance(d).0 == 0,
                "the slot 93 of check_d_node (0x2db8a0) of an angle or a directed distance of an offset tree comes \
                 with task CC.2"
            );
            return measured(self.measure_offset_dimension(d));
        }
        let (g1, g2) = self.check_ends(d);
        let view = self.bond_globals().view;
        match node.kind.0 {
            0 => {
                if self.d_directed_distance(d).0 == 0 {
                    measured(self.d_measured_value_in_present_state(d))
                } else {
                    measured(self.measure_directed_distance(d))
                }
            }
            // `DCM2_dm_measured_value(ANGLE)` (0x38aaa0) selects its case by the aliases (slot 3). A curve (the alias
            // 3) with an end that is not a set or a pattern (the aliases 10, 16, and 17) gives the angle of the two
            // directions of slot 172, as `DCM2_dm_measured_angle`.
            1 if [g1, g2]
                .iter()
                .any(|&g| self.geometry(g).kind.class_alias() == GeometryKind::ELLIPSE)
                && ![g1, g2]
                    .iter()
                    .any(|&g| matches!(self.geometry(g).kind.class_alias().0, 10 | 16 | 17)) =>
            {
                Some(self.dm_measured_angle(g1, g2))
            }
            1 => {
                let (v1, v2) = (self.view_value(g1), self.view_value(g2));
                Some(
                    dm_measured_value(ConstraintKind::ANGLE, &v1, &v2, self.globals.resolutions.angular).unwrap_or(0.0),
                )
            }
            2 => {
                let v2 = self.bond_geometry(g2).value(&view);
                let v1 = self.bond_geometry(g1).value(&view);
                Some((v1 - v2).length())
            }
            3 | 8..=11 => None,
            4 => {
                let a = self.bond_geometry(g1).direction(&view);
                let b = self.bond_geometry(g2).direction(&view);
                Some(a.cross(b).abs())
            }
            5 => {
                let b = self.bond_geometry(g2).direction(&view);
                let a = self.bond_geometry(g1).direction(&view);
                Some(a.dot(b).abs())
            }
            6 if node.flags & D_IDENTITY != 0 => {
                let r = self.globals.resolutions;
                let same = super::failure::rig::identical(
                    &self.bond_geometry(g1),
                    &self.bond_geometry(g2),
                    r.linear,
                    r.angular,
                    &view,
                );
                Some(if same { 0.0 } else { r.linear + r.linear })
            }
            6 | 7 => measured(self.d_measured_value_in_present_state(d)),
            // Slot 54 (`circle_radius(true)`) of g1, then of g2: |r1 − r2| (0x415fb0 thru 0x415c80).
            12 => {
                let r1 = self.bond_geometry(g1).radius(&view);
                let r2 = self.bond_geometry(g2).radius(&view);
                Some((r1 - r2).abs())
            }
            // NORMAL: two new help points of the ends of the two bonds (`DCM2_help_point(g, false)`), then
            // `DCM2_normal_d_node::get_help_points(h1, h2, null, false)` (0x73fa20), and m is |h1 − h2| (the vector of
            // h2 first, `vector(true)`). The result is the result of `get_help_points`.
            18 => {
                let (points, result) = self.normal_get_help_points_with_result(d, false);
                let ok = result.expect("get_help_points (0x73fa20) with no relax gives its result");
                let ends = node.bonds.map(|h| self.bonds[h].g_node);
                let [p1, p2] = [0, 1].map(|i| match points[i] {
                    super::normal_help::EndHelp::Vector(v) => v,
                    super::normal_help::EndHelp::Parameter(h) => {
                        crate::construct::spline_root::help_parameter_point(&self.bond_geometry(ends[i]), &h, &view)
                    }
                });
                ok.then(|| (p1 - p2).length())
            }
            t => panic!("the slot 93 (0x415ac0) of the type {t} in check_d_node (0x2db8a0) comes with task CC.2"),
        }
    }

    /// `regenerate_for_check(g)` (0x2dad10): a parametric, a spline, or a conic (the offset base has the type 4, 5, or
    /// 6) gets its computed shape. The other nodes do not change. O(n) in the control points.
    ///
    /// The offset base (slot 13 of the node data) is the node itself, because the port has no offset tree. If the base
    /// is a regenerated parametric (`a_regenerated_parametric(false)`), the geometry of its original (slot 62) gets
    /// the "computed" copy of the apply state: `DCM2_spline::set_from_computed` (0x5dd3b0) for a spline, or
    /// `DCM2_conic::set_from_computed` (0x306be0) for a conic. Then `DCM2_geometry::zero_transform(false)` (0x5b5620)
    /// of that geometry. Else the walk of the split children (`child(i)`, from 0) looks for a child whose base is a
    /// regenerated parametric, and a node with no such child does not change.
    ///
    /// Measured with `gdb` in the CAD seed 16185: the node is a spline, `a_regenerated_parametric` gives 1, and the
    /// original calls `set_from_computed` and `zero_transform(false)` of the spline.
    ///
    /// A regenerated parametric of the application (the type 4) gets the shape change of its node data
    /// ([`Self::apply_shape_change`] with (false, 0, true, false): the application makes the curve again), and then
    /// `DCM2_g_node::zero_transforms(flag, true, false)` (0x8fd790): `zero_transform(false)` of each node of its split
    /// family.
    ///
    /// # Panics
    ///
    /// For a split child that is a regenerated parametric (`zero_transform(true)`): task CC.2. Also for the stops of
    /// [`Self::apply_shape_change`].
    pub(crate) fn regenerate_for_check(&mut self, g: Option<Id<GNode>>) {
        let Some(g) = g else {
            return;
        };
        let kind = self.geometry(g).kind;
        if !(4..=6).contains(&kind.0) {
            return;
        }
        if !self.a_regenerated_parametric(g, false) {
            let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
            assert!(
                children.iter().all(|&c| !self.a_regenerated_parametric(c, false)),
                "regenerate_for_check (0x2dad10) of a split child that is a regenerated parametric comes with task \
                 CC.2"
            );
            return;
        }
        let original = self.split_original(g);
        match kind {
            GeometryKind::SPLINE => {
                let index = super::spline_regenerate::computed_index(self.globals.apply_state);
                let spline = self.spline_mut(original);
                spline.curve = spline.computed[index].clone();
                spline.update_limits();
            }
            GeometryKind::CONIC => self.conic_set_from_computed(original),
            _ => {
                // Slot 295 of the g node is the base `apply_shape_change`, thus slot 21 of the node data with (false,
                // 0, true, false). Then `zero_transforms(flag, true, false)` with a new flag of the controller (global
                // data +140): `zero_transform(false)` of each node of the split family.
                let _ = self.apply_shape_change(g, false, 0, true, false);
                for x in self.split_family(g) {
                    self.zero_transform(x);
                }
                return;
            }
        }
        self.zero_transform(original);
    }

    /// The step of `check_d_node` (0x2db8a0) after each measure in a jiggled state (the states 6, 7, and 9): the state
    /// 0 (`set_apply_transforms`), then [`Self::regenerate_for_check`] of the ends. Thus a regenerated spline or conic
    /// gets its "computed" copy of the state 0 again, and the shape of the solve of the check does not stay after the
    /// check. O(n) in the control points.
    ///
    /// `gdb` measured the API model of the seed 3766: four `DCM2_conic::set_from_computed` (0x306be0) in one check of
    /// a PARALLEL of a line and a conic (the states 6, 0, 7, and 0). After the check, the axis direction of the conic
    /// is (0, −1) again.
    fn reset_after_check_measure(&mut self, p: Id<Partition>, g1: Id<GNode>, g2: Id<GNode>) {
        self.set_apply_transforms(p, ApplyState(0));
        self.regenerate_for_check(Some(g1));
        self.regenerate_for_check(Some(g2));
    }

    /// `DCM2_idimension_system::check_d_node(d)` (0x2db8a0) in the partition `p`, for the d node of a check on two
    /// geometries. The result is a `DCM_check_result` value. O(1) plus the measures.
    ///
    /// The type t of the d node and the two ends g1 and g2 (the ends of the bonds +120 and +64). The compare type is t,
    /// but a COINCIDENT of two lines compares as an ANGLE (1) and keeps the flag `v50`.
    ///
    /// 1. If g1 or g2 is not `computed_for_check` (`my_partial_resolve_node` is null in the port, thus
    ///    [`Self::util_computed`]), the result is 3.
    /// 2. m0: the measure ([`Self::check_measure`]) in the state 0 (1 with the last command 9). `false` gives 1 in the
    ///    state 0.
    /// 3. The state J: 5 for the states 4, 5, 8, and 13, else 2. With the stale byte +2805: it becomes 0, the jiggle
    ///    `jiggle_and_recompute(true, false, false, false)` runs in the state 5, and g1 and g2 must be computed (else 3
    ///    in the state 0). Then the state 6. With no stale byte, the state 6 for a last command that is not 9.
    /// 4. m1: the measure. `false` gives 1 in the state 0. With the last command 9 and option 10110 off, also m3 in the
    ///    state 7 (`false` gives 1 in the state 0), and a difference of m0 and m3 as in step 6 gives `v50`.
    /// 5. The tolerances: A (manager +96) and L (+88), or, if each end has the t status `Exact` in the slots 0, 2, and
    ///    3, `min(A, 1000E)` and `max(that, 10 · linear accuracy)` (`minsd` and `maxsd`).
    /// 6. The compare: for the types 1, 4, and 5, |m0 − m1| > A and ||m0 − m1| − 2π| > A gives `v50`. For the other
    ///    types, |m0 − m1| > L gives `v50`.
    /// 7. Without the byte +2806 and with a last command that is not 8 or 9: m2 in the state 9 (`false` gives 1 in the
    ///    state 9), then the state 0, and the same compare of m0 and m2. A difference gives `v50` for the angular
    ///    types, else 0 (no `v50`) or 1 (`v50`).
    /// 8. The result is 2, or with `v50` `2 − DCM2_geometries_parallel(G1, G2, L, A)`.
    /// 9. A PARALLEL, PERPENDICULAR, or ANGLE of two lines with no directed distance, with the bit 16 of +488 on the
    ///    two ends, gives 0. A DISTANCE of two points with no set and no directed distance gives 0 if a point has one
    ///    active bond of two (the counter +16 of the list +168 is 1 and the list has two nodes), no active cf, and
    ///    a line at the other end of its first bond.
    ///
    /// Each measure in the states 6, 7, and 9 comes after [`Self::regenerate_for_check`] of the ends, and each return to
    /// the state 0 after such a measure (also after a measure that fails) comes before a regenerate of the ends again
    /// ([`Self::reset_after_check_measure`]). The byte +139 of the g2 globals (set around the regenerate steps) has no
    /// reader in the port.
    ///
    /// # Panics
    ///
    /// For the types 13, 14, and 31 (their third and fourth geometries), for the panics of
    /// [`Self::regenerate_for_check`], and for the panics of the measures. A SYMMETRIC goes to
    /// [`Self::check_symmetric_d_node`].
    pub(crate) fn check_d_node(&mut self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        let v2 = self.d_nodes[d].kind.0;
        assert!(
            !matches!(v2, 13 | 14 | 31),
            "check_d_node (0x2db8a0) of the type {v2} with a third geometry comes with task CC.2"
        );
        if v2 == 9 {
            return self.check_symmetric_d_node(p, d);
        }
        let last_9 = self.partitions[p].last_command == 9;
        let (v4, v5) = self.check_ends(d);
        let (k4, k5) = (self.geometry(v4).kind, self.geometry(v5).kind);
        let (v49, v50) = if v2 == 6 && k4 == GeometryKind::LINE && k5 == GeometryKind::LINE {
            (1, true)
        } else {
            (v2, false)
        };
        if !self.util_computed(v4) || !self.util_computed(v5) {
            return super::check::NOT_EVALUATED;
        }
        self.set_apply_transforms(p, ApplyState(i32::from(last_9)));
        let Some(v69) = self.check_measure(d) else {
            self.set_apply_transforms(p, ApplyState(0));
            return super::check::UNKNOWN;
        };
        let state = self.globals.apply_state.0;
        let jiggled = if (0..=13).contains(&state) && JIGGLE_5_STATES & (1 << state) != 0 {
            5
        } else {
            2
        };
        self.set_apply_transforms(p, ApplyState(jiggled));
        if self.partitions[p].stale {
            self.partitions[p].stale = false;
            self.set_apply_transforms(p, ApplyState(5));
            self.jiggle_and_recompute(p, true, false, false, false);
            if !self.util_computed(v4) || !self.util_computed(v5) {
                self.set_apply_transforms(p, ApplyState(0));
                return super::check::NOT_EVALUATED;
            }
            self.set_apply_transforms(p, ApplyState(6));
        } else if !last_9 {
            self.set_apply_transforms(p, ApplyState(6));
        }
        self.regenerate_for_check(Some(v4));
        self.regenerate_for_check(Some(v5));
        let Some(v70) = self.check_measure(d) else {
            self.reset_after_check_measure(p, v4, v5);
            return super::check::UNKNOWN;
        };
        self.reset_after_check_measure(p, v4, v5);
        // The last command 9 with option 10110 off: m3 in the state 7 (0x2dc710), then the state 0. `false` gives 1 in
        // the state 0.
        let v71 = if last_9 && !self.globals.options.flag(super::autoconstrain::AUTOCON_V49) {
            self.set_apply_transforms(p, ApplyState(7));
            self.regenerate_for_check(Some(v4));
            self.regenerate_for_check(Some(v5));
            let Some(m) = self.check_measure(d) else {
                self.reset_after_check_measure(p, v4, v5);
                return super::check::UNKNOWN;
            };
            self.reset_after_check_measure(p, v4, v5);
            Some(m)
        } else {
            None
        };
        let (v14, v16) = self.check_tolerances(&[v4, v5]);
        let angular_type = v49 == 1 || v49 == 4 || v49 == 5;
        let differs = |a: f64, b: f64| {
            if angular_type {
                let x = (a - b).abs();
                x > v14 && (x - TAU).abs() > v14
            } else {
                (a - b).abs() > v16
            }
        };
        if differs(v69, v70) || v71.is_some_and(|m| differs(v69, m)) {
            return i32::from(v50);
        }
        let partition = &self.partitions[p];
        if !partition.evaluated && !matches!(partition.last_command, 8 | 9) {
            self.set_apply_transforms(p, ApplyState(9));
            self.regenerate_for_check(Some(v4));
            self.regenerate_for_check(Some(v5));
            let Some(v71) = self.check_measure(d) else {
                return super::check::UNKNOWN;
            };
            self.reset_after_check_measure(p, v4, v5);
            if differs(v69, v71) {
                // The angular types give v50 (0x2dc6e9), and the other types 0 without v50 or 1 with v50
                // (0x2dc875 and 0x2dcf81).
                return i32::from(v50);
            }
        }
        let v8 = if v50 {
            let r = self.globals.resolutions;
            let view = self.bond_globals().view;
            let parallel = super::failure::rig::geometries_parallel(
                &self.bond_geometry(v4),
                &self.bond_geometry(v5),
                r.angular,
                &view,
            );
            2 - i32::from(parallel)
        } else {
            super::check::NOT_POSSIBLE
        };
        if self.check_d_node_possible(d, v2, v4, v5) {
            return super::check::POSSIBLE;
        }
        v8
    }

    /// `DCM2_idimension_system::check(dimension, kind, g1, g2, g3, null)` (0x2dd1c0) in the partition `p` for a
    /// SYMMETRIC of `g1` and `g2` about the axis `g3`. The result is a `DCM_check_result` value. O(n) plus the
    /// measures.
    ///
    /// 1. `DCM2_symmetric_d_node(dimension, g1, g2, g3, list +144, null, false, 3)` (0x40df50): the d node of the
    ///    plain dimension (the value 0.0), with the axis at +312. The d node is in the system dimension list, thus the
    ///    hx node does not put it into the application d nodes of `g3`.
    /// 2. Slot 39 (`just_constructed`) and `make_passive`. The function calls no `activate` and no `update_cache`.
    /// 3. [`Self::check_d_node`], then the dimension data loses its dimension, and slot 21 (`erase`).
    ///
    /// # Panics
    ///
    /// For MIDPOINT and ARC_LENGTH (the other d nodes of 0x2dd1c0, task CC.2), and for the panics of
    /// [`Self::check_d_node`].
    pub(crate) fn idim_check3(
        &mut self,
        p: Id<Partition>,
        kind: ConstraintKind,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
    ) -> i32 {
        assert!(
            kind == ConstraintKind::SYMMETRIC,
            "DCM2_idimension_system::check (0x2dd1c0) of the type {} comes with task CC.2",
            kind.0
        );
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_plain_d_node(g1, g2, kind, list);
        self.d_nodes[d].data.internal_source = Some(0.0);
        self.d_nodes[d].extra[0] = Some(g3);
        self.just_constructed(d);
        self.make_passive(d);
        let result = self.check_d_node(p, d);
        self.d_nodes[d].data.internal_source = None;
        self.erase_d_node(d);
        result
    }

    /// The three measures of a SYMMETRIC in `check_d_node` (0x2db8a0): `DCM2_dm_measure_dimension(G, H, DISTANCE,
    /// null)` (0x38cd10) of g1 and g2, of g1 and the axis, and of g2 and the axis, in this sequence, in the present
    /// state. O(1).
    fn symmetric_measures(&self, g1: Id<GNode>, g2: Id<GNode>, axis: Id<GNode>) -> [f64; 3] {
        let globals = self.bond_globals();
        let measure = |a: Id<GNode>, b: Id<GNode>| {
            crate::measure::dimension_points::dm_measure_dimension(
                &self.bond_geometry(a),
                &self.bond_geometry(b),
                0,
                &globals,
            )
        };
        let first = measure(g1, g2);
        let second = measure(g1, axis);
        [first, second, measure(g2, axis)]
    }

    /// `check_d_node` (0x2db8a0) of a SYMMETRIC d node (the type 9) of the ends g1 and g2 and the axis g3 (slot
    /// 287, +312). The result is a `DCM_check_result` value. O(1) plus the measures.
    ///
    /// A measure m is the three distances of [`Self::symmetric_measures`]: (g1, g2), (g1, g3), and (g2, g3). Two
    /// measures m and n are the same if `|m1 − m2| ≤ L` and `|n1 − n2| ≤ L` (the symmetry holds in each state), or if
    /// each of the three differences `|mi − ni|` is L or less (nothing moved). Each compare is `comisd` with `jbe`
    /// or `ja`: a NaN difference is L or less. L is the tolerance v16 of [`Self::check_tolerances`] of the three
    /// nodes.
    ///
    /// 1. If g1 or g2 is not `computed_for_check`, the result is 3.
    /// 2. m0 in the state 0 (1 with the last command 9). Then the state J (5 for the states 4, 5, 8, and 13, else 2).
    ///    With the stale byte +2805: it becomes 0, the state 5, `jiggle_and_recompute(true, false, false, false)`,
    ///    the computed test of step 1 (3 in the state 0), and the state 6. With no stale byte, the state 6 if the
    ///    last command is not 9.
    /// 3. m1 in that state, then the state 0. With the last command 9 and option 10110 off: m3 in the state 7, then
    ///    the state 0.
    /// 4. With the last command 9: m0 and m1 that are not the same give 0. With option 10110 off, also m0 and m3.
    ///    Else the result is 2.
    /// 5. With another last command: m0 and m1 that are not the same give 0. Without the byte +2806 and with a last
    ///    command that is not 8: m2 in the state 9, the state 0, and m0 and m2 that are not the same give 0. Else
    ///    the result is 2.
    fn check_symmetric_d_node(&mut self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        let (v4, v5) = self.check_ends(d);
        let v6 = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        if !self.util_computed(v4) || !self.util_computed(v5) {
            return super::check::NOT_EVALUATED;
        }
        let last_9 = self.partitions[p].last_command == 9;
        self.set_apply_transforms(p, ApplyState(i32::from(last_9)));
        let m0 = self.symmetric_measures(v4, v5, v6);
        let state = self.globals.apply_state.0;
        let jiggled = if (0..=13).contains(&state) && JIGGLE_5_STATES & (1 << state) != 0 {
            5
        } else {
            2
        };
        self.set_apply_transforms(p, ApplyState(jiggled));
        if self.partitions[p].stale {
            self.partitions[p].stale = false;
            self.set_apply_transforms(p, ApplyState(5));
            self.jiggle_and_recompute(p, true, false, false, false);
            if !self.util_computed(v4) || !self.util_computed(v5) {
                self.set_apply_transforms(p, ApplyState(0));
                return super::check::NOT_EVALUATED;
            }
            self.set_apply_transforms(p, ApplyState(6));
        } else if !last_9 {
            self.set_apply_transforms(p, ApplyState(6));
        }
        for g in [v4, v5, v6] {
            self.regenerate_for_check(Some(g));
        }
        let m1 = self.symmetric_measures(v4, v5, v6);
        self.set_apply_transforms(p, ApplyState(0));
        let m3 = if last_9 && !self.globals.options.flag(super::autoconstrain::AUTOCON_V49) {
            self.set_apply_transforms(p, ApplyState(7));
            let m3 = self.symmetric_measures(v4, v5, v6);
            self.set_apply_transforms(p, ApplyState(0));
            Some(m3)
        } else {
            None
        };
        let (_, tolerance) = self.check_tolerances(&[v4, v5, v6]);
        let within = |a: f64, b: f64| crate::branch::jbe((a - b).abs(), tolerance);
        let same = |m: [f64; 3], n: [f64; 3]| {
            (within(m[1], m[2]) && within(n[1], n[2]))
                || (within(m[0], n[0]) && within(m[1], n[1]) && within(m[2], n[2]))
        };
        if !same(m0, m1) {
            return super::check::POSSIBLE;
        }
        if last_9 {
            return match m3 {
                Some(m3) if !same(m0, m3) => super::check::POSSIBLE,
                _ => super::check::NOT_POSSIBLE,
            };
        }
        let partition = &self.partitions[p];
        if !partition.evaluated && partition.last_command != 8 {
            self.set_apply_transforms(p, ApplyState(9));
            for g in [v4, v5, v6] {
                self.regenerate_for_check(Some(g));
            }
            let m2 = self.symmetric_measures(v4, v5, v6);
            self.set_apply_transforms(p, ApplyState(0));
            if !same(m0, m2) {
                return super::check::POSSIBLE;
            }
        }
        super::check::NOT_POSSIBLE
    }

    /// The tolerances v14 and v16 of `check_d_node` (0x2dbe9d thru 0x2dc842) for the ends `ends` (and the third node
    /// of a SYMMETRIC). O(1).
    fn check_tolerances(&self, ends: &[Id<GNode>]) -> (f64, f64) {
        let r = self.globals.resolutions;
        let exact = ends.iter().all(|&g| {
            let t = &self.g_nodes[g].t_status;
            [0, 2, 3].iter().all(|&i| t[i] == TStatus::Exact)
        });
        if !exact {
            return (r.angular, r.linear);
        }
        // `minsd xmm0, xmm2` and `maxsd xmm7, xmm1` (0x2dc82e and 0x2dc83a): the second operand on a NaN.
        let a = 1000.0 * r.relative;
        let v14 = if r.angular < a { r.angular } else { a };
        let b = 10.0 * self.globals.linear_accuracy;
        let v16 = if v14 > b { v14 } else { b };
        (v14, v16)
    }

    /// The last test of `check_d_node` (0x2dbf58 thru 0x2dc43e, LABEL_63): `true` if the result is 0. O(b).
    fn check_d_node_possible(&self, d: Id<DNode>, v2: i32, v4: Id<GNode>, v5: Id<GNode>) -> bool {
        let (k4, k5) = (self.geometry(v4).kind, self.geometry(v5).kind);
        if v2 != 0 {
            return matches!(v2, 1 | 4 | 5)
                && k4 == GeometryKind::LINE
                && k5 == GeometryKind::LINE
                && self.d_directed_distance(d).0 == 0
                && self.g_nodes[v4].flags & G_FLAG_16 != 0
                && self.g_nodes[v5].flags & G_FLAG_16 != 0;
        }
        if k4 != GeometryKind::POINT || k5 != GeometryKind::POINT {
            return false;
        }
        if self.my_set(v4).is_some() || self.my_set(v5).is_some() || self.d_directed_distance(d).0 != 0 {
            return false;
        }
        let single = |g: Id<GNode>| {
            let list = self.g_nodes[g].bonds;
            let nodes = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, list);
            self.g_nodes[g].bond_counts.0[0] == 1
                && nodes.len() == 2
                && self.n_active_cf(g) == 0
                && self.geometry(self.partner(nodes[0])).kind == GeometryKind::LINE
        };
        single(v4) || single(v5)
    }
}
