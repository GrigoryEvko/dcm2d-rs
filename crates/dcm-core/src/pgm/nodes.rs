//! The slots of the interface that add, change, and erase the nodes of the PGM: 8 `add_d`, 21 `add_e`, 22 `add_g_to_e`, 23
//! `erase` of an e node, 27 `add_g`, 28 `erase` of a g node, 29 `frus_erased_node`, 30 `set_application_pointer_g`,
//! 31 `register_geometry`, 32 `set_point`, and 38 `reset_position`.
//!
//! A node that the interface adds has the PGM flag of its add (refer to [`super::frustum`]). For an equation (slot
//! 21), the flag word of the equation object has the bit 2 (refer to [`crate::system::System::add_pgm_equation`]).
//! For a geometry (slot 27), the frustum word +32 has the bits 1 and 2 in place of the bit 0, and the PGM frustum
//! pointer +48 is the pointer of the add: the readers and the output of the geometry ask the profile manager
//! ([`super::PgmFrustum`]) with that pointer.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::NodeType;

use super::not_ported;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::system::System;
use crate::system::delete::g_handle;
use crate::system::e_node::ENode;
use crate::system::nodes::{FixedState, GNode};

/// The option 1000580: the adds of the interface give a label to the new node (`DCM2_idim_sys_manager::set_label`).
const OPTION_LABEL: i32 = 1_000_580;

impl<F: Application> System<F> {
    /// Return the registered profile manager for a call of the PGM frustum at `address`, after the frustum reads of
    /// the application that the port has not sent yet.
    ///
    /// # Panics
    ///
    /// With no profile manager: the original calls through a null pointer.
    pub(crate) fn pgm_frustum_manager(&self, address: u32) -> std::rc::Rc<dyn super::ProfileManager> {
        let Some(manager) = self.pgm.shared_manager() else {
            not_ported("a call of the PGM frustum with no profile manager", address);
        };
        self.app.send_frustum_reads();
        manager
    }

    /// Slot 21 `add_e(app, &e)` (0x814840): [`System::add_pgm_equation`]. O(1).
    ///
    /// Before the add, the slot tests the old value of the output `e`: if it is not null and the option 1000580 is on,
    /// `DCM2_idim_sys_manager::set_label` gives the old node a label. The caller gives a null output, thus the label
    /// does not occur.
    pub fn pgm_add_e(&mut self, app: AppPtr) -> Id<ENode> {
        self.add_pgm_equation(app)
    }

    /// Slot 23 `erase(e)` (0x80f390): `DCM2_idim_sys_manager::change_app_pointer(e, null)` (0x693bd0, slot 45 of the
    /// e node writes the pointer of the equation), then `DCM2_idim_sys_manager::erase(e)` (0x6920c0, refer to
    /// [`System::erase_e`]). Thus the callback `erased_node(3, e, null)` has a null pointer. O(n) in the nodes of the
    /// partition.
    pub fn pgm_erase_e(&mut self, e: Id<ENode>) {
        self.change_pointer_e(e, AppPtr::NULL);
        self.erase_e(e);
    }

    /// Slot 27 `add_g(app, &g, a3)` (0x8148f0): `DCM2_idim_sys_manager::add_g(app, true, a3)` (0x68c4b0). O(n) in the
    /// bonds of the node for a solved partition (refer to `resolve_new_g_node`).
    ///
    /// The manager asks the base `allowed_to_add_g`, calls the partition add with the PGM flag (refer to
    /// `add_g_to_partition` in `system/edit.rs`), and deletes its two checkers. `new_g_node` (slot 29 of the manager,
    /// for `!pgm || a3`) is the base function, which does nothing. The positioner of the partition add (manager
    /// globals +400) acts only without the PGM flag. The result is `None` for a spline or a conic, as for `DCM_add_g`.
    ///
    /// # Panics
    ///
    /// With the option 1000580 (the label of the new node, `DCM2_idim_sys_manager::set_label`), and for the panics of
    /// the partition add.
    pub fn pgm_add_g(&mut self, app: AppPtr) -> Option<Id<GNode>> {
        let node = self.add_g_to_partition(app, true);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        if node.is_some() && self.globals.options.get(OPTION_LABEL) != 0 {
            not_ported(
                "the label of a g node of slot 27 with the option 1000580 (DCM2_idim_sys_manager::set_label)",
                0x81_48f0,
            );
        }
        node
    }

    /// Slot 8 `add_d(app, g1, g2, &d)` (0x8149b0): `DCM2_idim_sys_manager::add_d(app, g1, g2, true)` (0x68e830). The
    /// result is `None` for a null node (before the delete of the checkers) and for each refused add. O(n) in the
    /// nodes of the partition (the reset of the add).
    ///
    /// The manager does not ask `allowed_to_add_v` and does not call `new_v_node`. The add is the add of
    /// `DCM_add_d` with the PGM flag (refer to `add_d_with` in `system/dimension_edit.rs`): the type comes from slot
    /// 67 of the profile manager, and the dimension data gets the flag 0x20, thus its readers, its status output, and
    /// its `erased_node` go to the profile manager.
    ///
    /// # Panics
    ///
    /// With the option 1000580 (the label of the new node), and for the panics of the add.
    pub fn pgm_add_d(
        &mut self,
        app: AppPtr,
        g1: Option<Id<GNode>>,
        g2: Option<Id<GNode>>,
    ) -> Option<Id<crate::system::nodes::DNode>> {
        let (Some(g1), Some(g2)) = (g1, g2) else {
            return None;
        };
        let d = self.add_d_with(app, g1, g2, true);
        if d.is_some() && self.globals.options.get(OPTION_LABEL) != 0 {
            not_ported(
                "the label of a d node of slot 8 with the option 1000580 (DCM2_idim_sys_manager::set_label)",
                0x81_49b0,
            );
        }
        d
    }

    /// The geometry read (slot 175, `update_cached_value`) of a geometry with the PGM frustum: the bit 0 of +32 is
    /// clear and the bit 1 is set, thus the reader asks the profile manager with the PGM frustum pointer (+48). O(1).
    ///
    /// - A point (0x5b8040): slot 54.
    /// - A line (0x5bd690): slot 55, then slot 56, normalised with [`Vec2::normalised`].
    /// - A circle (0x5b88f0): slot 57, then slot 58.
    ///
    /// A geometry with no cache reads nothing.
    ///
    /// # Panics
    ///
    /// For the other types, whose readers of the PGM frustum have no port.
    pub(crate) fn read_pgm_geometry(&mut self, node: Id<GNode>) {
        let geometry = self.geometry(node);
        let pointer = geometry.pgm.pointer;
        let Some(cached) = geometry.cached else {
            return;
        };
        let manager = self.pgm_frustum_manager(0x55_ce10);
        let vec = |v: [f64; 2]| Vec2::new(v[0], v[1]);
        let (answers, value) = match cached {
            GeometryValue::Point { .. } => {
                let value = GeometryValue::Point {
                    position: vec(manager.pgm_point_point(pointer)),
                };
                (value, value)
            }
            GeometryValue::Line { .. } => {
                let point = vec(manager.pgm_line_point(pointer));
                let direction = vec(manager.pgm_line_direction(pointer));
                (
                    GeometryValue::Line { point, direction },
                    GeometryValue::Line {
                        point,
                        direction: direction.normalised(),
                    },
                )
            }
            GeometryValue::Circle { .. } => {
                let centre = vec(manager.pgm_circle_centre(pointer));
                let radius = manager.pgm_circle_radius(pointer);
                let value = GeometryValue::Circle { centre, radius };
                (value, value)
            }
            _ => not_ported(
                "the read of the PGM frustum of a geometry that is not a point, a line, or a circle",
                0x5b_8040,
            ),
        };
        let geometry = self.geometry_mut(node);
        geometry.cached = Some(value);
        geometry.answers = Some(answers);
    }

    /// `DCM2_gm_apply_transform(geometry, a2, true)` (0x5c1e40) of a geometry with the PGM frustum (+32 bit 1): the
    /// output transform goes to slot 31 of the profile manager (`DCM2_frustum_wrapper::transform`, 0x55e2c0, with the
    /// PGM frustum pointer), unless the transform of the apply state moves nothing to the tolerances. O(1).
    ///
    /// # Panics
    ///
    /// For a geometry that is not a point (its radii, its scales, and its offset tree go to other slots of the PGM
    /// frustum), and for a geometry that also has the application frustum (+32 bit 0, two outputs).
    pub(crate) fn apply_pgm_transform_output(&self, node: Id<GNode>) {
        let geometry = self.geometry(node);
        if !geometry.internal || geometry.kind != GeometryKind::POINT || !self.g_nodes[node].offsets.is_empty() {
            not_ported(
                "the output of the PGM frustum of a geometry that is not a point of the interface",
                0x5c_1e40,
            );
        }
        let r = &self.globals.resolutions;
        let t = geometry.slots.read(self.globals.apply_state, r.angular, r.relative);
        let tol_l = self.globals.linear_accuracy;
        if t.am_i_offset_and_scale_only(r.relative, tol_l) {
            return;
        }
        let (matrix, ..) = t.output(r.relative, tol_l);
        self.pgm_frustum_manager(0x55_e2c0)
            .pgm_transform(&matrix, geometry.pgm.pointer);
    }

    /// `DCM2_high_frustum_wrapper::erased_node(g, globals, true)` (0x61d530): slot 25 of the profile manager with the
    /// node type 0, the g node, and the PGM frustum pointer `pointer`. O(1).
    pub(crate) fn pgm_erased_g_node(&mut self, g: Id<GNode>, pointer: AppPtr) {
        self.pgm_frustum_manager(0x61_d530)
            .pgm_erased_node(0, g_handle(g), pointer);
    }

    /// Slot 28 `erase(g)` (0x80f520): the slot clears the manager globals byte +25 around
    /// `DCM2_idim_sys_manager::erase(g)`. The byte is 0 outside `erase_all`, thus the erase is [`System::erase_g`].
    /// O(n) in the nodes of the partition.
    pub fn pgm_erase_g(&mut self, g: Id<GNode>) {
        self.erase_g(g);
    }

    /// Slot 29 `frus_erased_node(g, app)` (0x813dd0): the slot calls `erased_node(0, g, app)` of the application
    /// frustum (slot 113) with the part parent of `g` (slot 316), and erases nothing. O(1).
    pub fn pgm_frus_erased_node(&mut self, g: Id<GNode>, app: AppPtr) {
        let node = self.g_nodes[g].part_parent.unwrap_or(g);
        self.app.erased_node(NodeType::GNode, g_handle(node), app);
    }

    /// Slot 30 `set_application_pointer_g(g, app)` (0x80f600): `DCM2_idim_sys_manager::change_app_pointer(g, app,
    /// true)` (0x693a40). `DCM2_g_node::set_app_frustum_pointer(app, true)` (0x5e3c40) writes the application frustum
    /// pointer +40 of the node and of each part child. With the flag `true`, it does not ask the profile manager, and
    /// a g node of the port has no import bit (+492). A null node does nothing. The status is 0. O(c) in the part
    /// children.
    pub fn pgm_set_application_pointer_g(&mut self, g: Option<Id<GNode>>, app: AppPtr) {
        if let Some(g) = g {
            self.change_pointer_g(g, app);
        }
    }

    /// Slot 31 `register_geometry(g, frustum)` (0x80f5a0): `DCM2_idim_sys_manager::register_geometry` (0x8176f0).
    /// The PGM frustum pointer +48 of the geometry gets `frustum`, the bit 1 of +32 (`set_pgm_frustum`) gets
    /// `frustum != null`, and the manager deletes its two checkers. The result is `false` for a null node. O(1).
    ///
    /// # Panics
    ///
    /// For a spline, a conic, or a parametric curve: slot 12 of the node data (+120) and slot 202 of the geometry have
    /// no port.
    pub fn pgm_register_geometry(&mut self, g: Option<Id<GNode>>, frustum: AppPtr) -> bool {
        let Some(g) = g else {
            return false;
        };
        let geometry = self.geometry_mut(g);
        geometry.pgm.pointer = frustum;
        geometry.pgm.frustum = !frustum.is_null();
        if geometry.spline.is_some() || geometry.conic.is_some() || geometry.parametric.is_some() {
            not_ported(
                "register_geometry of a curve with node data (slot 12 of the node data, slot 202 of the geometry)",
                0x81_76f0,
            );
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        true
    }

    /// Slot 32 `set_point(g, v, a3)` (0x80f660): `DCM2_idim_sys_manager::set_point` (0x81a6c0). O(1).
    ///
    /// The result is `false` for a null node and for a geometry that is not a point. With `a3`, the position cache
    /// entry of the geometry (+384) must exist, else the result is `false`, and slot 5 of the entry keeps the current
    /// position (`store_current_entry` in the module `pgm::positions`). Without `a3`, a fixed node (+140 is 0) gives
    /// `true` with no change. Then the transform slot of the apply state gets the translation `v − p`
    /// (`DCM2_geometry::then_translate(d, false)`, 0x5ba830), with p the position of the point (slot 50,
    /// `point_value(true)`), and the result is `true`.
    ///
    /// # Panics
    ///
    /// For a point in a set (`find_child_in_any_set` and `DCM2_pgm_rigid_positioning::move_point`), which has no
    /// port.
    pub fn pgm_set_point(&mut self, g: Option<Id<GNode>>, v: [f64; 2], a3: bool) -> bool {
        let Some(g) = g else {
            return false;
        };
        if self.geometry(g).kind != GeometryKind::POINT {
            return false;
        }
        if self.my_set(g).is_some() {
            not_ported("set_point of a point in a set (DCM2_pgm_rigid_positioning)", 0x81_a6c0);
        }
        if a3 {
            let Some(n) = self.geometry(g).position_cache else {
                return false;
            };
            if !self.store_current_entry(g, n) {
                return false;
            }
        } else if self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        let p = self.partition_of(g);
        self.use_g2(p);
        let globals = self.bond_globals();
        let position = self.bond_geometry(g).value(&globals.view);
        let d = Vec2::new(v[0], v[1]) - position;
        let k = self.globals.apply_state.slot();
        self.geometry_mut(g).slots.slots[k].then_translate(d);
        true
    }

    /// Slot 34 `set_circle(g, c, r, a4)` (0x80f750): `DCM2_idim_sys_manager::set_circle` (0x81a880), which has the
    /// body of `DCM2_idimension_system::set_circle` (0x81af40) inline. O(1).
    ///
    /// The result is `false` for a null node and for a geometry that is not a circle (the types 2 and 12). Without
    /// `a4`, a fixed node (+140 is 0) gives `true` with no change. Then the slot of the apply state gets the
    /// translation `c − p` (`DCM2_geometry::then_translate(d, false)`), with p the centre (slot 53, `circle_centre(true)`),
    /// and `then_offset_1(r − q, false)` (0x5bad50) with q the radius after the translation (slot 54), and the result
    /// is `true`.
    ///
    /// # Panics
    ///
    /// For a circle in a set (`find_child_in_any_set` and `DCM2_pgm_rigid_positioning::move_circle`), and for `a4`
    /// (slot 5 of the circle entry of the positions cache, which the generator does not give).
    pub fn pgm_set_circle(&mut self, g: Option<Id<GNode>>, c: [f64; 2], r: f64, a4: bool) -> bool {
        let Some(g) = g else {
            return false;
        };
        if !matches!(self.geometry(g).kind.0, 2 | 12) {
            return false;
        }
        // `DCM2_g_node_util::find_child_in_any_set` (0x604740) also finds a split child in a set.
        if self.pgm_is_in_set(Some(g)) {
            not_ported(
                "set_circle of a circle in a set (DCM2_pgm_rigid_positioning)",
                0x81_a880,
            );
        }
        if a4 {
            not_ported(
                "set_circle with the store of the current position (slot 5 of the circle entry)",
                0x81_a880,
            );
        }
        if self.g_nodes[g].fixed == FixedState::FIXED {
            return true;
        }
        let p = self.partition_of(g);
        self.use_g2(p);
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(g).value(&view);
        let d = Vec2::new(c[0], c[1]) - centre;
        let k = self.globals.apply_state.slot();
        self.geometry_mut(g).slots.slots[k].then_translate(d);
        let view = self.bond_globals().view;
        let q = self.bond_geometry(g).radius(&view);
        self.then_offset_1(g, r - q);
        true
    }

    /// Slot 129 `update_equivalent_bond_help_from_this(d)` (0x811b60): `DCM2_idimension_system::
    /// update_equivalent_bond_help_from_this` (0x818ec0). The result is `false` (the status 2) for a null node, for a
    /// node with no dimension data (slot 40, a high-level PGM d node), and for a d node whose two bonds have one g
    /// node. A d node with no help point (`DCM2_dimension_data::n_help_points`, 0x386750) gives `true` with no
    /// change. O(1).
    ///
    /// # Panics
    ///
    /// For a d node with a help point: `DCM2_g_node_util::stack_equivalent_2_way_bonds` (0x607070) and the copies of
    /// the help points to the equivalent bonds have no port.
    pub fn pgm_update_equivalent_bond_help(&mut self, d: Option<super::interface::DArg>) -> bool {
        let Some(super::interface::DArg::D(d)) = d else {
            return false;
        };
        let [g1, g2] = self.d_ends(d);
        if g1 == g2 {
            return false;
        }
        if self.d_nodes[d].data.help_points.iter().any(|&help| help) {
            not_ported(
                "update_equivalent_bond_help_from_this of a d node with a help point (stack_equivalent_2_way_bonds)",
                0x81_8ec0,
            );
        }
        true
    }

    /// Slot 72 `internal_move_and_evaluate(mode, help_points, &evaluation, a5, a6, iteration)` (0x810860):
    /// `DCM2_idim_sys_manager::internal_move_and_evaluate` (0x819890). The result is the `DCM_evaluation_type` of the
    /// output. O(1).
    ///
    /// The manager writes the PGM solve iteration (`set_pgm_solve_iteration`, 0x6937b0), deletes its two checkers,
    /// and writes 3 into the last evaluation type (+1124). Then, if `DCM2_user_abort` gives `true` or if the manager
    /// has no drag positions cache (+2456), the result is the last evaluation type. The scope of its
    /// `DCM2_internal_evaluate_manager` changes nothing else. The slots 53 thru 56 make the cache, and with a cache the
    /// port stops: the move of each partition (0x65dc10) has no port.
    ///
    /// The nodes with the move transform of slot 92 (`apply_move_transforms`, the bit 26 of +488) keep it: the tail of
    /// 0x819890 with no drag positions cache changes no node. The undo statuses after the move (the pgm seeds 567,
    /// 2743, and 2968) come from `inform_dcm_of_pgm_compute_start(4)` before this slot: refer to
    /// `set_status_slots_from_current` of the module `interface`.
    ///
    /// Two open differences after the move (task C.1pz): in the pgm seed 1187, the internal evaluate (slot 70) of the
    /// `DCM_re_evaluate` after the move of `ptr#31` calls slot 20 of the profile manager 10 times in the port and 9
    /// times in the original (one more iteration of the solve). In the seed 561, the journal file that opens after
    /// the move has the first line number 31042 in the port and 30997 in the original (45 more journal lines before
    /// it), with the same callbacks.
    pub fn pgm_internal_move_and_evaluate(&mut self, iteration: i32) -> i32 {
        if self.pgm.drag.is_some() {
            not_ported(
                "internal_move_and_evaluate with the drag positions cache (DCM2_move_and_evaluate_model_changes and \
                 internal_move_and_evaluate of each partition, 0x65dc10)",
                0x81_9890,
            );
        }
        self.solve_iteration = iteration;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = dcm_types::enums::EvaluationType::try_from(dcm_types::ffi::DCM_evaluation_type(3))
            .unwrap_or_else(|_| not_ported("the evaluation type 3 of internal_move_and_evaluate", 0x81_9890));
        self.user_abort(false);
        self.last_result as i32
    }

    /// Slot 224 `reset_drag_and_move_arrays()` (0x813a10): `DCM2_idim_sys_manager::reset_drag_and_move_arrays`
    /// (0x817e10) calls `DCM2_idimension_system::reset_drag_and_move_arrays(true)` (0x437ef0) on each partition of the
    /// stack. O(n) in the partitions.
    pub fn pgm_reset_drag_and_move_arrays(&mut self) {
        for p in self.stack_partitions() {
            self.reset_drag_and_move_arrays(p);
        }
    }

    /// Slot 38 `reset_position(g)` (0x80f920): `DCM2_idim_sys_manager::reset_position` (0x816370). The result is
    /// `false` for a null node, and `true` for a node that is not a geometry or that has no position cache entry
    /// (+384). With an entry, slot 8 of the entry puts the geometry into the current position of the entry
    /// (`place_current_entry` in the module `pgm::positions`). O(1), and O(n) in the control points of a spline.
    ///
    /// # Panics
    ///
    /// For an entry other than a point entry with no store of the current position, as `place_current_entry`.
    pub fn pgm_reset_position(&mut self, g: Option<Id<GNode>>) -> bool {
        let Some(g) = g else {
            return false;
        };
        let geometry = self.geometry(g);
        if geometry.is_not_geometry() {
            return true;
        }
        match geometry.position_cache {
            None => true,
            Some(n) => self.place_current_entry(g, n),
        }
    }
}
