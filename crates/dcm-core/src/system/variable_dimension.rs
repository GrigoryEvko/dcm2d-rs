//! The cf node of the d node of a public dimension variable (`DCM_add_vd`): the d node branches of
//! `DCM2_variable_g_node::resolve` (slot 174, 0xb7cbf0), of `compute_value_without_inequalities` (0xb7d190), of
//! `passify_transient_bonds` (slot 213, 0xb7d540), and of `activate_transient_bonds` (slot 214, 0xb7d5d0) (task X.7).
//!
//! A dimension variable with no active equation measures its d node. COMSOL 6.4 makes such a variable in each temporary
//! dimension system of `CGDistance::measureDimension` (the scenario `x2_comsol_measure`): two fixed points, a
//! coincident free copy of each point, a distance between the copies, and a variable distance on that distance. The
//! only active cf node of the variable is then the cf node of the d node (d node +128).
//!
//! The resolve makes the d node a readout: the d node gets the status 11 and two passive bonds, and the ends of the d
//! node go to the unknown list. The compute gives the variable the measured value of the d node. Then `restore_graph`
//! makes the two bonds of the d node active again. Each later `reset_for_compute` makes them passive again with
//! `passify_transient_bonds`, thus a second compute of the same resolve does not use the d node.

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode, RNode, VNode};
use super::{Partition, System};
use crate::measure::correct_points::{PointTolerances, readout_dimension_points};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::NodeList;
use crate::model::status::NodeStatus;

/// The bit of the flag word of the dimension data (+120) that `DCM2_d_node::make_readout` (0x413620) sets. The chain
/// variable (`super::chain`) sets the same bit.
const READOUT: u32 = 0x0040_0000;
/// The constraint type 46, which has the p node branch of `DCM2_d_node::required_value` (0x415130).
const TYPE_46: i32 = 46;
/// The types 0 thru 46 for which `DCM2_variable_g_node::distance_variable` (0xb7c3e0) is true: the bits of this mask.
/// The types 25, 31, and 46 have no bit.
const DISTANCE_VARIABLE_TYPES: u64 = 0xFFFF_BFFF_7DFF_FFFF;

impl<F: Application> System<F> {
    /// The d node branch of `DCM2_variable_g_node::resolve` (slot 174, 0xb7cbf0, the decompiled lines 69 to 86) for the
    /// cf node of the d node `d` of the public variable `v`. O(b) in the bonds of the two ends of `d`.
    ///
    /// 1. Slot 4 of the node of the cf node (`DCM2_v_node::an_e_node`, 0xb85870) is false for a d node. Thus slot 56
    ///    ([`Self::d_make_readout`]) runs, then slot 85 ([`Self::d_move_supports`]) on the unknown list.
    /// 2. `variable_v` of `v` is `d`. If slot 105 of `d` (`an_angle`, 0x3fe110) is true or `d` has the type 46, the
    ///    variable gets `set_undo_for_dynamic(0, 0, 1)` (slot 75, 0xb7be10): the byte +128 of the scalar freedom
    ///    becomes 0. Slot 75 is 0xb7be10 also in the vtable of `DCM2_arc_length_angle_g_node` (0xda0bf0).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_make_readout`].
    pub fn public_variable_resolve_dimension(
        &mut self,
        p: Id<Partition>,
        v: Id<GNode>,
        d: Id<DNode>,
        unknown: Id<NodeList<GNode>>,
    ) {
        debug_assert_eq!(self.public_variable(v).dimension, Some(VNode::D(d)));
        self.d_make_readout(p, d);
        self.d_move_supports(p, d, unknown);
        if self.d_an_angle(d) || self.d_nodes[d].kind.0 == TYPE_46 {
            self.public_variable_mut(v).undo_for_dynamic = false;
        }
    }

    /// The r node branch of `DCM2_variable_g_node::resolve` (slot 174, 0xb7cbf0, the decompiled lines 69 to 86) for
    /// the cf node of the r node `r` of the public variable `v` (`DCM_add_vr`). O(b) in the bonds of the geometry of
    /// `r`.
    ///
    /// Slot 4 of an r node (`an_e_node`) is false. Thus slot 56 ([`Self::r_make_readout`]) runs, then slot 85
    /// ([`Self::r_move_supports`]) on the unknown list. `add_radius_variable` makes no variable of an angle r node, and
    /// the type 46 is not a type of an r node: thus no `set_undo_for_dynamic` occurs.
    ///
    /// # Panics
    ///
    /// For an r node of the type 46 (`set_undo_for_dynamic`, task K.6c).
    pub fn public_variable_resolve_radius(
        &mut self,
        p: Id<Partition>,
        v: Id<GNode>,
        r: Id<RNode>,
        unknown: Id<NodeList<GNode>>,
    ) {
        debug_assert_eq!(self.public_variable(v).dimension, Some(VNode::R(r)));
        self.r_make_readout(r);
        self.r_move_supports(p, r, unknown);
        assert!(
            self.r_nodes[r].kind.0 != TYPE_46 && !self.r_an_angle(r),
            "set_undo_for_dynamic (0xb7be10) of an r node in DCM2_variable_g_node::resolve (0xb7cbf0) comes with task \
             K.6c"
        );
    }

    /// `DCM2_r_node::make_readout()` (slot 56, 0x9433b0). O(1).
    ///
    /// Slot 58 is `DCM2_r_node::prune` (0x942a40) for each r node with a variable: `DCM2_hr_node::passify` (0x61e0d0)
    /// of the radius bond (+120, `passify_radius_bond`), then slot 29 (`set_status(11)`). Then slot 29 writes
    /// the status 11 again. `DCM2_r_node::set_status` (0x942a30) is `DCM2_s_node::set_status`: the status goes into
    /// the slot of the present state.
    pub fn r_make_readout(&mut self, r: Id<RNode>) {
        let bond = self.r_nodes[r].bond;
        self.passify_radius_bond(bond);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = NodeStatus::Resolved as i32;
    }

    /// `DCM2_r_node::move_supports(U)` (slot 85, 0x93e0c0): slot 177 (`move_now_resolvable_to_unknown_list`,
    /// 0x909200) of the graph node (`DCM2_g_node::graph_node`, the set of a member) of the g node of the list
    /// of the radius bond of `r` (`*(*(r +120) +8) +24`). Then, if slot 149 of that g node (`external_equal_dist`)
    /// gives a size, slot 369 of the size (`move_equal_v_dependent`, [`Self::move_equal_v_dependent_of`]). O(b) in
    /// the bonds of the geometry.
    ///
    /// The g node of the radius bond is not always the geometry node of `r` (+240): `split_position` moves the radius
    /// bonds of a circle to its position child. Measured with `gdb` in the wide model of the seed 5 (step 81): the
    /// resolve of the radius variable of an arc length moves the child, not the resolved circle, to the unknown list.
    pub fn r_move_supports(&mut self, p: Id<Partition>, r: Id<RNode>, unknown: Id<NodeList<GNode>>) {
        let g = self.radius_bond_owner(r);
        self.move_now_resolvable_to_unknown_list(p, self.graph_node(g), unknown);
        if self.is_external_equal_dist(g) {
            self.move_equal_v_dependent_of(p, g, unknown);
        }
    }

    /// `DCM2_v_node::required_value(cf, &value)` (slot 94, 0xb85640) of an r node. The result is `None` if slot 92
    /// fails. O(1).
    ///
    /// Slot 92 (`DCM2_r_node::measured_value(&m, null, null)`, 0x93e1f0) in the present apply state
    /// ([`Self::removed_measured_value`]). The variable of a plain r node is not a distance variable
    /// ([`Self::distance_variable`]), thus the result is m with no sign change.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::removed_measured_value`] and of [`Self::distance_variable`].
    pub fn r_required_value(&self, r: Id<RNode>) -> Option<f64> {
        let m = self.removed_measured_value(VNode::R(r))?;
        let negative = self.r_nodes[r]
            .variable
            .is_some_and(|v| self.distance_variable(v) && self.public_variable(v).start_sign == 1);
        Some(if negative { -m } else { m })
    }

    /// `DCM2_d_node::make_readout()` (slot 56, 0x413620) of a d node with no directed d node (+272) and no t node.
    /// O(1).
    ///
    /// With no directed d node, `d` is the last d node of the chain at +272. With `use_t_nodes` false, slot 58
    /// (`DCM2_d_node::prune(11)`, 0x4145f0) runs. With no helper object (+288) and no t node at the bonds, that slot
    /// is `prune_without_t_nodes(11)` (0x4144f0): the status 11 and two passive bonds. With the equal distance handler
    /// of an internal distance, it is slot 13 of the handler (`DCM2_equal_dimension_handler::prune(11)`, 0x46e940).
    /// Then the dimension data (slot 40) gets the readout bit 0x400000.
    ///
    /// # Panics
    ///
    /// - For a directed d node at +272: `make_readout` of the last d node of the chain comes with task B.4 (part p).
    /// - With `use_t_nodes`: the passive bonds and the status `NOT_CONSISTENT_PENDING | NOT_RESOLVABLE` come with task
    ///   K.6c.
    /// - For a helper object (+288) that is not an equal distance handler: slot 13 of the helper in
    ///   `DCM2_d_node::prune` comes with task B.4.
    pub fn d_make_readout(&mut self, p: Id<Partition>, d: Id<DNode>) {
        assert!(
            self.directed_d_node_of(d).is_none(),
            "make_readout (0x413620) of a d node with a directed d node (+272) comes with task B.4 (part p)"
        );
        assert!(
            !self.use_t_nodes(p),
            "the t node branch of make_readout (0x413620) comes with task K.6c"
        );
        let curve_length = self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH;
        match self.d_nodes[d].equal {
            // Slot 58 of a curve length d node is its own prune (0x2f4570).
            _ if curve_length => {
                self.curve_length_prune(d, NodeStatus::Resolved);
            }
            None => {
                self.prune_without_t_nodes(d, NodeStatus::Resolved);
            }
            // Slot 13 of an equal distance handler: `DCM2_equal_dimension_handler::prune(11)` (0x46e940).
            Some(super::equal_distance::EqualLink::Handler { .. }) => {
                self.equal_handler_prune(d, NodeStatus::Resolved);
            }
            Some(_) => panic!(
                "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) that is not an equal distance \
                 handler in make_readout comes with task B.4"
            ),
        }
        self.d_nodes[d].data.flags |= READOUT;
        if curve_length {
            // `DCM2_curve_length_d_node::make_readout` (0x2f5000) after the base function: the solve object gets the
            // root number −1 and `resolve_common` with the resolved list (+72) of its partition.
            let g = self.curve_length_solve_object(d);
            self.set_root_number_all(g, -1);
            let q = self.partition_of(g);
            self.chain_resolve_common(q, g);
        }
    }

    /// `DCM2_d_node::move_supports(U)` (slot 85, 0x3fe8d0): slot 177 (`move_now_resolvable_to_unknown_list`,
    /// 0x909200) of the g node of the first bond (+120), then of the g node of its pair bond (+64). O(b) in the bonds
    /// of the two g nodes.
    ///
    /// A curve length d node has its own slot (0x2f42d0): slot 177 of its solve object if the solve object is not
    /// resolved (the statuses 6 thru 15), then slot 177 of the curve. The d node is not replaced (`replaced_by` gives
    /// the d node: the port makes no directed d node of a curve length).
    pub fn d_move_supports(&mut self, p: Id<Partition>, d: Id<DNode>, unknown: Id<NodeList<GNode>>) {
        if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH {
            let g = self.curve_length_solve_object(d);
            if !self.g_resolved(g) {
                self.move_now_resolvable_to_unknown_list(p, g, unknown);
            }
            let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            self.move_now_resolvable_to_unknown_list(p, curve, unknown);
            return;
        }
        let h1 = self.d_nodes[d].bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        for h in [h1, h2] {
            let end = self.bonds[h].g_node;
            self.move_now_resolvable_to_unknown_list(p, end, unknown);
        }
    }

    /// `DCM2_d_node::required_value(cf, &value)` (slot 94, 0x415130) of a d node that is not of the type 46. The result
    /// is `None` if slot 92 fails. O(1).
    ///
    /// Slot 254 (`an_interp_d_node`, 0x2878c0) of a `DCM2_d_node` is false. Thus `DCM2_v_node::required_value`
    /// (0xb85640) gives the value:
    ///
    /// 1. Slot 92 (`measured_value(&m, null, null)`, 0x409f90) in the present apply state
    ///    ([`Self::d_measured_value_in_present_state`]).
    /// 2. If the d node has a cf node (+128), slot 309 (`variable_g`, 0x287b90) gives its variable. A distance
    ///    variable ([`Self::dimension_distance_variable`]) with the start sign 1 gives −m.
    ///
    /// The type 46 first takes the p node P of the d node (`DCM2_g_node::parameter_node(d)`, 0x854dc0, of the g node
    /// of the first bond). A P that is not fixed (+248 is not 0) also goes to `DCM2_v_node::required_value`.
    ///
    /// # Panics
    ///
    /// For the type 46 with a fixed P or with no P: the walk of the p nodes +152 and the callback `dimension_parameter`
    /// of the end of the last p node come with task K.6c. Also for the panics of
    /// [`Self::d_measured_value_in_present_state`].
    pub fn d_required_value(&mut self, d: Id<DNode>) -> Option<f64> {
        if self.d_nodes[d].kind.0 == TYPE_46 {
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            let free = self
                .g_parameter_node(first, d)
                .is_some_and(|p| self.p_nodes.nodes[p].fixed != super::nodes::FixedState::FIXED);
            assert!(
                free,
                "the fixed p node branch of DCM2_d_node::required_value (0x415130) for the type 46 comes with task K.6c"
            );
        }
        let (measured, m) = self.d_measured_value_in_present_state(d);
        if !measured {
            return None;
        }
        let negative = self
            .dimension_variables
            .get(&d)
            .is_some_and(|&v| self.dimension_distance_variable(d) && self.public_variable(v).start_sign == 1);
        Some(if negative { -m } else { m })
    }

    /// `DCM2_variable_g_node::distance_variable()` (0xb7c3e0) of a public variable of the d node `d`. O(1).
    ///
    /// Slot 3 (`a_d_node`) of a d node is true. Then an angle d node (slot 105, `an_angle`) gives `false`. A type more
    /// than 46 gives `true` (an unsigned compare with 0x2E), and each other type gives its bit of
    /// `0xFFFFBFFF7DFFFFFF`: `false` for the types 25, 31, and 46.
    #[must_use]
    pub fn dimension_distance_variable(&self, d: Id<DNode>) -> bool {
        if self.d_an_angle(d) {
            return false;
        }
        let kind = self.d_nodes[d].kind.0 as u32;
        kind > 46 || (DISTANCE_VARIABLE_TYPES >> kind) & 1 != 0
    }

    /// `DCM2_variable_g_node::compute_value_without_inequalities(cf, &value)` (0xb7d190) for the cf node of the d node
    /// `d` of the public variable `v`: slot 94 of `d` ([`Self::d_required_value`]). The result is `None` for a
    /// failure. O(1).
    ///
    /// After a success, the variable has the cf node of its d node (+528), and slot 3 (`a_d_node`) of the d node is
    /// true. Thus an angle d node (slot 105 of `variable_v`) wraps the value x around the value c of the variable
    /// (`DCM2_variable::value(true)`): if x − c is more than π, x becomes x − ⌊(x − c)/2π + 0.5⌋·2π. Then, if x − c
    /// is less than −π, x becomes ⌊(c − x)/2π + 0.5⌋·2π + x. The rounding is `roundsd` with the mode 9 (down).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_required_value`].
    pub fn public_variable_dimension_value(&mut self, v: Id<GNode>, d: Id<DNode>) -> Option<f64> {
        const PI: f64 = std::f64::consts::PI;
        const TWO_PI: f64 = std::f64::consts::TAU;
        debug_assert_eq!(self.public_variable(v).dimension, Some(VNode::D(d)));
        let mut value = self.d_required_value(d)?;
        if !self.d_an_angle(d) {
            return Some(value);
        }
        let current = self.public_variable(v).value_in(self.globals.apply_state);
        let mut difference = value - current;
        if difference > PI {
            value -= (difference / TWO_PI + 0.5).floor() * TWO_PI;
            difference = value - current;
        }
        if difference < -PI {
            value += ((current - value) / TWO_PI + 0.5).floor() * TWO_PI;
        }
        Some(value)
    }

    /// `DCM2_variable_g_node::activate_transient_bonds()` (slot 214, 0xb7d5d0) of a public variable.
    /// `DCM2_variable_g_node::restore_graph` (slot 186, 0xb7bd80) calls it after the compute. O(t) in the terms.
    ///
    /// A free variable (no v node) does not change. For a d node, slot 65 (`actual_d_node`, 0x287640) gives the d node
    /// itself. If the variable has one active cf node, and it is the cf node of the d node (+128), slot 53
    /// (`DCM2_d_node::make_active`, 0x3ff160) of the d node makes its two bonds active. Then slot 272 of the d node
    /// runs ([`Self::d_activate_transient_bonds`], 0x4027a0). Slot 65 of an r node is the base function (0xb85430),
    /// which gives null: thus the variable of an r node does not change.
    pub fn public_variable_activate_transient_bonds(&mut self, v: Id<GNode>) {
        let Some(VNode::D(d)) = self.public_variable(v).dimension else {
            return;
        };
        if self.active_cfs(v)[..] != [super::variable_solve::Cf::Dimension(d)] {
            return;
        }
        self.make_active_internal(d);
        self.d_activate_transient_bonds(d);
    }

    /// `DCM2_variable_g_node::passify_transient_bonds()` (slot 213, 0xb7d540) of a public variable: the opposite of
    /// [`Self::public_variable_activate_transient_bonds`]. `DCM2_g_node_list::passify_transient_bonds` (0x72ad10)
    /// calls it from `reset_for_compute` and `do_the_compute`. O(t) in the terms.
    ///
    /// A free variable (no v node) does not change. For a d node, slot 65 (`actual_d_node`) gives the d node itself.
    /// If the variable has one active cf node, and it is the cf node of the d node (+128), `DCM2_d_node::make_passive`
    /// (0x4077b0) makes the two bonds of the d node passive. Then slot 271 of the d node runs
    /// ([`Self::d_passify_transient_bonds`], 0x400d80, a tail jump).
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130): the compute of the variable 48 at the abort count 404
    /// makes the two bonds of the DISTANCE 47 active. The second `reset_for_compute` of `re_evaluate_compute`
    /// (0x64fda3) makes them passive again at the abort count 420, before the second compute of the point 9. In the
    /// four solves of the scenario, the original calls slot 213 and slot 214 of the variable 24 times, at the same
    /// abort counts as the port. It does not call `set_failing_statuses_post_evaluate` (0x638890) there.
    ///
    /// Slot 65 of an r node gives null (0xb85430): thus the variable of an r node does not change.
    pub fn public_variable_passify_transient_bonds(&mut self, v: Id<GNode>) {
        let Some(VNode::D(d)) = self.public_variable(v).dimension else {
            return;
        };
        if self.active_cfs(v)[..] != [super::variable_solve::Cf::Dimension(d)] {
            return;
        }
        self.make_passive(d);
        self.d_passify_transient_bonds(d);
    }

    /// The readout branch of `DCM2_dm_update_help_points(g1, g2, data, +244, a1, a2)` (0x395280, the decompiled lines
    /// 33 to 57) for the d node `d` with the readout bit of its data. `available` is the result of
    /// `DCM2_dimension_data::help_point_available` (0x386220) for g1 and g2. O(1).
    ///
    /// 1. [`readout_dimension_points`] gives the vectors of the new help points h1 and h2. The arguments a1 and a2 have
    ///    no effect on this branch.
    /// 2. The label 6: for end 0, then end 1, if the end is available, `unlock_for_compute` (0x386470) writes 0 into +32
    ///    of the help object. Then `DCM2_dim_end::set_help_point` (0x389850) acts if +28 of the help object is not 1:
    ///    slot 28 of the help vector (`set_value(DCM2_help_point *)`, 0x61ab80) writes the vector of h1 or h2.
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130, the abort count 467): the tidy-up of the partition of the
    /// point 9 updates the help points of the DISTANCE 47 between the point 9 and the circle 12 with no callback.
    ///
    /// # Panics
    ///
    /// - For n = 0: `DCM2_get_improved_dimension_points` of the label 14 comes with task G.7.
    /// - For an available end with no help vector (a help parameter): task B.3.
    pub(crate) fn update_readout_help_points(&mut self, d: Id<DNode>, available: [bool; 2]) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let data = self.d_nodes[d].data;
        let root = self.d_nodes[d].circle_roots[1];
        let globals = self.bond_globals();
        let view = globals.view;
        let tol = PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        let (bg1, bg2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let Some((_, points)) = readout_dimension_points(&bg1, &bg2, &data, root, &view, tol) else {
            panic!(
                "DCM2_get_improved_dimension_points after a readout with no dimension points in \
                 DCM2_dm_update_help_points (0x395280) comes with task G.7"
            )
        };
        let state = view.state;
        for (i, point) in points.into_iter().enumerate() {
            if !available[i] {
                continue;
            }
            let Some(end) = self.d_nodes[d].data.vectors[i].as_mut() else {
                panic!(
                    "DCM2_dim_end::set_help_point (0x389850) of a readout end with no help vector comes with task B.3"
                )
            };
            end.dword_32 = 0;
            if end.dword_28 != 1 {
                end.set_value(state, point);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, SolvingMode};

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of `x2_comsol_measure` with the ids of the TestApp: the fixed points 1 at (1, 2) and 4 at (4, 6),
    /// their free copies 2 and 5 at the same positions, the coincidences 3 (1 and 2) and 6 (4 and 5), the distance 7
    /// between 2 and 5 with the value 0, and the variable distance 8 on it. Return the system, the distance, and the
    /// variable.
    fn measure() -> (System<TestApp>, Id<DNode>, Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (id, x, y) in [(1, 1.0, 2.0), (2, 1.0, 2.0), (4, 4.0, 6.0), (5, 4.0, 6.0)] {
            s.app.shapes.insert(id, Shape::Point([x, y]));
        }
        s.app.dimensions.insert(3, (DType::Coincident, 0.0));
        s.app.dimensions.insert(6, (DType::Coincident, 0.0));
        s.app.dimensions.insert(7, (DType::Distance, 0.0));
        let g: Vec<Id<GNode>> = [1, 2, 4, 5]
            .into_iter()
            .map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"))
            .collect();
        s.fix(g[0]);
        s.fix(g[2]);
        s.add_d(AppPtr::from_addr(3), g[0], g[1]).expect("coincidence 3");
        s.add_d(AppPtr::from_addr(6), g[2], g[3]).expect("coincidence 6");
        let d = s.add_d(AppPtr::from_addr(7), g[1], g[3]).expect("distance 7");
        let v = s.add_dimension_variable(AppPtr::from_addr(8), d);
        let _ = s.app.take_log();
        (s, d, v)
    }

    #[test]
    fn the_measure_gives_the_variable_the_distance_of_the_two_fixed_points() {
        let (mut s, d, v) = measure();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        assert_eq!(s.variable_value(v), 5.0);
        assert_eq!(s.d_nodes[d].data.flags & READOUT, READOUT);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(
            !s.bonds[h1].passive && !s.bonds[h2].passive,
            "restore_graph activates the two bonds"
        );
        let log = s.app.take_log();
        assert!(log.iter().all(|line| !line.starts_with("transform")), "{log:?}");
    }

    #[test]
    fn make_readout_resolves_the_d_node_and_move_supports_moves_its_ends() {
        let (mut s, d, _) = measure();
        let main = s.main;
        s.d_make_readout(main, d);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert_eq!(s.d_status(d), NodeStatus::Resolved as i32);
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        assert_eq!(s.d_nodes[d].data.flags & READOUT, READOUT);
        let unknown = s.partitions[main].unknown;
        s.d_move_supports(main, d, unknown);
        let ends = [s.bonds[h1].g_node, s.bonds[h2].g_node];
        let listed = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, unknown);
        assert!(ends.iter().all(|g| listed.contains(g)), "{listed:?}");
    }

    #[test]
    fn the_required_value_is_the_measure_with_the_start_sign() {
        let (mut s, d, v) = measure();
        assert_eq!(s.d_required_value(d), Some(5.0));
        assert_eq!(s.public_variable_dimension_value(v, d), Some(5.0));
        s.public_variable_mut(v).start_sign = 1;
        assert_eq!(s.d_required_value(d), Some(-5.0));
    }

    #[test]
    fn a_distance_variable_is_each_type_but_25_31_46_and_the_angles() {
        let (mut s, d, _) = measure();
        let mut types = Vec::new();
        for kind in 0..80 {
            s.d_nodes[d].kind.0 = kind;
            if !s.dimension_distance_variable(d) {
                types.push(kind);
            }
        }
        assert_eq!(types, [1, 4, 5, 25, 31, 46, 63]);
    }

    #[test]
    fn activate_transient_bonds_activates_the_bonds_of_the_only_cf_node() {
        let (mut s, d, v) = measure();
        let [h1, h2] = s.d_nodes[d].bonds;
        s.passify_bond(h1);
        s.passify_bond(h2);
        s.public_variable_mut(v).dimension_passive = true;
        s.public_variable_activate_transient_bonds(v);
        assert!(
            s.bonds[h1].passive && s.bonds[h2].passive,
            "no active cf node: no change"
        );
        s.public_variable_mut(v).dimension_passive = false;
        s.public_variable_activate_transient_bonds(v);
        assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
    }

    #[test]
    fn passify_transient_bonds_passifies_the_bonds_of_the_only_cf_node() {
        let (mut s, d, v) = measure();
        let [h1, h2] = s.d_nodes[d].bonds;
        s.public_variable_mut(v).dimension_passive = true;
        s.public_variable_passify_transient_bonds(v);
        assert!(
            !s.bonds[h1].passive && !s.bonds[h2].passive,
            "no active cf node: no change"
        );
        s.public_variable_mut(v).dimension_passive = false;
        s.public_variable_passify_transient_bonds(v);
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
        s.public_variable_activate_transient_bonds(v);
        assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
    }

    /// After the solve, `restore_graph` of the variable made the bonds of the d node active. The walk of the resolved
    /// list (`DCM2_g_node_list::passify_transient_bonds`, 0x72ad10) that a second `reset_for_compute` does makes them
    /// passive again.
    #[test]
    fn the_walk_of_the_resolved_list_passifies_the_bonds_of_the_readout() {
        let (mut s, d, v) = measure();
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(!s.bonds[h1].passive && !s.bonds[h2].passive);
        let p = s.partition_of(v);
        let resolved = s.partitions[p].resolved;
        assert!(crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, resolved).contains(&v));
        s.passify_transient_bonds_of_list(resolved);
        assert!(s.bonds[h1].passive && s.bonds[h2].passive);
    }

    /// The point 1 at (2.4, 0.5), the circle 2 with the centre (1.2, 1.8) and the radius 0.25, and the DISTANCE 10 of
    /// 3.0 between them with the help point (0, 0) on the circle and the circle root 79. The data has the readout bit,
    /// as for the DISTANCE 47 of `x2_comsol_params`. The system is in the state 4.
    fn readout_distance() -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.4, 0.5]));
        app.shapes.insert(2, Shape::Circle([1.2, 1.8], 0.25));
        app.dimensions.insert(10, (DType::Distance, 3.0));
        app.dimension_points.borrow_mut().insert((10, 2), [0.0, 0.0]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let d = s.add_d(AppPtr::from_addr(10), p, c).expect("a distance");
        s.d_nodes[d].circle_roots[1] = 79;
        s.d_nodes[d].data.flags |= READOUT;
        s.globals.apply_state = crate::model::view::ApplyState(4);
        let _ = s.app.take_log();
        (s, d)
    }

    /// The readout branch of `DCM2_dm_update_help_points` (0x395280) writes the plain dimension point of the circle
    /// into the available end 1, with no correction to the target and with no callback. The argument a1 has no effect.
    #[test]
    fn the_update_of_a_readout_writes_the_plain_dimension_point() {
        let (mut s, d) = readout_distance();
        assert_eq!(s.d_nodes[d].data.help_points, [false, true]);
        let [h1, h2] = s.d_nodes[d].bonds;
        let (bg1, bg2) = (s.bond_geometry(s.bonds[h1].g_node), s.bond_geometry(s.bonds[h2].g_node));
        let view = s.bond_globals().view;
        let tol = PointTolerances {
            linear: s.globals.resolutions.linear,
            accuracy: s.bond_globals().accuracy,
            prepare_undone: s.globals.prepare_undone,
            circle_help_points: s.bond_globals().circle_help_points,
        };
        let data = s.d_nodes[d].data;
        let (_, [_, p2]) = readout_dimension_points(&bg1, &bg2, &data, 79, &view, tol).expect("dimension points");
        let centre = d3u::geom::Vec2::new(1.2, 1.8);
        assert!(
            ((p2 - centre).length() - 0.25).abs() < 1.0e-12,
            "{p2:?} is on the circle"
        );
        s.update_help_data(d, false, 0.0);
        let state = s.globals.apply_state;
        let end = s.d_nodes[d].data.vectors[1].expect("a help vector on the circle");
        assert_eq!((end.help.vector(state, true), end.dword_32), (p2, 0));
        assert!(s.d_nodes[d].data.vectors[0].is_none());
        assert!(s.app.take_log().is_empty());
    }

    /// `DCM2_d_node::satisfied` (0x40f150) of a readout DISTANCE measures the plain dimension points with the readout
    /// branch of `DCM2_dm_distance`: their distance satisfies the test, and a different value does not.
    #[test]
    fn the_satisfied_test_of_a_readout_uses_the_plain_points() {
        let (s, d) = readout_distance();
        let [h1, h2] = s.d_nodes[d].bonds;
        let (bg1, bg2) = (s.bond_geometry(s.bonds[h1].g_node), s.bond_geometry(s.bonds[h2].g_node));
        let tol = PointTolerances {
            linear: s.globals.resolutions.linear,
            accuracy: s.bond_globals().accuracy,
            prepare_undone: s.globals.prepare_undone,
            circle_help_points: s.bond_globals().circle_help_points,
        };
        let data = s.d_nodes[d].data;
        let view = s.bond_globals().view;
        let (_, [p1, p2]) = readout_dimension_points(&bg1, &bg2, &data, 79, &view, tol).expect("dimension points");
        let m = (p2 - p1).length();
        assert!(s.distance_satisfied(d, m));
        assert!(!s.distance_satisfied(d, m + 1.0));
    }

    /// The measure of a point and a line with the root 0 goes to `DCM2_m_1d`, which does not read the readout bit:
    /// the satisfied test of a readout DISTANCE with no circle end is the test of a plain DISTANCE.
    #[test]
    fn the_satisfied_test_of_a_readout_with_no_circle_end_measures_with_m_1d() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.4, 0.5]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 0.5));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let l = s.add_g(AppPtr::from_addr(2)).expect("a line");
        let d = s.add_d(AppPtr::from_addr(10), p, l).expect("a distance");
        let plain = [0.5, 0.6].map(|t| s.distance_satisfied(d, t));
        s.d_nodes[d].data.flags |= READOUT;
        assert_eq!([0.5, 0.6].map(|t| s.distance_satisfied(d, t)), plain);
        assert_eq!(plain, [true, false]);
    }

    /// A help vector with +28 = 1 gets only the unlock of +32.
    #[test]
    fn the_update_of_a_readout_keeps_a_locked_vector() {
        let (mut s, d) = readout_distance();
        let end = s.d_nodes[d].data.vectors[1].as_mut().expect("a help vector");
        (end.dword_28, end.dword_32) = (1, 1);
        let before = *end;
        s.update_readout_help_points(d, [false, true]);
        let after = s.d_nodes[d].data.vectors[1].expect("a help vector");
        assert_eq!(after.help, before.help);
        assert_eq!((after.dword_28, after.dword_32), (1, 0));
    }
}
