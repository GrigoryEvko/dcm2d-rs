//! The `DCM2_variable_g_node` (type 13, `NUMBER`, 0x238 bytes) of a chain: the constructor (0xb7db30),
//! `initialise_value` (0xb7d8d0), `resolve` (slot 174, 0xb7cbf0), `compute` (slot 185, 0xb7ea90), and `set_value`
//! (slot 369, 0xb7d820).
//!
//! A variable g node holds one freedom: the value of a d node (its v node). The chain resolve (0x2d9940) makes one
//! for the internal d node of the chain. The original connects the two through a `DCM2_cf_node` (0x50 bytes) in the
//! cf list (+344) of the variable: d node +128 and variable +528 hold the cf node, and the cf node +56 holds the d
//! node. The port keeps the d node in [`VariableData`], and the d node has no field for its variable.
//!
//! The geometry of the node is a `DCM2_variable` (0x98 bytes, constructor 0xb7b740): a `DCM2_scalar_freedom` of the
//! type 13 with no application pointer. The constructor of `DCM2_geometry_freedom` (0x5b38e0) writes +32 = 0, thus
//! the geometry is internal (`DCM2_geometry_freedom::internal`, 0x2741b0).
//!
//! The scalar freedom keeps a start value and five transforms, one for each slot of the apply-transforms state
//! (`DCM2_scalar_freedom::set_value`, 0x59a410, refer to [`crate::model::scalar_freedom`]). The slots 102, 239, 243,
//! and 244 of the class read and write them as for a public variable (`super::super::variable_solve`).

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::measure::correct_points::{PointTolerances, dm_distance_with_globals};
use crate::measure::residual::effective_type;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::scalar_freedom;
use crate::model::status::NodeStatus;
use crate::model::view::{ApplyState, ViewModelMode, view_state};
use crate::system::nodes::{DNode, GNode, Geometry};
use crate::system::{Partition, System};

/// The status 11 (`RESOLVED`) of a node.
const RESOLVED: i32 = 11;
/// 2π, the double 6.283185307179586 that `DCM2_m_l_l_a` (0xb236c0) adds to a negative angle.
const TWO_PI: f64 = std::f64::consts::TAU;
/// The bit of the d node flag word +296 of an offset tree: slot 92 then calls `measure_offset_dimension`.
const OFFSET_TREE: u32 = 4;
/// The constraint type 38, which measures a directed distance as a DISTANCE does.
const TYPE_38: i32 = 38;
/// The constraint type 46, whose measured value is the relaxed value of its p node.
const TYPE_46: i32 = 46;
/// The bit of the flag word of the dimension data (+120) that `DCM2_d_node::make_readout` (0x413620) sets.
const READOUT: u32 = 0x0040_0000;

/// Stop at the entry of a callee of `DCM2_d_node::measured_value` (slot 92, 0x409f90) that the port does not have.
fn not_ported_measure(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_d_node::measured_value (0x409f90) comes with task K.6")
}

/// The data of a `DCM2_variable_g_node` (+528 thru +567) and of its `DCM2_variable` (+208).
#[derive(Clone, Debug, PartialEq)]
pub struct VariableData {
    /// The v node: the d node at +56 of the cf node (+528)
    pub d_node: Id<DNode>,
    /// The start value of the scalar freedom of the `DCM2_variable` (+56): `set_start_value` (in `initialise_value`)
    /// writes it. The value of the state 0 is the start value. `set_value` writes [`Self::transforms`].
    pub value: f64,
    /// The start sign of the `DCM2_variable` (+140): `initialise_start_sign` (0xb7b960) writes it. 1 negates the
    /// value of the d node.
    pub start_sign: i32,
    /// The five transforms of the scalar freedom (+64 thru +96), one for each slot of the apply-transforms state, as
    /// `super::super::variables::PublicVariable::transforms`. The constructor writes 0.
    pub transforms: [f64; 5],
    /// The byte +128 of the scalar freedom: the constructor (0x59a3b0) writes 1 (measured with `gdb` in
    /// `k6_chain_four`). No path of the chain writes it again.
    pub undo_for_dynamic: bool,
    /// The passive dword (+52) of the cf node of the d node (+528, the only cf node of the cf list +344). The
    /// constructor of the cf node writes 0. `DCM2_d_node::free_subgraph` (0x400cc0) of the d node with the status 11
    /// writes 1 (`DCM2_ap_node::passify`, 0x61da80).
    pub cf_passive: bool,
}

impl VariableData {
    /// `DCM2_scalar_freedom::value(true)` (0x59a650) in the apply state `state`: refer to
    /// [`scalar_freedom::value`]. O(1).
    #[must_use]
    pub fn value_in(&self, state: ApplyState) -> f64 {
        scalar_freedom::value(self.value, &self.transforms, state)
    }

    /// `DCM2_scalar_freedom::set_value(x, false)` (0x59a410) in the apply state `state`: refer to
    /// [`scalar_freedom::set_value`]. O(1).
    pub fn set_value_in(&mut self, state: ApplyState, x: f64) {
        scalar_freedom::set_value(self.value, &mut self.transforms, state, x);
    }
}

impl<F: Application> System<F> {
    /// The variable data of a variable g node.
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node.
    #[must_use]
    pub fn variable_data(&self, v: Id<GNode>) -> &VariableData {
        self.g_nodes[v]
            .variable
            .as_deref()
            .expect("a variable g node has variable data")
    }

    /// `DCM2_variable_g_node(variable, list, v, gd, mg, true)` (0xb7db30) for the d node `d`: a new node at the head
    /// of `list`. Return the node. O(1).
    ///
    /// 1. The g node constructor (0x5e4ee0) with the type 13. `make_geometry_data` (0x5e4750) uses the
    ///    `DCM2_variable` as the geometry, because the argument a3 is true. The node gets no `initialise`.
    /// 2. The freedoms (+136) become 1. `make_internal` (0x3848f0) of the dimension data of `d`. The cf node.
    /// 3. `an_angle` (slot 105) of a d node of the type 0 is false, and the node has no ic node (+536). Thus +556
    ///    becomes 2·(type == 46), which is 0. The port does not keep +556. The port makes no `DCM2_interp_d_node`
    ///    (0x625af0) and no `DCM2_interp_var_g_node` (0x65e170). `gdb` measured no call of the two constructors in
    ///    `x2_comsol_spline`, also for its `InterpolationCurve`.
    /// 4. [`Self::variable_initialise_value`], `set_creation_number` ([`Self::set_variable_creation_number`]), and slot 41
    ///    of `d`
    ///    (`set_dimension_properties`, 0x406850).
    pub fn new_variable_g_node(&mut self, d: Id<DNode>, list: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NUMBER, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let v = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, Some(list), None);
        self.g_nodes[v].freedoms = 1;
        self.d_nodes[d].data.make_internal();
        self.g_nodes[v].variable = Some(Box::new(VariableData {
            d_node: d,
            value: 0.0,
            start_sign: 0,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            cf_passive: false,
        }));
        self.chain_variables.insert(d, v);
        self.variable_initialise_value(v);
        self.set_variable_creation_number(v);
        self.set_dimension_properties(d);
        v
    }

    /// `DCM2_variable_g_node::initialise_value()` (0xb7d8d0) for a variable with a cf node. O(1).
    ///
    /// 1. Slot 60 of the d node (`DCM2_d_node::set_root_number(0)`, 0x4013c0).
    /// 2. The measured value m of the d node (slot 92, 0x409f90) in the view model mode 0
    ///    ([`Self::d_measured_value`]). A failure gives m = 0.0, and steps 3 and 4 then write 0.0 with no start sign.
    /// 3. `distance_variable` (0xb7c3e0) is true for a d node of the type 0. With no half space and no dd alignment
    ///    (`half_space_set`, 0x40e730, and `dd_alignment`, 0x40e8d0), `initialise_start_sign` (0xb7b960) runs.
    ///    It asks `variable_dist_start_sign` with the null application pointer of the variable. The answer 2 (the
    ///    default) gives the start sign 1 if the value of the variable is less than 0.0. `gdb` measured 8 calls from
    ///    `DCM2_chain_g_node::resolve` in the api session of the seed 582.
    /// 4. `DCM2_variable::initialise_value` (0xb7b850): the bytes +131 and +132 are 0, thus `set_start_value` writes
    ///    m, or −m with the start sign 1, into the variable.
    /// 5. The dimension data of the d node gets m with no sign change (`DCM2_dimension_data::set_value`).
    pub fn variable_initialise_value(&mut self, v: Id<GNode>) {
        let d = self.variable_data(v).d_node;
        self.set_root_number(d);
        let (ok, m) = self.d_measured_value(d);
        // A failure writes 0.0 into m, and the start sign does not change (0xb7d95b).
        let measured = if ok { m } else { 0.0 };
        let data = &self.d_nodes[d].data;
        let mut start = measured;
        if ok && !data.allowed_to_be_negative() {
            // `initialise_start_sign` asks the frustum with the application pointer of the variable (+40), which is
            // null for the variable of a chain. The call takes a journal line.
            let answer = self.app.variable_dist_start_sign(self.geometry(v).app).0;
            let variable = self.g_nodes[v]
                .variable
                .as_mut()
                .expect("a variable g node has variable data");
            variable.start_sign = start_sign(answer, variable.value);
            if variable.start_sign == 1 {
                start = -start;
            }
        }
        self.g_nodes[v]
            .variable
            .as_mut()
            .expect("a variable g node has variable data")
            .value = start;
        self.d_nodes[d].data.set_value(measured);
    }

    /// The measured value of the d node of a variable, as [`Self::d_measured_value`] gives it, with m = 0.0 for a
    /// failure. `initialise_value` (0xb7d8d0) writes 0.0 into m before the call and again after a failure. O(1).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_measured_value`].
    pub fn variable_measured_value(&mut self, d: Id<DNode>) -> f64 {
        let (measured, m) = self.d_measured_value(d);
        if measured { m } else { 0.0 }
    }

    /// `DCM2_d_node::measured_value(&m, null, null)` (slot 92, 0x409f90) in a `DCM2_temp_view_model_mode` with the
    /// mode 0, which sets the state 11. The result is the flag of the original and m. O(1).
    ///
    /// g1 and g2 are the geometries of the first and the second bond (+120, then its +64), and the root is the circle
    /// root +244. The function does these steps for a d node with no offset tree (+296 bit 2), not of the type 46,
    /// with an effective type that is not an angle, and with no ic node (the port has none):
    ///
    /// 1. A DISTANCE (0) or the type 38 with no directed record: `DCM2_d_node::directed_distance` gives 0.
    /// 2. `DCM2_dm_distance(&m, g1, g2, data, root, false, 0.0, null, null, null, false)` (0x395570). The root 0 with
    ///    no help point between two points goes to `DCM2_m_1d`, which gives the length of the difference of the two
    ///    positions. Each other case is [`crate::measure::correct_points::dm_distance`].
    ///
    /// Measured in `x2_comsol_params` (step 129): the DISTANCE 47 between the point 9 and the circle 12 with a help
    /// point at the circle gives 1 and m = 0x3ffc95f1171c8358 (the far side of the circle).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_measured_value_in_present_state`].
    pub fn d_measured_value(&mut self, d: Id<DNode>) -> (bool, f64) {
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let result = self.d_measured_value_in_present_state(d);
        self.globals.apply_state = old;
        result
    }

    /// `DCM2_d_node::measured_value(&m, null, null)` (slot 92, 0x409f90) of the base class in the present apply
    /// state: the steps 1 and 2 of [`Self::d_measured_value`]. The function itself does not change the view model
    /// mode. Its caller `initialise_value` (0xb7d8d0) sets the mode 0, and `DCM2_v_node::required_value` (0xb85640)
    /// does not. O(1).
    ///
    /// g1 and g2 are the geometries of the first and the second bond (+120, then its +64), the data is slot 40, and
    /// the root is the circle root +244. The steps:
    ///
    /// 1. An offset tree (+296 bit 2) gives `measure_offset_dimension` (0x409e80, [`Self::measure_offset_dimension`]).
    /// 2. The type 46 gives `relaxed_parameter_value` of the p node of the first end (0x853940), or 0.0.
    /// 3. The effective type ANGLE (slot 155) gives `DCM2_dm_measured_angle(g1, g2)` (0x38d830,
    ///    [`Self::dm_measured_angle`]).
    /// 4. An ic node (slot 254) gives `DCM2_ic_node::measured_vector`. The port makes no ic node.
    /// 5. A type other than 0 and 38, or a directed d node (slot 166, [`Self::d_is_directed`]), goes to step 7.
    /// 6. `directed_distance` (0x408630, [`Self::d_directed_distance`]): the directed types 1, 2, and 3 give
    ///    `DCM2_dm_measured_directed_distance` (0x391320). Each other result goes to step 7.
    /// 7. `DCM2_dm_distance(&m, g1, g2, data, root, false, 0.0, null, null, null, false)` (0x395570): the path of
    ///    `DCM2_m_1d`, else the ellipse ends, else the other ends ([`dm_distance_with_globals`]).
    ///
    /// The classes `DCM2_normal_d_node` (type 18), `DCM2_curve_length_d_node` (25), `DCM2_arc_length_d_node` (31),
    /// and the t star d nodes have their own slot 92. The callers of this function measure the base class only.
    ///
    /// # Panics
    ///
    /// For step 6, for the panics of [`Self::relaxed_parameter_value`] in step 2, and for step 3 of an angle d node that is not the internal angle d node of an arc length
    /// (task K.6), and for the panics of [`d_directed_distance`](Self::d_directed_distance),
    /// and [`dm_distance_with_globals`].
    #[must_use]
    pub fn d_measured_value_in_present_state(&self, d: Id<DNode>) -> (bool, f64) {
        let node = &self.d_nodes[d];
        let kind = node.kind;
        if node.flags & OFFSET_TREE != 0 {
            return self.measure_offset_dimension(d);
        }
        if kind.0 == TYPE_46 {
            let value = self
                .parameter_value_p_node(d)
                .map_or(0.0, |p| self.relaxed_parameter_value(p));
            return (true, value);
        }
        if effective_type(node.data.kind) == ConstraintKind::ANGLE {
            // Only the internal angle d node of an arc length is measured: the public angle variables read the
            // callback `variable_angle_value` after the measure (task K.6).
            if !self.is_arc_length_angle_node(d) {
                not_ported_measure("DCM2_dm_measured_angle", 0x38_d830);
            }
            let [h1, h2] = node.bonds;
            return (
                true,
                self.dm_measured_angle(self.bonds[h1].g_node, self.bonds[h2].g_node),
            );
        }
        if matches!(kind.0, 0 | TYPE_38) && !self.d_is_directed(d) && matches!(self.d_directed_distance(d).0, 1..=3) {
            not_ported_measure("DCM2_dm_measured_directed_distance", 0x39_1320);
        }
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let root = node.circle_roots[1];
        let globals = self.bond_globals();
        let (a, b) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let data = &node.data;
        let tol = PointTolerances {
            linear: globals.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        // `DCM2_m_1d` first, then the ellipse ends with the globals of their dimension points, then the other ends.
        dm_distance_with_globals(&a, &b, data, root, false, 0.0, &globals, tol)
    }

    /// `DCM2_dm_measured_angle(G1, G2)` (0x38d830): `DCM2_m_l_l_a` (0xb236c0) of the bond data of the geometries of
    /// `g1` and `g2`. With the directions d1 and d2 of slot 172 (`direction(true, true)`, `gm_direction` and
    /// `gm_direction_f`), the angle is `atan2(d1 × d2, d1 · d2)`, plus 2π if it is less than 0. O(1).
    #[must_use]
    pub fn dm_measured_angle(&self, g1: Id<GNode>, g2: Id<GNode>) -> f64 {
        let view = self.bond_globals().view;
        let d1 = self.bond_geometry(g1).direction(&view);
        let d2 = self.bond_geometry(g2).direction(&view);
        let angle = d3u::maths::atan2(d1.cross(d2), d1.dot(d2));
        if angle < 0.0 { angle + TWO_PI } else { angle }
    }

    /// `DCM2_variable_g_node::resolve(R, U, D)` (slot 174, 0xb7cbf0). The result is `true`. O(b) in the bonds of the
    /// two ends of the d node.
    ///
    /// 1. `resolve_common` (0x902ef0): the head of R (no move for a node of R), the next sequence number, and the
    ///    status 11.
    /// 2. The cf node of the d node: slot 4 (`an_e_node`) of a d node is false. Thus slot 56 (`make_readout`,
    ///    0x413620): with no t node, `prune(11)` (slot 58, 0x4145f0) is `prune_without_t_nodes(11)`. It writes the
    ///    status 11 and makes the two bonds passive. Then the dimension data gets the readout bit 0x400000.
    /// 3. Slot 85 of the d node (`DCM2_d_node::move_supports`, 0x3fe8d0): slot 177
    ///    (`move_now_resolvable_to_unknown_list`) of the end of the first bond, then of the second.
    /// 4. `an_angle` is false and the type is not 46, thus `set_undo_for_dynamic` does not run.
    /// 5. Slot 176 is `DCM2_g_node::move_supports`, thus slot 6 of the node data (0x90e690) runs on U.
    ///
    /// # Panics
    ///
    /// For a variable with one active bond: `resolvable_within_spline_set` and `resolve_spline_set` come with task
    /// B.3.
    pub fn variable_resolve(&mut self, p: Id<Partition>, v: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        assert!(
            self.g_nodes[v].bond_counts.0[0] != 1,
            "resolve_spline_set of a variable g node (0xb7cbf0) comes with task B.3"
        );
        self.chain_resolve_common(p, v);
        let d = self.variable_data(v).d_node;
        self.prune_without_t_nodes(d, NodeStatus::Resolved);
        self.d_nodes[d].data.flags |= READOUT;
        for h in self.d_nodes[d].bonds {
            let end = self.bonds[h].g_node;
            self.move_now_resolvable_to_unknown_list(p, end, unknown);
        }
        self.move_supports(p, v, unknown);
        true
    }

    /// `DCM2_g_node::resolve_common(R)` (0x902ef0) as the chain functions call it: the node goes to the head of the
    /// resolved list (no move for a node of that list), it gets the next sequence number (+2524), and the status 11.
    /// O(1).
    pub(crate) fn chain_resolve_common(&mut self, p: Id<Partition>, g: Id<GNode>) {
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[g].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(g, RESOLVED);
    }

    /// `DCM2_variable_g_node::compute(args)` (slot 185, 0xb7ea90): a node that is not `RESOLVED`, or with the root
    /// −1, gives `true`. The variable of a chain has the root −1. O(1).
    ///
    /// # Panics
    ///
    /// For a resolved variable with a root that is not −1: `compute_without_inequalities` (0xb7d2a0) and
    /// `compute_with_inequalities` (0xb7e910) come with task K.6c.
    pub fn variable_compute(&mut self, v: Id<GNode>) -> bool {
        if self.s_status(v) != RESOLVED || self.g_nodes[v].root_number == -1 {
            return true;
        }
        panic!("DCM2_variable_g_node::compute_without_inequalities (0xb7d2a0) comes with task K.6c")
    }

    /// The d node of the variable of a chain for the slots 213 and 214, if its cf node is the only active cf node of
    /// the variable. O(1).
    ///
    /// The slots 213 (0xb7d540) and 214 (0xb7d5d0) start with the same test. `variable_v` (0xb7c0c0) gives the d node:
    /// the first active cf node whose v node is not an e node, else the v node of the cf node +528. Slot 65 of the d
    /// node (`actual_d_node`, 0x287640) gives the d node itself. Then the active count (+16) of the cf list (+344)
    /// must be 1, and the head of the list (+8) must be the cf node of the d node (+128). The cf list of a chain
    /// variable holds only that cf node, thus the test is true if the cf node is active.
    fn chain_variable_transient_d(&self, v: Id<GNode>) -> Option<Id<DNode>> {
        let data = self.variable_data(v);
        (!data.cf_passive).then_some(data.d_node)
    }

    /// `DCM2_variable_g_node::passify_transient_bonds()` (slot 213, 0xb7d540) of the variable of a chain. O(h + b) in
    /// the hes nodes and the bonds of an equal size.
    ///
    /// If the cf node of the d node is active (`chain_variable_transient_d`): `DCM2_d_node::make_passive`
    /// (0x4077b0) makes the two bonds of the d node passive, and slot 271 of the d node runs
    /// ([`Self::d_passify_transient_bonds`], 0x400d80).
    pub fn chain_variable_passify_transient_bonds(&mut self, v: Id<GNode>) {
        if let Some(d) = self.chain_variable_transient_d(v) {
            self.make_passive(d);
            self.d_passify_transient_bonds(d);
        }
    }

    /// `DCM2_variable_g_node::activate_transient_bonds()` (slot 214, 0xb7d5d0) of the variable of a chain. O(h + b)
    /// in the hes nodes and the bonds of an equal size.
    ///
    /// If the cf node of the d node is active (`chain_variable_transient_d`): slot 53 of the d node
    /// (`DCM2_d_node::make_active`, 0x3ff160) makes its two bonds active, and slot 272 of the d node runs
    /// ([`Self::d_activate_transient_bonds`], 0x4027a0).
    ///
    /// Measured with `gdb` in the generated CAD model of seed 7235 (step 22, `set_failing_statuses_post_evaluate`):
    /// the cf list of the chain variable has the active count 1, and its head is the cf node +528 of the variable.
    pub fn chain_variable_activate_transient_bonds(&mut self, v: Id<GNode>) {
        if let Some(d) = self.chain_variable_transient_d(v) {
            self.make_active_internal(d);
            self.d_activate_transient_bonds(d);
        }
    }

    /// `DCM2_d_node::free_subgraph` (slot 61, 0x400cc0) for the internal d node of a chain: with the internal status
    /// 11, `DCM2_ap_node::passify` (0x61da80) of the cf node (+128). O(1).
    pub(crate) fn free_subgraph_chain_variable(&mut self, d: Id<DNode>) {
        let Some(&v) = self.chain_variables.get(&d) else {
            return;
        };
        if self.d_status(d) == RESOLVED {
            self.g_nodes[v]
                .variable
                .as_mut()
                .expect("a variable g node has variable data")
                .cf_passive = true;
        }
    }

    /// `DCM2_variable_g_node::set_value(value, a2, a3)` (slot 369, 0xb7d820). O(1).
    ///
    /// The scalar freedom gets the value in the present state (`DCM2_scalar_freedom::set_value`, 0x59a410, with
    /// [`VariableData::set_value_in`]). The state 0 does not change it. Then the d node gets the value, or its
    /// negative with the start sign 1, through slot 117 of `variable_v` and slot 117 of the d node of the cf node.
    /// Each of the two is the same d node, and slot 117 writes the value of its dimension data two times. The
    /// arguments a2 and a3 do not change the result in the port.
    pub fn variable_set_value(&mut self, v: Id<GNode>, value: f64) {
        let state = self.globals.apply_state;
        let variable = self.g_nodes[v]
            .variable
            .as_mut()
            .expect("a variable g node has variable data");
        variable.set_value_in(state, value);
        let d = variable.d_node;
        let signed = if variable.start_sign == 1 { -value } else { value };
        self.d_nodes[d].data.set_value(signed);
        self.d_nodes[d].data.set_value(signed);
    }
}

/// The start sign of `DCM2_variable::initialise_start_sign` (0xb7b960) for the result `frustum` of
/// `variable_dist_start_sign`: the result itself, or for 2, 1 if `value` (+56) is less than 0.0 (`ucomisd` with
/// `setb` at 0xb7b9b5, thus a NaN gives 1).
fn start_sign(frustum: i32, value: f64) -> i32 {
    if frustum == 2 {
        i32::from(crate::branch::jb(value, 0.0))
    } else {
        frustum
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::{DType, Option as DcmOption, SolvingMode};
    use dcm_types::ffi;

    use super::*;
    use crate::options::keys;
    use crate::system::test_app::{Shape, TestApp};

    /// The steps 0 thru 8 of `k6_chain_four`: the options, the four points with the three distances, the fix of the
    /// point 1, a reset, and a solve. The result is the system and its chain variable.
    fn chain_four_solved() -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([1.5, 0.2])),
            (3, Shape::Point([3.2, 0.5])),
            (4, Shape::Point([4.5, 1.5])),
        ]);
        app.dimensions.extend([10, 11, 12].map(|a| (a, (DType::Distance, 2.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for option in [
            DcmOption::UseWorstPartialStatusOn,
            DcmOption::ChainSolvingOn,
            DcmOption::AbortOn,
        ] {
            s.set_option(ffi::DCM_option::from(option));
        }
        s.set_option2(keys::STATUSES_MODE, 0);
        s.set_option2(10440, 0);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        for (a, [g1, g2]) in [(10, [0, 1]), (11, [1, 2]), (12, [2, 3])] {
            s.add_d(AppPtr::from_addr(a), g[g1], g[g2]).expect("a distance");
        }
        s.fix(g[0]);
        s.reset_manager(false, true);
        s.re_evaluate(true, SolvingMode::StandardSolve);
        let v = s
            .g_nodes
            .iter()
            .find(|(_, node)| node.variable.is_some())
            .map(|(id, _)| id)
            .expect("the chain variable");
        (s, v)
    }

    /// The values of the chain variable of `k6_chain_four` after the solve, as `gdb` measures them at the slot 102
    /// (0xb4bb30): the start value is the value of the state 4, the transform of slot 1 is −0.0 from the reset of the
    /// state 5, and slot 2 holds the jiggled length. Thus the s status of the state 4 is 13. The jiggle of the
    /// variable counts in the jiggler: the numerator is 5 after the resolved list.
    #[test]
    fn the_chain_variable_of_k6_chain_four_gets_the_solved_status_13() {
        let (s, v) = chain_four_solved();
        let data = s.variable_data(v);
        assert_eq!(data.value.to_bits(), 0x4012_f942_2c23_c47e);
        assert_eq!(data.transforms[1].to_bits(), 0x8000_0000_0000_0000);
        assert_eq!(data.transforms[2].to_bits(), 0x3f52_c6e0_c15a_e000);
        assert_eq!(data.value_in(ApplyState(4)).to_bits(), 0x4012_f942_2c23_c47e);
        assert_eq!(data.value_in(ApplyState(5)).to_bits(), 0x4012_fa6e_9a2f_da2c);
        assert!(data.undo_for_dynamic);
        assert_eq!(s.g_nodes[v].s_status[0], 13);
        let p = s.partition_of(v);
        assert_eq!(s.partitions[p].jiggler.numerator, 5);
    }

    /// The scalar freedom of the chain variable: the state 0 does not change it, and the state 5 composes slot 2 with
    /// slot 1. The d node gets the value of each write.
    #[test]
    fn set_value_writes_the_transform_of_the_present_state() {
        let (mut s, v) = chain_four_solved();
        let start = s.variable_data(v).value;
        s.globals.apply_state = ApplyState(0);
        s.variable_set_value(v, 9.0);
        assert_eq!(s.variable_data(v).value_in(ApplyState(0)), start);
        s.globals.apply_state = ApplyState(5);
        s.variable_set_value(v, 4.0);
        assert_eq!(s.variable_g_value_in(v, ApplyState(5)), 4.0);
        assert_eq!(s.variable_data(v).value, start);
        let d = s.variable_data(v).d_node;
        assert_eq!(s.d_nodes[d].data.value(), 4.0);
    }

    /// After the solve of `k6_chain_four`, the two bonds of the internal d node are passive, and the cf node of the
    /// chain variable is active. Slot 214 makes the two bonds active, and slot 213 makes them passive again.
    #[test]
    fn the_transient_bonds_of_the_chain_variable_follow_its_active_cf_node() {
        let (mut s, v) = chain_four_solved();
        let d = s.variable_data(v).d_node;
        assert!(!s.variable_data(v).cf_passive);
        assert_eq!(s.v_variable_g(crate::system::nodes::VNode::D(d)), Some(v));
        s.chain_variable_passify_transient_bonds(v);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        s.chain_variable_activate_transient_bonds(v);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive));
        s.chain_variable_passify_transient_bonds(v);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    /// `free_subgraph` of the internal d node with the status 11 makes the cf node of the chain variable passive.
    /// Then the slots 213 and 214 do not change the bonds.
    #[test]
    fn a_passive_cf_node_keeps_the_bonds_of_the_chain_variable() {
        let (mut s, v) = chain_four_solved();
        let d = s.variable_data(v).d_node;
        s.set_d_status(d, RESOLVED);
        s.d_free_subgraph(d);
        assert!(s.variable_data(v).cf_passive && s.dimension_cf_passive(v));
        s.chain_variable_activate_transient_bonds(v);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        s.make_active_internal(d);
        s.chain_variable_passify_transient_bonds(v);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    /// The default of the frustum gives 2: the start sign is 1 only for a negative value.
    #[test]
    fn the_start_sign_of_the_default_frustum() {
        assert_eq!(start_sign(2, 0.0), 0);
        assert_eq!(start_sign(2, -1.0), 1);
        assert_eq!(start_sign(2, f64::NAN), 1);
        assert_eq!(start_sign(0, -1.0), 0);
        assert_eq!(start_sign(1, 1.0), 1);
    }
}
