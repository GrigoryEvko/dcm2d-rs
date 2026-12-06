//! The public variable: a `DCM2_variable_g_node` (type 13, `NUMBER`, 0x238 bytes, vtable 0xde12c8) with an
//! application pointer, from `DCM_add_v` or `DCM_add_vd` (notes section 47.2).
//!
//! The variable of a chain (`super::chain::variable`) is the same class with no application pointer. The port keeps
//! the data of a public variable in [`PublicVariable`], because a free variable has no d node.
//!
//! The geometry of the node is a `DCM2_variable` (a `DCM2_scalar_freedom` of the type 13). The geometry of a public
//! variable has the application frustum (+32 is not 0), thus it is not internal, and its frustum calls get the
//! application pointer of the variable.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::e_node::{ENode, EType};
use super::nodes::{DNode, GNode, Geometry, RNode, VNode};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::model::scalar_freedom;
use crate::model::view::{ApplyState, ViewModelMode, view_state};

/// The kind (+556) of a free variable.
pub const FREE: i32 = 3;
/// The constraint type of a d node of an angle (`DCM_ANGLE`).
const ANGLE: i32 = 1;
/// The constraint type 46, which gives the kind 2 (+556).
const TYPE_46: i32 = 46;

/// The data of a public variable: the fields +528 thru +567 of the `DCM2_variable_g_node` and of its `DCM2_variable`
/// (+208).
#[derive(Clone, Debug, PartialEq)]
pub struct PublicVariable {
    /// The node of a dimension variable (the v node at +56 of the cf node at +528), or `None` for a free variable
    pub dimension: Option<VNode>,
    /// The kind (+556): 3 for a free variable. For a dimension variable: 1 for an angle, 2 for the type 46, else 0.
    pub kind: i32,
    /// The start sign of the `DCM2_variable` (+140): 1 negates the value of the d node
    pub start_sign: i32,
    /// The e nodes of the cf nodes in the cf list (+344), the newest first. The cf node of a dimension variable (the
    /// constructor makes it first) is after them.
    pub equations: Vec<Id<ENode>>,
    /// The passive dword (+52) of the cf node of a dimension variable (+528): `DCM2_d_node::free_subgraph` (0x400cc0)
    /// sets it, and `DCM2_d_node::activate` clears it
    pub dimension_passive: bool,
    /// The start value of the `DCM2_scalar_freedom` (+56): `set_start_value` (0x59a400) writes it in
    /// `initialise_value` (0xb7d8d0) and in `apply_transform` (0xb7e040). The value of the state 0 is the start value.
    pub start: f64,
    /// The five transforms of the scalar freedom (+64 thru +96), one for each slot of the apply-transforms state
    /// (`ApplyState::slot`). The value of a state is the start value plus the transform of its slot, plus the
    /// transform of slot 1 in the states 4, 5, 8, and 13 (`DCM2_scalar_freedom::value`, 0x59a650, measured with
    /// `gdb`).
    pub transforms: [f64; 5],
    /// The byte +128 of the scalar freedom: the constructor (0x59a3b0) writes 1, and `set_undo_for_dynamic` (0x59a8c0)
    /// writes its argument. `reset_transform` (0x599a60) and `reset_for_compute` (0x599f50) read it.
    pub undo_for_dynamic: bool,
    /// The clock of the cf list (+344): each move of a cf node of the list to its head (the constructor of the cf
    /// node and `DCM2_ap_node::activate`, 0x61dab0) or to its tail (`DCM2_ap_node::passify`, 0x61da80) takes the
    /// next value
    pub cf_clock: u64,
    /// The clock value of the last move of the cf node of the dimension (+528) in the cf list
    pub dimension_stamp: u64,
    /// The angle status of the `DCM2_variable` (+136): the last result of `variable_angle_value`
    /// (`update_angle_start_value`, 0xb7b790) of an angle variable. The constructor (0xb7b740) writes 0. With 1
    /// (`DCM_VARIABLE_ANGLE_VALUE`), the answer of the callback is the start value, and `initialise_value` (0xb7b850)
    /// keeps it.
    pub angle_status: i32,
}

impl PublicVariable {
    /// `DCM2_scalar_freedom::value(true)` (0x59a650) in the apply state `state`: refer to
    /// [`scalar_freedom::value`]. O(1).
    #[must_use]
    pub fn value_in(&self, state: ApplyState) -> f64 {
        scalar_freedom::value(self.start, &self.transforms, state)
    }

    /// `DCM2_scalar_freedom::transform()` (0x59a740) in the apply state `state`: refer to
    /// [`scalar_freedom::transform`]. O(1).
    #[must_use]
    pub fn transform_in(&self, state: ApplyState) -> f64 {
        scalar_freedom::transform(&self.transforms, state)
    }

    /// `DCM2_scalar_freedom::set_value(x, false)` (0x59a410) in the apply state `state`: refer to
    /// [`scalar_freedom::set_value`]. O(1).
    pub fn set_value_in(&mut self, state: ApplyState, x: f64) {
        scalar_freedom::set_value(self.start, &mut self.transforms, state, x);
    }

    /// `DCM2_scalar_freedom::initialise_for_resolve()` (0x599450): refer to
    /// [`scalar_freedom::initialise_for_resolve`]. O(1).
    pub const fn initialise_transforms(&mut self) {
        scalar_freedom::initialise_for_resolve(&mut self.transforms);
    }

    /// `DCM2_scalar_freedom::reset_for_compute()` (0x599f50) in the apply state `state`, with the g2 globals byte +136
    /// `undone`: refer to [`scalar_freedom::reset_for_compute`]. O(1).
    pub fn reset_for_compute(&mut self, state: ApplyState, undone: bool) {
        scalar_freedom::reset_for_compute(&mut self.transforms, state, self.undo_for_dynamic, undone);
    }
}

/// Slots 310 and 309 of a g node, then `DCM2_variable_g_node::value()` (0xb7d720) in the apply state `state`. O(1).
///
/// Slot 310 (`variable_g`) of a plain g node is `DCM2_g_node::variable_g` (0x60e5f0), which gives null. Slots 309 and
/// 310 of a `DCM2_variable_g_node` (0x287b90 and 0x287ba0) give the node. `value()` reads the `DCM2_variable` at +208
/// with `DCM2_variable::value(true)` (0xb7baa0). The manager globals byte +146 is 0, thus that read is
/// `DCM2_scalar_freedom::value(true)` in the state `state`. The result is `None` for a node that is not a variable g
/// node.
#[must_use]
pub fn variable_g_value_of(node: &GNode, state: ApplyState) -> Option<f64> {
    if let Some(rho) = node.rho_variable.as_deref() {
        return Some(crate::model::scalar_freedom::value(rho.start, &rho.transforms, state));
    }
    match (&node.public_variable, &node.variable) {
        (Some(public), _) => Some(public.value_in(state)),
        (None, Some(chain)) => Some(chain.value_in(state)),
        (None, None) => None,
    }
}

impl<F: Application> System<F> {
    /// Return the data of a public variable.
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    #[must_use]
    pub fn public_variable(&self, v: Id<GNode>) -> &PublicVariable {
        self.g_nodes[v]
            .public_variable
            .as_deref()
            .expect("the node is a public variable")
    }

    /// Return the data of a public variable for a change.
    ///
    /// # Panics
    ///
    /// If `v` is not a public variable.
    pub fn public_variable_mut(&mut self, v: Id<GNode>) -> &mut PublicVariable {
        self.g_nodes[v]
            .public_variable
            .as_deref_mut()
            .expect("the node is a public variable")
    }

    /// `DCM2_idim_sys_manager::add_v(av)` (0x68f6c0) and the partition `add_v(av)` (0x62cb10): a free variable. O(n) in
    /// the nodes of the partition reset.
    ///
    /// The variable goes into the partition of `next_idim_sys` (0x6ac520): a new partition while the partitions are
    /// active (manager byte +32).
    ///
    /// 1. `reset(0, 0, 1, 0)` of the partition.
    /// 2. The constructor 0xb7da80 with `a6 = 1`: the g node of the type 13 at the head of the unknown list (+56),
    ///    the byte +132 of the `DCM2_variable` is 1, the freedoms (+136) are 1, and the kind (+556) is 3.
    /// 3. `initialise_value` (0xb7d8d0): the free variable has no cf node at +528, thus
    ///    `DCM2_variable::initialise_value(var, nullptr)` (0xb7b850). The byte +132 is set and the geometry has the
    ///    frustum, thus `set_start_value` gets the answer of `variable_start_value`.
    /// 4. `set_creation_number`: the next number of the manager +36 ([`Self::set_variable_creation_number`]).
    /// 5. The manager deletes the two checkers.
    pub fn add_free_variable(&mut self, av: AppPtr) -> Id<GNode> {
        let p = self.next_idim_sys();
        self.reset(p, true);
        let unknown = self.partitions[p].unknown;
        let v = self.new_public_variable(av, unknown, None);
        let start = self.app.variable_start_value(av);
        self.set_start_value(v, start);
        self.set_variable_creation_number(v);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        v
    }

    /// `DCM2_idim_sys_manager::add_v(av, d)` (0x68f7b0) and the partition `add_v(av, d, &found)` (0x62cb90) for a d
    /// node: the variable of the dimension `d`. O(n) in the nodes of the partition reset.
    ///
    /// 1. If `d` has a variable (`DCM2_v_node::variable_g`), the result is that variable, with no other step.
    /// 2. `reset(0, 0, 1, 0)` of the partition of `d`. A PGM loop d node (slot 968) is not in the port.
    /// 3. The constructor 0xb7db30 with `a6 = 0`: the g node of the type 13 at the head of the unknown list, the
    ///    freedoms 1, `make_internal` of the dimension data, and the cf node from the variable to `d` (d +128 and
    ///    v +528). The kind (+556) is 1 for an angle, 2 for the type 46, else 0.
    /// 4. `initialise_value` (0xb7d8d0) with the cf node: refer to `public_variable_initialise_value`.
    /// 5. `set_creation_number` ([`Self::set_variable_creation_number`]) and slot 41 of `d` (`set_dimension_properties`).
    /// 6. `reset_cached_rigidity` of the dimension data: the rigidity (+88) becomes 0.
    /// 7. The manager deletes the two checkers.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::d_measured_value`].
    pub fn add_dimension_variable(&mut self, av: AppPtr, d: Id<DNode>) -> Id<GNode> {
        if let Some(&v) = self.dimension_variables.get(&d) {
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
            return v;
        }
        let p = self.partition_of_d(d);
        self.reset(p, true);
        let unknown = self.partitions[p].unknown;
        let v = self.new_public_variable(av, unknown, Some(VNode::D(d)));
        self.d_nodes[d].data.make_internal();
        self.dimension_variables.insert(d, v);
        let kind = match self.d_nodes[d].kind.0 {
            ANGLE => 1,
            TYPE_46 => 2,
            _ => 0,
        };
        self.public_variable_mut(v).kind = kind;
        self.public_variable_initialise_value(v, d);
        self.set_variable_creation_number(v);
        self.set_dimension_properties(d);
        self.d_nodes[d].data.rigidity = 0;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        v
    }

    /// `DCM2_idim_sys_manager::add_v(av, r)` (0x68f7b0) and the partition `add_v(av, r, &found)` (0x62cb90) for an r
    /// node: the variable of the r node `r`. `DCM_add_vr` (0x39a820) calls the same manager function as `DCM_add_vd`.
    /// O(n) in the nodes of the partition reset.
    ///
    /// 1. If `r` has a variable (+128), the result is that variable, with no other step.
    /// 2. `reset(0, 0, 1, 0)` of the partition of `r`. Slot 121 (`a_pgm_loop_d_node`) of an r node is the base
    ///    function, which gives `false`.
    /// 3. The constructor 0xb7db30 with `a6 = 0`: the g node of the type 13 at the head of the unknown list, the
    ///    freedoms 1, `make_internal` of the dimension data, and the cf node from the variable to `r` (r +128 and
    ///    v +528). The kind (+556) is 2 for the type 46, else 0.
    /// 4. `initialise_value` (0xb7d8d0) with the cf node: slot 60 of an r node is `DCM2_v_node::set_root_number`
    ///    (0xb85410), which does nothing. Then the measured value m of `r` in the view model mode 0 (slot 92,
    ///    `DCM2_r_node::measured_value`, 0x93e1f0). `distance_variable` (0xb7c3e0) of a plain r node is `false`: slot 3
    ///    (`a_d_node`) is `false`, slot 7 (`an_r_node`) is `true`, and slot 170 (`from_directed`, 0x287b50) of the
    ///    actual r node (slot 67, the node itself) is `false`. Thus the start value is m, with no start sign, and the
    ///    dimension data gets m.
    /// 5. `set_creation_number` ([`Self::set_variable_creation_number`]), then slot 41 of `r`
    ///    (`DCM2_r_node::set_dimension_properties`, 0x93f150): with a variable (+128), the bit `READ_RIGIDITY` of the
    ///    dimension data becomes clear.
    /// 6. `reset_cached_rigidity` of the dimension data: the rigidity (+88) becomes 0.
    /// 7. The manager deletes the two checkers. Slot 29 (`new_g_node`) is the base function.
    ///
    /// # Panics
    ///
    /// For an angle r node (slot 105, the kind 1 sets the byte +131 of the variable: task K.6c), for a directed r node
    /// (`distance_variable` asks the original distance: task B.2), and for the panics of
    /// [`Self::removed_measured_value`].
    pub fn add_radius_variable(&mut self, av: AppPtr, r: Id<RNode>) -> Id<GNode> {
        if let Some(v) = self.r_nodes[r].variable {
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
            return v;
        }
        assert!(
            !self.r_an_angle(r),
            "the variable of an angle r node (the byte +131 of DCM2_variable_g_node, 0xb7db30) comes with task K.6c"
        );
        assert!(
            self.r_nodes[r].directed.is_none(),
            "distance_variable (0xb7c3e0) of the variable of a directed r node comes with task B.2"
        );
        let p = self.partition_of_r(r);
        self.reset(p, true);
        let unknown = self.partitions[p].unknown;
        let v = self.new_public_variable(av, unknown, Some(VNode::R(r)));
        self.r_nodes[r].data.make_internal();
        self.r_nodes[r].variable = Some(v);
        self.public_variable_mut(v).kind = if self.r_nodes[r].kind.0 == TYPE_46 { 2 } else { 0 };
        self.radius_variable_initialise_value(v, r);
        self.set_variable_creation_number(v);
        self.set_r_dimension_properties(r);
        self.r_nodes[r].data.rigidity = 0;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        v
    }

    /// The constructor `DCM2_variable_g_node(var, list, v, gd, mg, true)` (0xb7db30) with an internal
    /// `DCM2_variable(null, g2, mg, true)` (0xb7b740): the variable g node of the v node `v`, with no application
    /// pointer, at the head of `list`. `angle` is the byte +131 of the variable, which the caller writes before the
    /// constructor. O(1) plus the measure of `v`.
    ///
    /// 1. The g node constructor (type 13, a6 = 1), the freedoms 1, `make_internal` of the dimension data of `v`, and
    ///    the cf node from the variable to `v` (v +128 and variable +528).
    /// 2. The kind (+556): 1 if slot 105 of `v` (`an_angle`) is true or `angle` is set, else 2 for the type 46, else 0.
    /// 3. `initialise_value` (0xb7d8d0): the geometry has no frustum (+32 is 0), thus `DCM2_variable::initialise_value`
    ///    writes the measured value of `v` with no callback.
    /// 4. `set_creation_number` ([`Self::set_variable_creation_number`]) and slot 41 of `v`
    ///    (`set_dimension_properties`).
    ///
    /// # Panics
    ///
    /// For the panics of the measures of `v`.
    pub(crate) fn new_internal_variable(&mut self, list: Id<NodeList<GNode>>, v: VNode, angle: bool) -> Id<GNode> {
        let g = self.new_public_variable(AppPtr::NULL, list, Some(v));
        self.geometry_mut(g).internal = true;
        match v {
            VNode::D(d) => {
                self.d_nodes[d].data.make_internal();
                self.dimension_variables.insert(d, g);
                let kind = self.d_nodes[d].kind.0;
                self.public_variable_mut(g).kind = if angle || kind == ANGLE {
                    1
                } else if kind == TYPE_46 {
                    2
                } else {
                    0
                };
                self.public_variable_initialise_value(g, d);
                self.set_variable_creation_number(g);
                self.set_dimension_properties(d);
            }
            VNode::R(r) => {
                assert!(
                    !angle && !self.r_an_angle(r),
                    "the internal variable of an angle r node (0xb7db30) comes with task K.6c"
                );
                self.r_nodes[r].data.make_internal();
                self.r_nodes[r].variable = Some(g);
                self.public_variable_mut(g).kind = if self.r_nodes[r].kind.0 == TYPE_46 { 2 } else { 0 };
                self.radius_variable_initialise_value(g, r);
                self.set_variable_creation_number(g);
                self.set_r_dimension_properties(r);
            }
        }
        g
    }

    /// The common part of the two constructors (0xb7da80 and 0xb7db30): the g node constructor (0x5e4ee0) with the
    /// type 13 and the application pointer `av`, at the head of `list`, with the freedoms (+136) 1. O(1).
    fn new_public_variable(&mut self, av: AppPtr, list: Id<NodeList<GNode>>, dimension: Option<VNode>) -> Id<GNode> {
        let geometry = Geometry::new(GeometryKind::NUMBER, av, false);
        let bonds = self.bond_lists.insert(NodeList::new());
        let v = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, v, Some(list), None);
        self.g_nodes[v].freedoms = 1;
        self.g_nodes[v].public_variable = Some(Box::new(PublicVariable {
            dimension,
            kind: FREE,
            start_sign: 0,
            equations: Vec::new(),
            dimension_passive: false,
            start: 0.0,
            transforms: [0.0; 5],
            undo_for_dynamic: true,
            cf_clock: 1,
            dimension_stamp: 1,
            angle_status: 0,
        }));
        v
    }

    /// The next value of the clock of the cf list of `v` ([`PublicVariable::cf_clock`]), or 0 if `v` is not a public
    /// variable. O(1).
    pub(crate) fn next_cf_stamp(&mut self, v: Id<GNode>) -> u64 {
        self.g_nodes[v].public_variable.as_deref_mut().map_or(0, |public| {
            public.cf_clock += 1;
            public.cf_clock
        })
    }

    /// The cf node of the term `index` of `e` becomes passive (`DCM2_ap_node::passify`, 0x61da80, which moves it to
    /// the tail of its cf list) or active (`DCM2_ap_node::activate`, 0x61dab0, which moves it to the head). A cf node
    /// that has the state already does not move. O(1).
    pub fn set_term_cf_passive(&mut self, e: Id<super::e_node::ENode>, index: usize, passive: bool) {
        let term = &self.e_nodes[e].terms[index];
        if term.passive == passive {
            return;
        }
        let stamp = self.next_cf_stamp(term.variable);
        let term = &mut self.e_nodes[e].terms[index];
        term.passive = passive;
        term.cf_stamp = stamp;
    }

    /// The cf node of the dimension (+528) of the public variable `v` becomes passive or active, as
    /// [`Self::set_term_cf_passive`]. O(1).
    pub fn set_dimension_cf_passive(&mut self, v: Id<GNode>, passive: bool) {
        if self.public_variable(v).dimension_passive == passive {
            return;
        }
        let stamp = self.next_cf_stamp(v);
        let public = self.public_variable_mut(v);
        public.dimension_passive = passive;
        public.dimension_stamp = stamp;
    }

    /// `DCM2_variable_g_node::initialise_value()` (0xb7d8d0) for a public variable of the d node `d`. O(1).
    ///
    /// 1. Slot 60 of `d` (`set_root_number(0)`).
    /// 2. The measured value m of `d` in the view model mode 0 (slot 92, [`Self::d_measured_value`]). A failure gives
    ///    m = 0.0 with no start sign (0xb7d95b).
    /// 3. A distance (`distance_variable`) with no half space and no dd alignment calls `initialise_start_sign`
    ///    (0xb7b960): the answer of `variable_dist_start_sign`, or for 2 (`KEEP`), 1 if the value (+56) is less than
    ///    0.0. With the start sign 1, the start value is −m.
    /// 4. `DCM2_variable::initialise_value` (0xb7b850): for an angle variable (the byte +131, the kind 1) with the
    ///    angle status 1, the start value of `variable_angle_value` stays (`store_in_cache` only). Else the byte +132 is
    ///    0, thus `set_start_value` writes the start value.
    /// 5. The dimension data gets m (`set_value`).
    pub(crate) fn public_variable_initialise_value(&mut self, v: Id<GNode>, d: Id<DNode>) {
        self.set_root_number(d);
        let (ok, m) = self.d_measured_value(d);
        // A failure writes 0.0 into m, and the start sign does not change (0xb7d95b).
        let measured = if ok { m } else { 0.0 };
        let mut start = measured;
        if ok && self.d_nodes[d].kind.0 == 0 && !self.d_nodes[d].data.allowed_to_be_negative() {
            let answer = self.app.variable_dist_start_sign(self.geometry(v).app).0;
            let variable = self.public_variable_mut(v);
            variable.start_sign = if answer == 2 {
                i32::from(crate::branch::jb(variable.start, 0.0))
            } else {
                answer
            };
            if variable.start_sign == 1 {
                start = -start;
            }
        }
        let public = self.public_variable(v);
        if !(public.kind == 1 && public.angle_status == 1) {
            self.set_start_value(v, start);
        }
        self.d_nodes[d].data.set_value(measured);
    }

    /// `DCM2_variable::update_angle_start_value()` (0xb7b790), the last step of `DCM2_variable_g_node::update_cache`
    /// (0xb7f790). For an angle variable (the byte +131, the kind 1) with the frustum (+32 bit 0: a variable of the
    /// application), the callback `variable_angle_value` gives the angle status (+136). The status 1 also gives the
    /// start value. O(1).
    pub(crate) fn update_angle_start_value(&mut self, v: Id<GNode>) {
        if self.public_variable(v).kind != 1 || self.geometry(v).internal {
            return;
        }
        let (status, value) = self.app.variable_angle_value(self.geometry(v).app);
        self.public_variable_mut(v).angle_status = status.0;
        if status.0 == 1 {
            self.set_start_value(v, value);
        }
    }

    /// `DCM2_variable_g_node::initialise_value()` (0xb7d8d0) for a public variable of the r node `r`. O(1).
    ///
    /// 1. Slot 60 of an r node is `DCM2_v_node::set_root_number` (0xb85410), which does nothing.
    /// 2. The measured value m of `r` in the view model mode 0 (slot 92, `DCM2_r_node::measured_value`, 0x93e1f0, refer
    ///    to [`Self::removed_measured_value`]). A failure gives m = 0.0.
    /// 3. `distance_variable` of the variable of a plain r node is `false`: no start sign.
    /// 4. `DCM2_variable::initialise_value` (0xb7b850): the byte +132 is 0, thus `set_start_value` writes m.
    /// 5. The dimension data of `r` gets m (`set_value`).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::removed_measured_value`].
    pub(crate) fn radius_variable_initialise_value(&mut self, v: Id<GNode>, r: Id<RNode>) {
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let measured = self.removed_measured_value(VNode::R(r)).unwrap_or(0.0);
        self.globals.apply_state = old;
        self.set_start_value(v, measured);
        self.r_nodes[r].data.set_value(measured);
    }

    /// `DCM2_g_node::set_creation_number()` (0x5e46c0) of a variable g node. O(1).
    ///
    /// The type bit 0x800 of a `DCM2_variable` has a bit of 0xA703800, thus the function asks slot 310. For a variable
    /// g node, slot 310 is `DCM2_variable_g_node::variable_g` (0x287ba0), which gives the node. Thus the node gets the
    /// next number of the manager +36, as a geometry does. Measured in `x2_comsol_params` (step 129): the variable of
    /// the DISTANCE 47 gets the number 18, and the two split lines of the next solve get 19 and 20.
    pub fn set_variable_creation_number(&mut self, v: Id<GNode>) {
        self.globals.geometry_counter = self.globals.geometry_counter.wrapping_add(1);
        self.geometry_mut(v).creation_number = self.globals.geometry_counter;
    }

    /// `DCM2_scalar_freedom::set_start_value(value)` (0x59a400): the start value (+56). The transforms do not change.
    /// O(1).
    pub(crate) fn set_start_value(&mut self, v: Id<GNode>, start: f64) {
        self.public_variable_mut(v).start = start;
    }

    /// `DCM2_idim_sys_manager::status(DCM2_variable_g_node *)` (0x692910, then 0x6314c0): the status +496 of the
    /// variable with the conversion of the status version, as for a g node. O(1).
    #[must_use]
    pub fn public_variable_status(&self, v: Id<GNode>) -> i32 {
        self.status_g(v)
    }

    /// Return `true` if the d node `d` has a variable: `DCM2_v_node::variable_g` (the cf node at d node +128) is not
    /// null. The variable is a public variable or the variable of a chain. O(n) in the g nodes.
    #[must_use]
    pub fn dimension_has_variable(&self, d: Id<DNode>) -> bool {
        self.dimension_variables.contains_key(&d)
            || self
                .g_nodes
                .iter()
                .any(|(_, g)| g.variable.as_ref().is_some_and(|data| data.d_node == d))
    }

    /// Return `true` if `g` is a public variable: a v node of the application. O(1).
    #[must_use]
    pub fn is_public_variable(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].public_variable.is_some()
    }

    /// Return `true` if `g` is a `DCM2_variable_g_node` (the vtable 0xde12c8): a public variable, the variable of a
    /// chain, or the rho variable of a conic (the subclass `DCM2_rho_variable_g_node`, vtable 0xe0e260). O(1).
    #[must_use]
    pub fn is_variable_g(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        node.public_variable.is_some() || node.variable.is_some() || node.rho_variable.is_some()
    }

    /// `DCM2_variable_g_node::value()` (0xb7d720) in the apply state `state`: `DCM2_variable::value(1)` of the
    /// scalar freedom of a public variable or of the variable of a chain. O(1).
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node.
    #[must_use]
    pub fn variable_g_value_in(&self, v: Id<GNode>, state: ApplyState) -> f64 {
        variable_g_value_of(&self.g_nodes[v], state)
            .unwrap_or_else(|| panic!("the value (0xb7d720) of a node that is not a variable g node"))
    }

    /// The five transforms and the byte +128 of the scalar freedom of a variable g node, for a change. O(1).
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node.
    pub(crate) fn variable_g_transforms_mut(&mut self, v: Id<GNode>) -> (&mut [f64; 5], bool) {
        let node = &mut self.g_nodes[v];
        if let Some(rho) = node.rho_variable.as_deref_mut() {
            return (&mut rho.transforms, rho.undo_for_dynamic);
        }
        match (node.public_variable.as_deref_mut(), node.variable.as_deref_mut()) {
            (Some(public), _) => (&mut public.transforms, public.undo_for_dynamic),
            (None, Some(chain)) => (&mut chain.transforms, chain.undo_for_dynamic),
            (None, None) => panic!("the scalar freedom of a node that is not a variable g node"),
        }
    }

    /// `DCM2_v_node::variable_g()` of the v node `v`: the variable g node of the cf node at +128 of the node, or
    /// `None` for a null cf node. The variable of a d node is a public variable or the variable g node of a chain, and
    /// the variable of an r node is a public variable (`DCM_add_vr`). O(1).
    #[must_use]
    pub fn v_variable_g(&self, v: VNode) -> Option<Id<GNode>> {
        match v {
            VNode::D(d) => self
                .dimension_variables
                .get(&d)
                .or_else(|| self.chain_variables.get(&d))
                .copied(),
            VNode::R(r) => self.r_nodes[r].variable,
        }
    }

    /// The passive dword (+52) of the cf node of the d node of the variable `v` (the cf node +128 of the d node):
    /// [`PublicVariable::dimension_passive`] of a public variable, and
    /// [`VariableData::cf_passive`](super::chain::VariableData::cf_passive) of the variable of a chain. A
    /// free variable gives `false`. O(1).
    #[must_use]
    pub fn dimension_cf_passive(&self, v: Id<GNode>) -> bool {
        let node = &self.g_nodes[v];
        node.public_variable
            .as_ref()
            .map(|p| p.dimension_passive)
            .or_else(|| node.variable.as_ref().map(|data| data.cf_passive))
            .unwrap_or(false)
    }

    /// The byte +552 of the variable g node `v`: `distance_variable` of a variable with a v node (+528, which
    /// `DCM2_variable_g_node::initialise`, 0xb7f7f0, writes), else the result of `determine_resolution` (slot 265,
    /// 0xb7c490) in the prepare of the solve. O(t) in the terms of the equations of `v`.
    ///
    /// `determine_resolution` of a free variable: the byte starts at 0. For each of the active cf nodes (the count
    /// +16 of the cf list +344, from the head), the e node that is not an inequality (slot 160) gives: a linear
    /// equation (slot 154) walks its terms (+240) from the index 0. A term that is not a variable (slot 309 gives
    /// null) gives 1 and stops the walk. A variable term with a v node (+528) gives `distance_variable` of `v`, thus 0,
    /// and stops the walk. A non-linear equation sets a flag that gives 1 after the loop. The prepare
    /// (`DCM2_e_node::initialise`) makes each term active, thus each cf node of the list counts.
    ///
    /// The rho variable of a conic has no v node and no cf node, thus its byte stays 0.
    #[must_use]
    pub fn variable_resolution_byte(&self, v: Id<GNode>) -> bool {
        if self.g_nodes[v].rho_variable.is_some() {
            return false;
        }
        let Some(public) = self.g_nodes[v].public_variable.as_ref() else {
            return self.distance_variable(v);
        };
        if public.dimension.is_some() {
            return self.distance_variable(v);
        }
        let mut byte = false;
        let mut non_linear = false;
        for &e in &public.equations {
            let kind = self.e_nodes[e].equation.kind;
            if matches!(kind, EType::INEQUALITY | EType::RIGID_LINEAR_INEQUALITY) {
                continue;
            }
            if !matches!(kind, EType::LINEAR | EType::RIGID_LINEAR) {
                non_linear = true;
                continue;
            }
            for term in &self.e_nodes[e].terms {
                if !self.is_variable_g(term.variable) {
                    byte = true;
                    break;
                }
                // The variable of a chain has the v node of its d node.
                let has_v = self.g_nodes[term.variable]
                    .public_variable
                    .as_ref()
                    .is_none_or(|p| p.dimension.is_some());
                if has_v {
                    byte = false;
                    break;
                }
            }
        }
        byte || non_linear
    }

    /// `DCM2_variable_g_node::distance_variable()` (0xb7c3e0) of the variable g node `v`. O(1).
    ///
    /// A free variable (no cf node at +528) gives `false`. For the variable of a d node (slot 24), the result is
    /// `false` for an angle (slot 105, [`Self::d_an_angle`]). Else the type (+236) is an unsigned compare with 46: a
    /// type of 46 or less gives the bit of the mask 0xFFFFBFFF7DFFFFFF (thus the types 25, 31, and 46 give `false`),
    /// and a larger type gives `true`. The variable of an r node (slot 7, `an_r_node`) gives `false` if slot 170
    /// (`from_directed`, 0x287b50) of its actual r node is `false`: thus a plain r node gives `false`.
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node, and for the variable of a directed r node (task B.2).
    #[must_use]
    pub fn distance_variable(&self, v: Id<GNode>) -> bool {
        let node = &self.g_nodes[v];
        let d = match (&node.public_variable, &node.variable) {
            (Some(public), _) => match public.dimension {
                Some(VNode::D(d)) => d,
                Some(VNode::R(r)) => {
                    assert!(
                        self.r_nodes[r].directed.is_none(),
                        "distance_variable (0xb7c3e0) of the variable of a directed r node comes with task B.2"
                    );
                    return false;
                }
                None => return false,
            },
            (None, Some(chain)) => chain.d_node,
            (None, None) => panic!("distance_variable (0xb7c3e0) of a node that is not a variable g node"),
        };
        !self.d_an_angle(d)
            && match u32::try_from(self.d_nodes[d].kind.0) {
                Ok(t) if t <= 46 => (0xFFFF_BFFF_7DFF_FFFF_u64 >> t) & 1 != 0,
                _ => true,
            }
    }

    /// `DCM2_variable::start_sign()` of the variable g node `v`: the start sign (+140 of the `DCM2_variable`). O(1).
    ///
    /// # Panics
    ///
    /// If `v` is not a variable g node.
    #[must_use]
    pub fn variable_start_sign(&self, v: Id<GNode>) -> i32 {
        let node = &self.g_nodes[v];
        match (&node.public_variable, &node.variable) {
            (Some(public), _) => public.start_sign,
            (None, Some(chain)) => chain.start_sign,
            (None, None) => panic!("the start sign of a node that is not a variable g node"),
        }
    }

    /// `DCM2_variable_g_node::box_geometry(box, a2)` (slot 251, 0xb7f380): `DCM2_gm_box` (0x5bf330) of the scalar
    /// freedom, the type 13 (`NUMBER`). With v the value in the present state (`value(1)`), the box gets (v, v), then
    /// (−v, −v). O(1).
    pub(crate) fn box_public_variable(&self, v: Id<GNode>, b: &mut super::prepare::Box2) {
        let value = self.public_variable(v).value_in(self.globals.apply_state);
        let mut point = d3u::geom::Vec2::new(value, value);
        b.add(point);
        point = point * -1.0;
        b.add(point);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 4.0]));
        app.dimensions.insert(3, (DType::Distance, 5.0));
        app.variables.borrow_mut().insert(4, 1.5);
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn a_free_variable_reads_its_start_value_and_is_at_the_head_of_the_unknown_list() {
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(4));
        assert_eq!(s.app.take_log(), vec!["variable_start_value(4) = 1.5".to_owned()]);
        let data = s.public_variable(v);
        assert_eq!((data.kind, data.start, data.dimension), (FREE, 1.5, None));
        assert_eq!(s.g_nodes[v].freedoms, 1);
        // `next_idim_sys` gives a new partition before main.
        let p = s.partition_of(v);
        assert_eq!(s.partition_list, vec![p, s.main]);
        assert_eq!(s.g_lists[s.partitions[p].unknown].head(), Some(v));
        assert!(!s.geometry(v).internal && s.is_public_variable(v));
    }

    #[test]
    fn a_dimension_variable_measures_its_distance_and_a_second_add_gives_the_same_node() {
        let mut s = system();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("point 2");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("distance");
        let _ = s.app.take_log();
        let v = s.add_dimension_variable(AppPtr::from_addr(5), d);
        assert!(s.app.take_log().is_empty(), "add_vd makes no callback");
        let data = s.public_variable(v);
        assert_eq!((data.kind, data.start, data.start_sign), (0, 5.0, 0));
        assert_eq!(data.dimension, Some(VNode::D(d)));
        assert_eq!(s.add_dimension_variable(AppPtr::from_addr(6), d), v);
        assert_eq!(s.d_nodes[d].data.rigidity, 0);
        assert!(s.dimension_has_variable(d));
        // The variable makes the dimension internal, thus `can_be_rigid_dimension` (0x400de0) is false.
        assert_eq!(
            s.d_nodes[d].data.flags & crate::model::dimension::flags::READ_RIGIDITY,
            0
        );
    }

    #[test]
    fn a_dimension_variable_of_a_point_and_a_circle_measures_to_its_help_point() {
        // The DISTANCE 47 of `x2_comsol_params` (step 129): the point 9, the circle 12, and the help point (0, 0) on
        // the circle. Measured with gdb at 0xb7d94d: the flag 1 and m = 0x3ffc95f1171c8358, the far side of the circle.
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.3, 1.1]));
        app.shapes.insert(2, Shape::Circle([0.9, 0.6], 0.3));
        app.dimensions.insert(3, (DType::Distance, 0.0));
        app.dimension_points.borrow_mut().insert((3, 2), [0.0, 0.0]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("circle 2");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("distance");
        assert_eq!(s.d_nodes[d].circle_roots[1], 77);
        let v = s.add_dimension_variable(AppPtr::from_addr(5), d);
        assert_eq!(s.public_variable(v).start.to_bits(), 0x3ffc_95f1_171c_8358);
        assert!(s.d_measured_value(d).0);
        // The variable gets the next creation number after the two geometries.
        assert_eq!(s.geometry(v).creation_number, 3);
        // The bond of the point to the DISTANCE with the variable counts in V of the resolving util.
        assert_eq!(s.resolving_util(g1).v, 1);
    }

    /// The DISTANCE with a variable is a distance variable. The free variable is not, and the variable of the d node
    /// is the v node variable of the d node.
    #[test]
    fn a_distance_variable_and_the_variable_of_a_d_node() {
        let mut s = system();
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("point 2");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("distance");
        assert_eq!(s.v_variable_g(VNode::D(d)), None);
        let v = s.add_dimension_variable(AppPtr::from_addr(5), d);
        let free = s.add_free_variable(AppPtr::from_addr(4));
        assert_eq!(s.v_variable_g(VNode::D(d)), Some(v));
        assert!(s.distance_variable(v));
        assert!(!s.distance_variable(free));
        assert_eq!(s.variable_start_sign(v), 0);
        // The types 25, 31, and 46 are not distance variables, and an angle is not.
        for (kind, expected) in [(25, false), (31, false), (46, false), (47, true), (1, false), (3, true)] {
            s.d_nodes[d].kind = crate::model::kinds::ConstraintKind(kind);
            assert_eq!(s.distance_variable(v), expected, "the type {kind}");
        }
    }

    /// The variable of a RADIUS (`DCM_add_vr`) measures the radius of its circle with no callback, is not a distance
    /// variable, makes the r node scale invariant and not rigid, and a second add gives the same node.
    #[test]
    fn a_radius_variable_measures_its_circle_and_a_second_add_gives_the_same_node() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.5, 0.25], 1.5));
        app.dimensions.insert(2, (DType::Radius, 1.75));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("the circle");
        let r = s.add_r(AppPtr::from_addr(2), c).expect("the radius");
        let _ = s.app.take_log();
        let v = s.add_vr(AppPtr::from_addr(3), r);
        assert!(s.app.take_log().is_empty(), "add_vr makes no callback");
        let data = s.public_variable(v);
        assert_eq!((data.kind, data.start, data.start_sign), (0, 1.5, 0));
        assert_eq!(data.dimension, Some(VNode::R(r)));
        assert_eq!(s.r_nodes[r].data.value(), 1.5);
        assert_eq!(s.r_nodes[r].data.rigidity, 0);
        assert_eq!(
            s.r_nodes[r].data.flags & crate::model::dimension::flags::READ_RIGIDITY,
            0
        );
        assert_eq!(s.v_variable_g(VNode::R(r)), Some(v));
        assert!(!s.distance_variable(v));
        assert!(s.r_scale_invariant(r));
        assert_eq!(s.geometry(v).creation_number, 2);
        assert_eq!(s.add_vr(AppPtr::from_addr(4), r), v);
        // The cf list of the variable holds the cf node of the r node.
        assert_eq!(s.active_cfs(v), vec![crate::system::variable_solve::Cf::Radius(r)]);
    }

    #[test]
    fn the_scalar_freedom_composes_the_transforms_and_resets_them_for_a_compute() {
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(4));
        let data = s.public_variable_mut(v);
        // The write of the state 0 changes nothing, and the state 3 writes slot 1 with no composition.
        data.set_value_in(ApplyState(0), 9.0);
        data.set_value_in(ApplyState(3), 2.0);
        assert_eq!(
            (data.transforms, data.value_in(ApplyState(0))),
            ([0.0, 0.5, 0.0, 0.0, 0.0], 1.5)
        );
        // The state 5 composes slot 2 with slot 1.
        data.set_value_in(ApplyState(5), 4.0);
        assert_eq!((data.transforms[2], data.value_in(ApplyState(5))), (2.0, 4.0));
        assert_eq!(data.transform_in(ApplyState(5)), 2.5);
        // The state 4 with the byte +128 clear: slot 1 becomes −t, and slot 0 keeps t (measured in `e2_comsol`).
        data.transforms = [0.75, 0.0, 0.0, 0.0, 0.0];
        data.undo_for_dynamic = false;
        data.reset_for_compute(ApplyState(4), false);
        assert_eq!(data.transforms, [0.75, -0.75, 0.0, 0.0, 0.0]);
        assert_eq!(data.value_in(ApplyState(4)), 1.5);
        // With the byte +128 set, slot 0 becomes 0. The state 6 keeps the copy of slot 0, the state 1 moves it.
        data.undo_for_dynamic = true;
        data.reset_for_compute(ApplyState(5), false);
        assert_eq!(data.transforms, [0.75, -0.75, 0.0, 0.0, 0.0]);
        data.reset_for_compute(ApplyState(6), false);
        assert_eq!(data.transforms[2], 0.75);
        data.reset_for_compute(ApplyState(1), true);
        assert_eq!((data.transforms[0], data.transforms[1]), (0.0, -0.75));
        data.initialise_transforms();
        assert_eq!(data.transforms, [0.0; 5]);
        // The box of a variable gets (v, v) and (−v, −v).
        let mut b = crate::system::prepare::Box2::UNSET;
        s.box_public_variable(v, &mut b);
        assert!(b.set);
        assert_eq!(b.max_side(), 3.0);
    }

    #[test]
    fn the_value_and_the_status_of_a_variable_before_a_solve() {
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(4));
        assert_eq!(s.variable_value(v), 1.5);
        assert_eq!(s.public_variable_status(v), 0);
        assert_eq!(s.status_v(v), 0);
    }

    #[test]
    fn the_handles_of_an_e_node_and_a_variable_have_their_node_types() {
        use crate::system::delete::{e_handle, v_handle};
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(4));
        assert_eq!(v_handle(v).node_type().0, 4);
        let e = s.e_nodes.next_id();
        assert_eq!(e_handle(e).node_type().0, 3);
    }
}
