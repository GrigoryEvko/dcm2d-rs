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
use super::e_node::ENode;
use super::nodes::{DNode, GNode, Geometry, VNode};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};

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
    /// The value of the `DCM2_variable` (+56): `set_start_value` and `set_value` write it
    pub value: f64,
    /// The start sign of the `DCM2_variable` (+140): 1 negates the value of the d node
    pub start_sign: i32,
    /// The e nodes of the cf nodes in the cf list (+344), the newest first. The cf node of a dimension variable (the
    /// constructor makes it first) is after them.
    pub equations: Vec<Id<ENode>>,
    /// The passive dword (+52) of the cf node of a dimension variable (+528): `DCM2_d_node::free_subgraph` (0x400cc0)
    /// sets it, and `DCM2_d_node::activate` clears it
    pub dimension_passive: bool,
    /// The start value of the `DCM2_scalar_freedom`: `set_start_value` writes it in `initialise_value` (0xb7d8d0). The
    /// transform of the variable (`DCM2_scalar_freedom::transform`) is the value minus the start value.
    pub start: f64,
    /// The value of the scalar freedom in each slot of the apply-transforms state (`DCM2_scalar_freedom::set_value`,
    /// 0x59a410). [`Self::value`] is the value of the last write.
    pub state_values: [f64; 5],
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
    /// 4. `set_creation_number`: the type 13 is not a geometry, thus no number.
    /// 5. The manager deletes the two checkers.
    pub fn add_free_variable(&mut self, av: AppPtr) -> Id<GNode> {
        let p = self.next_idim_sys();
        self.reset(p, true);
        let unknown = self.partitions[p].unknown;
        let v = self.new_public_variable(av, unknown, None);
        let start = self.app.variable_start_value(av);
        self.set_start_value(v, start);
        self.set_creation_number(v);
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
    /// 5. `set_creation_number` (no number) and slot 41 of `d` (`set_dimension_properties`).
    /// 6. `reset_cached_rigidity` of the dimension data: the rigidity (+88) becomes 0.
    /// 7. The manager deletes the two checkers.
    ///
    /// # Panics
    ///
    /// If an end of `d` is not a point: the other measures come with task K.6c.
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
        self.set_creation_number(v);
        self.set_dimension_properties(d);
        self.d_nodes[d].data.rigidity = 0;
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        v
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
            value: 0.0,
            start_sign: 0,
            equations: Vec::new(),
            dimension_passive: false,
            start: 0.0,
            state_values: [0.0; 5],
        }));
        v
    }

    /// `DCM2_variable_g_node::initialise_value()` (0xb7d8d0) for a public variable of the d node `d`. O(1).
    ///
    /// 1. Slot 60 of `d` (`set_root_number(0)`).
    /// 2. The measured value m of `d` in the view model mode 0 (slot 92).
    /// 3. A distance (`distance_variable`) with no half space and no dd alignment calls `initialise_start_sign`
    ///    (0xb7b960): the answer of `variable_dist_start_sign`, or for 2 (`KEEP`), 1 if the value (+56) is less than
    ///    0.0. With the start sign 1, the start value is −m.
    /// 4. `DCM2_variable::initialise_value` (0xb7b850): the byte +132 is 0, thus `set_start_value` writes the start
    ///    value.
    /// 5. The dimension data gets m (`set_value`).
    pub(crate) fn public_variable_initialise_value(&mut self, v: Id<GNode>, d: Id<DNode>) {
        self.set_root_number(d);
        let measured = self.variable_measured_value(d);
        let mut start = measured;
        if self.d_nodes[d].kind.0 == 0 && !self.d_nodes[d].data.allowed_to_be_negative() {
            let answer = self.app.variable_dist_start_sign(self.geometry(v).app).0;
            let variable = self.public_variable_mut(v);
            variable.start_sign = if answer == 2 {
                i32::from(crate::branch::jb(variable.value, 0.0))
            } else {
                answer
            };
            if variable.start_sign == 1 {
                start = -start;
            }
        }
        self.set_start_value(v, start);
        self.d_nodes[d].data.set_value(measured);
    }

    /// `DCM2_scalar_freedom::set_start_value(value)`: the value and the start value of the variable. O(1).
    pub(crate) fn set_start_value(&mut self, v: Id<GNode>, start: f64) {
        let data = self.public_variable_mut(v);
        (data.value, data.start, data.state_values) = (start, start, [start; 5]);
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
        assert_eq!((data.kind, data.value, data.dimension), (FREE, 1.5, None));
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
        assert_eq!((data.kind, data.value, data.start_sign), (0, 5.0, 0));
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
    fn the_value_and_the_status_of_a_variable_before_a_solve() {
        let mut s = system();
        let v = s.add_free_variable(AppPtr::from_addr(4));
        assert_eq!(s.variable_value(v), 1.5);
        assert_eq!(s.public_variable_status(v), 0);
        assert_eq!(s.status_v(v), 0);
    }

    #[test]
    #[should_panic(expected = "DCM_re_evaluate (0x39ac10) of the equations and variables comes with task B.2")]
    fn a_system_with_a_variable_stops_at_a_named_entry() {
        let mut s = system();
        s.stop_at_equations("DCM_re_evaluate", 0x39_ac10);
        let _ = s.add_free_variable(AppPtr::from_addr(4));
        s.stop_at_equations("DCM_re_evaluate", 0x39_ac10);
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
