//! `add_r` and the radius side of the cache refresh (notes sections 97.5 and 111.11).
//!
//! An r node holds a constraint on one geometry, for example `DCM_RADIUS` on a circle. COMSOL adds each
//! dimension with one geometry with `add_r`. Different from `add_d`, `add_r` has no `e_status` test, no
//! `just_constructed`, and no `activate`.

use dcm_types::AppPtr;

use dcm_frustum::app::Application;

use super::nodes::{GNode, LockData, RNode, RadiusBond, VNode};
use super::{Partition, System};
use crate::measure::allowed::allowed_one;
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, flags};
use crate::model::kinds::ConstraintKind;
use crate::model::list::{Links, NodeList, move_to_list};

/// The types `t` from 32 to 74 for which a radius node cannot be rigid: bit `t − 32` of 0x6000F6A4027
/// (`DCM2_r_node::can_be_rigid_dimension`, 0x93f2c0, and the constructor 0x9401d0).
const NOT_RIGID_TYPES_FROM_32: u64 = 0x0600_0F6A_4027;

/// Return `true` for the types of a lock r node (`DCM2_lock_r_node`): 32 (`DCM_LOCK_WHOLE`), 33
/// (`DCM_LOCK_CENTRE`), and 34 (`DCM_LOCK_DIRECTION`). `add_r` (0x650d00) makes a lock r node for the types 32 thru
/// 34 (`v6 - 32 <= 2`).
#[must_use]
pub const fn is_lock(t: ConstraintKind) -> bool {
    matches!(t.0, 32..=34)
}

/// Return `true` if a radius node of the type `t` can be rigid: `DCM2_r_node::can_be_rigid_dimension` (0x93f2c0)
/// with the v node +128 null and no equal size (slot 77). The compare is unsigned, thus each type less than 32 can
/// be rigid.
fn can_be_rigid(t: ConstraintKind) -> bool {
    let k = t.0.wrapping_sub(32) as u32;
    k > 0x2A || (NOT_RIGID_TYPES_FROM_32 >> k) & 1 == 0
}

impl<F: Application> System<F> {
    /// Add a constraint on one geometry: `DCM2_idim_sys_manager::add_r(ar, g)` (0x68f5c0) and the partition
    /// `add_r` (0x650d00) on the partition of `g`.
    ///
    /// The callbacks: `dimension_type`, then the full refresh of the r node: `dimension_rigid` and
    /// `dimension_value` for a radius (notes 111.12 e). A null `ar` or a geometry that `DCM2_dm_allowed` refuses gives
    /// `None`. The manager deletes the re-evaluate checker after the partition `add_r`, also after a null result.
    ///
    /// # Panics
    ///
    /// For the replace path (the last command 8, task K.4).
    ///
    /// A lock r node (the types 32 to 34) and a conic circular r node (the type 37) get only the callback
    /// `dimension_type` (the lock measured in `x2_comsol_model3`, the conic circular r node in the `feat` session of the
    /// seed 8).
    pub fn add_r(&mut self, ar: AppPtr, g: Id<GNode>) -> Option<Id<RNode>> {
        // Slot 7 (`allowed_to_add_v`) is the base function, and a null g is not possible in the port.
        let p = self.partition_of(g);
        let r = self.add_r_to_partition(p, ar, g);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        // Slot 31 (`new_v_node`) is the base function.
        r
    }

    /// The partition `add_r` (0x650d00): the part of [`Self::add_r`] in the partition `p` of `g`.
    fn add_r_to_partition(&mut self, p: Id<Partition>, ar: AppPtr, g: Id<GNode>) -> Option<Id<RNode>> {
        if ar.is_null() {
            return None;
        }
        let kind = ConstraintKind(self.app.dimension_type(ar) as i32);
        let facts = self.facts(g);
        if !allowed_one(kind, &facts) {
            return None;
        }
        assert!(
            self.partitions[p].last_command != 8,
            "the replace path of add_r comes with task K.4"
        );
        // `reset(true)` (0x640e30): the same reset as in `add_d`, with no test of `e_status`.
        self.reset_partition(p, true);
        let r = self.new_r_node(p, ar, g, kind);
        if kind == ConstraintKind::CONIC_CIRCULAR {
            // The constructor `DCM2_conic_circular_r_node(null, g, radius_list, ar)` (0x9428e0) makes the same
            // dimension data (the type 37, the geometry of a curve with the type bits 0xF047F) and the same radius bond
            // as the r node constructor, then writes null into +256 and +264. `add_r` calls only `make_readout`
            // (0xb853f0, empty), and no slot 50: no callback occurs.
            self.r_nodes[r].conic_circular = Some(super::nodes::ConicCircular::default());
        } else if is_lock(kind) {
            // The lock r node constructor (0x941e70) is the r node constructor with the lock fields 0. Its
            // `set_dimension_properties` (0x93f150) runs with the vtable of the r node, thus the rigidity rule is the
            // same. `add_r` calls only `make_readout` (0xb853f0, empty), and no slot 50: no callback occurs.
            self.r_nodes[r].lock = Some(LockData::default());
        } else {
            // `DCM2_v_node::make_readout` (0xb853f0) is empty. Then slot 50: `update_cache(true)`.
            self.update_r_cache(r, true);
        }
        // The positioner (manager globals +400) is null. `add_application_r_node` (0x5e71c0) pushes a new node.
        self.g_nodes[g].app_r_nodes.push(r);
        Some(r)
    }

    /// The r node constructor `DCM2_r_node(null, g, radius_list, t, ar)` (0x9401d0) with its radius bond
    /// (`DCM2_hr_node`, 0x61e050).
    ///
    /// The `DCM2_node` constructor puts the r node at the head of the radius list of `p`. The bond goes to the head of
    /// the list at g node +176, which `verify_hr_list` (0x5e4450) makes on the first use. The dimension data has one
    /// end, thus no `CURVE_DISTANCE` bit. It gets `READ_RIGIDITY` unless the type cannot be rigid.
    fn new_r_node(&mut self, p: Id<Partition>, ar: AppPtr, g: Id<GNode>, kind: ConstraintKind) -> Id<RNode> {
        let list = self.radius_list(p);
        self.insert_r_node(list, ar, g, kind, None)
    }

    /// The r node constructor `DCM2_r_node(dimension, g, list, t, ar)` (0x9401d0) with its radius bond: the body of
    /// [`Self::new_r_node`] for a list. `internal_source` is the value of the `DCM2_dimension` argument (`None` for a
    /// null argument). The application pointer `ar` is null for an internal r node. O(1).
    pub(crate) fn insert_r_node(
        &mut self,
        list: Id<NodeList<RNode>>,
        ar: AppPtr,
        g: Id<GNode>,
        kind: ConstraintKind,
        internal_source: Option<f64>,
    ) -> Id<RNode> {
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        let value = internal_source.unwrap_or(0.0);
        let mut data = DimensionData::new(kind, !ar.is_null(), value, 0, internal_source, None);
        // `initialise(true, g2 globals byte +138)` (0x384ae0): no root lock, no help point, and no change of the
        // value bits.
        data.initialise_roots(true);
        if can_be_rigid(kind) {
            data.flags |= flags::READ_RIGIDITY;
        } else {
            data.flags &= !flags::READ_RIGIDITY;
        }
        // The r node needs its bond id, and the bond needs the r node id: the arena gives the next id in order.
        let r = self.r_nodes.next_id();
        let bond = self.new_radius_bond(r, g);
        let inserted = self.r_nodes.insert(RNode {
            links: Links::default(),
            app: ar,
            data,
            bond,
            kind,
            g_node: g,
            creation_number,
            s_status: [16; 3],
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            changed: super::changes::NO_CHANGE,
            number: 0,
            walk: false,
            stored_status: [16; 2],
            drag_construction: false,
            fully_incremental: false,
            lock: None,
            directed: None,
            renormalise: None,
            variable: None,
            depends_on_inequality: false,
            int_patt_val: None,
            conic_circular: None,
        });
        debug_assert_eq!(inserted, r, "the arena gave the announced id");
        self.take_handle(super::delete::r_handle(r));
        move_to_list(&mut self.r_nodes, &mut self.r_lists, r, Some(list), None);
        r
    }

    /// `verify_hr_list` (0x5e4450) and `DCM2_hr_node::DCM2_hr_node(r, g)` (0x61e050): a radius bond at the head of
    /// the list at g node +176. Each of the two counters of the list increases by 1 (the qword at 0xb90200).
    fn new_radius_bond(&mut self, r: Id<RNode>, g: Id<GNode>) -> Id<RadiusBond> {
        self.assert_not_dormant(g, "DCM2_hr_node::DCM2_hr_node (0x61e050)");
        let list = match self.g_nodes[g].radius_bonds {
            Some(list) => list,
            None => {
                let list = self.radius_bond_lists.insert(NodeList::new());
                self.g_nodes[g].radius_bonds = Some(list);
                list
            }
        };
        let bond = self.radius_bonds.insert(RadiusBond {
            links: Links::default(),
            g_node: g,
            r_node: r,
            passive: false,
            number: 0,
        });
        move_to_list(
            &mut self.radius_bonds,
            &mut self.radius_bond_lists,
            bond,
            Some(list),
            None,
        );
        let counts = &mut self.g_nodes[g].radius_bond_counts.0;
        counts[0] += 1;
        counts[1] += 1;
        bond
    }

    /// `DCM2_r_node::set_dimension_properties()` (slot 41, 0x93f150). O(1).
    ///
    /// Slot 123 is `DCM2_r_node::can_be_rigid_dimension` (0x93f2c0) for each r node class of the port. An r node with
    /// no variable (+128) and no equal size (slot 77, the base function) whose type can be rigid ([`can_be_rigid`])
    /// gets the bit [`flags::READ_RIGIDITY`] of its dimension data. Each other r node loses the bit.
    pub(crate) fn set_r_dimension_properties(&mut self, r: Id<RNode>) {
        let node = &mut self.r_nodes[r];
        if node.variable.is_none() && can_be_rigid(node.kind) {
            node.data.flags |= flags::READ_RIGIDITY;
        } else {
            node.data.flags &= !flags::READ_RIGIDITY;
        }
    }

    /// `DCM2_r_node::update_cache(full)` (slot 50, 0x93f490): the cache status 2, the refresh of the dimension data
    /// (`DCM2_dimension_data::update_cache`, 0x385740), then `set_rigidity` if `full`.
    ///
    /// Different from the d node, it calls no `set_dimension_properties`, no `set_alignment`, and no root update.
    pub(crate) fn update_r_cache(&mut self, r: Id<RNode>, full: bool) {
        self.update_cache_status(2);
        self.update_data_cache(VNode::R(r), full);
        if full {
            self.set_rigidity(VNode::R(r));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Circle([3.0, 0.0], 1.0));
        app.dimensions.insert(10, (DType::Radius, 2.0));
        app.dimensions.insert(11, (DType::Radius, 3.0));
        app.dimensions.insert(12, (DType::Distance, 3.0));
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn add_r_asks_the_measured_callbacks_and_makes_the_radius_bond() {
        let mut s = system();
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.fix(p);
        s.app.take_log();
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        // Measured (notes 111.12 e): the type, the rigidity, and the value.
        assert_eq!(
            s.app.take_log(),
            ["dimension_type(10)", "dimension_rigid(10)", "dimension_value(10)"]
        );
        let node = &s.r_nodes[r];
        assert_eq!((node.creation_number, node.data.value, node.g_node), (1, 2.0, c));
        assert_eq!(node.data.flags & flags::READ_RIGIDITY, flags::READ_RIGIDITY);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[c].app_r_nodes, [r]);
        assert_eq!(s.globals.cache_status, 2);
        assert_eq!(s.partitions[s.main].changed_status, 4);
        // The d nodes and the r nodes share the counter of the creation numbers.
        let d = s.add_d(AppPtr::from_addr(12), p, c).expect("a distance");
        assert_eq!(s.d_nodes[d].creation_number, 2);
        let r2 = s.add_r(AppPtr::from_addr(11), c).expect("a second radius");
        assert_eq!(s.r_nodes[r2].creation_number, 3);
        // The new r node and the new bond are at the heads of their lists.
        let radii = s.partitions[s.main].radii.expect("a radius list");
        assert_eq!(nodes_of(&s.r_nodes, &s.r_lists, radii), [r2, r]);
        let bonds = s.g_nodes[c].radius_bonds.expect("a list of radius bonds");
        let order: Vec<_> = nodes_of(&s.radius_bonds, &s.radius_bond_lists, bonds)
            .into_iter()
            .map(|h| s.radius_bonds[h].r_node)
            .collect();
        assert_eq!(order, [r2, r]);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0, [2, 2]);
    }

    #[test]
    fn a_radius_on_a_point_and_a_null_pointer_give_no_node() {
        let mut s = system();
        let p = s.add_g(AppPtr::from_addr(1)).expect("a point");
        s.app.take_log();
        s.re_evaluate_checker = Some(super::super::manager::ReEvaluateChecker::new(
            &[],
            true,
            dcm_types::enums::SolvingMode::StandardSolve,
        ));
        assert_eq!(s.add_r(AppPtr::from_addr(10), p), None);
        assert_eq!(s.app.take_log(), ["dimension_type(10)"]);
        assert_eq!(s.re_evaluate_checker, None);
        assert_eq!(s.add_r(AppPtr::NULL, p), None);
        assert!(s.app.take_log().is_empty());
        // A refused add makes no node, and does not reset the partition.
        assert_eq!(s.partitions[s.main].changed_status, 0);
        assert_eq!(s.globals.node_counter, 0);
        assert!(s.g_nodes[p].radius_bonds.is_none());
    }

    #[test]
    fn the_rigidity_rule_of_the_r_node() {
        assert!(can_be_rigid(ConstraintKind::RADIUS));
        assert!(can_be_rigid(ConstraintKind(-1)));
        for t in [32, 33, 34, 37, 46, 49, 51, 53, 54, 56, 57, 58, 59, 73, 74] {
            assert!(!can_be_rigid(ConstraintKind(t)), "type {t}");
        }
        for t in [35, 36, 38, 47, 48, 50, 52, 55, 60, 72, 75] {
            assert!(can_be_rigid(ConstraintKind(t)), "type {t}");
        }
    }

    #[test]
    fn a_rigid_answer_sets_the_rigidity_bit() {
        let mut s = system();
        let c = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        assert!(!s.r_nodes[r].rigid);
        s.r_nodes[r].data.rigidity = 1;
        s.set_rigidity(VNode::R(r));
        assert!(s.r_nodes[r].rigid);
    }
}
