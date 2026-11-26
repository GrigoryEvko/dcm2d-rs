//! The resolved set: `DCM2_resolved_set` (0x230 bytes, vtable 0xe0d6a8, constructor 0x912490) and its resolve.
//!
//! # The resolved set
//!
//! A resolved set is a g node of the type 23 (`NOT_GEOMETRY`) with no bond of its own. It holds the supports of a set
//! of geometries that move as one rigid body: the bonds from the members to the nodes outside the set. The node
//! resolve of a member with the code 6 (`DCM2_g_node::resolve_set`, 0x90f160) makes it from the stack of
//! `resolvable`, at the head of the resolved list.
//!
//! The resolve of the set (`DCM2_resolved_set::resolve_set`, 0x912d70) calculates the root from the supports, gives
//! each support d node the status `RESOLVED`, makes the two bonds of each support passive, and gives each member with
//! a support the set as its computing object. The members stay in the unknown list: the supports move the member of
//! each support to the head of U, and the partner of each support goes to U if it is resolvable now. Only the set
//! gets the sequence number of the plan.
//!
//! The set type (+544) selects the compute: 1 and 3 are rigid sets, 2 is a set with a variable circle, and 0 is a
//! set that cannot resolve.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::model::view::ApplyState;
use crate::system::nodes::{Bond, GNode, Geometry};
use crate::system::resolve::RESOLVED;
use crate::system::{Partition, System};

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The data of a `DCM2_resolved_set` (+528 thru +559).
#[derive(Clone, Debug)]
pub struct SetData {
    /// The supports (the array +528 and its count +536): the stack of the constructor from its top
    pub supports: Vec<Id<Bond>>,
    /// The set type (+544): 0 none, 1 and 3 rigid, 2 with a variable circle. `construct_set` writes it.
    pub set_type: i32,
    /// The set bond kind (+548), a `DCM2_resolvable_set_bond_type`
    pub kind: i32,
    /// The variable circle of a set of the type 2 (+552)
    pub variable: Option<Id<GNode>>,
    /// The byte +541: `resolve_set` writes 1 for a set of the kind 3 with the equal distances of one equal size
    /// util. The constructor writes 0 (the word +540).
    pub equal_distances: bool,
    /// The byte +542: the kind is 2
    pub kind_2: bool,
}

impl<F: Application> System<F> {
    /// Return the data of a resolved set.
    ///
    /// # Panics
    ///
    /// If the node is not a resolved set.
    #[must_use]
    pub fn set_data(&self, set: Id<GNode>) -> &SetData {
        self.g_nodes[set].set.as_deref().expect("a resolved set has set data")
    }

    /// `DCM2_g_node::resolve_set(R, U, stack)` (0x90f160): make a resolved set from the stack of `resolvable` for the
    /// node `g` with the code 6, and resolve it. The result is `true` if the set resolves. O(n) in the supports, with a
    /// `resolvable` call for each partner.
    ///
    /// `resolve_coupled_equal_distances` has no equal distance in the port. The set gets the kind of the set bond
    /// type of `g` (+292). If the set resolves, it gets the next sequence number of the plan.
    ///
    /// # Panics
    ///
    /// If the set does not resolve: the erase of the set (slot 21, 0x912d50) is not ported (task B.5, second part).
    pub fn resolve_set(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        stack: &[Id<Bond>],
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let kind = self.g_nodes[g].set_bond_type;
        let set = self.make_resolved_set(p, stack, kind);
        if stack.is_empty() {
            return false;
        }
        if !self.resolved_set_resolve(p, set, unknown) {
            not_in_slice(
                "DCM2_resolved_set::erase of a set that does not resolve",
                0x91_2d50,
                "B.5",
            );
        }
        let partition = &mut self.partitions[p];
        self.g_nodes[set].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        true
    }

    /// The constructor `DCM2_resolved_set(stack, R, kind, globals, MG)` (0x912490): a g node of the type 23 at the
    /// head of the resolved list of `p`, then `construct_set` (0x912160). O(n) in the supports.
    ///
    /// The g node constructor (0x5e4ee0) with no application geometry makes a `DCM2_geometry_base` (0x20 bytes,
    /// 0x5b3850) of the type 23: only the type and the type bit, thus no cache, no frustum, and no creation number. The
    /// port marks it internal, as the geometry of a chain.
    ///
    /// `construct_set` copies the stack from its top into the supports. The set type is 1, unless the stack has more
    /// than two bonds (0). With the kind 2, the byte +542 is set.
    ///
    /// # Panics
    ///
    /// For a member of the kind 0 or 1 that is a variable circle with a support that does not go to its centre
    /// (`variable_radius_set`, task B.5, second part), for the kind 4 (task B.3), and for three supports
    /// (`two_equal_d_plus_one_set_resolvable`, task B.5, second part).
    pub fn make_resolved_set(&mut self, p: Id<Partition>, stack: &[Id<Bond>], kind: i32) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let set = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(resolved), None);
        let supports: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        let mut set_type = 1;
        if kind <= 1 {
            for &h in &supports {
                let member = self.bonds[h].g_node;
                if self.a_variable_circle(member) && !self.to_circle_centre(h) {
                    not_in_slice("variable_radius_set of construct_set", 0x91_2160, "B.5");
                }
            }
        } else if kind == 4 {
            not_in_slice("construct_set of the kind 4", 0x91_2160, "B.3");
        }
        match supports.len() {
            3 => not_in_slice("two_equal_d_plus_one_set_resolvable of construct_set", 0x92_46e0, "B.5"),
            n if n > 2 => set_type = 0,
            _ => {}
        }
        self.g_nodes[set].set = Some(Box::new(SetData {
            supports,
            set_type,
            kind,
            variable: None,
            equal_distances: false,
            kind_2: kind == 2,
        }));
        set
    }

    /// `DCM2_resolved_set::support_h_nodes()` (slot 38, 0x912bf0): the supports in their sequence, without the types
    /// 46 and 71. If two bonds remain, the last bond of the types 46 and 71 comes after them. O(n).
    #[must_use]
    pub fn set_support_h_nodes(&self, set: Id<GNode>) -> Vec<Id<Bond>> {
        let supports = &self.set_data(set).supports;
        let mut out = Vec::with_capacity(supports.len());
        let mut last = None;
        for &h in supports {
            if matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 46 | 71) {
                last = Some(h);
            } else {
                out.push(h);
            }
        }
        if let (Some(h), 2) = (last, out.len()) {
            out.push(h);
        }
        out
    }

    /// `DCM2_resolved_set::find_root_number(supports, ok, mode)` (slot 39, 0x911770): no support gives 1 for the set
    /// type 3, else −1. One support gives `DCM2_set_g_root` (0x9448c0): `DCM2_rigid_set_g_root` (0x944840) for the set
    /// types 1 to 3, else −1. More than three supports give −1.
    ///
    /// # Panics
    ///
    /// For two and three supports (`DCM2_set_g_g_root` 0x947390, `DCM2_set_g_g_g_root` 0x947970, task B.5, second
    /// part).
    pub fn set_find_root_number(&mut self, set: Id<GNode>, supports: &[Id<Bond>]) -> i32 {
        let set_type = self.set_data(set).set_type;
        match *supports {
            [] => 2 * i32::from(set_type == 3) - 1,
            [h] if (1..=3).contains(&set_type) => self.rigid_set_g_root(h),
            [_] => -1,
            [_, _] => not_in_slice("DCM2_set_g_g_root", 0x94_7390, "B.5"),
            [_, _, _] => not_in_slice("DCM2_set_g_g_g_root", 0x94_7970, "B.5"),
            _ => -1,
        }
    }

    /// `DCM2_g_node::calculate_roots(&keep, 0, 0, false)` (0x902f60) of a resolved set: `DCM2_roots::calculate`
    /// (0x948440) with the slots 38 and 39 of the set, in the apply-transforms state 0. A negative root gives `false`,
    /// and the set keeps its root. Else the root goes to the set. `keep` stays `true`. O(n) in the supports.
    pub fn set_calculate_roots(&mut self, set: Id<GNode>) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let supports = self.set_support_h_nodes(set);
        let root = self.set_find_root_number(set, &supports);
        self.globals.apply_state = saved;
        if root < 0 {
            return false;
        }
        self.g_nodes[set].root_number = root;
        true
    }

    /// `DCM2_resolved_set::resolve_set(R, U)` (0x912d70). The result is `true` if the set resolves. O(n) in the
    /// supports, with a `resolvable` call for each partner.
    ///
    /// 1. A set of the type 0 does not resolve. A negative root ([`Self::set_calculate_roots`]) does not resolve.
    /// 2. `resolve_set_internal(keep = true)` ([`Self::resolve_set_internal`]).
    /// 3. For each support: `move_dependent` of the d node does nothing without a variable. The member of the support
    ///    moves to the head of U (slot 202). The partner goes to U if it is resolvable now (slot 177).
    /// 4. The byte +541 gets 0. For the kind 3, it gets 1 only with internal equal distances, which the port does not
    ///    have.
    /// 5. `passify_transient_bonds` (slot 213, 0x911890): each support becomes passive.
    ///    `DCM2_d_node::passify_transient_bonds` (0x400d80) does nothing without an equal size (d +288).
    /// 6. The set gets the status `RESOLVED` (slot 29).
    pub fn resolved_set_resolve(&mut self, p: Id<Partition>, set: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        if self.set_data(set).set_type == 0 || !self.set_calculate_roots(set) {
            return false;
        }
        self.resolve_set_internal(set, true);
        let supports = self.set_data(set).supports.clone();
        for &h in &supports {
            let member = self.bonds[h].g_node;
            self.move_to_unknown_list(p, member, unknown);
            let partner = self.other_node(h);
            self.move_now_resolvable_to_unknown_list(p, partner, unknown);
        }
        if let Some(data) = self.g_nodes[set].set.as_deref_mut() {
            data.equal_distances = false;
        }
        for &h in &supports {
            self.passify_bond(h);
        }
        self.set_node_status(set, RESOLVED);
        true
    }

    /// `DCM2_resolved_set::compute(args)` (slot 185, 0x913370): the compute of a resolved set.
    ///
    /// The record of `o4_concentric_radius` (entries 45 to 50) agrees with this interpretation, which no test measured:
    /// the walk computes the set after its members, and the set moves each member by one rigid transform. The circle 1
    /// moves by (1, 0). The circle 2 moves by (0.7, −0.2): first onto the centre of the circle 1, then by (1, 0).
    ///
    /// The call chain from reading only: `the_internal_compute_method` with slot 40 (`compute_root` 0x912a70,
    /// `do_resolved_set_compute_root` 0x912970, `DCM2_set_g_compute` 0x2facf0), then a `DCM2_resolved_set_data`
    /// (0x26f340) with the transform and `DCM2_g_node_util::all_connected` from the member of the first support, then
    /// slot 186 (`restore_graph`, 0x912040).
    ///
    /// # Panics
    ///
    /// Always: the compute (`do_resolved_set_compute_root` 0x912970, `DCM2_set_g_compute` 0x2facf0) comes with task
    /// B.5, second part.
    pub fn resolved_set_compute(&mut self, set: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        let _ = (set, args);
        not_in_slice("DCM2_resolved_set::compute", 0x91_3370, "B.5")
    }

    /// `DCM2_resolved_set::resolve_set_internal(keep)` (0x912570). O(n) in the supports.
    ///
    /// For each support: the d node gets the status `RESOLVED`, the bond of the partner (h +64) becomes passive,
    /// `free_subgraph` (slot 61) does nothing without a variable, and the member gets the set as its computing object.
    ///
    /// # Panics
    ///
    /// For `keep` false: the reset of the roots and of the equivalent members (`stack_equivalent`, task B.5, second
    /// part). `DCM2_roots::calculate` writes `keep` false only for the combinations of inequalities.
    pub fn resolve_set_internal(&mut self, set: Id<GNode>, keep: bool) {
        if !keep {
            not_in_slice("resolve_set_internal with keep false", 0x91_2570, "B.5");
        }
        let supports = self.set_data(set).supports.clone();
        for h in supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            if let Some(pair) = self.bonds[h].pair {
                self.passify_bond(pair);
            }
            let member = self.bonds[h].g_node;
            self.g_nodes[member].computing_object = Some(set);
        }
    }
}
