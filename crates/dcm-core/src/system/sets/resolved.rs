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

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::ApplyState;
use crate::system::midpoint::PathWalk;
use crate::system::nodes::{Bond, GNode, Geometry};
use crate::system::resolve::{RESOLVED, ResolvingUtil};
use crate::system::{Partition, System};

/// The internal status 13 (`UNDER_DEF`) that a set gets after its compute.
const UNDER_DEF: i32 = 13;

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The data of a walk of the set compute: `DCM2_resolved_set_data` (0x40 bytes, constructor 0x26f340, vtable
/// 0xd8be70).
#[derive(Debug)]
pub(super) struct SetDataWalk {
    /// The transform T of the compute (+32)
    full: Transform2d,
    /// A copy of T with the two offsets 0 (+40)
    rigid: Transform2d,
    /// The variable circle of the set (+48)
    variable: Option<Id<GNode>>,
    /// The set bond kind (+56)
    kind: i32,
    /// The t status of the compute (+60)
    status: TStatus,
    /// The g nodes with the flag of the data (+8)
    flagged: HashSet<Id<GNode>>,
}

impl SetDataWalk {
    /// The constructor (0x26f340): the copy +40 starts as the identity, takes T (`operator=`), and gets 0 in its first
    /// 16 bytes, which are the two offsets.
    pub(super) fn new(t: &Transform2d, variable: Option<Id<GNode>>, kind: i32, status: TStatus) -> Self {
        let mut rigid = Transform2d::IDENTITY;
        rigid.copy_from(t);
        rigid.offset_1 = 0.0;
        rigid.offset_2 = 0.0;
        Self {
            full: *t,
            rigid,
            variable,
            kind,
            status,
            flagged: HashSet::new(),
        }
    }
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
    /// `resolve_coupled_equal_distances(stack, R, U)` (0x902fd0) runs first ([`Self::resolve_coupled_equal_distances_in`]).
    /// The set gets the kind of the set bond type of `g` (+292). If the set resolves, it gets the next sequence number of the plan. Else slot 21 erases the
    /// set ([`Self::erase_resolved_set`]). With an empty stack, the original does not resolve the set and does not
    /// erase it: the set stays at the head of the resolved list.
    pub fn resolve_set(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        stack: &[Id<Bond>],
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        self.resolve_coupled_equal_distances_in(p, stack, unknown);
        let kind = self.g_nodes[g].set_bond_type;
        let set = self.make_resolved_set(p, stack, kind);
        if stack.is_empty() {
            return false;
        }
        if !self.resolved_set_resolve(p, set, unknown) {
            self.erase_resolved_set(set);
            return false;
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
    /// `construct_set` copies the stack from its top into the supports. The set type and the variable circle come from
    /// `construct_set_type`. With the kind 2, the byte +542 is set.
    ///
    /// # Panics
    ///
    /// As `construct_set_type`.
    pub fn make_resolved_set(&mut self, p: Id<Partition>, stack: &[Id<Bond>], kind: i32) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let set = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(resolved), None);
        let supports: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        let (set_type, variable) = self.construct_set_type(&supports, kind);
        self.g_nodes[set].set = Some(Box::new(SetData {
            supports,
            set_type,
            kind,
            variable,
            equal_distances: false,
            kind_2: kind == 2,
        }));
        set
    }

    /// The set type (+544) and the variable circle (+552) of `construct_set` (0x912160) for the supports in their
    /// sequence and the set bond kind. O(s·b) in the supports and the bonds of their variable circles.
    ///
    /// The type starts at 1. For the kinds 0 and 1, each support h whose g node M is a variable circle
    /// (`a_variable_circle`) and that does not go to the centre (`to_circle_centre`):
    ///
    /// 1. If a variable circle was found before, an identity class (+144) of M that is not the class c of that
    ///    circle gives the type 0 and the end.
    /// 2. Else `variable_radius_set(kind)` of M ([`Self::variable_radius_set`]) gives the type 2, M at +552, and c
    ///    the class of M.
    /// 3. An active bond of M that is not h, does not go to the centre, has no identity bit (bit 0 of d +296), and
    ///    whose partner is `concentric` with M, gives the type 1 again.
    ///
    /// The type 2 ends the function. For the type 1, a util of three bonds goes to
    /// `two_equal_d_plus_one_set_resolvable` (0x9246e0). If it gives `true`, the type 1 and +552 stay. Else more than
    /// two supports give the type 0, and two supports or less clear +552.
    ///
    /// # Panics
    ///
    /// For the kind 4 (task B.3), and for the panics of `two_equal_d_plus_one_set_resolvable`.
    fn construct_set_type(&self, supports: &[Id<Bond>], kind: i32) -> (i32, Option<Id<GNode>>) {
        let mut set_type = 1;
        let mut variable = None;
        if kind <= 1 {
            let mut class = 0;
            for &h in supports {
                let m = self.bonds[h].g_node;
                if !self.a_variable_circle(m) || self.to_circle_centre(h) {
                    continue;
                }
                if class != 0 {
                    if class != self.g_nodes[m].identity_class {
                        return (0, variable);
                    }
                } else if self.variable_radius_set(m, kind) {
                    class = self.g_nodes[m].identity_class;
                    variable = Some(m);
                    set_type = 2;
                }
                let concentric = self.active_bonds(m).into_iter().any(|b| {
                    b != h
                        && !self.to_circle_centre(b)
                        && self.d_nodes[self.bonds[b].d_node].flags & 1 == 0
                        && self.concentric(self.other_node(b), m)
                });
                if concentric {
                    set_type = 1;
                }
            }
        } else if kind == 4 {
            not_in_slice("construct_set of the kind 4", 0x91_2160, "B.3");
        }
        if set_type != 1 {
            return (set_type, variable);
        }
        // The util of `construct_set` copies the stack from its top (constructor 0x9227f0), thus its top is the last
        // support.
        if supports.len() == 3 {
            let stacked = ResolvingUtil {
                bonds: supports.to_vec(),
                ..ResolvingUtil::default()
            };
            if self.two_equal_d_plus_one_set_resolvable(&stacked) {
                return (1, variable);
            }
        }
        if supports.len() > 2 { (0, variable) } else { (1, None) }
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
    /// types 1 to 3, else −1. Two supports give [`Self::set_g_g_root`], and three supports
    /// [`Self::set_g_g_g_root_keep`]. More than three supports give −1.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_g_g_root`] and [`Self::set_g_g_g_root_keep`].
    pub fn set_find_root_number(&mut self, set: Id<GNode>, supports: &[Id<Bond>]) -> i32 {
        self.set_find_root_number_keep(set, supports, None)
    }

    /// `DCM2_set_g_g_g_root(type, h1, h2, h3, V, ok)` (0x947970) of the three supports `h` of the resolved set `set`.
    /// O(1) plus the root function.
    ///
    /// - The set type 2: `DCM2_variable_circle_set_g_g_g_root(V, h1, h2, h3, null, true, ok)`
    ///   (`variable_circle_set_g_g_g_root_keep` of `resolve/unresolvable_circle.rs`) with the variable circle V of
    ///   the set (+552).
    /// - Else −1 unless the node of h1 is a point. A point gives `DCM2_2_equal_d_plus_1_root`
    ///   ([`Self::two_equal_d_plus_one_root`]).
    ///
    /// # Panics
    ///
    /// For a set of the type 2 with no variable circle, and as the root functions.
    pub fn set_g_g_g_root_keep(&mut self, set: Id<GNode>, h: [Id<Bond>; 3], ok: Option<&mut bool>) -> i32 {
        let data = self.set_data(set);
        if data.set_type == 2 {
            let v = data
                .variable
                .expect("a resolved set of the type 2 has its variable circle (+552)");
            return self.variable_circle_set_g_g_g_root_keep(v, h, true, ok);
        }
        if self.geometry(self.bonds[h[0]].g_node).kind != GeometryKind::POINT {
            return -1;
        }
        self.two_equal_d_plus_one_root(h, ok)
    }

    /// [`Self::set_find_root_number`] with the flag `ok` of the caller: the original gives it to `DCM2_set_g_root`,
    /// `DCM2_set_g_g_root`, and `DCM2_set_g_g_g_root`, and a root construction can write `false` into it.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_find_root_number`].
    pub fn set_find_root_number_keep(&mut self, set: Id<GNode>, supports: &[Id<Bond>], ok: Option<&mut bool>) -> i32 {
        // `DCM2_temp_view_model_mode(g2, mg, mode, true)` with the mode 0 of each caller of the slot: the root
        // functions read the geometries in the state of that mode, and the destructor puts the old state back.
        // Measured with `gdb` in the ineq session 2075 (the `DCM_dynamic_evaluateg` of the step 663): in the
        // apply-transforms state 2 of the drag, `update_ambiguous_roots` gives the roots 0 and 4 to the two
        // combinations of the set, the roots of its resolve.
        let saved = self.globals.apply_state;
        self.globals.apply_state =
            crate::model::view::view_state(crate::model::view::ViewModelMode(0), saved, false, 0);
        let root = self.set_find_root_number_in_view(set, supports, ok);
        self.globals.apply_state = saved;
        root
    }

    /// The body of [`Self::set_find_root_number_keep`] in the state of the view model mode. O(1) plus the root
    /// function.
    fn set_find_root_number_in_view(&mut self, set: Id<GNode>, supports: &[Id<Bond>], ok: Option<&mut bool>) -> i32 {
        let set_type = self.set_data(set).set_type;
        match *supports {
            [] => 2 * i32::from(set_type == 3) - 1,
            [h] if (1..=3).contains(&set_type) => self.rigid_set_g_root_keep(h, ok),
            [_] => -1,
            [h1, h2] => self.set_g_g_root_keep(set, h1, h2, ok),
            [h1, h2, h3] => self.set_g_g_g_root_keep(set, [h1, h2, h3], ok),
            _ => -1,
        }
    }

    /// `DCM2_g_node::calculate_roots(&keep, 0, 0, false)` (0x902f60) of a resolved set: `DCM2_roots::calculate`
    /// (0x948440) with the slots 38 and 39 of the set, in the apply-transforms state 0. A negative root gives `false`,
    /// and the set keeps its root. Else the root goes to the set. O(n) in the supports.
    ///
    /// Slot 39 ([`Self::set_find_root_number_keep`]) gives `keep` to the root functions, and a root construction can
    /// write `false` into it.
    pub fn set_calculate_roots(&mut self, set: Id<GNode>, keep: &mut bool) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let ok = self.set_calculate_roots_in_state(set, Some(keep));
        self.globals.apply_state = saved;
        ok
    }

    /// `DCM2_roots::calculate(keep, 0, 0)` (0x948440) with the slots 38 and 39 of the resolved set `set`, in the
    /// present apply-transforms state, with the allowed roots 0. A negative root gives `false`, and the set keeps
    /// its root. O(2^k · s) for k inequality supports.
    ///
    /// `DCM2_g_node::update_ambiguous_roots` (0x5f62b0) calls `calculate_roots(null, 0, 0, false)`
    /// (0x902f60): the flag `false` of `DCM2_apply_transforms` keeps the state. Measured with `gdb` in the ineq
    /// session 2075 (the `DCM_dynamic_evaluateg` of the step 663): `update_ambiguous_roots` of the drag calls
    /// `calculate_for_all_combinations` (0x948290) of the set, whose computer loop activated an inequality support.
    pub fn set_calculate_roots_in_state(&mut self, set: Id<GNode>, keep: Option<&mut bool>) -> bool {
        let supports = self.set_support_h_nodes(set);
        if supports.iter().any(|&h| self.bond_has_associated_inequality(h)) {
            // The path of the combinations of `DCM2_roots::calculate` (0x948440) with the slot 39 of the set: measured
            // with `gdb` in the ineq session 4879, the set of a point with the only support a distance of an inequality
            // variable gets the root −1 for the combination with no support, and the set does not resolve.
            return self.calculate_roots_for_all_combinations_with(set, &supports, 0, keep, |s, g, c, k| {
                s.set_find_root_number_keep(g, c, k)
            });
        }
        self.g_nodes[set].root_combinations = None;
        let root = self.set_find_root_number_keep(set, &supports, keep);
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
    /// 2. `resolve_set_internal(keep)` ([`Self::resolve_set_internal`]), with the flag `keep` of step 1.
    /// 3. For each support (the loop 0x912e10 thru 0x912e66): slot 63 of the d node (`move_dependent`, the call at
    ///    0x912e29, [`Self::d_move_dependent`]). The member of the support moves to the head of U (slot 202). The
    ///    graph node of the partner (the set of a set member) goes to U if it is resolvable now (slot 177).
    /// 4. The byte +541 gets 0. For the kind 3, it gets 1 only with internal equal distances, which the port does not
    ///    have.
    /// 5. `passify_transient_bonds` (slot 213, 0x911890): each support becomes passive.
    ///    `DCM2_d_node::passify_transient_bonds` (0x400d80) does nothing without an equal size (d +288).
    /// 6. The set gets the status `RESOLVED` (slot 29).
    ///
    /// Measured with `gdb` in `gen_7876_30` (the abort count 7403 of the step 1423): the set of the split child of the
    /// point 43 has one support with a renormalised d node. Its slot 63 (`DCM2_renormalise_d_node::move_dependent`,
    /// 0x3fe920) moves the split children of the line 31 and of the point 43 into U. Then slot 177 moves the line 31.
    pub fn resolved_set_resolve(&mut self, p: Id<Partition>, set: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let mut keep = true;
        if self.set_data(set).set_type == 0 || !self.set_calculate_roots(set, &mut keep) {
            return false;
        }
        self.resolve_set_internal(set, keep);
        let supports = self.set_data(set).supports.clone();
        for &h in &supports {
            self.d_move_dependent(p, self.bonds[h].d_node, unknown);
            let member = self.bonds[h].g_node;
            self.move_to_unknown_list(p, member, unknown);
            // `DCM2_h_node::graph_node` (0x61db60) of the other bond: the set of a set member.
            let partner = self.other_node(h);
            let partner = self.my_set(partner).unwrap_or(partner);
            self.move_now_resolvable_to_unknown_list(p, partner, unknown);
        }
        if let Some(data) = self.g_nodes[set].set.as_deref_mut() {
            data.equal_distances = false;
        }
        self.set_passify_transient_bonds(set);
        self.set_node_status(set, RESOLVED);
        true
    }

    /// `DCM2_resolved_set::compute(args)` (slot 185, 0x913370): the compute of a resolved set. The result is `true`
    /// for a success. O(n + b) in the members and their bonds, with the construction of the supports.
    ///
    /// 1. A set that does not have the status `RESOLVED` gets slot 186 ([`Self::set_restore_graph`]), and the result
    ///    is `true`.
    /// 2. T starts as the identity. `the_internal_compute_method(prop, T)` (0x8fdcb0): with no support of an
    ///    associated inequality, the `DCM2_computer` loop calls slot 40 ([`Self::set_compute_root`]) one time with the
    ///    supports of slot 38. Else the loop starts with the supports that have no associated inequality
    ///    ([`Self::computer_loop_with`]), also for a set with no root combinations. The construction writes T.
    ///    Measured with `gdb` in the ineq session 759: a set of two DISTANCE supports, one of them with an associated
    ///    inequality, calls `do_resolved_set_compute_root` (0x912970) with one support.
    /// 3. A success: slot 29 writes the status 13 (`UNDER_DEF`). A `DCM2_resolved_set_data` (0x26f340) with T, the
    ///    variable circle (+552), the kind (+548), and the status walks from the member of the first support of the
    ///    array +528 (`set_data_next`). With the incremental argument, a T that is not the identity with offsets (E
    ///    and the g2 globals +96) marks the set and its members (`set_mark_internal_incremental`). Last, slot 186.
    /// 4. A failure: slot 183 (`get_scaling_bonds`, 0x911a40) asks slot 109 of the d node of each support. That slot
    ///    of a `DCM2_d_node` is `DCM2_v_node::a_scaling_bond` (0x287500), which gives `false`. Thus slot 186 runs,
    ///    and the result is `false`. Slot 184 (`retry_without_scaling_bonds`, 0x911340) does not run.
    ///
    /// The record of `o4_concentric_radius` agrees with this sequence: the walk computes the members before the set,
    /// and the set moves each member by one rigid transform. The circle 1 moves by (1, 0). The circle 2 moves by
    /// (0.7, −0.2): first onto the centre of the circle 1, then by (1, 0).
    pub fn resolved_set_compute(&mut self, set: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        if self.s_status(set) != RESOLVED {
            self.set_restore_graph(set);
            return true;
        }
        let mut t = Transform2d::IDENTITY;
        let supports = self.set_support_h_nodes(set);
        let status = if supports.iter().any(|&h| self.bond_has_associated_inequality(h)) {
            self.computer_loop_with(set, &supports, args.transform_propagation, Some(&mut t))
        } else {
            self.roots_set_current(set, &supports);
            self.set_compute_root(set, &supports, args.transform_propagation, &mut t)
        };
        if status == TStatus::Failed {
            self.set_restore_graph(set);
            return false;
        }
        self.set_node_status(set, UNDER_DEF);
        let data = self.set_data(set);
        let (first, variable, kind) = (data.supports.first().copied(), data.variable, data.kind);
        if let Some(h) = first {
            let mut walk = SetDataWalk::new(&t, variable, kind, status);
            let member = self.bonds[h].g_node;
            self.set_data_next(&mut walk, member, None);
        }
        if args.incremental {
            let (epsilon, accuracy) = (self.globals.resolutions.relative, self.globals.incremental_accuracy);
            if !t.am_i_offset_identity(epsilon, accuracy) {
                self.mark_incremental(set);
                self.set_mark_internal_incremental(set);
            }
        }
        self.set_restore_graph(set);
        true
    }

    /// `DCM2_resolved_set::compute_root(supports, prop, T)` (slot 40, 0x912a70). O(n) in the supports, with the
    /// construction.
    ///
    /// The status of the supports starts at 2 (`Exact`) and gets the worse t status of the partner of each support
    /// (h +64, +8, +24), with no test of the d node. The byte +540 removes the last support with a scaling bond (d node
    /// slot 109). Only `retry_without_scaling_bonds` (0x911340) writes 1 into that byte, and the port does not run
    /// it (refer to [`Self::resolved_set_compute`]). Thus all the supports go to `do_resolved_set_compute_root`. The
    /// result is the worse of its result and the status of the supports.
    pub fn set_compute_root(
        &mut self,
        set: Id<GNode>,
        supports: &[Id<Bond>],
        prop: bool,
        t: &mut Transform2d,
    ) -> TStatus {
        let mut partners = TStatus::Exact;
        for &h in supports {
            partners = partners.worse(self.t_status(self.other_node(h)));
        }
        self.do_resolved_set_compute_root(set, prop, t, supports)
            .worse(partners)
    }

    /// `DCM2_resolved_set::do_resolved_set_compute_root(prop, T, n, supports)` (0x912970): the dispatch on the count
    /// of the supports, with the root of the set, the set type (+544), the byte +542, and the variable circle (+552).
    /// O(1), with the construction.
    ///
    /// No support gives 2 (`Exact`). One support gives `DCM2_set_g_compute` (0x2facf0): for the set types 1 and 2
    /// (`sub edi, 1` and `cmp edi, 1` with `ja` at 0x2fad00), `DCM2_rigid_set_g_compute(h, root, prop, +542, T, null)`
    /// ([`Self::rigid_set_g_compute`]). The other set types give 0. Two supports give [`Self::set_g_g_compute`].
    /// Three supports give `DCM2_set_g_g_g_compute(type, h1, h2, h3, root, prop, V, T)` (0x2fc6e0): for the set
    /// type 2 `DCM2_variable_circle_set_g_g_g_compute`, else 0 unless the node of h1 is a point, and a point
    /// `DCM2_2_equal_d_plus_1_compute` ([`Self::two_equal_d_plus_one_compute`]). More than three supports give 0.
    ///
    /// # Panics
    ///
    /// For three supports of the set type 2 (`DCM2_variable_circle_set_g_g_g_compute`, 0x2fbad0, task G.7), and the
    /// panics of [`Self::set_g_g_compute`] and of the compute functions.
    pub fn do_resolved_set_compute_root(
        &mut self,
        set: Id<GNode>,
        prop: bool,
        t: &mut Transform2d,
        supports: &[Id<Bond>],
    ) -> TStatus {
        let root = self.g_nodes[set].root_number;
        let data = self.set_data(set);
        let (set_type, kind_2, variable) = (data.set_type, data.kind_2, data.variable);
        match *supports {
            [] => TStatus::Exact,
            [h] if (1..=2).contains(&set_type) => self.rigid_set_g_compute(h, root, prop, kind_2, t),
            [_] => TStatus::Failed,
            [h1, h2] => self.set_g_g_compute(set_type, h1, h2, root, prop, kind_2, variable, t),
            [h1, h2, h3] => {
                if set_type == 2 {
                    let g = variable.expect("a set of the type 2 has a variable circle (+552)");
                    return self.variable_circle_set_g_g_g_compute(g, [h1, h2, h3], root, prop, t);
                }
                if self.geometry(self.bonds[h1].g_node).kind != GeometryKind::POINT {
                    return TStatus::Failed;
                }
                self.two_equal_d_plus_one_compute([h1, h2, h3], root, t)
            }
            _ => TStatus::Failed,
        }
    }

    /// `DCM2_set_g_g_compute(type, h1, h2, root, prop, b, variable, T)` (0x2fd1f0), with `b` the byte +542. O(n) in
    /// the bonds of the member, with the construction.
    ///
    /// - The set types 1 and 3 (`type & ~2 == 1`): `DCM2_rigid_set_g_g_compute(h1, h2, root, prop, b, T, null,
    ///   false)` ([`Self::rigid_set_g_g_compute`]).
    /// - The set type 2 with `b`: the same call with `tr` = `true`.
    /// - The set type 2 without `b`: for a d node of h1 of the type 12 (`EQUAL_RADIUS`),
    ///   `DCM2_t_make_radii_equal(g1, p1, T)` (0xb1f220, `t_make_radii_equal`) with the node g1 of h1 and its
    ///   partner p1, then `DCM2_rigid_set_g_compute(h2, root, prop, false, T, null)`
    ///   ([`Self::rigid_set_g_compute`]). The same for h2 with h1. Else
    ///   `DCM2_variable_circle_set_g_g_compute(V, h1, h2, root, prop, T, null)`
    ///   ([`Self::variable_circle_set_g_g_compute`]) with the variable circle V.
    /// - The other set types give 0.
    ///
    /// # Panics
    ///
    /// For the set type 2 with no variable circle, and as the compute functions.
    #[allow(clippy::too_many_arguments)]
    pub fn set_g_g_compute(
        &mut self,
        set_type: i32,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        prop: bool,
        b: bool,
        variable: Option<Id<GNode>>,
        t: &mut Transform2d,
    ) -> TStatus {
        let equal_radius = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind.0 == 12;
        match set_type {
            1 | 3 => self.rigid_set_g_g_compute(h1, h2, root, prop, b, t),
            2 if b => self.rigid_set_g_g_compute(h1, h2, root, prop, true, t),
            2 if equal_radius(self, h1) => {
                self.t_make_radii_equal(h1, t);
                self.rigid_set_g_compute(h2, root, prop, false, t)
            }
            2 if equal_radius(self, h2) => {
                self.t_make_radii_equal(h2, t);
                self.rigid_set_g_compute(h1, root, prop, false, t)
            }
            2 => {
                let v = variable.expect("a resolved set of the type 2 has its variable circle (+552)");
                self.variable_circle_set_g_g_compute(v, h1, h2, root, prop, t)
            }
            _ => TStatus::Failed,
        }
    }

    /// `DCM2_t_make_radii_equal(g, p, T)` (0xb1f220) for the node g of the bond `h` and its partner p:
    /// `DCM2_transform_2d::then_offset_1(r(p) − r(g))` (0xb18ac0) of T, with r the radius in the view (slot 54 with
    /// `true`, p first). With no scale of the kind 1 or more, the offset 1 of T increases by the difference. O(1).
    ///
    /// # Panics
    ///
    /// For a transform with a scale of the kind 1 or more (task B.5).
    fn t_make_radii_equal(&self, h: Id<Bond>, t: &mut Transform2d) {
        assert!(
            t.scale.kind() == 0,
            "DCM2_transform_2d::then_offset_1 (0xb18ac0) of a scale in DCM2_t_make_radii_equal comes with task B.5"
        );
        let view = self.bond_globals().view;
        let rp = self.bond_geometry(self.other_node(h)).radius(&view);
        let rg = self.bond_geometry(self.bonds[h].g_node).radius(&view);
        t.offset_1 += rp - rg;
    }

    /// `DCM2_set_g_g_root(type, h1, h2, b, variable, ok)` (0x947390), with `b` the byte +542. O(n) in the bonds of
    /// the member, with the root function.
    ///
    /// - The set types 1 and 3: `DCM2_rigid_set_g_g_root(h1, h2, b, null, ok)` ([`Self::rigid_set_g_g_root`]).
    /// - The set type 2 with `b`: the same call with `tr` = `true`.
    /// - The set type 2 without `b`: for a d node of h1 of the type 12 (`EQUAL_RADIUS`, d +236),
    ///   `DCM2_rigid_set_g_root(h2, 0, null, ok)` ([`Self::rigid_set_g_root_keep`]). The same for h2 with h1. Else
    ///   `DCM2_variable_circle_set_g_g_root(V, h1, h2, null, ok)` ([`Self::variable_circle_set_g_g_root_keep`]) with
    ///   the variable circle V of the set (+552).
    /// - The other set types give −1.
    ///
    /// # Panics
    ///
    /// For a set of the type 2 with no variable circle, and as the root functions.
    pub fn set_g_g_root(&mut self, set: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        self.set_g_g_root_keep(set, h1, h2, None)
    }

    /// [`Self::set_g_g_root`] with the flag `ok` of the caller, which goes to `DCM2_rigid_set_g_g_root`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::set_g_g_root`].
    pub fn set_g_g_root_keep(&mut self, set: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>, ok: Option<&mut bool>) -> i32 {
        let data = self.set_data(set);
        let (set_type, b, variable) = (data.set_type, data.kind_2, data.variable);
        let equal_radius = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind.0 == 12;
        match set_type {
            1 | 3 => self.rigid_set_g_g_root_keep(h1, h2, b, ok),
            2 if b => self.rigid_set_g_g_root_keep(h1, h2, true, ok),
            2 if equal_radius(self, h1) => self.rigid_set_g_root_keep(h2, ok),
            2 if equal_radius(self, h2) => self.rigid_set_g_root_keep(h1, ok),
            2 => {
                let v = variable.expect("a resolved set of the type 2 has its variable circle (+552)");
                self.variable_circle_set_g_g_root_keep(v, h1, h2, ok)
            }
            _ => -1,
        }
    }

    /// `DCM2_depth_first_recursive_search::next(g, arriving)` (0x26b490) with `DCM2_g_node_data::all_connected`
    /// (0x5df9b0) and the data `DCM2_resolved_set_data`. O(n + b) in the nodes and the bonds of the walk.
    ///
    /// A node with the flag of the data stops the walk. Else the node gets the flag and `g_hit`
    /// ([`Self::set_data_g_hit`]). With `true`, `all_con_hn` (0x5df770) goes through each bond of the list +168 from
    /// the head, also a passive bond, but not the arriving bond. `d_hit` ([`Self::set_data_d_hit`]) decides if the
    /// walk goes to the partner. The vtable of the data (0xd8be70) gives 0 for slot 12 (`renormalised_bond_hit`), slot
    /// 13 (the position-only partner), and slot 14 (the computing object +304). Thus the walk does not go to the set.
    /// `r_hit` (0x269af0) gives no next node, and a node of the slice has no set list. After the bonds, the walk goes
    /// to each positioned split child (`child(i)` from the index 0), and to the split parent of a positioned child:
    /// slots 10 and 11 of the data are `parent_hit` (0x26c520), which gives slot 254 (`positioned`) of the node.
    /// Measured with `gdb` in the first drag of the CAD model of the seed 32276: the walk from a point goes to the
    /// split children of the two points of a two-point marker after their parents.
    ///
    /// The flag of the data goes away at the end of `all_connected(g, data, null, true, true)` (0x60cc00). The walk of
    /// the port keeps its flags in `walk`.
    ///
    /// # Panics
    ///
    /// For a d node with its two ends on one set (`internal_to_set`, slot 262, task B.5), and for a bond of a node to
    /// itself.
    pub(super) fn set_data_next(&mut self, walk: &mut SetDataWalk, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        if !walk.flagged.insert(g) || !self.set_data_g_hit(walk, g) {
            return;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving {
                continue;
            }
            let [a, b] = self.d_nodes[self.bonds[h].d_node].bonds;
            let one = self.bonds[a].g_node;
            if one == self.bonds[b].g_node && self.geometry(one).type_bit & super::NOT_SET_GEOMETRY != 0 {
                not_in_slice("DCM2_d_node::internal_to_set in the walk of a set", 0x40_4ad0, "B.5");
            }
            if !self.set_data_d_hit(walk, h) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
            let partner = self.bonds[pair].g_node;
            assert!(
                partner != g,
                "a bond of a node to itself (all_con_hn, 0x5df770) is not in the slice"
            );
            self.set_data_next(walk, partner, Some(pair));
        }
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if self.split_nodes.positioned.contains(&c) {
                self.set_data_next(walk, c, None);
            }
        }
        if let Some(parent) = self.split_parent(g)
            && self.split_nodes.positioned.contains(&g)
        {
            self.set_data_next(walk, parent, None);
        }
    }

    /// `DCM2_resolved_set_data::g_hit(g)` (0x26bb70). The result `true` lets the walk go through the bonds of `g`.
    /// O(1).
    ///
    /// 1. The status `RESOLVED`, slot 94 (`unmovable`), or a type bit of 0xA703800 gives `false`, and the node does
    ///    not move.
    /// 2. A node with a set (`my_set`) gives `true`. The port has no set list.
    /// 3. With a variable circle: a node with the identity class (+144) of the variable circle, if the class is more
    ///    than 0, gets the full T. With no variable circle, a node of the type 17 gets the full T. Each other node
    ///    gets T with the two offsets 0. Slot 236 (`transform_geometry(T, false)`) applies it.
    /// 4. `set_worst_t_status` with the status of the data, and `true`.
    fn set_data_g_hit(&mut self, walk: &SetDataWalk, g: Id<GNode>) -> bool {
        if self.s_status(g) == RESOLVED || self.unmovable(g) || self.geometry(g).type_bit & super::NOT_GEOMETRY != 0 {
            return false;
        }
        if self.my_set(g).is_some() {
            return true;
        }
        let full = match walk.variable {
            Some(v) => {
                let class = self.g_nodes[g].identity_class;
                class > 0 && class == self.g_nodes[v].identity_class
            }
            None => self.geometry(g).kind.0 == 17,
        };
        let t = if full { walk.full } else { walk.rigid };
        self.transform_geometry(g, &t);
        self.set_worst_t_status(g, walk.status);
        true
    }

    /// `DCM2_resolved_set_data::d_hit(h)` (0x26b980). The result `true` lets the walk go to the partner. O(1).
    ///
    /// Two passive bonds (+52 of `h` and of its pair) give `false`. A set bond of the kind of the data
    /// (`resolvable_set_bond(kind, false)`) gives `true`. Else the result is `true` only if slot 59
    /// (`position_only_partner`, [`Self::position_only_partner`]) of the partner is the node of `h`: the partner is an
    /// angular or a position child of that node.
    fn set_data_d_hit(&self, walk: &SetDataWalk, h: Id<Bond>) -> bool {
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
        if self.bonds[h].passive && self.bonds[pair].passive {
            return false;
        }
        if self.resolvable_set_bond(self.bonds[h].d_node, walk.kind, false) {
            return true;
        }
        self.position_only_partner(self.bonds[pair].g_node) == Some(self.bonds[h].g_node)
    }

    /// `DCM2_resolved_set::mark_internal_incremental()` (0x913140). O(n b) in the supports and the bonds of their
    /// members.
    ///
    /// The member of each support gets `mark_incremental` if these conditions are true:
    ///
    /// - The member is a geometry with bit 0 of +372 (`flag(0)`).
    /// - One of its active bonds (the first n of the list +168) is a set bond of the kind.
    /// - The partner of that bond is a geometry with no bit 0 of +372.
    ///
    /// # Panics
    ///
    /// With the byte +541 (the equal distances): `stack_equivalent` comes with task B.5.
    pub(crate) fn set_mark_internal_incremental(&mut self, set: Id<GNode>) {
        let data = self.set_data(set);
        let (supports, kind, equal) = (data.supports.clone(), data.kind, data.equal_distances);
        for h in supports {
            let member = self.bonds[h].g_node;
            let geometry = self.geometry(member);
            if geometry.type_bit & super::NOT_GEOMETRY != 0 || geometry.flags_372 & 1 == 0 {
                continue;
            }
            let found = self.active_bonds(member).into_iter().any(|b| {
                let partner = self.geometry(self.other_node(b));
                self.resolvable_set_bond(self.bonds[b].d_node, kind, false)
                    && partner.type_bit & super::NOT_GEOMETRY == 0
                    && partner.flags_372 & 1 == 0
            });
            if found {
                self.mark_incremental(member);
            }
        }
        if equal {
            not_in_slice("stack_equivalent of mark_internal_incremental", 0x91_3140, "B.5");
        }
    }

    /// `DCM2_resolved_set::restore_graph()` (slot 186, 0x912040). O(n) in the supports.
    ///
    /// 1. Slot 214 ([`Self::set_activate_transient_bonds`]).
    /// 2. Slot 187 (`restore_subgraphs`, 0x911640): slot 62 ([`Self::restore_subgraph`]) of the d node of each
    ///    support, in the array +528.
    /// 3. A set with the status `RESOLVED` gets the status 13 (`UNDER_DEF`, slot 29).
    pub fn set_restore_graph(&mut self, set: Id<GNode>) {
        self.set_activate_transient_bonds(set);
        for h in self.set_data(set).supports.clone() {
            self.restore_subgraph(self.bonds[h].d_node);
        }
        if self.s_status(set) == RESOLVED {
            self.set_node_status(set, UNDER_DEF);
        }
    }

    /// `DCM2_resolved_set::passify_transient_bonds()` (slot 213, 0x911890): each support becomes passive
    /// (`DCM2_h_node::passify`), then slot 271 of its d node ([`Self::d_passify_transient_bonds`]) runs. O(n) in the
    /// supports.
    pub fn set_passify_transient_bonds(&mut self, set: Id<GNode>) {
        for h in self.set_data(set).supports.clone() {
            self.passify_bond(h);
            self.d_passify_transient_bonds(self.bonds[h].d_node);
        }
    }

    /// `DCM2_resolved_set::activate_transient_bonds()` (slot 214, 0x911940): each support becomes active
    /// (`DCM2_h_node::activate`), then slot 272 of its d node ([`Self::d_activate_transient_bonds`]) runs. That slot
    /// changes only an internal equal distance, thus the other bond of each other d node stays passive. O(n) in the
    /// supports.
    pub fn set_activate_transient_bonds(&mut self, set: Id<GNode>) {
        for h in self.set_data(set).supports.clone() {
            self.activate_bond(h);
            self.d_activate_transient_bonds(self.bonds[h].d_node);
        }
    }

    /// `DCM2_g_node_list::activate_computing_bonds()` (0x72b0a0) on `list`: slot 216 of each node, from the head. O(n
    /// + s) in the nodes and the supports.
    ///
    /// The slot of a resolved set is `DCM2_resolved_set::activate_computing_bonds` (0x9119a0): each support in the
    /// array +528 becomes active (`DCM2_h_node::activate`, [`Self::activate_bond`]). The other bond of each support
    /// d node stays passive. The slot of a plain node and of a `DCM2_ladder_resolved_set` (0x5e8270) does nothing.
    /// The function also walks the list of slot 26 (`glist`) of each node, and `DCM2_g_node::glist` (0x5e8270 too)
    /// gives null. The slot of a `DCM2_equally_local_pair` (0x47c6c0) activates its supports and its bonds between.
    /// The classes `DCM2_arc_height`, `DCM2_min_dist_ineqs`, and `DCM2_equal_dist_chain_g_node` have their own slot
    /// 216, but the port does not make these nodes.
    ///
    /// `gdb` measured the CAD model of the seed 23095: the evaluate after `DCM_add_d(app#70)` resolves a set with
    /// two DISTANCE supports. `resolve_set` (0x912d70) makes the two bonds of each support passive, and this function
    /// makes the supports active again before `initialise_step_handlers`. Thus `valid_dnode` (0x9d4730) accepts the
    /// two DISTANCE nodes, and the decreasing handler steps one of them.
    pub fn activate_computing_bonds(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.g_nodes[g].set.is_some() {
                for h in self.set_data(g).supports.clone() {
                    self.activate_bond(h);
                }
            } else if self.g_nodes[g].equally_local_pair.is_some() {
                self.elp_activate_computing_bonds(g);
            }
        }
    }

    /// `DCM2_resolved_set::dynamic_root_update()` (slot 80, 0x9119f0): `DCM2_dynamic_root_update` of the d node of
    /// each support, in the array +528 ([`Self::d_dynamic_root_update`]). O(n) in the supports.
    pub fn set_dynamic_root_update(&mut self, set: Id<GNode>) {
        for h in self.set_data(set).supports.clone() {
            let d = self.bonds[h].d_node;
            self.d_dynamic_root_update(d);
        }
    }

    /// `DCM2_resolved_set::erase()` (slot 21, 0x912d50): the supports array (+528) goes, then `DCM2_g_node::erase`
    /// (0x5fb5b0). O(1).
    ///
    /// The base erase removes the node from its list and deletes the bond list and the geometry. `system(true)` of a
    /// set (0x911320) gives 1, thus the partition gets no `erasing` call, and the frustum gets no `erased_node`
    /// callback. A set has no bond and no radius bond of its own. The computing object (+304) of each member does not
    /// change: `DCM2_g_node::clean_up` (0x5fb440) of the member writes null into it.
    ///
    /// # Panics
    ///
    /// If the node is not a resolved set, or if it has a bond.
    pub fn erase_resolved_set(&mut self, set: Id<GNode>) {
        assert!(
            self.g_nodes[set].set.is_some(),
            "erase_resolved_set of a node that is not a set"
        );
        let list = self.g_nodes[set].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a resolved set with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, None, None);
        let node = self.g_nodes.remove(set).expect("the set is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_resolved_set::set_not_consistent(s)` (slot 70, 0x930f50) for `s` that is not 16. The result is `s`, and
    /// the set does not change its status. O(n) in the supports.
    ///
    /// For the argument 16, the function is the base function (0x9303a0), refer to [`Self::set_not_consistent`].
    /// Else, m is the member of the first support, and the bond type is 1 if m is not a line (the type 1), else 0.
    /// For each other support, in the array +528: if its member is not m, `stack_d_nodes_on_path(member, bond type,
    /// stack, F, null, false, false)` (the eight-argument function 0x5f3650, called at 0x93105c, in `midpoint.rs`)
    /// from m, with a new flag F, gives the d nodes between them: the walk reads the passive bonds also. Each d node gets slot 30 (`set_worse_status`) with `s`, from the top of the stack (the d
    /// node at m first). Then m becomes the member of that support. O(k (n + b) log n) in the supports and the paths.
    ///
    /// Measured with `gdb` in the generated CAD model 8466 (step 42): the walk of `set_failing_statuses_post_evaluate`
    /// gives this slot to the resolved set of the circle app#1 with the status 6. In the CAD model of the seed 6303
    /// (size 30), the path of the walk at 0x93105c goes through a CONCENTRIC (`DCM2_d_node::set_status` 8 from
    /// 0x9310a2), and the walk of the active bonds (0x5f3900) does not find that path.
    pub fn set_set_not_consistent(&mut self, set: Id<GNode>, s: i32) -> i32 {
        let members: Vec<Id<GNode>> = self
            .set_data(set)
            .supports
            .iter()
            .map(|&h| self.bonds[h].g_node)
            .collect();
        let Some(&first) = members.first() else {
            return s;
        };
        let bond_type = u32::from(self.geometry(first).kind != GeometryKind::LINE);
        let mut m = first;
        for &member in &members[1..] {
            if member != m {
                let mut stack = Vec::new();
                let mut flagged = HashSet::new();
                let walk = PathWalk {
                    target: member,
                    bond_type,
                    a6: false,
                    a7: false,
                };
                if self.stack_d_nodes_on_path(m, walk, &mut stack, &mut flagged, None) {
                    for d in stack.into_iter().rev() {
                        self.set_worse_d_status(d, s);
                    }
                }
            }
            m = member;
        }
        s
    }

    /// `DCM2_g_node::stack_d_nodes_on_path(target, bond_type, stack, flagged, from)` (0x5f3900) on `g`: a depth-first
    /// search from `g` to `target` through the active bonds. The result is `true` if the search finds `target`. Then
    /// `stack` holds the d nodes of the path in the push sequence: the d node at `target` first. O(n + b) in the nodes
    /// and the bonds of the search.
    ///
    /// The node `g` goes into `flagged`. A node that is in `flagged` gives `false`. Then the first n bonds of the list
    /// (+168) from the head, with n the active count (+16), give the next nodes. The search skips the bond `from`, a
    /// bond whose pair is passive (+52 is 1), and a d node with no bit `bond_type` in its property bits (+284) or with
    /// bit 1 of its flag word (+296). The 8-argument function (0x5f3650) is `stack_d_nodes_on_path` of `midpoint.rs`.
    pub fn stack_d_nodes_on_path_active(
        &self,
        g: Id<GNode>,
        target: Id<GNode>,
        bond_type: u32,
        stack: &mut Vec<Id<crate::system::nodes::DNode>>,
        flagged: &mut HashSet<Id<GNode>>,
        from: Option<Id<Bond>>,
    ) -> bool {
        if !flagged.insert(g) {
            return false;
        }
        let count = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(count)
        {
            if Some(h) == from {
                continue;
            }
            let pair = self.bonds[h]
                .pair
                .expect("a bond of a d node has the other bond of the d node (+64)");
            if self.bonds[pair].passive {
                continue;
            }
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            if (node.properties >> bond_type) & 1 == 0 || node.flags & 2 != 0 {
                continue;
            }
            let other = self.bonds[pair].g_node;
            if other == target
                || self.stack_d_nodes_on_path_active(other, target, bond_type, stack, flagged, Some(pair))
            {
                stack.push(d);
                return true;
            }
        }
        false
    }

    /// `DCM2_resolved_set::not_consistent(s)` (slot 74, 0x911c40). O(k (n + b) log n) in the supports and the walks.
    ///
    /// The member of each support, in the array +528, gets slot 70 (`set_not_consistent(s)`), and the support goes on
    /// a stack. Then `not_consistent_propagation(stack, s)` (0x5fcce0) runs with the set as `this`. The stack from the
    /// top holds the supports in the opposite sequence.
    ///
    /// With two or three supports, `not_consistent_propagation` gives the set to `chain_ends` (0x5e8310) and
    /// `rigid_support` (0x5e8040) as `this`. The two functions do not read `this`, and `not_consistent_propagation`
    /// reads only its system (+56). The walks start at the g node of each bond of the stack, that is at the member of
    /// each support.
    pub fn set_not_consistent_supports(&mut self, set: Id<GNode>, s: i32) {
        let supports = self.set_data(set).supports.clone();
        for &h in &supports {
            let member = self.bonds[h].g_node;
            self.set_not_consistent(member, s);
        }
        let stack: Vec<Id<Bond>> = supports.into_iter().rev().collect();
        self.not_consistent_propagation(&stack, s);
    }

    /// The member of the first support in the array +528. `DCM2_resolved_set::not_changed` (slot 72, 0x911690) and
    /// `reset_not_changed_transforms` (slot 73, 0x9116c0) call the same slot of that member with the same arguments.
    ///
    /// # Panics
    ///
    /// For a set with no support: the original reads the first item of an empty array.
    #[must_use]
    pub fn set_first_member(&self, set: Id<GNode>) -> Id<GNode> {
        let h = *self
            .set_data(set)
            .supports
            .first()
            .expect("a resolved set in a status walk has a support");
        self.bonds[h].g_node
    }

    /// The slot 213 of each node of the resolved list: `DCM2_g_node_list::passify_transient_bonds` (0x72ad10). O(n · b)
    /// in the nodes and their bonds.
    ///
    /// A resolved set, a symmetric pair, a ladder resolved set, and a scalable g node
    /// ([`Self::scalable_passify_transient_bonds`]) have their own slot. A variable g node has its own slot (0xb7d540): refer
    /// to [`Self::public_variable_passify_transient_bonds`] and [`Self::chain_variable_passify_transient_bonds`]. Each
    /// other node gets the slot of a plain node ([`Self::g_passify_transient_bonds`]), which changes only the bonds of
    /// an internal equal distance. The walk also visits the member list (slot 26) of a set g node, after the set.
    pub fn passify_transient_bonds_of_list(&mut self, list: Id<NodeList<GNode>>) {
        for g in self.g_list_tree(list) {
            self.passify_transient_bonds_of_node(g);
        }
    }

    /// Slot 213 (`passify_transient_bonds`) of one node, with the dispatch of
    /// [`Self::passify_transient_bonds_of_list`]. O(b) in the bonds of the node.
    pub fn passify_transient_bonds_of_node(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].set.is_some() {
            self.set_passify_transient_bonds(g);
        } else if self.g_nodes[g].symmetric_pair.is_some() {
            self.pair_passify_transient_bonds(g);
        } else if self.g_nodes[g].equally_local_pair.is_some() {
            self.elp_passify_transient_bonds(g);
        } else if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_passify_transient_bonds(g);
        } else if self.g_nodes[g].scalable.is_some() {
            self.scalable_passify_transient_bonds(g);
        } else if self.g_nodes[g].affine.is_some() {
            self.affine_passify_transient_bonds(g);
        } else if self.is_public_variable(g) {
            self.public_variable_passify_transient_bonds(g);
        } else if self.g_nodes[g].variable.is_some() {
            self.chain_variable_passify_transient_bonds(g);
        } else if self.split_nodes.markers.contains_key(&g) {
            self.two_point_marker_passify_transient_bonds(g);
        } else if self.g_nodes[g].relative_transform.is_some() {
            self.passify_transient_bonds(g);
        } else {
            self.g_passify_transient_bonds(g);
        }
    }

    /// `DCM2_two_point_marker::passify_transient_bonds()` (slot 213, 0x9b0b30) of the marker `g`. O(1).
    ///
    /// The split d node of the marker (+544, slot 377) is a renormalised d node. If `collect_constraint_loops(2)` of
    /// the partition of the marker is `false`, or the status of the split d node is not 1, the defining member of its
    /// ring (the d node if `defining`, slot 164, else its partner if the partner is `defining`,
    /// [`Self::renormalised_transient_member`]) gets `make_passive` (0x4077b0). Slot 214 of a two-point marker is
    /// the base slot of a g node.
    ///
    /// `gdb` measured the CAD model of the seed 32109: the end of a last chance `execute` (0x67c830) makes the split
    /// d node of a marker passive through this slot. Thus the next last chance walk does not go through it, and the
    /// v records of its subdiagram are in the sequence of the original.
    pub fn two_point_marker_passify_transient_bonds(&mut self, g: Id<GNode>) {
        let split = self.split_nodes.markers[&g].split;
        let p = self.idim_sys(g);
        if self.collect_constraint_loops(p, 2) && self.d_status(split) == 1 {
            return;
        }
        if let Some(member) = self.renormalised_transient_member(split) {
            self.make_passive(member);
        }
    }

    /// The slot 214 of each node of the resolved list: `DCM2_g_node_list::activate_transient_bonds` (0x72a980), the
    /// opposite walk of [`Self::passify_transient_bonds_of_list`]. O(n · b) in the nodes and their bonds.
    pub fn activate_transient_bonds_of_list(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.activate_transient_bonds_of_node(g);
        }
    }

    /// Slot 214 (`activate_transient_bonds`) of one node. A resolved set activates its supports
    /// ([`Self::set_activate_transient_bonds`]), and a symmetric pair and a variable g node have their own slot. The
    /// slot of each other node ([`Self::g_activate_transient_bonds`]) changes only the bonds of an internal equal
    /// distance. O(b) in the bonds of the node.
    pub fn activate_transient_bonds_of_node(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].set.is_some() {
            self.set_activate_transient_bonds(g);
        } else if self.g_nodes[g].symmetric_pair.is_some() {
            self.pair_activate_transient_bonds(g);
        } else if self.g_nodes[g].equally_local_pair.is_some() {
            self.elp_activate_transient_bonds(g);
        } else if self.g_nodes[g].ladder_set.is_some() {
            self.ladder_set_activate_transient_bonds(g);
        } else if self.g_nodes[g].scalable.is_some() {
            self.scalable_activate_transient_bonds(g);
        } else if self.g_nodes[g].affine.is_some() {
            self.affine_activate_transient_bonds(g);
        } else if self.is_public_variable(g) {
            self.public_variable_activate_transient_bonds(g);
        } else if self.g_nodes[g].variable.is_some() {
            self.chain_variable_activate_transient_bonds(g);
        } else if self.g_nodes[g].relative_transform.is_some() {
            self.activate_transient_bonds(g);
        } else {
            self.g_activate_transient_bonds(g);
        }
    }

    /// `DCM2_resolved_set::resolve_set_internal(keep)` (0x912570). O(n) in the supports, plus the walk of
    /// [`Self::stack_equivalent`] for `keep` false.
    ///
    /// With `keep` false (the decompiled lines 25 thru 64), the undo flags of a dynamic solve are cleared:
    ///
    /// 1. Slot 114 (`set_undo_for_dynamic(false)`, 0x416690) of the d node of each support, in the array +528.
    /// 2. `DCM2_g_node::stack_equivalent(stack, kind, flag, null, null)` (0x5ee8a0) from the member of the first support,
    ///    with the set bond kind (+548). Each node from the top of the stack gets slot 75
    ///    (`set_undo_for_dynamic(false, false, true)`, 0x5ee770), then its flag is reset.
    ///
    /// `DCM2_roots::calculate` writes `keep` false for the combinations of inequalities, and a root construction of
    /// the supports can write `false` (for example `root_from_one` before `DCM2_r_p_pa`).
    ///
    /// For each support (the last loop of 0x912570): the d node gets the status `RESOLVED` (slot 29), the bond of the
    /// partner (h +64) becomes passive, slot 61 of the d node runs (`free_subgraph`, offset 488,
    /// [`Self::d_free_subgraph`]), and the member gets the set as its computing object.
    ///
    /// Measured with `gdb` in `gen_7876_30` (the abort count 7403): after this loop, the ring of the renormalised
    /// support has one member with the byte +320, thus the `move_dependent` of [`Self::resolved_set_resolve`] moves the
    /// ends of that member.
    ///
    /// # Panics
    ///
    /// For `keep` false, for the panics of `set_g_undo_for_dynamic` (the module `undo_dynamic`).
    pub fn resolve_set_internal(&mut self, set: Id<GNode>, keep: bool) {
        let supports = self.set_data(set).supports.clone();
        if !keep {
            for &h in &supports {
                self.set_v_undo_for_dynamic(super::super::nodes::VNode::D(self.bonds[h].d_node), false);
            }
            let first = self.set_first_member(set);
            let mut stack = Vec::new();
            self.stack_equivalent(first, self.set_data(set).kind, None, &mut stack);
            for &g in stack.iter().rev() {
                self.set_g_undo_for_dynamic(g, false);
            }
        }
        for h in supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            if let Some(pair) = self.bonds[h].pair {
                self.passify_bond(pair);
            }
            self.d_free_subgraph(d);
            let member = self.bonds[h].g_node;
            self.g_nodes[member].computing_object = Some(set);
        }
    }

    /// `DCM2_g_node::stack_equivalent(stack, kind, flag, from, null)` (0x5ee8a0) with no invalid test: push `g` if it
    /// has no flag, then walk each active bond of `g` (the first n of the list +168 from the head, with n the active
    /// count +16, [`Self::active_bonds`]) whose d node is not `from`. A d node that is a set bond of `kind` (`resolvable_set_bond(kind, false)`) continues the walk at the
    /// partner, with that d node as `from`. The result is in the sequence of the pushes: the top of the stack of the
    /// original is the last item. O(n · b) in the nodes and the bonds of the walk (the flag test is a search of the
    /// stack).
    ///
    /// Then, for an offset node (slot 12 of the node data) or a node with offsets: `gather_offset_tree(stack, false,
    /// false)` (0x76aa90) of the base of the tree (slot 13) pushes only the nodes that are not offset nodes, that is
    /// the base. If the base is not `g`, it continues the walk with no `from`.
    pub fn stack_equivalent(
        &self,
        g: Id<GNode>,
        kind: i32,
        from: Option<Id<super::super::nodes::DNode>>,
        stack: &mut Vec<Id<GNode>>,
    ) {
        if stack.contains(&g) {
            return;
        }
        stack.push(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == from || !self.resolvable_set_bond(d, kind, false) {
                continue;
            }
            self.stack_equivalent(self.bond_partner_g(h), kind, Some(d), stack);
        }
        if self.g_nodes[g].offset_parent.is_some() || !self.g_nodes[g].offsets.is_empty() {
            let base = self.offset_root(g);
            if base != g {
                self.stack_equivalent(base, kind, None, stack);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// Three circles: a CONCENTRIC joins 1 and 2, and a second CONCENTRIC joins 2 and 3. A DISTANCE joins 1 and 3.
    fn circles() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Circle([0.0, 0.0], 1.0)),
            (2, Shape::Circle([0.0, 0.0], 2.0)),
            (3, Shape::Circle([0.0, 0.0], 3.0)),
        ]);
        app.dimensions.extend([
            (10, (DType::Concentric, 0.0)),
            (11, (DType::Concentric, 0.0)),
            (12, (DType::Distance, 1.0)),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a circle"));
        for (d, a, b) in [(10, 0, 1), (11, 1, 2), (12, 0, 2)] {
            s.add_d(AppPtr::from_addr(d), g[a], g[b]).expect("a constraint");
        }
        (s, g)
    }

    #[test]
    fn stack_equivalent_follows_the_set_bonds_of_the_kind_in_the_sequence_of_the_pushes() {
        let (s, g) = circles();
        let mut stack = Vec::new();
        s.stack_equivalent(g[0], 0, None, &mut stack);
        assert_eq!(stack, g, "the CONCENTRIC d nodes are set bonds of the kind 0");
        let mut stack = Vec::new();
        s.stack_equivalent(g[2], 3, None, &mut stack);
        assert_eq!(
            stack,
            [g[2]],
            "a DISTANCE of two circles is not a set bond of the kind 3"
        );
    }
}
