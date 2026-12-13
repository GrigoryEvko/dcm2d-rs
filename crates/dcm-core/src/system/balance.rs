//! The constraint balance (task K.2 c, notes section 27.7): the freedoms, the constraints, and the rigid freedoms of a
//! system.
//!
//! `dimension_system::constraint_balance(&n1, &n2, &n3)` (0x3aafc0) calls `DCM2_idim_sys_manager::constraint_balance`
//! (0x69b830). The manager runs one `Constraint_balance_calculator` (0x64dad0) for each partition, always serially.
//! Each calculator calls `DCM2_idimension_system::constraint_balance` (0x64d670). A partition with a valid balance
//! (the byte +2428) gives the counts of its last `count_constraints` (0x64ce10) again. `prepare_for_resolve` calls
//! `count_constraints` in each solve that is not a drag, thus after a solve the balance makes no callback except the
//! abort tests. A different partition prepares its nodes as a solve does, and then counts them.
//!
//! COMSOL (`CGHandler::computeStatus`, 0x10677d in `libcscghandlerimpl.so`) calls the function after a solve if an
//! entity has the status 0. It shows `n1 − n2` more constraints if the difference is more than 0, `n2 − n1` constraints
//! too many if the difference is less than 0, and `n3` rigid freedoms if `n3` is more than 0. It reads the counts only
//! if the result is `DCM_CONSBAL_SUCCEEDED`.

use dcm_frustum::app::Application;
use dcm_types::enums::ConstraintBalanceResult;

use super::nodes::{DNode, FixedState, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::model::view::ApplyState;

/// The type bits of a node that is not a geometry (0xA703800): `sum_constraints` counts no freedom for it.
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The type bits of a set geometry (0x4000380).
const SET_BITS: u32 = 0x0400_0380;
/// The type bits that `underdefined_system_nodes` (0x636420) reads (0xF047F).
const UNDERDEFINED_BITS: u32 = 0x000F_047F;
/// The constraint type of a lock r node (`DCM2_lock_r_node`, +236 = 32).
const LOCK: i32 = 32;
/// The internal status 11 of an s node, which a passive system d node needs to count.
const STATUS_11: i32 = 11;
/// The bit 0x400 of the flag word +296 of a d node: no dependence row (`process_sd_constraints`, 0x3508d0).
const NO_DEPENDENCE_ROW: u32 = 0x400;

/// `DCM2_rigid_body_freedoms` of each geometry type: `CSWTCH_1489` at 0xb996a0, which `DCM2_gm_rigid_body_freedoms`
/// (0x5bf2d0, 0x5bf2f0) reads. A type that is more than 27 gives 0.
const RIGID_BODY_FREEDOMS: [i32; 28] = [
    2, 2, 2, 3, 3, 3, 3, 3, 3, 3, 3, 1, 2, 1, 2, 0, 1, 2, 0, 0, 0, 0, 0, 0, 0, 2, 1, 1,
];

/// The rigid freedoms of a geometry type: `DCM2_gm_rigid_body_freedoms(type)` (0x5bf2f0). O(1).
#[must_use]
pub fn rigid_body_freedoms(kind: i32) -> i32 {
    usize::try_from(kind)
        .ok()
        .and_then(|k| RIGID_BODY_FREEDOMS.get(k))
        .copied()
        .unwrap_or(0)
}

/// The counts of one balance: `DCM2_constraint_balance_info` (52 bytes, 0x3008c0). Each field gives its offset.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct BalanceInfo {
    /// The count of the counted constraints (+0)
    pub constraints: i32,
    /// The internal constraints of the g nodes: `n_internal_constraints` (slot 200) (+4)
    pub internal: i32,
    /// The rows of the counted constraints (+8)
    pub rows: i32,
    /// The rigid freedoms of the fixed and frozen g nodes (+12)
    pub fixed_rigid: i32,
    /// The rigid freedoms of the fixed and frozen system g nodes (+16)
    pub system_fixed_rigid: i32,
    /// The class count of `prune_overconstrained`: the partition +2512 (+20)
    pub classes: i32,
    /// The count of the g nodes (+24)
    pub g_nodes: i32,
    /// The rigid freedoms of the last g node, if it is a geometry (+28)
    pub last_rigid: i32,
    /// No g node is a geometry (+32)
    pub no_geometry: bool,
    /// Each g node is a point or a line: the type is less than 2 (+33)
    pub points_and_lines: bool,
    /// The count of the parts that are not their own part parent (+36)
    pub parts: i32,
    /// The count of the system points with rigid freedoms (+40)
    pub system_points: i32,
    /// The cached result of [`Self::rigid`] (+44), with its byte +48
    pub cached_rigid: Option<i32>,
}

impl Default for BalanceInfo {
    /// The constructor C1 (0x300890): all counts 0, the two bytes +32 and +33 set, and no cached result.
    fn default() -> Self {
        Self {
            constraints: 0,
            internal: 0,
            rows: 0,
            fixed_rigid: 0,
            system_fixed_rigid: 0,
            classes: 0,
            g_nodes: 0,
            last_rigid: 0,
            no_geometry: true,
            points_and_lines: true,
            parts: 0,
            system_points: 0,
            cached_rigid: None,
        }
    }
}

impl BalanceInfo {
    /// `operator+=` (0x300b20): add each count, and keep a byte only if the two bytes are set. The cached result
    /// goes. The original adds with 32-bit wrap. O(1).
    pub fn add(&mut self, other: &Self) {
        self.constraints = self.constraints.wrapping_add(other.constraints);
        self.internal = self.internal.wrapping_add(other.internal);
        self.rows = self.rows.wrapping_add(other.rows);
        self.fixed_rigid = self.fixed_rigid.wrapping_add(other.fixed_rigid);
        self.system_fixed_rigid = self.system_fixed_rigid.wrapping_add(other.system_fixed_rigid);
        self.classes = self.classes.wrapping_add(other.classes);
        self.g_nodes = self.g_nodes.wrapping_add(other.g_nodes);
        self.last_rigid = self.last_rigid.wrapping_add(other.last_rigid);
        self.no_geometry = self.no_geometry && other.no_geometry;
        self.points_and_lines = self.points_and_lines && other.points_and_lines;
        self.parts = self.parts.wrapping_add(other.parts);
        self.system_points = self.system_points.wrapping_add(other.system_points);
        self.cached_rigid = None;
    }

    /// `calculate_rigid()` (0x300a70): the rigid freedoms of the counted nodes. O(1).
    ///
    /// With no geometry, the result is 0. With one g node, the result is the rigid freedoms of that node if nothing is
    /// fixed. If only system nodes are fixed with 1 to 4 rigid freedoms and no system point has rigid freedoms, the
    /// result is 1 for one class, else 2. Else, with 2 or less fixed rigid freedoms and two g nodes or more, the result
    /// is `3 − f + c`, with c = −1 for a model of points and lines with `rows = 2 · constraints > 0`, else c = −1 if
    /// the classes minus the parts are 1, else c = 0.
    #[must_use]
    pub fn calculate_rigid(&self) -> i32 {
        if self.no_geometry {
            return 0;
        }
        let (n, f) = (self.g_nodes, self.fixed_rigid);
        // The unsigned test `f − 1 <= 3`.
        let only_system = self.system_fixed_rigid == f && (1..=4).contains(&f);
        if n == 1 {
            if f == 0 {
                return self.last_rigid;
            }
            if !only_system || self.system_points != 0 {
                return 0;
            }
            return if self.classes == 1 { 1 } else { 2 };
        }
        if only_system && self.system_points == 0 {
            return if self.classes == 1 { 1 } else { 2 };
        }
        if f > 2 || n <= 1 {
            return 0;
        }
        let pairs = self.points_and_lines && self.rows > 0 && self.rows == self.constraints.wrapping_mul(2);
        let c = if pairs {
            -1
        } else {
            -i32::from(self.classes.wrapping_sub(self.parts) == 1)
        };
        c - f + 3
    }

    /// `rigid()` (0x300be0): [`Self::calculate_rigid`] with the cache of the fields +44 and +48. O(1).
    pub fn rigid(&mut self) -> i32 {
        if let Some(rigid) = self.cached_rigid {
            return rigid;
        }
        let rigid = self.calculate_rigid();
        self.cached_rigid = Some(rigid);
        rigid
    }
}

/// The counts that one partition gives to its calculator: the freedoms (+16), the constraints (+20), and the info
/// (+24) of `Constraint_balance_calculator`. A calculator whose partition aborts keeps the counts 0 and the info of
/// the constructor.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct PartitionBalance {
    /// The freedoms: the partition +2448
    pub freedoms: i32,
    /// The constraints: the partition +2452
    pub constraints: i32,
    /// The info: the partition +2456
    pub info: BalanceInfo,
}

/// The sums that `sum_constraints` (0x62f320) adds to: the out arguments a2 thru a12.
#[derive(Clone, Copy, Debug)]
struct Sums {
    /// The last g node (a2)
    last: Option<Id<GNode>>,
    /// The rigid freedoms of the fixed and frozen g nodes (a3, v54)
    fixed_rigid: i32,
    /// The rigid freedoms of the fixed and frozen system g nodes (a4, v55)
    system_fixed_rigid: i32,
    /// The g node count (a5, v56)
    g_nodes: i32,
    /// The internal constraints (a6, v57)
    internal: i32,
    /// The rows (a7, v53)
    rows: i32,
    /// The freedoms (a8, the partition +2448)
    freedoms: i32,
    /// The freedoms of the system g nodes (a9, v58)
    system_freedoms: i32,
    /// No g node is a geometry (a10, v52)
    no_geometry: bool,
    /// The parts that are not their own part parent (a11, v59)
    parts: i32,
    /// The system points with rigid freedoms (a12, v60)
    system_points: i32,
}

impl<F: Application> System<F> {
    /// `dimension_system::constraint_balance(&n1, &n2, &n3)` (0x3aafc0): the result and the three counts. O(n) in the
    /// nodes after a solve, else O(n log n) as a solve without the resolve.
    ///
    /// The object at manager globals +344 is null in the port (no PGM), thus the function always calls
    /// [`Self::manager_constraint_balance`] and gives [`ConstraintBalanceResult::Succeeded`]. The original writes the
    /// counts with no null test. The journal and the timer of the function make no callback.
    pub fn constraint_balance(&mut self) -> (ConstraintBalanceResult, [i32; 3]) {
        (ConstraintBalanceResult::Succeeded, self.manager_constraint_balance())
    }

    /// `DCM2_idim_sys_manager::constraint_balance(&n1, &n2, &n3)` (0x69b830, notes section 27.7). The result is the
    /// freedoms, the constraints, and the rigid freedoms. O(p) partitions plus the partition steps.
    ///
    /// 1. The re-evaluate checker and the dynamic evaluate checker go, and the three counts become 0.
    /// 2. The user abort test with a reset of the sticky flag. An abort gives the counts 0.
    /// 3. The slot `configured` of the manager is the base function, thus the reset branch does not run.
    /// 4. Unless each partition of the list has a valid balance (byte +2428), `partition()` and the abort test
    ///    without a reset. An abort gives the counts 0.
    /// 5. One calculator for each partition, from the head of the list. The predicate of option 10400 is the base
    ///    predicate (0x796da0), which always gives the serial run.
    /// 6. The sums of the freedoms and of the constraints, and `rigid()` of the sum of the infos.
    pub fn manager_constraint_balance(&mut self) -> [i32; 3] {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        if self.user_abort(true) {
            return [0; 3];
        }
        let valid = self.partition_list.iter().all(|&p| self.partitions[p].balance_valid);
        if !valid {
            self.partition();
            if self.user_abort(false) {
                return [0; 3];
            }
        }
        let list = self.partition_list.clone();
        let results: Vec<PartitionBalance> = list.iter().map(|&p| self.partition_constraint_balance(p)).collect();
        let mut info = BalanceInfo::default();
        let (mut freedoms, mut constraints) = (0_i32, 0_i32);
        for result in &results {
            freedoms = freedoms.wrapping_add(result.freedoms);
            constraints = constraints.wrapping_add(result.constraints);
            info.add(&result.info);
        }
        [freedoms, constraints, info.rigid()]
    }

    /// `DCM2_idimension_system::constraint_balance(&n1, &n2, &info)` (0x64d670) for one partition. O(n) in the nodes
    /// with a valid balance, else as [`Self::prepare_balance`].
    ///
    /// The abort test without a reset comes first: an abort gives the counts of the constructor of the calculator.
    /// Without a valid balance (byte +2428), [`Self::prepare_balance`] counts the nodes. Then the function copies
    /// the counts +2448 and +2452 and the info +2456, and does the abort test again. The second test changes no
    /// count.
    pub fn partition_constraint_balance(&mut self, p: Id<Partition>) -> PartitionBalance {
        // The byte +247 of the manager globals (`DCM2_set_maintain_dependee_constraints`), decompiled line 111.
        self.assert_backdoor_defaults("DCM2_idimension_system::constraint_balance (0x64d670)");
        if self.user_abort(false) {
            return PartitionBalance::default();
        }
        if !self.partitions[p].balance_valid && !self.prepare_balance(p) {
            return PartitionBalance::default();
        }
        let q = &self.partitions[p];
        let result = PartitionBalance {
            freedoms: q.balance_counts[0],
            constraints: q.balance_counts[1],
            info: q.balance_info,
        };
        self.user_abort(false);
        result
    }

    /// The branch of `DCM2_idimension_system::constraint_balance` (0x64d670, decompiled lines 59 thru 168) for a
    /// partition with no valid balance: the preparation of a solve without the resolve, then `count_constraints`.
    /// The result is `false` after a user abort. O(n log n) in the nodes, as `prune_overconstrained`.
    ///
    /// 1. The changed flag of the `DCM2_deduce` object (+2712, its +64) becomes 1. `reset(P, true)`, and
    ///    `DCM2_global_data::zero`.
    /// 2. `Cache_updater::update_cache(null)` (0x63aae0) with the full refresh, the update options 3, the type 0, and
    ///    the mask 15. The active types table becomes 0.
    /// 3. `activate` on the dimension list, the radius list (`activate_and_do_lock_constraints`, 0x942540: slot 52 of
    ///    each r node, with the locks last as in `r_node_initialise_sequence`), and the unknown list. Slot 52 of a
    ///    lock (`activate_lock_r_node`) makes its internal nodes. The e list is empty. Then the PGM list
    ///    (`activate_high_level_nodes`).
    /// 4. The resolving biases of the unknown list, as in `initialise_nodes`: the propagation flag (+2532) and
    ///    `count_resolving_bias_data`. `initialise_after_constraints` and `initialise_before_preprocess` do nothing
    ///    for the slice, and slot 228 (`set_gnode`, 0x2834d0) of a g node is null.
    /// 5. [`Self::process_simple_dependence_constraints`]. With the manager globals byte +247 (1 by default),
    ///    `initialise_dependee_solvers` (0x727000) on the unknown list. The
    ///    apply-transforms state 2,
    ///    `reset_geometry_for_compute` and `reset_positioned` on the unknown list. The d node `reset_transform` has no
    ///    state in the port.
    /// 6. `pre_process_constraints`, `pre_resolve`, `replace_2d_patterns`, `prune_overconstrained(false)`, and the
    ///    moves of the pre-resolve lists (+120, +128) back to the dimension lists (0x64d8f4 and 0x64d907).
    /// 7. The abort test without a reset. An abort gives `clean_up_abort` and the result `false`.
    /// 8. `count_constraints`, `clean_up_nodes`, `e_status` 0, twelve new `DCM2_dof_cache` objects, the byte +2428 =
    ///    1, and the apply-transforms state 0.
    ///
    /// # Panics
    ///
    /// For a pattern node or a 2D pattern node (`initialise_after_constraints` acts for such a node, task B.4), and for
    /// the stops of the steps that it calls.
    pub fn prepare_balance(&mut self, p: Id<Partition>) -> bool {
        self.use_g2(p);
        self.partitions[p].deduce.changed = true;
        self.reset(p, true);
        self.partitions[p].global_data.zero();
        self.partitions[p].conflicting_par_nos.clear();
        self.refresh_partition_with(p, true, 3, 15);
        self.partitions[p].global_data.types_table = 0;
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            self.activate(d);
        }
        if let Some(radii) = self.partitions[p].radii {
            // `DCM2_r_node_list::activate_and_do_lock_constraints` (0x942540): slot 52 (`activate(true)`) in the
            // sequence of `DCM2_r_node_list::initialise` (0x72e8c0), the locks after the other r nodes.
            let nodes: Vec<_> = nodes_of(&self.r_nodes, &self.r_lists, radii)
                .into_iter()
                .map(|r| (r, self.r_nodes[r].lock.map(|_| self.r_nodes[r].kind)))
                .collect();
            for r in super::locks::r_node_initialise_sequence(&nodes) {
                if self.r_nodes[r].lock.is_some() {
                    self.activate_lock_r_node(r);
                } else {
                    self.activate_r_node(r);
                }
            }
        }
        let unknown = self.partitions[p].unknown;
        // `DCM2_g_node_list::activate` (0x725e00) also activates the members of each set after the set.
        let tree = self.g_list_tree(unknown);
        for &g in &tree {
            self.activate_g_node(p, g);
        }
        self.activate_high_level_nodes(p);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        // Decompiled line 78: `initialise_after_constraints` comes before the resolving biases. Slot 197 is empty for
        // each node that is not a set g node, a pattern node, or a 2D pattern node.
        assert!(
            tree.iter()
                .all(|&g| self.g_nodes[g].pattern.is_none() && self.g_nodes[g].pattern_2d.is_none()),
            "initialise_after_constraints (0x726c70) of a pattern node in constraint_balance (0x64d670) comes with \
             task B.4"
        );
        for &g in &tree {
            if self.is_app_set(g) {
                self.set_initialise_after_constraints(g);
            }
        }
        for &g in &nodes {
            self.initialise_resolving_bias(g);
        }
        let partition = &mut self.partitions[p];
        if !matches!(partition.last_command, 8 | 9) || !partition.bias_propagated {
            partition.bias_propagated = true;
        }
        let biased = nodes.iter().filter(|&&g| self.resolving_bias_kind(g) != 1).count();
        let data = &mut self.partitions[p].global_data;
        data.biased = data
            .biased
            .wrapping_add(i32::try_from(biased).expect("a partition holds less than 2^31 nodes"));
        self.process_simple_dependence_constraints(p);
        if self.globals.backdoor.maintain_dependee_constraints {
            let unknown = self.partitions[p].unknown;
            self.initialise_dependee_solvers(unknown);
        }
        self.globals.apply_state = ApplyState(2);
        for &g in &nodes {
            self.reset_geometry_for_compute(g);
            self.reset_positioned(g);
        }
        self.pre_process_constraints(p);
        self.pre_resolve(p);
        self.replace_2d_patterns(p);
        // After an abort in `prune_overconstrained`, the sticky flag gives `true` with no callback.
        self.prune_overconstrained(p);
        // 0x64d8f4 and 0x64d907: the pre-resolve lists go back to the dimension lists.
        self.move_pre_res_lists_back(p);
        if self.user_abort(false) {
            self.clean_up_abort(p);
            return false;
        }
        self.count_constraints(p);
        self.clean_up_nodes(p);
        let partition = &mut self.partitions[p];
        partition.e_status = 0;
        partition.dof_caches = Default::default();
        partition.balance_valid = true;
        self.globals.apply_state = ApplyState(0);
        true
    }

    /// `DCM2_idimension_system::process_simple_dependence_constraints()` (0x356fd0), which `prepare_for_resolve`
    /// (0x64eaf0, decompiled line 69) and `constraint_balance` (0x64d670, line 110) call with no gate. O(n + b).
    ///
    /// The static `process_sd_constraints(unknown_list, system_dimension_list)` (0x3508d0) walks the bond list (+168)
    /// of each node of the unknown list, each list from its head. Each d node of the type SIMPLE_DEPENDENCE (24) whose
    /// first bond is on the node goes onto a stack. `DCM2_dm_allowed` permits the type 24 only if the first geometry
    /// is of the type 4 or 5 (a spline). Then, from the top of the stack, for each such d node S between g1 and g2:
    ///
    /// 1. A new d node of the type DEPENDENCE (15) between g1 and g2 with no dimension, at the head of the system
    ///    dimension list, then slot 39 (`just_constructed`) and slot 51 (`initialise(0, true, false)`).
    /// 2. The bit 0x400 of +296 of the new d node: it gives no dependence row.
    /// 3. Slot 58 of S (`DCM2_d_node::prune(14)`, 0x4145f0).
    ///
    /// The reset of each solve erases the system d nodes, thus each solve makes the DEPENDENCE again (measured with
    /// `gdb` in the wide seed 23: one new DEPENDENCE in each `prepare_for_resolve` after the add of S).
    pub fn process_simple_dependence_constraints(&mut self, p: Id<Partition>) {
        let mut stack = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if node.kind == ConstraintKind::SIMPLE_DEPENDENCE && self.bonds[node.bonds[0]].g_node == g {
                    stack.push(d);
                }
            }
        }
        let list = self.partitions[p].system_dimensions;
        while let Some(s) = stack.pop() {
            let [h1, h2] = self.d_nodes[s].bonds;
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let d = self.construct_plain_d_node(g1, g2, ConstraintKind::DEPENDENCE, list);
            self.just_constructed(d);
            self.initialise_new_d_node(d);
            self.d_nodes[d].flags |= NO_DEPENDENCE_ROW;
            self.prune_simple_dependence(s);
        }
    }

    /// Slot 58 of a SIMPLE_DEPENDENCE with the status 14: `DCM2_d_node::prune(14)` (0x4145f0). With no helper object
    /// (+288) and no t node, that function is `prune_without_t_nodes` (0x4144f0). O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (slot 13 of the helper): task B.5.
    fn prune_simple_dependence(&mut self, d: Id<DNode>) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a SIMPLE_DEPENDENCE with a helper object (+288) in \
             process_sd_constraints (0x3508d0) comes with task B.5"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Pruned);
    }

    /// `DCM2_g_node::activate()` (slot 195, 0x5e8280) of a node of the unknown list: `count_geometry` of its type, the
    /// count of the fixed (+0) or frozen (+4) nodes, and bit 15 of +488 cleared. O(1).
    ///
    /// Slot 195 of a set g node (`DCM2_set_g_node::activate`, 0x9621b0) then calls `DCM2_types_tables::initialise`
    /// (0xb35df0) on the types tables of the tt 2 of the set (+616). The port does not keep the types tables of a set:
    /// the initialise gives the status 0 and no class.
    ///
    /// # Panics
    ///
    /// For a pattern node: its slot 195 (0x79e400 and 0x79e4e0) has no port (task B.4).
    fn activate_g_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        self.stop_at_pattern_node_slot(g, 195);
        let (kind, fixed) = (self.geometry(g).kind, self.g_nodes[g].fixed);
        let copy = self.g_nodes[g].copy_of.is_some();
        let data = &mut self.partitions[p].global_data;
        // `DCM2_copy_g_node::activate` (0x31db10) counts the copy (+24) before the base function.
        if copy {
            data.copies += 1;
        }
        data.count_geometry(kind);
        match fixed {
            FixedState::FIXED => data.fixed += 1,
            FixedState::FROZEN => data.frozen += 1,
            _ => {}
        }
        self.g_nodes[g].flags &= !0x8000;
    }

    /// `DCM2_d_node::within_set()` (slot 263, 0x400a40). O(1).
    ///
    /// The object at d node +288 of an internal distance is its equal distance handler: its slot 3
    /// (`DCM2_equal_dimension_handler::within_set`, 0x46e890) calls `my_set` of the two ends and gives 0. The equal
    /// parameter handler has the same slot 3 (vtable 0xdc28b8). The equal derivative handler of an internal d node of
    /// an equal derivative (0x46e8e0) reads the d node of its hes node (the handler +16, then slot 65 of +56), which is
    /// `d`: `true` if the first end of `d` has a set and the second end has the same set. For each other d node (+288
    /// is null), the result is `true` if the graph node of the first bond (`DCM2_h_node::graph_node`: the set of its g
    /// node, or the g node) has a set type bit (0x4000380), and the graph node of the second bond is the same node. A
    /// curve length d node has its own slot ([`Self::curve_length_within_set`], 0x2f3ae0).
    pub(crate) fn within_set(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::CURVE_LENGTH {
            return self.curve_length_within_set(d);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (s1, s2) = (self.my_set(g1), self.my_set(g2));
        if self.an_internal_equal_dimension(d) {
            let derivative = matches!(
                self.d_nodes[d].equal,
                Some(super::equal_distance::EqualLink::Derivative { .. })
            );
            return derivative && s1.is_some() && s1 == s2;
        }
        let graph = s1.unwrap_or(g1);
        self.geometry(graph).type_bit & SET_BITS != 0 && s2.unwrap_or(g2) == graph
    }

    /// `DCM2_idimension_system::count_constraints()` (0x64ce10, notes section 119.6): the balance of the partition.
    /// O(n + b) in the nodes and the bonds.
    ///
    /// 1. The dimension list (+104): each d node with no bit 2 in +296, not `within_set`, not a PGM loop spoke
    ///    (slot 79 is 0), and with an active bond adds 1 to the count and its rows (slot 64) to the rows. The PGM d
    ///    list (+2392) is empty. Each d node of the auto dimension list (+2912) with an active first bond adds 1 and
    ///    its rows.
    /// 2. The system dimension list (+144): each d node with no bit 2 in +296 counts if its first bond is active or
    ///    its internal status is 11. It adds its rows if `star_node` (slot 279) is 0, or if its first end is the third
    ///    node of its star (slot 281). Thus a midpoint star counts 3 d nodes and 1 row.
    /// 3. The radius list (+160): only a lock r node of the type 32 (`DCM_LOCK_WHOLE`) counts here, if a lock fixes
    ///    its geometry (`fixing_by_lock(true)`). A flag on the graph node (the geometry node) counts each geometry
    ///    one time: it adds 1 to the count and `lock_fixed_freedoms` to the rows. Then the e node list
    ///    (+184): each e node that is not an inequality and is active adds 1 to the count and 1 to the rows
    ///    ([`Self::active_equation_count`]). Then each active e node of the system e node list (+200), the e nodes of
    ///    the arc lengths, adds 1 to the two.
    /// 4. +2448 = 0, then `sum_constraints` (0x62f320) on the resolved list, the unresolved list, and the unknown list.
    /// 5. +2452 = `underdefined_system_nodes` + rows + internal constraints − `n_fixed_end_tangents`. The global data
    ///    counts +20 and +28 are 0 in the slice, thus the tangents are 0.
    /// 6. The info +2456, the byte +2428 = 1, and the freedoms of the system nodes leave +2448 and +2452.
    ///
    /// # Panics
    ///
    /// For a set geometry (task B.4).
    ///
    /// The flagged geometries of step 3 are a list: O(l²) in the locks of the partition.
    pub fn count_constraints(&mut self, p: Id<Partition>) {
        let (mut count, mut rows) = (0_i32, 0_i32);
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if node.flags & 2 != 0 || self.within_set(d) || (self.bonds[h1].passive && self.bonds[h2].passive) {
                continue;
            }
            count += 1;
            rows = rows.wrapping_add(node.rows);
        }
        // The auto-dimension list (+2912, decompiled lines 126 thru 151): each d node with an active first bond (+52 is
        // 0) adds 1 and its rows (slot 64, `n_constraints`).
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].auto_dimensions) {
            let node = &self.d_nodes[d];
            if !self.bonds[node.bonds[0]].passive {
                count += 1;
                rows = rows.wrapping_add(node.rows);
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions) {
            let node = &self.d_nodes[d];
            if node.flags & 2 != 0 {
                continue;
            }
            assert!(
                !self.within_set(d),
                "the equal distance branch of count_constraints (0x64ce10) comes with task B.4"
            );
            if !self.bonds[node.bonds[0]].passive || self.d_status(d) == STATUS_11 {
                count += 1;
                // Decompiled line 213: a star d node adds its rows only if its first end is the third node of its star
                // (slot 281, `star_third_node`).
                let third = self.star_of_d(d).map(|star| {
                    let d3 = self.g_nodes[star].star.as_ref().expect("the star has its data").d_nodes[2];
                    self.bonds[self.d_nodes[d3.expect("the star has three d nodes")].bonds[0]].g_node
                });
                if third.is_none_or(|g3| self.bonds[node.bonds[0]].g_node == g3) {
                    rows = rows.wrapping_add(node.rows);
                }
            }
        }
        if let Some(radii) = self.partitions[p].radii {
            let mut flagged: Vec<Id<GNode>> = Vec::new();
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &self.r_nodes[r];
                if node.lock.is_none() || node.kind.0 != LOCK {
                    continue;
                }
                let g = self.radius_bonds[node.bond].g_node;
                if !self.fixing_by_lock(g) {
                    continue;
                }
                // `graph_node` (0x5e52e0): the set of a member, else the node. Measured with `gdb` in the wide seed
                // 5289: the `DCM_LOCK_WHOLE` of a spline in a rigid set gives the rows of the set.
                let g = self.my_set(g).unwrap_or(g);
                if flagged.contains(&g) {
                    continue;
                }
                flagged.push(g);
                count += 1;
                rows = rows.wrapping_add(self.lock_fixed_freedoms(g));
            }
        }
        // The list +200 counts each active e node, with no test of slot 160 (the decompiled lines 279 thru 295).
        let system = self
            .system_e_nodes(p)
            .into_iter()
            .filter(|&e| self.e_node_active(e))
            .count();
        let equations = self.active_equation_count(p) + i32::try_from(system).expect("the e node count fits in an int");
        count += equations;
        rows = rows.wrapping_add(equations);
        let mut sums = Sums {
            last: None,
            fixed_rigid: 0,
            system_fixed_rigid: 0,
            g_nodes: 0,
            internal: 0,
            rows,
            freedoms: 0,
            system_freedoms: 0,
            no_geometry: true,
            parts: 0,
            system_points: 0,
        };
        let q = &self.partitions[p];
        let (resolved, unresolved, unknown) = (q.resolved, q.unresolved, q.unknown);
        let mut points_and_lines = true;
        for list in [resolved, unresolved, unknown] {
            points_and_lines &= self.sum_constraints(list, &mut sums);
        }
        let underdefined = self.underdefined_system_nodes(p);
        let last_rigid = sums
            .last
            .filter(|&g| self.geometry(g).type_bit & NOT_GEOMETRY == 0)
            .map_or(0, |g| {
                // Slot 89 (`DCM2_g_node::rigid_body_freedoms`, 0x5e6230) ignores its two arguments.
                rigid_body_freedoms(self.geometry(g).kind.0)
            });
        let classes = self.partitions[p].plan.class_counts.0;
        let constraints = underdefined.wrapping_add(sums.rows).wrapping_add(sums.internal);
        let partition = &mut self.partitions[p];
        partition.balance_info = BalanceInfo {
            constraints: count,
            internal: sums.internal,
            rows: sums.rows,
            fixed_rigid: sums.fixed_rigid,
            system_fixed_rigid: sums.system_fixed_rigid,
            classes,
            g_nodes: sums.g_nodes,
            last_rigid,
            no_geometry: sums.no_geometry,
            points_and_lines,
            parts: sums.parts,
            system_points: sums.system_points,
            cached_rigid: None,
        };
        partition.balance_valid = true;
        partition.balance_counts = [
            sums.freedoms.wrapping_sub(sums.system_freedoms),
            constraints.wrapping_sub(sums.system_freedoms),
        ];
    }

    /// `sum_constraints(list, ...)` (0x62f320) on one g list, from the head. The result is `false` if a node has a
    /// type of 2 or more. O(n) in the list.
    ///
    /// For each node that is its own part parent (slot 316): the type bits, the count, and `fixed_freedoms` (slot 88,
    /// 0x5e61b0). A free node gives its freedoms (+136) and no rigid freedoms. A fixed or frozen node gives no
    /// freedoms and the rigid freedoms of its type. A system node (slot 55) adds its freedoms to the system freedoms
    /// unless it is a set. Then `n_internal_constraints` (slot 200). A node that `a_regenerated_parametric(false)`
    /// accepts (a free spline) adds the counts of `regenerated_parametric_balance` (`system/spline_balance.rs`).
    ///
    /// # Panics
    ///
    /// For a split child, whose part parent is not the node (task K.2 c), and for a node that is not a geometry.
    fn sum_constraints(&self, list: Id<NodeList<GNode>>, sums: &mut Sums) -> bool {
        let mut points_and_lines = true;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            assert!(
                self.g_nodes[g].original.is_none(),
                "the part parent of a split child in sum_constraints (0x62f320) comes with task K.2 c"
            );
            // Slot 316 of a part child (`DCM2_part_g_node::part_parent`, 0x7974e0) gives its parent: the child adds 1
            // to the parts and nothing else.
            if self.g_nodes[g].part_parent.is_some_and(|parent| parent != g) {
                sums.parts += 1;
                continue;
            }
            sums.last = Some(g);
            let geometry = self.geometry(g);
            // A hub of a PGM loop dimension (the type 24) takes the path of a star g node: it is not a geometry, and it
            // is free with 0 freedoms.
            let star = self.g_nodes[g].star.is_some() || self.g_nodes[g].pgm_hub.is_some();
            let equal = self.g_nodes[g].equal_size.is_some();
            let rho = self.g_nodes[g].rho_variable.is_some();
            let variable = self.is_public_variable(g) || rho;
            // A curve length solve object has the base slots 88, 200, and 55 of a g node.
            let solve_object = self.curve_length_solve_d_node(g).is_some();
            // A t node (slot 88, `DCM2_t_node::fixed_freedoms`, 0xafdea0) and a value g node (slot 88,
            // `DCM2_scalar_value_g_node::fixed_freedoms`, 0x952b80) have the base slots 200 and 55.
            let t_like = self.g_nodes[g].t_node.is_some() || self.g_nodes[g].value_node.is_some();
            assert!(
                geometry.type_bit & NOT_GEOMETRY == 0 || star || equal || variable || solve_object || t_like,
                "a node that is not a geometry in sum_constraints (0x62f320) comes with task K.2 c"
            );
            if !star && !equal && !variable && !solve_object && !t_like {
                sums.no_geometry = false;
            }
            if geometry.kind.0 >= 2 {
                points_and_lines = false;
            }
            sums.g_nodes += 1;
            // `fixed_freedoms(&f, false)` and `fixed_freedoms(null, true)` ([`Self::g_fixed_freedoms`]): a geometry
            // that a lock fixes gives its freedoms and its rigid freedoms. A node that is not a geometry gets the rigid
            // freedoms 0 and `fixed_freedoms(&f, true)`: a star g node is free with 0 freedoms, and an equal size has
            // its own slot 88.
            let node = &self.g_nodes[g];
            let (freedoms, rigid) = if equal {
                (self.equal_size_fixed_freedoms(g, true).0, 0)
            } else if rho && node.fixed == FixedState::FIXED {
                // `DCM2_rho_variable_g_node::fixed_freedoms` (slot 88, 0x92cca0): a fixed rho has no freedom. A free
                // rho takes the function of a variable g node.
                (0, 0)
            } else if variable {
                self.public_variable_fixed_freedoms(g)
            } else if solve_object {
                (self.g_fixed_freedoms(g, true).0, 0)
            } else if t_like {
                // Slot 88 with `true` of a node that is not a geometry: a free node (+140 more than 1,
                // `DCM2_g_node::free`) gives 1, each other node 0, and no rigid freedoms. A vector value
                // (`DCM2_vec_2d_value_g_node::fixed_freedoms`, 0xb80480) gives 2 for a free node.
                let vector = node
                    .value_node
                    .as_deref()
                    .is_some_and(|v| v.kind == crate::system::value_nodes::ValueKind::Vector);
                let n = if vector { 2 } else { 1 };
                (n * i32::from(node.fixed.0 > 1), 0)
            } else if star {
                assert!(
                    node.fixed == FixedState::FREE && node.freedoms == 0,
                    "a star g node with freedoms in sum_constraints (0x62f320) comes with task B.4"
                );
                (0, 0)
            } else {
                (self.g_fixed_freedoms(g, false).0, self.g_fixed_freedoms(g, true).1)
            };
            sums.fixed_rigid = sums.fixed_rigid.wrapping_add(rigid);
            if self.system_node(g) && geometry.type_bit & SET_BITS == 0 {
                sums.system_freedoms = sums.system_freedoms.wrapping_add(freedoms);
                sums.system_fixed_rigid = sums.system_fixed_rigid.wrapping_add(rigid);
                if rigid > 0 && geometry.kind.0 == 0 {
                    sums.system_points += 1;
                }
            }
            sums.freedoms = sums.freedoms.wrapping_add(freedoms);
            sums.internal = sums.internal.wrapping_add(self.n_internal_constraints(g));
            if self.a_regenerated_parametric(g, false) {
                let (rows, more) = self.regenerated_parametric_balance(g, freedoms);
                sums.rows = sums.rows.wrapping_add(rows);
                sums.freedoms = sums.freedoms.wrapping_add(more);
            }
        }
        points_and_lines
    }

    /// `DCM2_g_node::fixed_freedoms(&f, a2)` (slot 88, 0x5e61b0) of a geometry: the pair (f, result). O(b) in the
    /// radius bonds of the node, for `fixing_by_lock`.
    ///
    /// A fixed node (+140 is 0) gives (0, the rigid freedoms of its type), unless `a2` is false and a lock fixes the
    /// node (`fixing_by_lock(true)`). A frozen node (1) gives the same. Each other node, and a fixed node of a lock
    /// with `a2` false, gives (the freedoms +136, 0).
    fn g_fixed_freedoms(&self, g: Id<GNode>, a2: bool) -> (i32, i32) {
        if self.is_app_set(g) {
            // Slot 88 of a set g node is its own function.
            return self.set_fixed_freedoms(g, a2);
        }
        let node = &self.g_nodes[g];
        let fixed = match node.fixed {
            FixedState::FIXED => a2 || !self.fixing_by_lock(g),
            FixedState::FROZEN => true,
            _ => false,
        };
        if fixed {
            (0, rigid_body_freedoms(self.geometry(g).kind.0))
        } else {
            (i32::try_from(node.freedoms).unwrap_or(i32::MAX), 0)
        }
    }

    /// The rows of a geometry that a `DCM_LOCK_WHOLE` fixes, in `count_constraints` (0x64ce10, decompiled lines 233
    /// thru 262): f of `fixed_freedoms(&f, false)` minus f of `fixed_freedoms(&f, true)`
    /// ([`Self::g_fixed_freedoms`]). O(b) in the radius bonds of the node.
    fn lock_fixed_freedoms(&self, g: Id<GNode>) -> i32 {
        self.g_fixed_freedoms(g, false)
            .0
            .wrapping_sub(self.g_fixed_freedoms(g, true).0)
    }

    /// `DCM2_idimension_system::underdefined_system_nodes()` (0x636420): the freedoms of the system nodes of the
    /// unknown list that their bonds do not fix. O(n + b) in the nodes and the bonds.
    ///
    /// The first loop acts only on the interpolation conditions of the splines (type 5): refer to
    /// [`Self::underdefined_condition_lines`]. The second loop takes each system node (slot 55) that is not fixed (+140 is not 0) and has a type bit of
    /// 0xF047F. The rows of the d nodes of its first active bonds (the count +16 of the bond list) go from its
    /// freedoms (+136). A DEPENDENCE (15) or a type 24 to a spline or a conic (type 5 or 6) that is not fixed counts the
    /// freedoms of the node in place of the rows. A positive rest adds to the result.
    fn underdefined_system_nodes(&self, p: Id<Partition>) -> i32 {
        let mut result = self.underdefined_condition_lines(p);
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let node = &self.g_nodes[g];
            if !self.system_node(g)
                || node.fixed == FixedState::FIXED
                || self.geometry(g).type_bit & UNDERDEFINED_BITS == 0
            {
                continue;
            }
            let active = usize::try_from(node.bond_counts.0[0]).unwrap_or(0);
            let mut fixed_rows = 0_i32;
            for h in nodes_of(&self.bonds, &self.bond_lists, node.bonds)
                .into_iter()
                .take(active)
            {
                let d = self.bonds[h].d_node;
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair bond (+64)");
                let other = self.bonds[pair].g_node;
                // A DEPENDENCE (15) or the type 24 on a spline or a conic that is not fixed (the control points and
                // the rho variable of the curve) counts the freedoms of the node, not the rows of the d node.
                let dependence = matches!(self.geometry(other).kind.0, 5 | 6)
                    && self.g_nodes[other].fixed != FixedState::FIXED
                    && matches!(self.d_nodes[d].kind.0, 15 | 24);
                let rows = if dependence {
                    i32::try_from(node.freedoms).unwrap_or(i32::MAX)
                } else {
                    self.d_nodes[d].rows
                };
                fixed_rows = fixed_rows.wrapping_add(rows);
            }
            let rest = i32::try_from(node.freedoms)
                .unwrap_or(i32::MAX)
                .wrapping_sub(fixed_rows);
            if rest > 0 {
                result = result.wrapping_add(rest);
            }
        }
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    #[test]
    fn a_simple_dependence_gives_a_system_dependence_and_is_pruned() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), g1, g2).expect("a distance");
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        s.process_simple_dependence_constraints(main);
        assert!(s.d_lists[system].is_empty(), "a DISTANCE makes no d node");
        // The type 24 needs a spline in the original. The test changes the type of the distance.
        s.d_nodes[d].kind = ConstraintKind::SIMPLE_DEPENDENCE;
        s.process_simple_dependence_constraints(main);
        let made = nodes_of(&s.d_nodes, &s.d_lists, system);
        assert_eq!(made.len(), 1);
        let n = &s.d_nodes[made[0]];
        assert_eq!(n.kind, ConstraintKind::DEPENDENCE);
        assert_eq!(n.flags & NO_DEPENDENCE_ROW, NO_DEPENDENCE_ROW);
        assert_eq!(
            n.bonds.map(|h| s.bonds[h].g_node),
            s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)
        );
        assert_eq!(s.d_nodes[d].s_status[0], NodeStatus::Pruned as i32);
    }

    #[test]
    fn the_rigid_freedoms_of_a_point_a_line_and_a_circle_are_2() {
        assert_eq!(
            [0, 1, 2, 3, 13, 27, 28, -1].map(rigid_body_freedoms),
            [2, 2, 2, 3, 1, 1, 0, 0]
        );
    }

    #[test]
    fn the_sum_keeps_a_byte_only_if_the_two_bytes_are_set() {
        let mut a = BalanceInfo {
            constraints: 2,
            g_nodes: 3,
            cached_rigid: Some(5),
            ..BalanceInfo::default()
        };
        let b = BalanceInfo {
            constraints: 1,
            g_nodes: 1,
            no_geometry: false,
            ..BalanceInfo::default()
        };
        a.add(&b);
        assert_eq!((a.constraints, a.g_nodes, a.cached_rigid), (3, 4, None));
        assert!(!a.no_geometry && a.points_and_lines);
    }

    #[test]
    fn the_rigid_freedoms_follow_the_rules_of_calculate_rigid() {
        let base = BalanceInfo {
            no_geometry: false,
            points_and_lines: false,
            ..BalanceInfo::default()
        };
        // No geometry gives 0.
        assert_eq!(BalanceInfo::default().calculate_rigid(), 0);
        // One free node gives its own rigid freedoms.
        let one = BalanceInfo {
            g_nodes: 1,
            last_rigid: 2,
            ..base
        };
        assert_eq!(one.calculate_rigid(), 2);
        // A fixed point and free nodes: 3 − 2 + 0.
        let mut under = BalanceInfo {
            g_nodes: 4,
            fixed_rigid: 2,
            ..base
        };
        assert_eq!(under.rigid(), 1);
        assert_eq!(under.cached_rigid, Some(1));
        // One class and no part gives c = −1.
        let class = BalanceInfo { classes: 1, ..under };
        assert_eq!(class.calculate_rigid(), 0);
        // Points and lines with rows = 2 · constraints give c = −1.
        let pairs = BalanceInfo {
            fixed_rigid: 0,
            points_and_lines: true,
            constraints: 2,
            rows: 4,
            ..under
        };
        assert_eq!(pairs.calculate_rigid(), 2);
        // Two fixed points give more than 2 rigid freedoms: 0.
        let well = BalanceInfo {
            fixed_rigid: 4,
            ..under
        };
        assert_eq!(well.calculate_rigid(), 0);
        // Only system nodes are fixed: 2, or 1 with one class.
        let system = BalanceInfo {
            system_fixed_rigid: 2,
            ..under
        };
        assert_eq!(system.calculate_rigid(), 2);
        assert_eq!(BalanceInfo { classes: 1, ..system }.calculate_rigid(), 1);
        under.add(&BalanceInfo::default());
        assert_eq!(under.cached_rigid, None);
    }

    /// The fixed point 1, the free point 2 at a distance from 1, and the free circle 3 with a radius.
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([3.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([5.0, 1.0], 1.5));
        app.dimensions.insert(10, (DType::Distance, 2.0));
        app.dimensions.insert(11, (DType::Radius, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        s.ds_app = AppPtr::from_addr(77);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let g3 = s.add_g(AppPtr::from_addr(3)).expect("a circle");
        s.add_d(AppPtr::from_addr(10), g1, g2).expect("a distance");
        s.add_r(AppPtr::from_addr(11), g3).expect("a radius");
        s.fix(g1);
        s.app.take_log();
        s
    }

    #[test]
    fn count_constraints_counts_the_free_freedoms_and_the_rows() {
        let mut s = system();
        let main = s.main;
        s.count_constraints(main);
        let q = &s.partitions[main];
        assert!(q.balance_valid);
        // The free point (2) and the free circle (3). The distance (1) and the radius (1).
        assert_eq!(q.balance_counts, [5, 2]);
        let info = q.balance_info;
        assert_eq!(
            (
                info.constraints,
                info.rows,
                info.internal,
                info.fixed_rigid,
                info.g_nodes
            ),
            (1, 1, 1, 2, 3)
        );
        assert!(!info.no_geometry && !info.points_and_lines);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_balance_of_a_new_system_prepares_each_partition_and_reads_the_cache() {
        let mut s = system();
        let (result, counts) = s.constraint_balance();
        assert_eq!(result, ConstraintBalanceResult::Succeeded);
        assert_eq!(counts, [5, 2, 1]);
        let log = s.app.take_log();
        assert!(log.iter().any(|entry| entry.starts_with("point_point")), "{log:?}");
        assert!(s.partition_list.iter().all(|&p| s.partitions[p].balance_valid));
        // The second balance reads the counts of each partition again, with no callback.
        assert_eq!(s.constraint_balance().1, counts);
        assert!(s.app.take_log().is_empty());
    }

    /// Return the g node of an application pointer. O(n) in the g nodes.
    fn node(s: &System<TestApp>, a: usize) -> Id<GNode> {
        s.g_nodes
            .iter()
            .find(|(_, node)| s.geometries[node.geometry].app == AppPtr::from_addr(a))
            .map(|(id, _)| id)
            .expect("a g node of the application pointer")
    }

    #[test]
    fn a_system_node_gives_the_freedoms_that_its_bonds_do_not_fix() {
        let mut s = system();
        let main = s.main;
        let g2 = node(&s, 2);
        let id = s.g_nodes[g2].geometry;
        s.geometries[id].internal = true;
        // The system point 2 has 2 freedoms, and its distance fixes 1 of them.
        assert_eq!(s.underdefined_system_nodes(main), 1);
        s.count_constraints(main);
        // The freedoms of the system point leave the two counts: [5 − 2, 1 + 1 + 1 − 2].
        assert_eq!(s.partitions[main].balance_counts, [3, 1]);
        // A fixed system node gives nothing.
        s.g_nodes[g2].fixed = FixedState::FIXED;
        assert_eq!(s.underdefined_system_nodes(main), 0);
    }

    #[test]
    fn a_part_child_counts_as_a_part_and_nothing_else() {
        let mut s = system();
        let main = s.main;
        let (g1, g3) = (node(&s, 1), node(&s, 3));
        s.g_nodes[g3].part_parent = Some(g1);
        s.count_constraints(main);
        let q = &s.partitions[main];
        // The circle and its radius do not count: the free point and the distance only.
        assert_eq!(q.balance_counts, [2, 1]);
        assert_eq!((q.balance_info.parts, q.balance_info.g_nodes), (1, 2));
        assert!(q.balance_info.points_and_lines);
    }

    #[test]
    fn an_abort_gives_the_counts_0() {
        let mut s = system();
        s.globals.options.set_key(10040, 1, || false);
        s.app.abort_answer = true;
        assert_eq!(s.constraint_balance().1, [0; 3]);
        assert_eq!(s.app.take_log(), vec!["abort_dcm(77)".to_owned()]);
    }
}
