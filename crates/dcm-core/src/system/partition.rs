//! The partitions of a system: `DCM2_idim_sys_manager::partition()` (0x6ac5a0), `merge` (0x6a6ed0), and their
//! list moves (notes sections 110.3, 120, and 121).
//!
//! A new node goes into the main partition. `partition()` divides the main partition into its connected groups
//! before each solve, and `merge` puts two partitions together when `add_d` connects them. The order of each list
//! operation is the order of the original, because the lists give the order of the callbacks.
//!
//! The port has no set and no f node. The steps of the original for them (the set members and the lists +192 thru
//! +208) change nothing for the slice. The module `e_list` has the e node list (+184). The module `between_fixed` has
//! the between-fixed steps, the
//! module `measures` has their geometry tests, and the module `part_child` has the copy of a fixed line that two
//! groups share (`DCM2_part_g_node`) and `undo_splits`.

use dcm_frustum::app::Application;

pub(crate) use self::between_fixed::BetweenFixed;
use super::e_node::ENode;
use super::nodes::{DNode, FixedState, GNode, RNode, VNode};
use super::{Partition, System};
use crate::model::arena::{Arena, Id};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_all, move_to_list, move_to_tail, nodes_of};

/// The partition count of the number rule: with more partitions, the size limit applies (0x6adc68 thru 0x6adc97).
const FEW_PARTITIONS: i32 = 11;
/// The type bits of a set geometry (0x4000380).
const SET_TYPES: u32 = 0x0400_0380;
/// The type bits of a node that is not a geometry (0xA703800).
const NOT_GEOMETRY_TYPES: u32 = 0x0A70_3800;

/// `DCM2_all_associated::add(g)` (0x6a3cf0): a g node with no walk flag gets it and goes on the stack. O(1).
fn found(nodes: &mut Arena<GNode>, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
    if !nodes[g].walk {
        nodes[g].walk = true;
        stack.push(g);
    }
}

/// A node on the v stack of the walk (`DCM2_all_associated::add(v)`, 0x6a3a70): a d node, an r node, or an e node.
#[derive(Clone, Copy, Debug)]
enum PendingV {
    /// A d node: `DCM2_d_node::associated` (0x6a9210)
    D(Id<DNode>),
    /// An r node: `DCM2_r_node::associated` (0x6a9480)
    R(Id<RNode>),
    /// An e node: `DCM2_e_node::associated` (0x6a94f0)
    E(Id<ENode>),
}

/// The four stacks of the nodes that the walk found and did not take yet (`DCM2_all_associated`): the g nodes (+1056),
/// the v nodes (+2112), the t nodes (+3168), and the p nodes (+4224). Each stack is last in, first out.
#[derive(Debug, Default)]
pub(super) struct Walk {
    /// The g nodes
    g: Vec<Id<GNode>>,
    /// The d nodes and the e nodes
    v: Vec<PendingV>,
    /// The p nodes
    p: Vec<Id<crate::system::p_node::PNode>>,
    /// The t nodes of `DCM2_all_associated::add(t)` (0x6a3570): the ends of a t d node
    t: Vec<Id<GNode>>,
}

/// One group of `partition()`: the g nodes and the v nodes of one flood fill (the stacks of `DCM2_all_associated`).
#[derive(Debug, Default)]
struct Group {
    /// The g nodes. Their count is m of the number rule.
    g: Vec<Id<GNode>>,
    /// The t nodes of the t stack. A t node that the g stack took is in [`Self::g`].
    t: Vec<Id<GNode>>,
    /// The d nodes of the application (the v stack)
    d: Vec<Id<DNode>>,
    /// The r nodes of the application (the v stack)
    r: Vec<Id<RNode>>,
    /// The e nodes (the v stack)
    e: Vec<Id<ENode>>,
}

/// One step of the number rule of `partition()` (notes section 120.4): the new number `k` and the new g node count
/// `n` of the open number, after a group of `m` g nodes. `c` is the count of the manager list, and `limit` is the
/// size limit (manager globals +256). All compares are signed.
///
/// The limit is 1 while `k + 1` and `k + 1 + c` are 11 or less. Thus each group opens a new number until the
/// eleventh partition. A group never divides: a group that makes `n` more than the limit opens a new number.
#[must_use]
pub const fn next_number(k: i32, n: i32, m: i32, c: i32, limit: i32) -> (i32, i32) {
    let t = if k + 1 > FEW_PARTITIONS || k + 1 + c > FEW_PARTITIONS {
        limit
    } else {
        1
    };
    if n + m > t { (k + 1, m) } else { (k, n + m) }
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::partition()` (0x6ac5a0): divide the main partition into its connected groups, and
    /// make one partition for each number (notes section 120.2). The result is `false` if the function only
    /// updates the solve signatures, and `true` otherwise. O(n) nodes and bonds.
    ///
    /// The steps:
    ///
    /// 1. The enable test keeps manager byte +32 at 1: `configured()` is the base function, manager globals byte
    ///    +242 is 1, and there is no PGM.
    /// 2. With an empty repartition stack and an empty main partition, the function stops.
    /// 3. The reset of main, then each partition of the repartition stack, from the top, goes back into main. Then
    ///    `undo_splits(main)` (module `part_child`).
    /// 4. `prune_identity` (0x632cd0) writes the identity classes (g +144, module `identity`). An identity d node that
    ///    closes a cycle of an identity class gets slot 58 (`prune(14)`), or `make_passive` if it is between fixed
    ///    geometries.
    /// 5. The between-fixed steps (module `between_fixed`): `add_identicals` puts the fixed geometries at the head
    ///    of the unknown list of main (notes 120.1). `add_simple_constraints`, `add_equivalents`, and
    ///    `add_equivalents_to_sets` make the between-fixed d nodes in `system_dimension_list` of main, and put the
    ///    fixed circles first, then the lines, then the points. Step 10 erases a parallel between two fixed lines.
    ///    The solve statuses of main are unlocked and reset from step 4 to this end, and then go into the master
    ///    (`DCM2_unlock_ids_solve_statuses`, module `solve_statuses`).
    /// 6. The abort test with option 10040 (a callback, if the option is on).
    /// 7. The seed loop and the fixed-node loop give the groups their numbers (notes 120.3 and 120.4). The fill
    ///    follows the bonds of the between-fixed d nodes, thus they join groups. A fixed line that two groups share
    ///    gets a part child for each group but the last (module `part_child`).
    /// 8. The partitions of the numbers: number 1 uses `main.prev` if it is not main. Each other number gets a
    ///    new partition just before main. Then `move_partitioned` moves the nodes (notes 120.5), and `undo_splits`
    ///    runs on each partition of the numbers, in their order.
    /// 9. Step 17: if `system_dimension_list` of main holds a node, `reset(main, false, true, true, false)`. Its
    ///    `clean_up_nodes` (0x640850) erases each between-fixed d node. Thus the list is empty after the call, and
    ///    the bond counters have their values from before the call. Only the creation numbers of the erased d
    ///    nodes stay used.
    /// 10. `shuffle_partitions` (0x6a6320): the random order of the partitions of `DCM2_set_shuffle_partitions`
    ///     (refer to `Self::shuffle_partitions` in the module `list_ints`). Then `update_partition_solve_sigs`
    ///     (0x68c3d0), as at the stop of step 2 (refer to `Self::update_partition_solve_sigs`).
    ///
    /// # Panics
    ///
    /// For the cases that the port does not have, with the task that ports them: a set (task B.5), a midpoint
    /// between two fixed points with a fixed line (task B.4), and the open items of task K.3: two identical fixed
    /// geometries (not measured in `partition()`), a bounded fixed line, and `add_between_all_fixed` of the localised
    /// modes. Also if a backdoor changed a value of the manager globals whose readers have no port (refer to
    /// [`Self::assert_backdoor_defaults`]).
    pub fn partition(&mut self) -> bool {
        // The byte +242 of the manager globals is a test of this function. The other values of the backdoors have
        // their readers in the solve after it.
        let mut others = self.globals.backdoor.clone();
        others.partitioning = true;
        if let Some((name, offset)) = others.first_changed() {
            panic!(
                "DCM2_idim_sys_manager::partition (0x6ac5a0): the backdoor {name} changed the byte {offset} of the \
                 manager globals, and its readers in the solver have no port (task C.1fj)"
            );
        }
        if !self.partition_start() {
            self.update_partition_solve_sigs();
            return false;
        }
        let main = self.main;
        if self.repartition.is_empty() && self.is_empty_partition(main) {
            // LABEL_10: `update_partition_solve_sigs` (0x68c3d0).
            self.update_partition_solve_sigs();
            return false;
        }
        self.reset_partition(main, true);
        while let Some(p) = self.repartition.pop() {
            self.reset_partition(p, true);
            self.move_nodes(p, main);
            self.safe_delete(p);
        }
        self.undo_splits(main);
        // `DCM2_unlock_ids_solve_statuses(main)` (0x63cea0) until the abort test (its destructor 0x63ced0 at LABEL_55).
        self.unlock_partition_statuses(&[main]);
        self.write_identity_classes();
        let b = BetweenFixed {
            system: main,
            list: self.partitions[main].system_dimensions,
            in_partition: true,
        };
        self.add_identicals(b);
        self.add_simple_constraints(b);
        self.add_equivalents(b);
        self.add_equivalents_to_sets(b);
        self.assert_no_midpoint_block();
        self.erase_outside_bounded_lines();
        self.lock_partition_statuses(&[main]);
        if self.user_abort(false) {
            return true;
        }
        let numbers = self.number_groups();
        self.end_p_node_walk();
        if numbers.count > 0 {
            let mut array = Vec::with_capacity(usize::try_from(numbers.count).unwrap_or(0));
            match numbers.reuse {
                Some(r) => {
                    array.push(r);
                    if numbers.reset_reuse {
                        self.reset_partition(r, true);
                    }
                }
                // The original inlines `next_idim_sys` (0x6ac520) at the two fills: a new partition gets
                // `set_apply_transforms(0)` (`xor esi, esi` at 0x6aeb42 and 0x6af4a5). Measured with `gdb` in the ineq
                // session 1030: after a drag, the new partition of the dragged point has the state 0 at the transmit
                // `start_re_eval`.
                None => array.push(self.next_idim_sys()),
            }
            for _ in 1..numbers.count {
                array.push(self.next_idim_sys());
            }
            self.move_partitioned(&array);
            for &p in &array {
                self.undo_splits(p);
            }
        }
        if !self.d_lists[self.partitions[main].system_dimensions].is_empty() {
            // The reset lock (main +3275) stops the reset and thus its `clean_up_nodes`.
            if !self.partitions[main].reset_locked {
                self.erase_system_dimensions(main);
            }
            self.reset_with_clean_up(main);
        }
        self.shuffle_partitions();
        self.update_partition_solve_sigs();
        true
    }

    /// The tests at the start of `partition()` (0x6ac5a0) on the manager byte +32 ([`System::partitioned`]), the
    /// partitioning of the manager globals (+242, `DCM2_disable_partitioning`), and slot 5 of the profile manager. The
    /// slot `configured` of the manager is the base function (`false`). The result is `false` for LABEL_10 (only the
    /// solve signatures, and the result 0) and `true` for LABEL_15 (the partitioning). O(n) in the nodes for a merge.
    ///
    /// - With active partitions: no partitioning, or an active PGM, merges all partitions (`merge_all(null)`,
    ///   0x6a7540), and the partitions become inactive. The test of the profile manager comes after the test of +242.
    /// - With inactive partitions: no partitioning stops at once. Else an active PGM stops, and an inactive PGM makes
    ///   the partitions active again.
    fn partition_start(&mut self) -> bool {
        let partitioning = self.globals.backdoor.partitioning;
        let pgm_active = |s: &Self| s.pgm.manager().is_some_and(crate::pgm::ProfileManager::is_active);
        if self.partitioned {
            if !partitioning || pgm_active(self) {
                self.merge_all();
                self.partitioned = false;
                return false;
            }
            return true;
        }
        if !partitioning || pgm_active(self) {
            return false;
        }
        self.partitioned = true;
        true
    }

    /// `DCM2_idimension_system::empty` (0x63c270) for the lists of the port: no g node, no d node (also in
    /// `system_dimension_list`), no r node, and no e node. The g lists include the dormant list (+96).
    pub(crate) fn is_empty_partition(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        [q.unknown, q.resolved, q.unresolved]
            .iter()
            .chain(q.dormant.iter())
            .all(|&list| self.g_lists[list].is_empty())
            && [q.dimensions, q.system_dimensions]
                .iter()
                .all(|&list| self.d_lists[list].is_empty())
            && q.radii.is_none_or(|list| self.r_lists[list].is_empty())
            && self.no_e_nodes(p)
            && q.flips.is_empty()
    }

    /// The radius list of a partition (+160). The port makes the list at its first use. O(1).
    pub(crate) fn radius_list(&mut self, p: Id<Partition>) -> Id<NodeList<RNode>> {
        if let Some(list) = self.partitions[p].radii {
            return list;
        }
        let list = self.r_lists.insert(NodeList::new());
        self.partitions[p].radii = Some(list);
        list
    }

    /// `DCM2_between_fixed::add_identicals(D)` (0x259530) for the slice: the erase of the between-fixed d nodes of D
    /// (in `partition()`, the d nodes of the last call after an abort), then the fixed geometries go to the head of
    /// the unknown list of the system, and each group keeps its order (notes section 120.1). O(n) nodes, plus O(f²)
    /// pairs of fixed geometries.
    ///
    /// `add_identicals(g_fixed)` (0x259230, [`Self::add_identicals_of_list`]) keeps the order when no pair is
    /// identical. Else each identical comes just after the first node of its class, and an IDENTICAL goes into D.
    ///
    /// The sets: each set g node (a type bit of 0x4000380) goes to the list "g_sets". Then, for each set of that
    /// list from the head, each member leaves the member list (slot 26) from the head. A free member of a free set
    /// goes to the list "gt", which goes back into the member list at the end. Each other member gets the number
    /// minus the number of its set, and goes to "g_fixed". After the identicals of "g_fixed",
    /// `restore_set_members` (0x257760) puts each of these members back into its set. With the byte +32 equal to 0
    /// (the call of `partition()`), each free set gets `add_identicals` of its member list. Then "g_fixed",
    /// "g_sets", and "g_drag_fixed" go to the head of the unknown list, in this sequence. O(n) nodes, plus O(f²)
    /// pairs of fixed geometries.
    ///
    /// A node that `being_dragged_directly(true)` accepts takes the drag branch first: with the drag status 1 and
    /// +140 equal to 0, it goes to "g_drag_fixed" (a set goes to "g_sets"), which gets `add_identicals` after
    /// "g_fixed". Each other dragged node goes to "g_sets" (a set) or to the temporary list, also if `prepare_drag`
    /// made its +140 equal to 0. `gdb` measured the drag of a free line in the `wide` model of the seed 1111: the line
    /// goes to the temporary list, not to "g_fixed". With t nodes, a node with the drag status 7 or 8 also goes to the
    /// temporary list.
    ///
    /// A fixed node goes to "g_fixed" if slot 267 (`equal_size`) gives a node, or if it is a geometry (no type bit of
    /// 0xA703800) that is not a relative transform (the type 26). `gdb` measured slot 267 in the `api` session of the
    /// seed 688 (a rigid conic): each g node, also the fixed rho variable (the type 13), has the base
    /// `DCM2_g_node::equal_size() const` (0x277500), which gives null. No g node class has a different slot 267. Thus
    /// a fixed node that is not a geometry goes to the temporary list.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::add_identicals_of_list`].
    pub(super) fn add_identicals(&mut self, b: BetweenFixed) {
        self.erase_d_list(b.list);
        let unknown = self.partitions[b.system].unknown;
        if self.g_lists[unknown].is_empty() {
            return;
        }
        let fixed = self.g_lists.insert(NodeList::new());
        let sets = self.g_lists.insert(NodeList::new());
        let drag_fixed = self.g_lists.insert(NodeList::new());
        let temp = self.g_lists.insert(NodeList::new());
        let t_nodes = self.use_t_nodes(b.system);
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            self.g_nodes[g].number = counter;
            counter += 1;
            let node = &self.g_nodes[g];
            let geometry = node.geometry;
            let bits = self.geometries[geometry].type_bit;
            let is_fixed = node.fixed == FixedState::FIXED;
            let set = bits & SET_TYPES != 0;
            let drag = self.drag_status(g);
            let target = if self.being_dragged_directly(g, true) {
                // A dragged node with the drag status 1 and +140 equal to 0 goes to "g_drag_fixed" (a set to
                // "g_sets"). Each other dragged node goes to "g_sets" or to the temporary list.
                match (drag == 1 && is_fixed, set) {
                    (_, true) => sets,
                    (true, false) => drag_fixed,
                    (false, false) => temp,
                }
            } else if set {
                sets
            } else if t_nodes && matches!(drag, 7 | 8) {
                temp
            } else if is_fixed && bits & NOT_GEOMETRY_TYPES == 0 && self.geometries[geometry].kind.0 != 26 {
                // Slot 267 (`DCM2_g_node::equal_size() const`, 0x277500) gives null for each g node class, thus a
                // fixed node that is not a geometry, or a relative transform (26), goes to the temporary list.
                fixed
            } else {
                temp
            };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
        }
        // The bulk moves (`DCM2_node_list::move_to_list`, 0x730b20): each list goes reversed to the head.
        self.move_all_g(temp, unknown);
        for set in nodes_of(&self.g_nodes, &self.g_lists, sets) {
            self.take_fixed_set_members(set, fixed);
        }
        self.add_identicals_of_list(b, fixed);
        self.add_identicals_of_list(b, drag_fixed);
        self.restore_set_members(fixed, sets);
        if !b.in_partition {
            for set in nodes_of(&self.g_nodes, &self.g_lists, sets) {
                if self.g_nodes[set].fixed != FixedState::FIXED {
                    let members = self.set_members_list(set);
                    self.add_identicals_of_list(b, members);
                }
            }
        }
        self.move_all_g(fixed, unknown);
        self.move_all_g(sets, unknown);
        self.move_all_g(drag_fixed, unknown);
        // `reset_int(main.unknown)`
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
        self.g_lists.remove(temp);
        self.g_lists.remove(fixed);
        self.g_lists.remove(sets);
        self.g_lists.remove(drag_fixed);
    }

    /// `DCM2_node_list::move_to_list(from, to)` (0x730b20) for two g lists: each node of `from`, from the head, goes
    /// to the head of `to`. Thus `from` goes reversed to the head. O(n).
    pub(crate) fn move_all_g(&mut self, from: Id<NodeList<GNode>>, to: Id<NodeList<GNode>>) {
        move_all(&mut self.g_nodes, &mut self.g_lists, from, Some(to), |n, l, x, t| {
            move_to_list(n, l, x, t, None);
        });
    }

    /// The loop of `add_identicals(D)` (0x259530, decompiled lines 312 thru 343) on one set g node of "g_sets". Each
    /// member leaves the member list from the head. A free member (+140 is not 0) of a free set goes to the list
    /// "gt". Each other member gets the number minus the number of the set (the integer +48), and goes to the head
    /// of `fixed`. Then "gt" goes reversed into the member list. O(m) in the members.
    ///
    /// The test of the set is `+140 != 0 || being_dragged_directly(set, false)`.
    fn take_fixed_set_members(&mut self, set: Id<GNode>, fixed: Id<NodeList<GNode>>) {
        let members = self.set_members_list(set);
        let gt = self.g_lists.insert(NodeList::new());
        let free_set = self.g_nodes[set].fixed != FixedState::FIXED || self.being_dragged_directly(set, false);
        let number = self.g_nodes[set].number;
        while let Some(m) = self.g_lists[members].head() {
            let target = if self.g_nodes[m].fixed != FixedState::FIXED && free_set {
                gt
            } else {
                self.g_nodes[m].number = number.wrapping_neg();
                fixed
            };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, m, Some(target), None);
        }
        self.move_all_g(gt, members);
        self.g_lists.remove(gt);
    }

    /// `DCM2_between_fixed::restore_set_members(fixed, sets)` (0x257760): each node of `fixed`, from the head, with a
    /// number of 0 or less and a type bit of 0xF047F goes back to the head of the member list of the set of `sets`
    /// with the opposite number, and gets the number 0. Each other node goes to the head of the list
    /// "g_temp-restore-set-members", which goes reversed back into `fixed` at the end. Thus the other nodes keep
    /// their sequence. O(n·s) in the nodes and the sets.
    ///
    /// # Panics
    ///
    /// If no set of `sets` has the number of a member: the original walks the circular list with no end.
    fn restore_set_members(&mut self, fixed: Id<NodeList<GNode>>, sets: Id<NodeList<GNode>>) {
        let temp = self.g_lists.insert(NodeList::new());
        while let Some(g) = self.g_lists[fixed].head() {
            let number = self.g_nodes[g].number;
            let movable = self.geometry(g).type_bit & super::move_to_set::MOVABLE_TYPES != 0;
            if number > 0 || !movable {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(temp), None);
                continue;
            }
            let set = nodes_of(&self.g_nodes, &self.g_lists, sets)
                .into_iter()
                .find(|&s| self.g_nodes[s].number.wrapping_add(number) == 0)
                .expect("restore_set_members (0x257760) finds the set of each member");
            let members = self.set_members_list(set);
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(members), None);
            self.g_nodes[g].number = 0;
        }
        self.move_all_g(temp, fixed);
        self.g_lists.remove(temp);
    }

    /// The stop for step 9 of `partition()` (the midpoint block, decompiled lines 488 to 649). O(n + d).
    ///
    /// The block collects the fixed lines of the unknown list of main (g +140 is 0, type 1). If it has a line, each
    /// MIDPOINT (14) d node of main with two fixed points as g1 and g2 gets the perpendicular bisector of the two
    /// points, if their distance is not less than the linear resolution. Each fixed line that is identical to the
    /// bisector gets a COINCIDENT d node (`make_constraint`, with the flag 2 at +296) in the system dimension list.
    /// Other d nodes and other ends change nothing.
    ///
    /// # Panics
    ///
    /// If main has a fixed line and a MIDPOINT d node between two fixed points: the bisector test and its
    /// `make_constraint` come with task B.4.
    fn assert_no_midpoint_block(&self) {
        let q = &self.partitions[self.main];
        let fixed_kind = |g: Id<GNode>| {
            let node = &self.g_nodes[g];
            (node.fixed == FixedState::FIXED).then_some(self.geometries[node.geometry].kind)
        };
        let fixed_line = nodes_of(&self.g_nodes, &self.g_lists, q.unknown)
            .into_iter()
            .any(|g| fixed_kind(g) == Some(GeometryKind::LINE));
        if !fixed_line {
            return;
        }
        let fixed_points = nodes_of(&self.d_nodes, &self.d_lists, q.dimensions)
            .into_iter()
            .any(|d| {
                self.d_nodes[d].kind == ConstraintKind::MIDPOINT
                    && self.d_nodes[d]
                        .bonds
                        .iter()
                        .all(|&h| fixed_kind(self.bonds[h].g_node) == Some(GeometryKind::POINT))
            });
        assert!(
            !fixed_points,
            "the midpoint block of partition() (0x6ac5a0) with two fixed points comes with task B.4"
        );
    }

    /// Steps 12 and 13 of `partition()`: the start values, the seed loop, and the fixed-node loop. O(n) nodes and
    /// bonds.
    fn number_groups(&mut self) -> Numbers {
        let len = self.partition_list.len();
        let c = i32::try_from(len).expect("the partition count fits in an int");
        let limit = self.globals.max_partition_size;
        let reuse = len.checked_sub(2).map(|i| self.partition_list[i]);
        let (mut k, mut n) = match reuse {
            None => (0, if c > FEW_PARTITIONS { limit } else { 1 }),
            Some(r) => (1, self.list_g_nodes(r)),
        };
        let mut reset_reuse = false;
        let unknown = self.partitions[self.main].unknown;
        // The two loops walk the unknown list of main from the head. No node moves before `move_partitioned`.
        let mut number = |s: &mut Self, group: &Group, split: bool| {
            let m = i32::try_from(group.g.len()).expect("the group count fits in an int");
            (k, n) = next_number(k, n, m, c, limit);
            reset_reuse |= reuse.is_some() && k == 1;
            s.partition_nodes(group, k, split);
        };
        for split in [true, false] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                let node = &self.g_nodes[g];
                if node.walk || (split && node.fixed == FixedState::FIXED) {
                    continue;
                }
                let group = self.fill(g, split);
                number(self, &group, split);
            }
        }
        // The loop of the e node list (+184) is the same as the fixed-node loop.
        if let Some(list) = self.partitions[self.main].equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                if self.e_nodes[e].walk {
                    continue;
                }
                let group = self.fill_from_equation(e);
                number(self, &group, false);
            }
        }
        Numbers {
            count: k,
            reuse,
            reset_reuse,
        }
    }

    /// `DCM2_idimension_system::list_g_nodes(0, null, null, 0)` (0x277c60): the count of the application g nodes of a
    /// partition. O(n) in the g nodes and the members of the sets.
    ///
    /// The walk reads the lists +56 thru +96 (the port keeps the unknown, the resolved, the unresolved, and the
    /// dormant list). `collect_g_list` (0x277980) counts a node that is its own part parent (slot 316), is not a
    /// system node (bit 0 of +492 without bit 1, or slot 57 false; the port reads slot 55), and has no type bit of
    /// 0xA703800 or is an equal size (slot 266) with an application pointer. After each list, `list_g_nodes_in_list`
    /// (0x277b00) counts the member list of each set (the type bits 0x4000380) of that list with the same rule.
    ///
    /// Measured with `gdb` in the `wide` model of the seed 1004 (size 30, the `DCM_evaluate` after `DCM_add_g` of the
    /// free point 48): the reuse partition holds only the part children of the fixed lines 2 and 3, thus its count
    /// is 0, and the point joins it.
    fn list_g_nodes(&self, p: Id<Partition>) -> i32 {
        let counted = |g: Id<GNode>| {
            let node = &self.g_nodes[g];
            let geometry = self.geometry(g);
            let system = if node.flags_492 & 1 != 0 && node.flags_492 & 2 == 0 {
                false
            } else {
                self.system_node(g)
            };
            let sized = node.equal_size.is_some() && !geometry.app.is_null();
            self.part_parent(g) == g && !system && (sized || geometry.type_bit & NOT_GEOMETRY_TYPES == 0)
        };
        let q = &self.partitions[p];
        let mut count = 0_usize;
        for list in [Some(q.unknown), Some(q.resolved), Some(q.unresolved), q.dormant]
            .into_iter()
            .flatten()
        {
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
            count += nodes.iter().filter(|&&g| counted(g)).count();
            for &g in &nodes {
                if self.geometry(g).type_bit & SET_TYPES != 0 && self.g_nodes[g].app_set.is_some() {
                    count += self.set_members(g).into_iter().filter(|&m| counted(m)).count();
                }
            }
        }
        i32::try_from(count).expect("the node count fits in an int")
    }

    /// The flood fill of one group from `seed`: the stack loop of the seed loop, or `fill_stacks` (0x6a7780) of the
    /// fixed-node loop. Each found node gets the walk flag. O(nodes + bonds) of the group.
    ///
    /// `DCM2_g_node_data::associated` (0x6a8cc0, slot 163 of a g node) adds:
    ///
    /// - the v nodes of the origins (g node +240): the d nodes and the r nodes of the application. A d node adds
    ///   its two g nodes and the g nodes of the slots 172 and 173 (`DCM2_d_node::associated`, 0x6a9210): the third
    ///   and the fourth geometry ([`DNode::extra`]). An r node adds its g node (0x6a9480). The hx node of a third
    ///   geometry is not a bond, but the hx constructor (0x61f070) gives the d node to the origins of the geometry.
    /// - the g node at the other end of each bond of the bond list (+168), if slot 55 (`system(false)`) of that g
    ///   node is false. Each g node of the port is an application node. This loop also follows the bonds of a
    ///   between-fixed d node, but that d node is not in the origins. Thus it joins the groups, gets no number, and
    ///   stays in `system_dimension_list` of main.
    ///
    /// With `split`, a split node other than the seed adds nothing (`DCM2_part_associated::hit`). Without it,
    /// `DCM2_all_associated::hit` is always true.
    ///
    /// A public variable (`DCM2_variable_g_node::associated`, 0x6a95c0) adds the d node of its cf node (+528) and
    /// the e node of each cf node of its cf list (+344). A d node with a variable adds the variable (d +128, the last
    /// step of 0x6a9210). An e node (`DCM2_e_node::associated`, 0x6a94f0) adds the g node of each term.
    ///
    /// The order of the walk is that of the original, because the split loop of `partition_nodes` uses it
    /// ([`Self::fill_stack`]).
    fn fill(&mut self, seed: Id<GNode>, split: bool) -> Group {
        let mut group = Group::default();
        self.g_nodes[seed].walk = true;
        let mut walk = Walk {
            g: vec![seed],
            ..Walk::default()
        };
        self.fill_stack(&mut group, &mut walk, Some(seed), split);
        group
    }

    /// The walks of the strategy of the radii of the auto-dimension (`DCM2_autodim_AAO_single_radii_strategy`,
    /// 0x2a6480): `DCM2_all_associated::find_associated(g)` (0x6a80c0) of a `DCM2_part_associated` with the flag of
    /// the strategy, from each node of `seeds` in sequence while `accept` takes it. The flag stays from one walk to
    /// the next, thus a node of an earlier group is not walked again. The result is the count of the accepted seeds.
    /// O(nodes + bonds) of the groups, plus O(n) for the flags.
    ///
    /// `accept(s, g)` gets the flag of `g` as the walk flag. The port uses the walk flag of `partition()` as the flag:
    /// the function keeps the walk flags of each node, clears them for the walks, and puts them back at the end.
    /// `DCM2_part_associated::hit` (0x6a2a30) is the `split` test of [`Self::fill`].
    pub(crate) fn part_associated_walks(
        &mut self,
        seeds: &[Id<GNode>],
        mut accept: impl FnMut(&Self, Id<GNode>) -> bool,
    ) -> usize {
        let kept_g: Vec<(Id<GNode>, bool)> = self.g_nodes.iter().map(|(id, n)| (id, n.walk)).collect();
        let kept_d: Vec<(Id<DNode>, bool)> = self.d_nodes.iter().map(|(id, n)| (id, n.walk)).collect();
        let kept_r: Vec<(Id<RNode>, bool)> = self.r_nodes.iter().map(|(id, n)| (id, n.walk)).collect();
        let kept_e: Vec<(Id<ENode>, bool)> = self.e_nodes.iter().map(|(id, n)| (id, n.walk)).collect();
        let kept_p: Vec<(Id<crate::system::p_node::PNode>, bool)> =
            self.p_nodes.nodes.iter().map(|(id, n)| (id, n.walk)).collect();
        for &(id, _) in &kept_g {
            self.g_nodes[id].walk = false;
        }
        for &(id, _) in &kept_d {
            self.d_nodes[id].walk = false;
        }
        for &(id, _) in &kept_r {
            self.r_nodes[id].walk = false;
        }
        for &(id, _) in &kept_e {
            self.e_nodes[id].walk = false;
        }
        for &(id, _) in &kept_p {
            self.p_nodes.nodes[id].walk = false;
        }
        let mut count = 0;
        for &g in seeds {
            if !accept(self, g) {
                break;
            }
            let _ = self.fill(g, true);
            count += 1;
        }
        for (id, walk) in kept_g {
            self.g_nodes[id].walk = walk;
        }
        for (id, walk) in kept_d {
            self.d_nodes[id].walk = walk;
        }
        for (id, walk) in kept_r {
            self.r_nodes[id].walk = walk;
        }
        for (id, walk) in kept_e {
            self.e_nodes[id].walk = walk;
        }
        for (id, walk) in kept_p {
            self.p_nodes.nodes[id].walk = walk;
        }
        count
    }

    /// `fill_stacks(e)` (0x6a7780) of the loop of the e node list: the flood fill from an e node with no walk flag,
    /// without `split`. O(nodes + bonds) of the group.
    fn fill_from_equation(&mut self, e: Id<ENode>) -> Group {
        let mut group = Group::default();
        let mut walk = Walk::default();
        self.fill_equation(e, &mut group, &mut walk);
        self.fill_stack(&mut group, &mut walk, None, false);
        group
    }

    /// The stack loop of [`Self::fill`] (`fill_stacks`, 0x6a7780, and its inline copy in the seed loop of
    /// `partition()`, decompiled lines 890 thru 1225). O(nodes + bonds) of the group.
    ///
    /// Each round takes the g stack from the top until it is empty, then the v stack, then the p stack. A node that a
    /// round takes can add nodes to each stack. The rounds stop when the three stacks are empty. The walk of a g node
    /// puts its d nodes and its e nodes on the v stack, its p nodes on the p stack, and its neighbours on the g stack.
    ///
    /// Measured with `gdb` in the CAD model of the seed 18394 (size 30), the first `partition()`: the fill from the
    /// point 32 takes the nodes 23, 25, 3, 22, 4, 7, 18, 17, 5, 1, and 2 in this order
    /// (`possible_partition_split_node`, 0x603a50).
    fn fill_stack(&mut self, group: &mut Group, walk: &mut Walk, seed: Option<Id<GNode>>, split: bool) {
        while !(walk.g.is_empty() && walk.v.is_empty() && walk.p.is_empty() && walk.t.is_empty()) {
            while let Some(x) = walk.g.pop() {
                group.g.push(x);
                if split && Some(x) != seed && self.is_split_node(x) {
                    continue;
                }
                self.g_associated(x, group, walk);
            }
            while let Some(v) = walk.v.pop() {
                match v {
                    PendingV::D(d) => self.d_associated(d, walk),
                    PendingV::R(r) => self.r_associated(r, walk),
                    PendingV::E(e) => self.e_associated(e, walk),
                }
            }
            while let Some(p) = walk.p.pop() {
                self.p_associated(p, group, walk);
            }
            // The t stack (0x6a7780, decompiled lines 243 thru 290): slot 163 of each t node, with no `hit` test.
            while let Some(t) = walk.t.pop() {
                group.t.push(t);
                self.t_associated(t, group, walk);
            }
        }
    }

    /// `DCM2_t_node::associated` (slot 163 of `DCM2_t_node` and `DCM2_llt_node`, 0x6a27d0) of the t node `x`. O(b) in
    /// the bonds of `x`.
    ///
    /// 1. A node with a bond (+528): the g stack gets slot 62 (`original`) of the curve (slot 377,
    ///    [`System::t_parametric`]), and the v stack the d node of the bond.
    /// 2. Each bond of the bond list (+168), from the head, whose d node is not a system d node (slot 129 with
    ///    `false`, [`System::d_system`]): the v stack gets the d node, then the g stack gets slot 62 of the curve.
    /// 3. The cf list (+344): the e node of each cf node.
    ///
    /// # Panics
    ///
    /// For a t node with a cf list (step 3, task C.1ml).
    fn t_associated(&mut self, x: Id<GNode>, group: &mut Group, walk: &mut Walk) {
        let curve = self.t_parametric(x).map(|c| self.g_nodes[c].original.unwrap_or(c));
        let bond = self.g_nodes[x].t_node.as_deref().and_then(|t| t.bond);
        if let Some(bond) = bond {
            if let Some(curve) = curve {
                found(&mut self.g_nodes, curve, &mut walk.g);
            }
            self.fill_d_node(self.bonds[bond].d_node, group, walk);
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
            let d = self.bonds[h].d_node;
            if self.d_system(d) {
                continue;
            }
            self.fill_d_node(d, group, walk);
            if let Some(curve) = curve {
                found(&mut self.g_nodes, curve, &mut walk.g);
            }
        }
        assert!(
            self.geometry_term_equation(x).is_none(),
            "the cf list of a t node in DCM2_t_node::associated (0x6a27d0) comes with task C.1ml"
        );
    }

    /// `DCM2_t_d_node::associated` (0x6a9350) of the t d node `d`: for each end, end 0 first, the t node of the end
    /// goes on the t stack and its curve (slot 377) on the g stack, or the g node of the end (+256, +264) goes on the
    /// g stack for an end that is not a t node. Then the variable of the d node (+128). O(1).
    fn t_d_associated(&mut self, d: Id<DNode>, walk: &mut Walk) {
        for h in self.d_nodes[d].bonds {
            let g = self.bonds[h].g_node;
            if self.g_nodes[g].t_node.is_some() {
                if !self.g_nodes[g].walk {
                    self.g_nodes[g].walk = true;
                    walk.t.push(g);
                }
                if let Some(curve) = self.t_parametric(g) {
                    found(&mut self.g_nodes, curve, &mut walk.g);
                }
            } else {
                found(&mut self.g_nodes, g, &mut walk.g);
            }
        }
        if let Some(&v) = self.dimension_variables.get(&d) {
            found(&mut self.g_nodes, v, &mut walk.g);
        }
    }

    /// `DCM2_variable_g_node::associated` (slot 163, 0x6a95c0) of the public variable `x`: only v nodes go on the v
    /// stack. O(k) in the e nodes and the v nodes of `x`.
    ///
    /// 1. The v node of the cf node +528 (the d node or the r node of a dimension variable).
    /// 2. The e node of each cf node of the cf list (+344), from the head. The cf node of step 1 is also in the list,
    ///    and its v node has the walk flag.
    /// 3. The dormant cf list: the port keeps no dormant cf node of a variable.
    /// 4. The v nodes of the origins (+240), as [`Self::fill_origin_v_nodes`]: the d nodes of `DCM_add_dv`.
    /// 5. The spline of the interpolation condition +536 on the g stack: the port makes no interpolation condition
    ///    with a variable.
    ///
    /// The function does not walk the bond list (+168). Thus the g node at the other end of a bond of a d node on the
    /// variable goes on the g stack only through that d node, in the round of the v stack. Measured with `gdb` in the
    /// API model of the seed 3816: in the partition of `DCM_dynamic_evaluate_partitionsg`, the fill of the first group
    /// takes the variable 47, and the spline 85 of its `DCM_add_dv` d node comes after the nodes 24 thru 6 of the
    /// group. The order of the split tests of the fixed lines 3 and 100 follows (refer to [`Self::partition_nodes`]).
    fn variable_associated(&mut self, x: Id<GNode>, group: &mut Group, walk: &mut Walk) {
        let variable = self.g_nodes[x]
            .public_variable
            .as_deref()
            .expect("the node is a public variable");
        let dimension = variable.dimension;
        let equations = variable.equations.clone();
        match dimension {
            Some(VNode::D(d)) => self.fill_d_node(d, group, walk),
            Some(VNode::R(r)) => self.fill_r_node(r, group, walk),
            None => {}
        }
        for e in equations {
            self.fill_equation(e, group, walk);
        }
        self.fill_origin_v_nodes(x, group, walk);
    }

    /// Slot 163 of the g node `x`: `DCM2_g_node_data::associated` (0x6a8cc0), [`Self::variable_associated`]
    /// (0x6a95c0), or the pattern forms (refer to [`Self::pattern_associated`]). O(b) in the bonds and the v nodes of
    /// `x`.
    ///
    /// The g stack gets the pattern nodes of the origins, the offset nodes of the offset list (+192), the g node at the
    /// other end of each bond, and last the references of a pattern node (`DCM2_pattern_node::associated`, 0x6a9120,
    /// runs the function of the node data first) or the parent of an offset node. The v stack gets the d nodes of the origins and the e nodes of the cf lists, the p stack the p
    /// nodes of the list +184, and the t stack the t nodes of the bonds (+80).
    fn g_associated(&mut self, x: Id<GNode>, group: &mut Group, walk: &mut Walk) {
        if self.g_nodes[x].t_node.is_some() {
            self.t_associated(x, group, walk);
            return;
        }
        if self.g_nodes[x].public_variable.is_some() {
            self.variable_associated(x, group, walk);
            return;
        }
        if let Some(set) = self.g_nodes[x].original_set {
            found(&mut self.g_nodes, set, &mut walk.g);
        }
        self.fill_origin_v_nodes(x, group, walk);
        if let Some(e) = self.geometry_term_equation(x) {
            // The cf list (+344) of a geometry holds its g node terms.
            self.fill_equation(e, group, walk);
        }
        self.fill_p_nodes_of_g(x, walk);
        // The t node (+80) of each bond of the bond list (+168), from the head, with no walk flag goes on the t stack
        // (`DCM2_all_associated::add(t)`, slot 6).
        for bond in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
            if let Some(t) = self.bonds[bond].t_node
                && !self.g_nodes[t].walk
            {
                self.g_nodes[t].walk = true;
                walk.t.push(t);
            }
        }
        for i in 0..self.g_nodes[x].app_g_nodes.len() {
            let g = self.g_nodes[x].app_g_nodes[i];
            found(&mut self.g_nodes, g, &mut walk.g);
        }
        // The offset list (+192) from its head: the last offset that the application added comes first.
        for i in (0..self.g_nodes[x].offsets.len()).rev() {
            let g = self.g_nodes[x].offsets[i];
            found(&mut self.g_nodes, g, &mut walk.g);
        }
        for bond in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
            if let Some(pair) = self.bonds[bond].pair {
                found(&mut self.g_nodes, self.bonds[pair].g_node, &mut walk.g);
            }
        }
        let references = self.pattern_associated(x);
        let origins = self.g_nodes[x].app_g_nodes.len();
        for &g in &references[origins..] {
            found(&mut self.g_nodes, g, &mut walk.g);
        }
        // `DCM2_offset_g_node_data::associated` (0x6a9160): the base function, then the parent (+32).
        if let Some(parent) = self.g_nodes[x].offset_parent {
            found(&mut self.g_nodes, parent, &mut walk.g);
        }
        // `DCM2_set_g_node::associated` (0x6a91a0): the application members (+552) after the node data.
        if let Some(data) = self.g_nodes[x].app_set.as_deref() {
            for m in data.app_members.clone() {
                found(&mut self.g_nodes, m, &mut walk.g);
            }
        }
    }

    /// The first loop of `DCM2_g_node_data::associated` (0x6a8cc0): each v node of the origins (+240) with no walk flag
    /// goes on the v stack. The original keeps the d nodes and the r nodes in one vector in the order of the adds,
    /// which is the order of the creation numbers (refer to [`GNode::app_r_nodes`]). O(k) in the v nodes of `x`, plus
    /// O(k log k) for a node with r nodes.
    fn fill_origin_v_nodes(&mut self, x: Id<GNode>, group: &mut Group, walk: &mut Walk) {
        let node = &self.g_nodes[x];
        if node.app_r_nodes.is_empty() {
            for i in 0..self.g_nodes[x].app_d_nodes.len() {
                let d = self.g_nodes[x].app_d_nodes[i];
                self.fill_d_node(d, group, walk);
            }
            return;
        }
        let mut origins: Vec<(i32, VNode)> = node
            .app_d_nodes
            .iter()
            .map(|&d| (self.d_nodes[d].creation_number, VNode::D(d)))
            .chain(
                node.app_r_nodes
                    .iter()
                    .map(|&r| (self.r_nodes[r].creation_number, VNode::R(r))),
            )
            .collect();
        origins.sort_by_key(|&(number, _)| number);
        for (_, v) in origins {
            match v {
                VNode::D(d) => self.fill_d_node(d, group, walk),
                VNode::R(r) => self.fill_r_node(r, group, walk),
            }
        }
    }

    /// The add of an r node to the v stack (`DCM2_all_associated::add(v)`, 0x6a3a70): an r node with no walk flag gets
    /// it. O(1).
    fn fill_r_node(&mut self, r: Id<RNode>, group: &mut Group, walk: &mut Walk) {
        if self.r_nodes[r].walk {
            return;
        }
        self.r_nodes[r].walk = true;
        group.r.push(r);
        walk.v.push(PendingV::R(r));
    }

    /// `DCM2_r_node::associated` (0x6a9480) of an r node of the v stack: its g node (+240, whose slot 62,
    /// `DCM2_g_node::original`, gives the node itself for an application geometry), then the variable of the r node
    /// (+128) go on the g stack. O(1).
    fn r_associated(&mut self, r: Id<RNode>, walk: &mut Walk) {
        found(&mut self.g_nodes, self.r_nodes[r].g_node, &mut walk.g);
        if let Some(v) = self.r_nodes[r].variable {
            found(&mut self.g_nodes, v, &mut walk.g);
        }
    }

    /// The add of a d node to the v stack (`DCM2_all_associated::add(v)`, 0x6a3a70): a d node with no walk flag gets
    /// it. O(1).
    fn fill_d_node(&mut self, d: Id<DNode>, group: &mut Group, walk: &mut Walk) {
        if self.d_nodes[d].walk {
            return;
        }
        self.d_nodes[d].walk = true;
        group.d.push(d);
        walk.v.push(PendingV::D(d));
    }

    /// `DCM2_d_node::associated` (0x6a9210) of a d node of the v stack: the two ends, the third and the fourth
    /// geometry ([`DNode::extra`]), and the variable of the d node go on the g stack. O(1).
    fn d_associated(&mut self, d: Id<DNode>, walk: &mut Walk) {
        if self.d_nodes[d].t_d.is_some() {
            self.t_d_associated(d, walk);
            return;
        }
        for h in self.d_nodes[d].bonds {
            found(&mut self.g_nodes, self.bonds[h].g_node, &mut walk.g);
        }
        for g in self.d_nodes[d].extra.into_iter().flatten() {
            found(&mut self.g_nodes, g, &mut walk.g);
        }
        if let Some(&v) = self.dimension_variables.get(&d) {
            found(&mut self.g_nodes, v, &mut walk.g);
        }
        // Slot 118 of an EQUAL_PARAMETER d node (0x6a9310) also adds the two geometries +312 and +320.
        if let Some(equal) = self.p_nodes.equal_parameters.get(&d).copied() {
            for g in equal.geometries {
                found(&mut self.g_nodes, g, &mut walk.g);
            }
        }
    }

    /// The add of an e node to the v stack: an e node with no walk flag gets it. O(1).
    fn fill_equation(&mut self, e: Id<ENode>, group: &mut Group, walk: &mut Walk) {
        if self.e_nodes[e].walk {
            return;
        }
        self.e_nodes[e].walk = true;
        group.e.push(e);
        walk.v.push(PendingV::E(e));
    }

    /// `DCM2_e_node::associated` (0x6a94f0) of an e node of the v stack: the g node of each term, the newest term
    /// first, then the p node of each p node term (the stack +248, module `p_nodes`). O(t) in the terms.
    fn e_associated(&mut self, e: Id<ENode>, walk: &mut Walk) {
        for i in 0..self.e_nodes[e].terms.len() {
            found(&mut self.g_nodes, self.e_nodes[e].terms[i].variable, &mut walk.g);
        }
        self.fill_p_terms_of_e(e, walk);
    }

    /// `DCM2_g_node_util::possible_partition_split_node` (0x603a50): a fixed line in no set (`my_set(false)`), with no
    /// cf list (+344), and with no active bond to a d node of type 15 or 24. The walk reads only the first c bonds of
    /// the bond list (+168), with c the active count (+16): a passive bond does not count. O(bonds).
    ///
    /// Measured with `gdb` in the feat model of the seed 3005 (with t nodes): the fill of the group of the fixed line
    /// 2 tests the nodes 58, 57, and 2, and does not walk through the line 2 to the fixed line 43.
    fn is_split_node(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        self.geometries[node.geometry].kind == GeometryKind::LINE
            && node.fixed == FixedState::FIXED
            && self.my_set(g).is_none()
            && self.geometry_term_equation(g).is_none()
            && self
                .active_bonds(g)
                .into_iter()
                .all(|h| !matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 15 | 24))
    }

    /// `DCM2_idim_sys_manager::partition_nodes(group, k, split)` (0x6ab700): each node of the group gets the number
    /// `k` (+48). With `split`, each split node of the g stack, in the order of the walk of the fill (the first node
    /// that the fill took from its stack first), with a relation to a node of a different number gets a part child
    /// (module `part_child`). O(group).
    ///
    /// The scenario `k3b_shared_fixed_line` measures the result: the refresh of `re_evaluate` reads the line, the point
    /// 3, and dv(11) in P1, then only the point 2 and dv(10) in P2.
    ///
    /// Measured with `gdb` in the CAD model of the seed 89 (size 30), the second `partition()`: the fill of the first
    /// group tests the fixed nodes 1, 3, and 2 in this order (`possible_partition_split_node`, 0x603a50), and the
    /// split loop tests them in the same order. The between-fixed bonds join the lines 2 and 3, thus the order
    /// matters: the line 3 keeps its number because the line 2 still has the number of the group, and then only the
    /// line 2 gets a part child.
    fn partition_nodes(&mut self, group: &Group, k: i32, split: bool) {
        for &g in group.g.iter().chain(&group.t) {
            self.g_nodes[g].number = k;
        }
        for &d in &group.d {
            self.d_nodes[d].number = k;
        }
        for &r in &group.r {
            self.r_nodes[r].number = k;
        }
        for &e in &group.e {
            self.e_nodes[e].number = k;
        }
        if !split {
            return;
        }
        for &g in &group.g {
            if self.is_split_node(g) {
                self.split_shared_node(g, k);
            }
        }
    }

    /// `DCM2_idimension_system::move_partitioned(array, flag)` (0x63c190) for the lists of the port: the unknown
    /// list (0x72d920), then the d node list (0x72e290), then the radius list (`DCM2_r_node_list::move_partitioned`,
    /// 0x72efa0), then the e node list (0x72f570). Each node of main, from the head to the tail that the walk read at
    /// its start, goes to the tail of the same list of the partition of its number. The number becomes 0, and the
    /// walk flag goes. Thus each new list keeps the order of main. O(n).
    ///
    /// # Panics
    ///
    /// If a node has no number in `1..=array.len()`. The original reads `array[n − 1]` with no test.
    fn move_partitioned(&mut self, array: &[Id<Partition>]) {
        let index = |n: i32| {
            usize::try_from(n)
                .ok()
                .filter(|&n| (1..=array.len()).contains(&n))
                .map(|n| n - 1)
                .unwrap_or_else(|| panic!("a node of main has the number {n}, which no partition has"))
        };
        // `partition()` writes the number of the d node of each f node into the f node (+48 of +56, the decompiled
        // line 1913) before the moves. The d loop takes the numbers of the d nodes.
        let flips: Vec<_> = self.partitions[self.main]
            .flips
            .iter()
            .map(|&f| (f, self.d_nodes[self.f_nodes[f].d].number))
            .collect();
        let unknown = self.partitions[self.main].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            let node = &mut self.g_nodes[g];
            let n = std::mem::take(&mut node.number);
            node.walk = false;
            let target = self.partitions[array[index(n)]].unknown;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
            move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
            // The walk flag is a `DCM2_flag` of the original, which its destructor takes from each flagged node: also
            // from the members of a set, which are in no list of main.
            if self.g_nodes[g].app_set.is_some() {
                for m in self.set_members(g) {
                    self.g_nodes[m].walk = false;
                }
            }
        }
        let dimensions = self.partitions[self.main].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            let node = &mut self.d_nodes[d];
            let n = std::mem::take(&mut node.number);
            node.walk = false;
            let target = self.partitions[array[index(n)]].dimensions;
            move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(target), None);
            move_to_tail(&mut self.d_nodes, &mut self.d_lists, d);
        }
        if let Some(radii) = self.partitions[self.main].radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                let n = std::mem::take(&mut node.number);
                node.walk = false;
                let target = self.radius_list(array[index(n)]);
                move_to_list(&mut self.r_nodes, &mut self.r_lists, r, Some(target), None);
                move_to_tail(&mut self.r_nodes, &mut self.r_lists, r);
            }
        }
        self.move_partitioned_e(array);
        // `DCM2_f_node_list::move_partitioned` (0x72f740): each f node, from the head, goes to the tail of the f node
        // list of the partition of its number.
        self.partitions[self.main].flips.clear();
        for (f, n) in flips {
            self.partitions[array[index(n)]].flips.push(f);
        }
    }

    /// A new partition (constructor 0x63ed40) in the manager list: an insert at the head if main is the head, else
    /// an insert before main. The two cases put the partition at the position of main. O(1) amortized.
    pub(super) fn new_partition(&mut self) -> Id<Partition> {
        let p = self.new_unlisted_partition();
        let at = self
            .partition_list
            .iter()
            .position(|&x| x == self.main)
            .expect("the main partition is in the manager list");
        self.partition_list.insert(at, p);
        p
    }

    /// A new partition (constructor 0x63ed40) that is not in the manager list: the second partition of a
    /// `DCM2_ds_data` (`add_solver`, 0x3526c0) and the base of [`Self::new_partition`]. The owner maps get its lists.
    /// O(1) amortized.
    pub(crate) fn new_unlisted_partition(&mut self) -> Id<Partition> {
        let p = self
            .partitions
            .insert(Partition::new(&mut self.g_lists, &mut self.d_lists));
        // The constructor of `DCM2_deduce` (0x34c7f0) reads option 10300.
        let level = self.globals.options.get(10300);
        self.partitions[p].deduce = super::deduce::DeduceState::new(level);
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.owner.insert(list, p);
        }
        for list in [
            q.dimensions,
            q.system_dimensions,
            q.pre_res_dimensions,
            q.pre_res_system_dimensions,
            q.auto_dimensions,
        ] {
            self.d_owner.insert(list, p);
        }
        p
    }

    /// `DCM2_idim_sys_manager::safe_delete(P)` (0x68b700): P leaves the repartition stack (`remove_from_stack` of
    /// manager +1128, the stack object of +2152) and the manager list, then the destructor runs. O(n) partitions.
    ///
    /// # Panics
    ///
    /// If P is main or if a list of P holds a node: the callers move all nodes first.
    pub(crate) fn safe_delete(&mut self, p: Id<Partition>) {
        assert!(p != self.main, "safe_delete of the main partition");
        self.repartition.retain(|&q| q != p);
        self.partition_list.retain(|&q| q != p);
        self.drop_type_classes(p);
        // The destructor (0x641d90) starts with `reset(1, 0, 1, 0)`, which erases the f nodes.
        self.erase_flips(p);
        let q = self.partitions.remove(p).expect("a partition of the manager list");
        for list in [q.unknown, q.resolved, q.unresolved] {
            assert!(self.g_lists[list].is_empty(), "safe_delete of a partition with g nodes");
            self.owner.remove(&list);
            self.g_lists.remove(list);
        }
        for list in [q.dimensions, q.system_dimensions, q.auto_dimensions] {
            assert!(self.d_lists[list].is_empty(), "safe_delete of a partition with d nodes");
            self.d_owner.remove(&list);
            self.d_lists.remove(list);
        }
        if let Some(list) = q.radii {
            assert!(self.r_lists[list].is_empty(), "safe_delete of a partition with r nodes");
            self.r_lists.remove(list);
        }
        if let Some(list) = q.dormant {
            // `move_nodes` (0x63c0d0) does not move the dormant list (+96). The destructor of the partition (slot 1,
            // 0x641d90) runs `erase_all` (0x630fb0), whose last list is the dormant list: each dormant node goes with
            // its `erased_node`, from the head, after the d nodes of its bonds. The other lists are empty here.
            while let Some(g) = self.g_lists[list].head() {
                self.erase_dormant_g_node(g);
            }
            self.owner.remove(&list);
            self.g_lists.remove(list);
        }
        self.delete_e_list(q.equations);
    }

    /// `DCM2_idimension_system::move_nodes(P, T)` (0x63c0d0) for the lists of the port: the unknown list
    /// (`DCM2_ds_g_node_list::move_nodes`, 0x724c10), then the d node list (`DCM2_node_list::move_nodes`,
    /// 0x730160), then the radius list (+160, the same list function), then the e node list (+184). Each node goes to
    /// the tail of the list of T, in the order of P. The resolved and the unresolved lists do not move. O(n).
    pub(crate) fn move_nodes(&mut self, from: Id<Partition>, to: Id<Partition>) {
        if from == to {
            return;
        }
        let (source, target) = (self.partitions[from].unknown, self.partitions[to].unknown);
        for g in nodes_of(&self.g_nodes, &self.g_lists, source) {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
            move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
        }
        let (source, target) = (self.partitions[from].dimensions, self.partitions[to].dimensions);
        for d in nodes_of(&self.d_nodes, &self.d_lists, source) {
            move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(target), None);
            move_to_tail(&mut self.d_nodes, &mut self.d_lists, d);
        }
        let radii = self.partitions[from]
            .radii
            .map(|source| nodes_of(&self.r_nodes, &self.r_lists, source))
            .unwrap_or_default();
        if !radii.is_empty() {
            let target = self.radius_list(to);
            for r in radii {
                move_to_list(&mut self.r_nodes, &mut self.r_lists, r, Some(target), None);
                move_to_tail(&mut self.r_nodes, &mut self.r_lists, r);
            }
        }
        self.move_e_nodes(from, to);
        // The f node list (+208): each node goes to the tail, in the order of the list.
        let flips = std::mem::take(&mut self.partitions[from].flips);
        self.partitions[to].flips.extend(flips);
    }

    /// `DCM2_idim_sys_manager::merge(A, B, null, null, null)` (0x6a6ed0, notes section 111.3): the partition T of
    /// the two, with the nodes of the other one at the tail of each list. T goes on the repartition stack unless
    /// it is main. O(n).
    pub(crate) fn merge(&mut self, a: Id<Partition>, b: Id<Partition>) -> Id<Partition> {
        if !self.partitioned {
            return a;
        }
        let (t, o) = if self.main == b { (b, a) } else { (a, b) };
        if t == o {
            return t;
        }
        self.reset_with_clean_up(t);
        self.reset_partition(o, true);
        self.move_nodes(o, t);
        self.safe_delete(o);
        self.undo_splits(t);
        self.set_requires_partitioning(t);
        t
    }

    /// `DCM2_idimension_system::reset(false, true, true, false)` (0x641bd0): the reset of T in `merge` (0x6a6ed0,
    /// the decompiled line 99) and of main in step 17 of `partition()` (0x6ac5a0, the decompiled line 1999). With
    /// the second argument, `clean_up_nodes` (0x640850) always runs. O(n) in the nodes.
    pub(crate) fn reset_with_clean_up(&mut self, p: Id<Partition>) {
        self.reset_with(p, false, true, true, false);
    }

    /// Return the partition of a d node: slot 28 through the owner of its list (`d_owner`).
    ///
    /// # Panics
    ///
    /// If the node is in no list of a partition.
    #[must_use]
    pub fn partition_of_d(&self, d: Id<DNode>) -> Id<Partition> {
        let list = self.d_nodes[d]
            .links
            .list_field()
            .expect("an application d node is in a list");
        *self
            .d_owner
            .get(&list)
            .expect("each d node list belongs to a partition")
    }
}

/// The result of the loops of `partition()`.
struct Numbers {
    /// The count of the numbers (k at the end)
    count: i32,
    /// The partition that number 1 uses: `main.prev`, if it is not main
    reuse: Option<Id<Partition>>,
    /// A group got number 1 while `reuse` is set: the reuse partition resets
    reset_reuse: bool,
}

mod between_fixed;
pub(crate) use between_fixed::measured_alignment;
mod e_list;
pub(crate) mod identicals;
mod identity;
pub mod measures;
mod p_nodes;
pub mod part_child;
#[cfg(test)]
mod tests;
