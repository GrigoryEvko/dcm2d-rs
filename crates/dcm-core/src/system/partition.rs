//! The partitions of a system: `DCM2_idim_sys_manager::partition()` (0x6ac5a0), `merge` (0x6a6ed0), and their
//! list moves (notes sections 110.3, 120, and 121).
//!
//! A new node goes into the main partition. `partition()` divides the main partition into its connected groups
//! before each solve, and `merge` puts two partitions together when `add_d` connects them. The order of each list
//! operation is the order of the original, because the lists give the order of the callbacks.
//!
//! The port has no part child, no set, no equation node, and no f node. The steps of the original for them
//! (`undo_splits`, `prune_identity`, the set members, and the lists +160 thru +208) change nothing for the slice.

use dcm_frustum::app::Application;

use super::nodes::{DNode, FixedState, GNode, RNode};
use super::{Partition, System};
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_all, move_to_head, move_to_list, move_to_tail, nodes_of};

/// The partition count of the number rule: with more partitions, the size limit applies (0x6adc68 thru 0x6adc97).
const FEW_PARTITIONS: i32 = 11;
/// The type bits of a set geometry (0x4000380).
const SET_TYPES: u32 = 0x0400_0380;
/// The type bits of a node that is not a geometry (0xA703800).
const NOT_GEOMETRY_TYPES: u32 = 0x0A70_3800;
/// The tolerance factor of the identity stop of [`System::add_identicals`]. The stop must occur for each pair that
/// the original can find identical, thus the tolerances are 1000 times the resolutions.
const IDENTITY_MARGIN: f64 = 1000.0;

/// One group of `partition()`: the g nodes and the v nodes of one flood fill (the stacks of `DCM2_all_associated`).
#[derive(Debug, Default)]
struct Group {
    /// The g nodes. Their count is m of the number rule.
    g: Vec<Id<GNode>>,
    /// The d nodes of the application (the v stack)
    d: Vec<Id<DNode>>,
    /// The r nodes of the application (the v stack)
    r: Vec<Id<RNode>>,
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

/// Return `true` if two fixed geometries can be identical for `DCM2_identity_finder::stack_identical`: the same
/// type, and the values agree to 1000 times the resolutions.
fn may_be_identical(a: GeometryValue, b: GeometryValue, linear: f64, angular: f64) -> bool {
    let (tol, angle) = (IDENTITY_MARGIN * linear, IDENTITY_MARGIN * angular);
    match (a, b) {
        (GeometryValue::Point { position: p }, GeometryValue::Point { position: q }) => (p - q).length() <= tol,
        (GeometryValue::Line { point: p, direction: u }, GeometryValue::Line { point: q, direction: v }) => {
            let w = q - p;
            (u.x * v.y - u.y * v.x).abs() <= angle && (u.x * w.y - u.y * w.x).abs() <= tol
        }
        (GeometryValue::Circle { centre: p, radius: r }, GeometryValue::Circle { centre: q, radius: s }) => {
            (p - q).length() <= tol && (r - s).abs() <= tol
        }
        _ => false,
    }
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
    /// 3. The reset of main, then each partition of the repartition stack, from the top, goes back into main.
    /// 4. `add_identicals` puts the fixed geometries at the head of the unknown list of main (notes 120.1), and
    ///    the other between-fixed steps put the fixed circles first, then the lines, then the points.
    /// 5. The abort test with option 10040 (a callback, if the option is on).
    /// 6. The seed loop and the fixed-node loop give the groups their numbers (notes 120.3 and 120.4).
    /// 7. The partitions of the numbers: number 1 uses `main.prev` if it is not main. Each other number gets a
    ///    new partition just before main. Then `move_partitioned` moves the nodes (notes 120.5).
    ///
    /// # Panics
    ///
    /// For the cases that the port does not have, with the task that ports them: a reset of a solved partition
    /// (task S.4), a set (task B.5), a symmetric constraint with a fixed line (task B.4), two fixed geometries
    /// that can be identical, a parallel, concentric, or identity relation between two fixed geometries, a fixed
    /// line that two groups share (a part child), and two fixed geometries in two groups (the between-fixed
    /// constraints). The last four are open items of task K.3.
    pub(crate) fn partition(&mut self) -> bool {
        self.partitioned = true;
        let main = self.main;
        if self.repartition.is_empty() && self.is_empty_partition(main) {
            return false;
        }
        self.reset_partition(main, true);
        while let Some(p) = self.repartition.pop() {
            self.reset_partition(p, true);
            self.move_nodes(p, main);
            self.safe_delete(p);
        }
        let fixed = self.add_identicals();
        self.between_fixed_order(&fixed);
        self.assert_no_symmetric_block();
        if self.user_abort(false) {
            return true;
        }
        let numbers = self.number_groups();
        self.check_fixed_groups(&fixed);
        if numbers.count == 0 {
            return true;
        }
        let mut array = Vec::with_capacity(usize::try_from(numbers.count).unwrap_or(0));
        match numbers.reuse {
            Some(r) => {
                array.push(r);
                if numbers.reset_reuse {
                    self.reset_partition(r, true);
                }
            }
            None => array.push(self.new_partition()),
        }
        for _ in 1..numbers.count {
            array.push(self.new_partition());
        }
        self.move_partitioned(&array);
        true
    }

    /// `DCM2_idimension_system::empty` (0x63c270) for the lists of the port: no g node, no d node, and no r node.
    fn is_empty_partition(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        [q.unknown, q.resolved, q.unresolved]
            .iter()
            .all(|&list| self.g_lists[list].is_empty())
            && self.d_lists[q.dimensions].is_empty()
            && q.radii.is_none_or(|list| self.r_lists[list].is_empty())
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

    /// `DCM2_between_fixed::add_identicals(main +144)` (0x259530) for the slice: the fixed geometries go to the
    /// head of the unknown list of main, and each group keeps its order (notes section 120.1). The result is the
    /// list of the fixed geometries in the order of main. O(n) nodes, plus O(f²) pairs of fixed geometries.
    ///
    /// `add_identicals(g_fixed)` (0x259230) keeps the order when no pair is identical: its pop (0x5009b0) is LIFO,
    /// and each pop goes to the head of the list.
    ///
    /// # Panics
    ///
    /// For a set (task B.5), for a fixed node that is not a geometry (slot 267 is not read), and for the fixed
    /// geometries of [`Self::assert_no_fixed_relation`].
    fn add_identicals(&mut self) -> Vec<Id<GNode>> {
        let unknown = self.partitions[self.main].unknown;
        if self.g_lists[unknown].is_empty() {
            return Vec::new();
        }
        let temp = self.g_lists.insert(NodeList::new());
        let fixed = self.g_lists.insert(NodeList::new());
        let mut counter = 1;
        while let Some(g) = self.g_lists[unknown].head() {
            let node = &mut self.g_nodes[g];
            node.number = counter;
            counter += 1;
            let bits = node.geometry.type_bit;
            assert!(
                bits & SET_TYPES == 0,
                "the set members of add_identicals come with task B.5"
            );
            let is_fixed = node.fixed == FixedState::FIXED;
            assert!(
                !(is_fixed && (bits & NOT_GEOMETRY_TYPES != 0 || node.geometry.kind.0 == 26)),
                "a fixed node that is not a geometry needs slot 267 of add_identicals (0x259530): not ported"
            );
            // No drag: `being_dragged_directly` is false, and `use_t_nodes` is false.
            let target = if is_fixed { fixed } else { temp };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
        }
        // The two bulk moves (`DCM2_node_list::move_to_list`, 0x730b20): each list goes reversed to the head.
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            temp,
            Some(unknown),
            |n, l, x, t| {
                move_to_list(n, l, x, t, None);
            },
        );
        let mut fixed_nodes = nodes_of(&self.g_nodes, &self.g_lists, fixed);
        self.assert_no_fixed_relation(&fixed_nodes);
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            fixed,
            Some(unknown),
            |n, l, x, t| {
                move_to_list(n, l, x, t, None);
            },
        );
        // `reset_int(main.unknown)`
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            self.g_nodes[g].number = 0;
        }
        self.g_lists.remove(temp);
        self.g_lists.remove(fixed);
        // The list "g_fixed" holds the fixed nodes in the reverse order of main.
        fixed_nodes.reverse();
        fixed_nodes
    }

    /// The order that `add_simple_constraints` (0x263370), `add_equivalents` (0x25d930), and
    /// `add_equivalents_to_sets` (0x2585d0) give to the fixed geometries at the head of main: the circles, then the
    /// lines, then the points, each in the order of main. Then the other nodes, which keep their order. O(f).
    ///
    /// The trace of the list moves, when no relation exists between two fixed geometries:
    ///
    /// - `add_simple_constraints` moves no g node to a different position.
    /// - `add_equivalents`: the list "g_fixed" holds the reverse of the fixed nodes. `add_concentrics` (0x25d4a0)
    ///   gives [not concentric] ++ [points] ++ [other concentric], and `add_angular_constraints` (0x259ec0) gives
    ///   [not angular] ++ [angular]. The bulk move to main reverses the list.
    /// - `add_equivalents_to_sets`: `add_set_equal_radii` (0x257fa0) gives [not circles] ++ [circles] on the
    ///   reverse of the fixed nodes, and the bulk move to main reverses it again.
    ///
    /// The port does the result with one `move_to_head` for each fixed node: no callback occurs between the moves
    /// of the original. Measured in `o4_angle_lines` (the line 1 before the point 4), in run f of the notes (the line
    /// 5 before the point 1), and in `o4_not_consistent` (two points in the order of main). No run measures a
    /// fixed circle.
    ///
    /// # Panics
    ///
    /// For a fixed geometry that is not a point, a line, or a circle: the code gives a rank for the other types,
    /// but no run measures it.
    fn between_fixed_order(&mut self, fixed: &[Id<GNode>]) {
        let rank = |kind: GeometryKind| match kind {
            GeometryKind::CIRCLE => 0,
            GeometryKind::LINE => 1,
            GeometryKind::POINT => 2,
            other => panic!(
                "the between-fixed order of a fixed geometry of type {} is not ported: task K.3",
                other.0
            ),
        };
        let mut target = fixed.to_vec();
        // A stable sort: each type keeps the order of main.
        target.sort_by_key(|&g| rank(self.g_nodes[g].geometry.kind));
        for &g in target.iter().rev() {
            move_to_head(&mut self.g_nodes, &mut self.g_lists, g);
        }
    }

    /// The stops for a relation between two fixed geometries (O(f²) pairs and their bonds). A relation changes the
    /// order of [`Self::between_fixed_order`], or makes a between-fixed d node:
    ///
    /// - `add_identicals(g_fixed)` (0x259230): two identical geometries.
    /// - The test of "gfil" in `add_equivalents` (0x25de1a): a d node with the identity bit (`set_identity`, a
    ///   coincidence of two geometries of the same class) between two fixed geometries.
    /// - `add_concentrics` (0x25ce40): a point at the centre of a circle, or two concentric circles.
    /// - `add_angular_constraints` (0x259ec0): two parallel lines.
    ///
    /// The tests use 1000 times the resolutions, thus they stop for each pair that the original can find.
    fn assert_no_fixed_relation(&self, fixed: &[Id<GNode>]) {
        let r = &self.globals.resolutions;
        let (tol, angle) = (IDENTITY_MARGIN * r.linear, IDENTITY_MARGIN * r.angular);
        for (i, &a) in fixed.iter().enumerate() {
            for &b in &fixed[i + 1..] {
                let (ga, gb) = (&self.g_nodes[a].geometry, &self.g_nodes[b].geometry);
                let (Some(x), Some(y)) = (ga.cached, gb.cached) else {
                    panic!("a fixed geometry with no cached value in partition() is not ported: task K.3");
                };
                assert!(
                    !may_be_identical(x, y, r.linear, r.angular),
                    "two identical fixed geometries (add_identicals of a g node list, 0x259230) are not ported: task K.3"
                );
                let centre = |v: GeometryValue| match v {
                    GeometryValue::Point { position } => Some(position),
                    GeometryValue::Circle { centre, .. } => Some(centre),
                    GeometryValue::Line { .. } => None,
                };
                let relation = match (x, y) {
                    (GeometryValue::Line { direction: u, .. }, GeometryValue::Line { direction: v, .. }) => {
                        (u.x * v.y - u.y * v.x).abs() <= angle
                    }
                    _ => match (centre(x), centre(y)) {
                        (Some(p), Some(q)) => (p - q).length() <= tol,
                        _ => false,
                    },
                };
                assert!(
                    !relation,
                    "two parallel or concentric fixed geometries change the between-fixed order: not ported (task K.3)"
                );
            }
        }
        for &g in fixed {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = &self.d_nodes[self.bonds[h].d_node];
                let other = d.bonds.iter().map(|&e| self.bonds[e].g_node).find(|&o| o != g);
                let other_fixed = other.is_some_and(|o| self.g_nodes[o].fixed == FixedState::FIXED);
                assert!(
                    !(d.flags & 1 != 0 && other_fixed),
                    "an identity constraint between two fixed geometries changes the between-fixed order: not ported (task K.3)"
                );
            }
        }
    }

    /// The stop for step 9 of `partition()` (the symmetric block): a fixed line in main and a d node of type 14.
    fn assert_no_symmetric_block(&self) {
        let q = &self.partitions[self.main];
        let fixed_line = nodes_of(&self.g_nodes, &self.g_lists, q.unknown).into_iter().any(|g| {
            let node = &self.g_nodes[g];
            node.fixed == FixedState::FIXED && node.geometry.kind == GeometryKind::LINE
        });
        let symmetric = nodes_of(&self.d_nodes, &self.d_lists, q.dimensions)
            .into_iter()
            .any(|d| self.d_nodes[d].kind.0 == 14);
        assert!(
            !(fixed_line && symmetric),
            "the symmetric block of partition() comes with task B.4"
        );
    }

    /// The stop for the between-fixed d nodes: they connect fixed geometries, thus they can join two groups. The
    /// port does not make them, thus it stops if the fixed geometries have more than one number. O(f).
    fn check_fixed_groups(&self, fixed: &[Id<GNode>]) {
        let mut numbers = fixed.iter().map(|&g| self.g_nodes[g].number);
        if let Some(first) = numbers.next() {
            assert!(
                numbers.all(|k| k == first),
                "two fixed geometries in two groups need the between-fixed constraints of partition(): task K.3"
            );
        }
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
        for split in [true, false] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                let node = &self.g_nodes[g];
                if node.walk || (split && node.fixed == FixedState::FIXED) {
                    continue;
                }
                let group = self.fill(g, split);
                let m = i32::try_from(group.g.len()).expect("the group count fits in an int");
                (k, n) = next_number(k, n, m, c, limit);
                reset_reuse |= reuse.is_some() && k == 1;
                self.partition_nodes(&group, k, split);
            }
        }
        Numbers {
            count: k,
            reuse,
            reset_reuse,
        }
    }

    /// `DCM2_idimension_system::list_g_nodes(0, null, null, 0)`: the count of the g nodes of a partition. O(n).
    fn list_g_nodes(&self, p: Id<Partition>) -> i32 {
        let q = &self.partitions[p];
        let count: usize = [q.unknown, q.resolved, q.unresolved]
            .iter()
            .map(|&list| nodes_of(&self.g_nodes, &self.g_lists, list).len())
            .sum();
        i32::try_from(count).expect("the node count fits in an int")
    }

    /// The flood fill of one group from `seed`: the stack loop of the seed loop, or `fill_stacks` (0x6a7780) of the
    /// fixed-node loop. Each found node gets the walk flag. O(nodes + bonds) of the group.
    ///
    /// `DCM2_g_node_data::associated` (0x6a8cc0, slot 163 of a g node) adds:
    ///
    /// - the v nodes of the origins (g node +240): the d nodes and the r nodes of the application. A d node adds
    ///   its two g nodes (`DCM2_d_node::associated`, 0x6a9210), and an r node adds its g node (0x6a9480).
    /// - the g node at the other end of each bond of the bond list (+168), if slot 55 (`system(false)`) of that g
    ///   node is false. Each g node of the port is an application node. This loop also follows the bonds of a
    ///   between-fixed d node, but that d node is not in the origins. Thus it joins the groups, gets no number, and
    ///   stays in `system_dimension_list` of main.
    ///
    /// With `split`, a split node other than the seed adds nothing (`DCM2_part_associated::hit`). Without it,
    /// `DCM2_all_associated::hit` is always true. The order of the fill has no effect: only the members and their
    /// count do.
    fn fill(&mut self, seed: Id<GNode>, split: bool) -> Group {
        let mut group = Group::default();
        self.g_nodes[seed].walk = true;
        let mut stack = vec![seed];
        /// `DCM2_all_associated::add(g)` (0x6a3cf0): a g node with no walk flag gets it and goes on the stack.
        fn found(nodes: &mut Arena<GNode>, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
            if !nodes[g].walk {
                nodes[g].walk = true;
                stack.push(g);
            }
        }
        while let Some(x) = stack.pop() {
            group.g.push(x);
            if split && x != seed && self.is_split_node(x) {
                continue;
            }
            for i in 0..self.g_nodes[x].app_d_nodes.len() {
                let d = self.g_nodes[x].app_d_nodes[i];
                if self.d_nodes[d].walk {
                    continue;
                }
                self.d_nodes[d].walk = true;
                group.d.push(d);
                for h in self.d_nodes[d].bonds {
                    found(&mut self.g_nodes, self.bonds[h].g_node, &mut stack);
                }
            }
            for i in 0..self.g_nodes[x].app_r_nodes.len() {
                let r = self.g_nodes[x].app_r_nodes[i];
                if !self.r_nodes[r].walk {
                    self.r_nodes[r].walk = true;
                    group.r.push(r);
                }
            }
            for bond in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if let Some(pair) = self.bonds[bond].pair {
                    found(&mut self.g_nodes, self.bonds[pair].g_node, &mut stack);
                }
            }
        }
        group
    }

    /// `DCM2_g_node_util::possible_partition_split_node` (0x603a50): a fixed line in no set, with no part parent,
    /// and with no bond to a d node of type 15 or 24. O(bonds).
    fn is_split_node(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        node.geometry.kind == GeometryKind::LINE
            && node.fixed == FixedState::FIXED
            && nodes_of(&self.bonds, &self.bond_lists, node.bonds)
                .into_iter()
                .all(|h| !matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 15 | 24))
    }

    /// `DCM2_idim_sys_manager::partition_nodes(group, k, split)` (0x6ab700): each node of the group gets the number
    /// `k` (+48). With `split`, a split node with a d node of a different number needs a part child. O(group).
    ///
    /// # Panics
    ///
    /// If a split node needs a part child (`DCM2_part_g_node`, lines 282 thru 591 of the decompiled text): a fixed
    /// line that two groups share. This is an open item of task K.3.
    fn partition_nodes(&mut self, group: &Group, k: i32, split: bool) {
        for &g in &group.g {
            self.g_nodes[g].number = k;
        }
        for &d in &group.d {
            self.d_nodes[d].number = k;
        }
        for &r in &group.r {
            self.r_nodes[r].number = k;
        }
        if !split {
            return;
        }
        for &g in group.g.iter().filter(|&&g| self.is_split_node(g)) {
            let shared = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].number != k);
            assert!(
                !shared,
                "a fixed line that two groups share needs a part child (partition_nodes, 0x6ab700): task K.3"
            );
        }
    }

    /// `DCM2_idimension_system::move_partitioned(array, flag)` (0x63c190) for the lists of the port: the unknown
    /// list (0x72d920), then the d node list (0x72e290), then the radius list (`DCM2_r_node_list::move_partitioned`,
    /// 0x72efa0). Each node of main, from the head to the tail that the walk read at its start, goes to the tail of
    /// the same list of the partition of its number. The number becomes 0, and the walk flag goes. Thus each new list
    /// keeps the order of main. O(n).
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
        let unknown = self.partitions[self.main].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            let node = &mut self.g_nodes[g];
            let n = std::mem::take(&mut node.number);
            node.walk = false;
            let target = self.partitions[array[index(n)]].unknown;
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(target), None);
            move_to_tail(&mut self.g_nodes, &mut self.g_lists, g);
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
        let Some(radii) = self.partitions[self.main].radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
            let node = &mut self.r_nodes[r];
            let n = std::mem::take(&mut node.number);
            node.walk = false;
            let target = self.radius_list(array[index(n)]);
            move_to_list(&mut self.r_nodes, &mut self.r_lists, r, Some(target), None);
            move_to_tail(&mut self.r_nodes, &mut self.r_lists, r);
        }
    }

    /// A new partition (constructor 0x63ed40) in the manager list: an insert at the head if main is the head, else
    /// an insert before main. The two cases put the partition at the position of main. O(1) amortized.
    fn new_partition(&mut self) -> Id<Partition> {
        let p = self
            .partitions
            .insert(Partition::new(&mut self.g_lists, &mut self.d_lists));
        let q = &self.partitions[p];
        for list in [q.unknown, q.resolved, q.unresolved] {
            self.owner.insert(list, p);
        }
        for list in [q.dimensions, q.system_dimensions] {
            self.d_owner.insert(list, p);
        }
        let at = self
            .partition_list
            .iter()
            .position(|&x| x == self.main)
            .expect("the main partition is in the manager list");
        self.partition_list.insert(at, p);
        p
    }

    /// `DCM2_idim_sys_manager::safe_delete(P)` (0x68b700): P leaves the repartition stack (`remove_from_stack` of
    /// manager +1128, the stack object of +2152) and the manager list, then the destructor runs. O(n) partitions.
    ///
    /// # Panics
    ///
    /// If P is main or if a list of P holds a node: the callers move all nodes first.
    fn safe_delete(&mut self, p: Id<Partition>) {
        assert!(p != self.main, "safe_delete of the main partition");
        self.repartition.retain(|&q| q != p);
        self.partition_list.retain(|&q| q != p);
        let q = self.partitions.remove(p).expect("a partition of the manager list");
        for list in [q.unknown, q.resolved, q.unresolved] {
            assert!(self.g_lists[list].is_empty(), "safe_delete of a partition with g nodes");
            self.owner.remove(&list);
            self.g_lists.remove(list);
        }
        for list in [q.dimensions, q.system_dimensions] {
            assert!(self.d_lists[list].is_empty(), "safe_delete of a partition with d nodes");
            self.d_owner.remove(&list);
            self.d_lists.remove(list);
        }
        if let Some(list) = q.radii {
            assert!(self.r_lists[list].is_empty(), "safe_delete of a partition with r nodes");
            self.r_lists.remove(list);
        }
    }

    /// `DCM2_idimension_system::move_nodes(P, T)` (0x63c0d0) for the lists of the port: the unknown list
    /// (`DCM2_ds_g_node_list::move_nodes`, 0x724c10), then the d node list (`DCM2_node_list::move_nodes`,
    /// 0x730160), then the radius list (+160, the same list function). Each node goes to the tail of the list of T,
    /// in the order of P. The resolved and the unresolved lists do not move. O(n).
    fn move_nodes(&mut self, from: Id<Partition>, to: Id<Partition>) {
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
        let Some(source) = self.partitions[from].radii else {
            return;
        };
        let radii = nodes_of(&self.r_nodes, &self.r_lists, source);
        if radii.is_empty() {
            return;
        }
        let target = self.radius_list(to);
        for r in radii {
            move_to_list(&mut self.r_nodes, &mut self.r_lists, r, Some(target), None);
            move_to_tail(&mut self.r_nodes, &mut self.r_lists, r);
        }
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
        // `undo_splits(T)`: the port has no part child.
        self.set_requires_partitioning(t);
        t
    }

    /// `DCM2_idimension_system::reset(false, true, true, false)` (0x641bd0): the reset of T in `merge`. With the
    /// second argument, `clean_up_nodes` (0x640850) always runs.
    ///
    /// Before a solve, the resolved and the unresolved lists are empty. Then `clean_up_nodes` does not change the
    /// order of the unknown list, and the port has none of the system lists that it erases.
    ///
    /// # Panics
    ///
    /// For a solved partition (`e_status` not 0): `clean_up_nodes` comes with task S.4.
    pub(crate) fn reset_with_clean_up(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        if q.reset_locked {
            return;
        }
        assert!(
            q.e_status == 0 && self.g_lists[q.resolved].is_empty() && self.g_lists[q.unresolved].is_empty(),
            "the reset of a solved partition (clean_up_nodes) comes with task S.4"
        );
        let q = &mut self.partitions[p];
        q.e_status = 0;
        q.last_command = 0;
        q.balance_valid = false;
        q.changed_status = 4;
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

#[cfg(test)]
mod tests;
