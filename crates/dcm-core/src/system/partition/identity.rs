//! The identity classes of `DCM2_idimension_system::prune_identity` (0x632cd0) for the slice: the g node +144 that
//! `DCM2_find_bonds_between_rigid_supports` and the bond loader read for a circle.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The bit of +296 of a d node for an identity bond (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bit of +296 of a d node between two fixed geometries (the value 2): the identity walk reads it as a separate
/// case.
const D_FLAG_2: u32 = 2;
/// The constraint type 72 that is an identity bond also without the bit 1.
const IDENTITY_TYPE: i32 = 72;
/// The geometry types of `partition_identities` (0x48d7e0) that get the class −1 and no number (bit t of 0x180C000):
/// a vector (14), a star node (15), `NOT_GEOMETRY` (23), and a loop hub node (24).
const NO_CLASS_TYPES: u32 = 0x180_C000;
/// The geometry types of `partition_identities` (0x48d7e0) that get the next number with no walk, and whose members
/// (slot 26) get their numbers after them (bit t of 0x780): the four sets 7 thru 10.
const SET_TYPES: u32 = 0x780;
/// The geometry types more than 4 of `partition_identities` (0x48d7e0) that get the walk of `prune_identity_class`
/// (bit t of 0xE3F3860).
const WALK_TYPES: u32 = 0xE3F_3860;

/// The case of `DCM2_g_node::partition_identities(g, n, a2)` (0x48d7e0) for the geometry type of g.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum IdentityCase {
    /// The walk of `prune_identity_class`: the types 0 thru 3 and the types of [`WALK_TYPES`]
    Walk,
    /// The class n and the next number with no walk: the type 4 and the types of [`SET_TYPES`]
    Own,
    /// The class −1 and no number: the types of [`NO_CLASS_TYPES`]
    None,
    /// No change and no number: the type 22 and the types more than 27
    Skip,
}

/// The case of `partition_identities` (0x48d7e0) for the geometry type `t`. O(1).
const fn identity_case(t: i32) -> IdentityCase {
    if t < 0 || t > 27 {
        return IdentityCase::Skip;
    }
    if t < 4 {
        return IdentityCase::Walk;
    }
    if t == 4 {
        return IdentityCase::Own;
    }
    let bit = 1_u32 << t;
    if bit & WALK_TYPES != 0 {
        IdentityCase::Walk
    } else if bit & NO_CLASS_TYPES != 0 {
        IdentityCase::None
    } else if bit & SET_TYPES != 0 {
        IdentityCase::Own
    } else {
        IdentityCase::Skip
    }
}

impl<F: Application> System<F> {
    /// The class numbers of `prune_identity(main)` (0x632cd0) and `DCM2_g_node::partition_identities` (0x48d7e0)
    /// for the slice. O(n + bonds).
    ///
    /// The steps:
    ///
    /// 1. With an empty unknown list of main, the function stops.
    /// 2. `reset_identity_class` ([`Self::reset_identity_classes`]) writes 0 into +144 of each node of the list.
    /// 3. If the global data has a fixed or a frozen node (+0 or +4 more than 0), the first pass: each fixed or frozen
    ///    node (+140 is 0 or 1) of the list, from the head, gets `partition_identities(g, n, true)`. That pass follows
    ///    only the between-fixed identities (the bits 1 and 2 of d +296), and its classes go at the second reset. Its
    ///    only other effect is `make_passive` of a redundant between-fixed identity.
    /// 4. Each node of the list, from the head: `partition_identities(g, n, false)` (0x48d7e0) with the case of its
    ///    type ([`identity_case`]). For the walk, a node with the class 0 gets the next number from 1, and
    ///    `prune_identity_class` (0x48d470, [`Self::prune_identity_class`]) gives the same number to each node that an
    ///    active identity bond connects. A set gets the next number with no walk, and a star node gets −1 and no
    ///    number. The parametric types 4 to 6 go onto a stack, and `DCM2_partition_parametric_identities` (0x48f190,
    ///    [`Self::partition_parametric_identities`]) gives their classes after the other nodes of the list.
    /// 5. Each node of the resolved list of main gets the next number.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_identity_class`] (task K.3).
    pub(super) fn write_identity_classes(&mut self) {
        self.prune_identity(self.main);
    }

    /// `DCM2_idimension_system::prune_identity()` (0x632cd0) on the partition `p`, with the steps of
    /// [`Self::write_identity_classes`]. The result is the next class number after the resolved list, or 0 for an
    /// empty unknown list. `pre_process_constraints` writes it into +2508, which the slice does not read. O(n +
    /// bonds).
    ///
    /// # Panics
    ///
    /// As [`Self::write_identity_classes`].
    pub(crate) fn prune_identity(&mut self, p: Id<Partition>) -> i32 {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        if nodes.is_empty() {
            return 0;
        }
        self.reset_identity_classes(p);
        let data = &self.partitions[p].global_data;
        if data.fixed > 0 || data.frozen > 0 {
            let mut next = 1;
            for &g in &nodes {
                // The unsigned compare of +140 (`<= 1u`): the fixed (0) and the frozen (1) nodes.
                if (0..=1).contains(&self.g_nodes[g].fixed.0) {
                    next = self.partition_identities(g, next, true);
                }
            }
            self.reset_identity_classes(p);
        }
        let mut next = 1;
        let mut parametrics = Vec::new();
        for &g in &nodes {
            if (4..=6).contains(&self.geometry(g).kind.0) {
                parametrics.push(g);
            } else {
                next = self.partition_identities(g, next, false);
            }
        }
        next = self.partition_parametric_identities(parametrics, next);
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].resolved) {
            self.g_nodes[g].identity_class = next;
            next += 1;
        }
        next
    }

    /// `DCM2_partition_parametric_identities(stack, n)` (0x48f190): the classes of the parametric curves (the types 4
    /// to 6) of the unknown list, which `prune_identity` puts onto `stack` in the sequence of the list. The result is
    /// the next class number. O(c²·b) in the curves and their bonds.
    ///
    /// Each pass pops the curves from the top. A curve with a class is skipped. A curve that depends (an active bond of
    /// the type 15 or 24 of which it is not the dependee) on a dependee with no class waits: it goes onto a second
    /// stack. Else `partition_identical_parametrics(g, n)` (0x48c560, [`Self::partition_identical_parametrics`]) gives
    /// it the class n, and n increases. After a pass with no class, each waiting curve gets the next number, from the
    /// top of the second stack. Else the waiting curves go back onto the stack (the top of the second stack first) for
    /// one more pass.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::partition_identical_parametrics`].
    fn partition_parametric_identities(&mut self, mut stack: Vec<Id<GNode>>, mut n: i32) -> i32 {
        loop {
            let mut progressed = false;
            let mut waiting = Vec::new();
            while let Some(g) = stack.pop() {
                if self.g_nodes[g].identity_class != 0 {
                    continue;
                }
                let waits = self.active_bonds(g).into_iter().any(|h| {
                    let d = &self.d_nodes[self.bonds[h].d_node];
                    matches!(d.kind.0, 15 | 24)
                        && self.other_node(d.bonds[0]) != g
                        && self.g_nodes[self.partner(h)].identity_class == 0
                });
                if waits {
                    waiting.push(g);
                    continue;
                }
                self.partition_identical_parametrics(g, n);
                n += 1;
                progressed = true;
            }
            if !progressed {
                for g in waiting.into_iter().rev() {
                    self.g_nodes[g].identity_class = n;
                    n += 1;
                }
                return n;
            }
            while let Some(g) = waiting.pop() {
                stack.push(g);
            }
        }
    }

    /// `partition_identical_parametrics(g, n, stack, d_stack, null)` (0x48c560) of the curve `g`: g gets the class n.
    /// Then each active bond of g (the count +16) with an identity d node (the bit 0 of +296) goes to the curve at its
    /// other end. O(b) in the bonds of `g`.
    ///
    /// # Panics
    ///
    /// For an active identity bond: the walk to the identical curve, the status 14 of a redundant identity (slot 58),
    /// and the reset of a failed walk (slot 203) come with task CB.P.
    fn partition_identical_parametrics(&mut self, g: Id<GNode>, n: i32) {
        self.g_nodes[g].identity_class = n;
        let identity = self
            .active_bonds(g)
            .into_iter()
            .any(|h| self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY != 0);
        assert!(
            !identity,
            "partition_identical_parametrics (0x48c560) of a curve with an identity bond comes with task CB.P"
        );
    }

    /// `DCM2_ds_g_node_list::reset_identity_class()` (0x724ef0) on the unknown list of `p`: +144 of each node is 0,
    /// also of the members of each set (slot 26). O(n) in the nodes and the members.
    ///
    /// `prune_identity` calls it, and `prune_overconstrained` calls it at its start (0x64447c, measured with `gdb` in
    /// `x2_comsol_pattern`: the classes of the two identical fixed lines are 0 at `make_identical`).
    pub(crate) fn reset_identity_classes(&mut self, p: Id<Partition>) {
        for g in self.g_list_tree(self.partitions[p].unknown) {
            self.g_nodes[g].identity_class = 0;
        }
    }

    /// `DCM2_g_node::partition_identities(g, n, a2)` (0x48d7e0) with the case of the type of g ([`identity_case`]).
    /// The result is the next class number (refer to [`Self::prune_identity`]). O(n + bonds) in the class.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_identity_class`].
    pub(crate) fn partition_identities(&mut self, g: Id<GNode>, n: i32, a2: bool) -> i32 {
        match identity_case(self.geometry(g).kind.0) {
            IdentityCase::Walk => n + i32::from(self.prune_identity_class(g, n, a2, None)),
            IdentityCase::Own => {
                self.g_nodes[g].identity_class = n;
                let mut next = n + 1;
                // The sets (the types 7 thru 10): each member, from the head of the member list (slot 26), gets its
                // class after the set.
                if self.geometry(g).kind.0 != 4 && self.is_app_set(g) {
                    for m in self.set_members(g) {
                        next = self.partition_identities(m, next, a2);
                    }
                }
                next
            }
            IdentityCase::None => {
                self.g_nodes[g].identity_class = -1;
                n
            }
            IdentityCase::Skip => n,
        }
    }

    /// `DCM2_g_node::prune_identity_class(g, a1, a2, from)` (0x48d470): give the class `a1` to `g` and to each node
    /// that an identity bond connects. The result is `false` with no change if `from` is null and the class of g is not
    /// 0, or if `from` is set and the class of g is `a1`. O(n + bonds) in the class.
    ///
    /// m is −|a1|, the mark of the class. An identity bond has the type 72 or bit 0 of d +296. A between-fixed bond
    /// has bit 1 of d +296 (the value 2). With `a2` false:
    ///
    /// 1. If the class of g is not m: g gets m. Each of the first c bonds of g (c is the active count, +16) with an
    ///    unbreakable d node (bits 0 and 1) whose other node o has a class that is not m: o gets m, and
    ///    `identity_unbreakable_class(x, m)` ([`Self::identity_unbreakable_class`]) runs on the other node x of each
    ///    unbreakable bond of o.
    /// 2. g gets `a1`. If g is fixed or frozen (+140 is 0 or 1), or `my_set(g)` is not null (a set member): each
    ///    of the first c bonds to the first passive one (+52) with a between-fixed d node, whose other node has the
    ///    class m, gets `prune_identity_class(other, a1, false, d)` ([`Self::fixed_identity_bonds`]).
    ///
    /// With `a2` true, g gets `a1` and steps 1 and 2 do not occur. Then the walk of [`Self::identity_bonds`] (both
    /// values).
    ///
    /// Measured with `gdb` in `x2_comsol_pattern`: the two fixed lines of the IDENTICAL of `add_identicals` (the flags
    /// 0x103) get one class in the first `prune_identity` of `prune_overconstrained`.
    ///
    /// # Panics
    ///
    /// For a redundant star d node or a redundant d node with a helper object ([`Self::prune_redundant_identity`],
    /// task K.3).
    pub(crate) fn prune_identity_class(&mut self, g: Id<GNode>, a1: i32, a2: bool, from: Option<Id<DNode>>) -> bool {
        let own = self.g_nodes[g].identity_class;
        let stop = match from {
            Some(_) => a1 == own,
            None => own != 0,
        };
        if stop {
            return false;
        }
        let mark = a1.wrapping_abs().wrapping_neg();
        if a2 {
            self.g_nodes[g].identity_class = a1;
        } else {
            if mark != own {
                self.g_nodes[g].identity_class = mark;
                for h in self.active_bonds(g) {
                    if !self.unbreakable_identity(h) {
                        continue;
                    }
                    let o = self.other_node(h);
                    if self.g_nodes[o].identity_class == mark {
                        continue;
                    }
                    self.g_nodes[o].identity_class = mark;
                    for h2 in self.active_bonds(o) {
                        if self.unbreakable_identity(h2) {
                            self.identity_unbreakable_class(self.other_node(h2), mark);
                        }
                    }
                }
            }
            let fixed_or_frozen = (0..=1).contains(&self.g_nodes[g].fixed.0);
            self.g_nodes[g].identity_class = a1;
            if fixed_or_frozen || self.my_set(g).is_some() {
                self.fixed_identity_bonds(g, a1, mark);
            }
        }
        self.identity_bonds(g, a1, mark, a2, from);
        true
    }

    /// The loop of a fixed or frozen node `g` in `prune_identity_class` (0x48d470, decompiled lines 136 thru 165): the
    /// first c bonds of the list from the head (c is the active count, read one time), to the first passive bond. The
    /// other node of a between-fixed d node, with the class `mark`, gets `prune_identity_class(other, a1, false, d)`.
    /// O(b) for b bonds, plus the recursion.
    ///
    /// The loop follows the live list, because a recursion can make a bond of `g` passive, and that bond goes to the
    /// tail of the list.
    fn fixed_identity_bonds(&mut self, g: Id<GNode>, a1: i32, mark: i32) {
        let count = self.g_nodes[g].bond_counts.0[0];
        let mut cursor = self.bond_lists[self.g_nodes[g].bonds].head();
        for _ in 0..count {
            let Some(h) = cursor.filter(|&h| !self.bonds[h].passive) else {
                return;
            };
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_FLAG_2 != 0 {
                let o = self.other_node(h);
                if self.g_nodes[o].identity_class == mark {
                    self.prune_identity_class(o, a1, false, Some(d));
                }
            }
            cursor = Some(self.next_bond(h));
        }
    }

    /// The walk of `prune_identity_class` (0x48d470, decompiled lines 167 thru 224) over the active bonds of `g` from
    /// the head. O(b) for b bonds, plus the recursion.
    ///
    /// The walk takes each bond whose d node is not `from`, is an identity, and is between fixed if and only if `a2`
    /// is true. If the class of the other node is not `a1` and not `mark`, the other node gets
    /// `prune_identity_class(other, a1, a2, d)`. Else the d node is redundant: the walk keeps the next bond, and the d
    /// node gets `DCM2_d_node::make_passive` (0x4077b0) with `a2`, or slot 58 (`prune(14)`,
    /// [`Self::prune_redundant_identity`]) without it. Then the walk continues from the bond before the kept one,
    /// because the passive bond goes to the tail of the list.
    ///
    /// The walk counts the visited bonds against the active count (+16), as `partition_concentrics` does. It reads the
    /// count again after each recursion and each redundant bond. A recursion counts the bond. A redundant bond counts
    /// only if the prune gives `false`.
    fn identity_bonds(&mut self, g: Id<GNode>, a1: i32, mark: i32, a2: bool, from: Option<Id<DNode>>) {
        let list = self.g_nodes[g].bonds;
        let mut active = self.g_nodes[g].bond_counts.0[0];
        let mut visited = 0;
        let mut cursor = self.bond_lists[list].head().filter(|_| active > 0);
        while let Some(mut h) = cursor {
            let d = self.bonds[h].d_node;
            let node = &self.d_nodes[d];
            let identity = node.kind.0 == IDENTITY_TYPE || node.flags & D_IDENTITY != 0;
            if Some(d) == from || !identity || a2 != (node.flags & D_FLAG_2 != 0) {
                visited += 1;
            } else {
                let o = self.other_node(h);
                let class = self.g_nodes[o].identity_class;
                if class != a1 && class != mark {
                    visited += 1;
                    self.prune_identity_class(o, a1, a2, Some(d));
                } else {
                    let next = self.next_bond(h);
                    if a2 {
                        self.make_passive(d);
                    } else {
                        visited += i32::from(!self.prune_redundant_identity(d));
                    }
                    h = self.bonds[next]
                        .links
                        .prev()
                        .expect("a bond of a circular list has a previous bond");
                }
                active = self.g_nodes[g].bond_counts.0[0];
            }
            cursor = (visited < active).then(|| self.next_bond(h));
        }
    }

    /// Slot 58 of a redundant identity of `prune_identity_class` (0x48d470, decompiled line 207):
    /// `DCM2_d_node::prune(14)` (0x4145f0). With no helper object (+288) and no t node, that function is
    /// `prune_without_t_nodes(14)` (0x4144f0), and its result is the result. O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a star d node (`DCM2_star_d_node::prune`, 0x9caf90) or a d node with a helper object (slot 13 of the
    /// helper): task K.3.
    fn prune_redundant_identity(&mut self, d: Id<DNode>) -> bool {
        assert!(
            self.star_of_d(d).is_none(),
            "slot 58 of a redundant star d node in prune_identity_class (0x48d470) comes with task K.3"
        );
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a redundant identity with a helper object (+288) in \
             prune_identity_class (0x48d470) comes with task K.3"
        );
        self.prune_without_t_nodes(d, NodeStatus::Pruned)
    }

    /// `true` if the d node of the bond `h` is an unbreakable identity: the bits 0 and 1 of d +296 (an identity
    /// between fixed geometries). O(1).
    fn unbreakable_identity(&self, h: Id<Bond>) -> bool {
        self.d_nodes[self.bonds[h].d_node].flags & (D_IDENTITY | D_FLAG_2) == D_IDENTITY | D_FLAG_2
    }

    /// `identity_unbreakable_class(g, a2)` (0x48ca40, static): if the class of g is not `a2`, g gets `a2`, and the
    /// function runs again on the other node of each of the first c bonds of g with an unbreakable identity (refer to
    /// [`Self::unbreakable_identity`]). The original unrolls four levels of the recursion. Only the classes change,
    /// thus the sequence of the walk has no effect. O(n + bonds) in the class.
    fn identity_unbreakable_class(&mut self, g: Id<GNode>, a2: i32) {
        let mut stack = vec![g];
        while let Some(x) = stack.pop() {
            if self.g_nodes[x].identity_class == a2 {
                continue;
            }
            self.g_nodes[x].identity_class = a2;
            for h in self.active_bonds(x) {
                if self.unbreakable_identity(h) {
                    stack.push(self.other_node(h));
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::{IdentityCase, identity_case};
    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::nodes_of;
    use crate::model::status::NodeStatus;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::partition::BetweenFixed;
    use crate::system::test_app::{Shape, TestApp};

    #[test]
    fn each_type_has_the_case_of_partition_identities() {
        for (t, case) in [
            (0, IdentityCase::Walk),
            (2, IdentityCase::Walk),
            (4, IdentityCase::Own),
            (7, IdentityCase::Own),
            (10, IdentityCase::Own),
            (12, IdentityCase::Walk),
            (14, IdentityCase::None),
            (15, IdentityCase::None),
            (17, IdentityCase::Walk),
            (22, IdentityCase::Skip),
            (24, IdentityCase::None),
            (28, IdentityCase::Skip),
            (-1, IdentityCase::Skip),
        ] {
            assert_eq!(identity_case(t), case, "the type {t}");
        }
    }

    #[test]
    fn the_star_of_a_pattern_gets_no_number_as_in_the_second_solve_of_the_record() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.25, 1.75]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a circular pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        s.prepare_patterned_for_resolve(d, true);
        let main = s.main;
        let star = s.d_nodes[d].star.expect("the pattern star");
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown);
        assert_eq!(unknown[0], star, "the star is at the head");
        assert_eq!(s.geometry(star).kind, GeometryKind::STAR_NODE);
        let next = s.prune_identity(main);
        let classes: Vec<i32> = unknown.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [-1, 1, 2, 3, 4], "the measured class 4 of the pattern node");
        assert_eq!(next, 5);
    }

    /// The fixed lines 1, 2, and 3 (all on the x axis) in main, with an unbreakable identity (the COINCIDENT of
    /// `make_identical`, flags 0x103) for each pair of `pairs`. Return the system and the g nodes.
    fn lines_with_identities(pairs: &[(usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, x) in [(1, 1.0), (2, 2.0), (3, 3.0)] {
            s.app.shapes.insert(a, Shape::Line([x, 0.0], [1.0, 0.0]));
        }
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        for &x in &g {
            s.fix(x);
        }
        let main = s.main;
        let b = BetweenFixed {
            system: main,
            list: s.temporary_d_list(main),
            in_partition: false,
        };
        for &(i, j) in pairs {
            let d = s.make_between_fixed(b, g[i - 1], g[j - 1], ConstraintKind::COINCIDENT);
            assert_eq!(s.d_nodes[d].flags, 0x103);
        }
        (s, g)
    }

    #[test]
    fn an_unbreakable_identity_joins_the_classes_of_two_fixed_lines() {
        // Main holds [3, 2, 1]. As measured in x2_comsol_pattern: the identity of the lines 1 and 2 gives them one
        // class, and the class of the first node of the pair in the list is the class of the two.
        let (mut s, g) = lines_with_identities(&[(1, 2)]);
        for &x in &g {
            s.g_nodes[x].identity_class = 9;
        }
        let next = s.prune_identity(s.main);
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [2, 2, 1]);
        assert_eq!(next, 3);
        s.reset_identity_classes(s.main);
        assert!(g.iter().all(|&x| s.g_nodes[x].identity_class == 0));
    }

    #[test]
    fn identity_unbreakable_class_follows_each_unbreakable_identity() {
        let (mut s, g) = lines_with_identities(&[(1, 2), (2, 3)]);
        s.identity_unbreakable_class(g[0], -7);
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [-7, -7, -7]);
        // A node with the class stops the walk.
        let (mut s, g) = lines_with_identities(&[(1, 2), (2, 3)]);
        s.g_nodes[g[1]].identity_class = -7;
        s.identity_unbreakable_class(g[0], -7);
        assert_eq!(s.g_nodes[g[2]].identity_class, 0);
    }

    #[test]
    fn a_chain_of_unbreakable_identities_gets_one_class_in_the_second_pass() {
        let (mut s, g) = lines_with_identities(&[(1, 2), (2, 3)]);
        assert!(s.prune_identity_class(g[2], 4, false, None));
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [4, 4, 4]);
        assert!(
            !s.prune_identity_class(g[2], 5, false, None),
            "a node with a class gives false"
        );
    }

    #[test]
    fn the_walk_from_a_new_d_node_stops_only_at_the_same_class() {
        // `make_constraint` gives the d node: the walk runs for a class that is not the class of the node.
        let (mut s, g) = lines_with_identities(&[(1, 2), (2, 3)]);
        let d = s.d_nodes.iter().next().map(|(x, _)| x).expect("an identity d node");
        for &x in &g {
            s.g_nodes[x].identity_class = 3;
        }
        assert!(!s.prune_identity_class(g[0], 3, false, Some(d)));
        assert!(s.prune_identity_class(g[0], 5, false, Some(d)));
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [5, 5, 5]);
    }

    /// The d nodes of `s` in the sequence of their creation, and `true` for each d node with two passive bonds.
    fn passive_d_nodes(s: &System<TestApp>) -> Vec<(Id<DNode>, bool)> {
        s.d_nodes
            .iter()
            .map(|(d, node)| (d, node.bonds.iter().all(|&h| s.bonds[h].passive)))
            .collect()
    }

    #[test]
    fn the_first_pass_makes_the_identity_that_closes_a_cycle_of_unbreakable_identities_passive() {
        // Main holds [3, 2, 1], and the head of a bond list is its newest bond. The walk from the line 3 goes through
        // (1, 3) to the line 1, and through (1, 2) to the line 2. Then the identity (2, 3) of the line 2 goes to the
        // line 3, which has the class: make_passive.
        let (mut s, g) = lines_with_identities(&[(1, 2), (2, 3), (1, 3)]);
        let main = s.main;
        s.partitions[main].global_data.fixed = 3;
        let next = s.prune_identity(main);
        let passive: Vec<bool> = passive_d_nodes(&s).into_iter().map(|(_, p)| p).collect();
        assert_eq!(passive, [false, true, false]);
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [1, 1, 1]);
        assert_eq!(next, 2);
    }

    /// The free points 1, 2, and 3 at the origin in main, with a COINCIDENT identity (bit 0 of +296) for each pair
    /// of `pairs`. Return the system, the g nodes, and the d nodes.
    fn points_with_identities(pairs: &[(usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Vec<Id<DNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for a in 1..=3 {
            s.app.shapes.insert(a, Shape::Point([0.0, 0.0]));
        }
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = (10..)
            .zip(pairs)
            .map(|(a, &(i, j))| {
                s.app.dimensions.insert(a, (DType::Coincident, 0.0));
                let d = s.add_d(AppPtr::from_addr(a), g[i - 1], g[j - 1]).expect("a COINCIDENT");
                s.activate(d);
                s.d_nodes[d].flags |= super::D_IDENTITY;
                d
            })
            .collect();
        (s, g, d)
    }

    #[test]
    fn the_second_pass_prunes_the_identity_that_closes_a_cycle() {
        let (mut s, g, d) = points_with_identities(&[(1, 2), (2, 3), (1, 3)]);
        let main = s.main;
        let head = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown)[0];
        assert_eq!(head, g[2], "main holds [3, 2, 1]");
        // As in the first pass: the walk from the point 3 goes through (1, 3) and (1, 2), and (2, 3) closes the cycle.
        let next = s.prune_identity(main);
        let passive: Vec<bool> = passive_d_nodes(&s).into_iter().map(|(_, p)| p).collect();
        assert_eq!(passive, [false, true, false]);
        assert_eq!(s.d_status(d[1]), NodeStatus::Pruned as i32);
        let classes: Vec<i32> = g.iter().map(|&x| s.g_nodes[x].identity_class).collect();
        assert_eq!(classes, [1, 1, 1]);
        assert_eq!(next, 2);
        // A second call finds no cycle: the pruned identity has no active bond.
        assert_eq!(s.prune_identity(main), 2);
        assert_eq!(passive_d_nodes(&s).iter().filter(|(_, p)| *p).count(), 1);
    }
}
