//! The rules of the type 41 d nodes in `DCM2_prune_implied_by_symmetry` (0xa810c0, task B.4, part v): the seven
//! rules of the loop at 0xa81260 and the two rules of the last loop at 0xa813f1.
//!
//! Each function has a port of the read paths that the measured models take, and of some more read-only tests.
//! The first branch after these tests that can change the graph (a `prune(14)`, a constraint loop, or a flag that
//! stays) stops with a named panic. Thus no rule changes the graph in silence. The exceptions are
//! `prune_symmetric_lines_coi_to_self_symm_point`, whose prune is a port (the CAD model of the seed 27006), and
//! `prune_coi_on_self_symmetric_circle` with `DCM2_active_through_ladder` (the COMSOL model of the seed 4905).
//!
//! Measured with `gdb` in two ways, always only in a call from 0xa810c0:
//!
//! - The call coverage: a breakpoint on each call instruction of the rules and on the graph functions, in
//!   `x2_comsol_mirror`, in the recorded scenarios (`b4_comsol`, `b4_symmetric_points`, `b4s_symmetric_lines`,
//!   `j1_b4_journal`, `s5_add_d3_stub`), and in 2368 generated models with a SYMMETRIC constraint (1387 of the
//!   COMSOL profile and 981 of the CAD profile). No rule of this module acts in the mirror, in the recorded scenarios, or in the 67 COMSOL
//!   models of the class "agree" with a SYMMETRIC constraint. In the generated models, only
//!   `prune_coi_on_self_symmetric_circle` acts, in the COMSOL seed 4905 (a `prune(14)` of a COINCIDENT and a
//!   constraint loop).
//! - The branch values: the results of `symmetric_to`, `coincident_to`, `concentric_point`, `intersection_point`,
//!   and `line_through_points` in each rule, in 118 of these models, with the same values of the port in the same
//!   process. In the mirror, the recorded scenarios, the 67 models of the class "agree", and the COMSOL seed 16196,
//!   the port gives the same sequence of values as the original, until the step where the port stops for a
//!   different cause. In the other probed models (for example 4905), the port stops before these rules. Thus the
//!   deeper paths in the doc of each function have a check only by reading of the decompiled code and by the unit
//!   tests.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::{GComp, TcItem, TypeClass};

/// The number of `symmetric_to` calls in the chain of a fan of `prune_vertices_of_symmetry_fans` (0xa68070 thru
/// 0xa68332). The node of the last call goes to `DCM2_fan_of_symmetry_lines::flagging_fan` (0xa81660).
const FAN_CHAIN: usize = 6;

/// `true` for the two circle types of the rules: 2 (a circle) and 12 (a circle with a fixed radius).
fn circle_kind(kind: GeometryKind) -> bool {
    matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE)
}

/// The vertex of a fan in `prune_vertices_of_symmetry_fans` (0xa67f50, decompiled lines 347 thru 350)
struct FanVertex {
    /// The node of the middle type class (v55): the g node of the bond of the second item
    node: Id<GNode>,
    /// The d node of the bond of the first item (v113 +56)
    first: Id<DNode>,
    /// The d node of the bond of the other item of the second item (v115 +56)
    second: Id<DNode>,
}

/// The nodes with the bit of the `DCM2_auto_reset_flag` of `prune_symmetric_lines_coi_to_self_symm_point` (0xa807c0)
/// that `find_active_representative` (0xa7fd20) reads and sets. The order of the flags has no effect.
struct RepresentativeFlags {
    /// The flagged d nodes
    d_nodes: HashSet<Id<DNode>>,
    /// The flagged stars (slot 279 of a star d node)
    stars: HashSet<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// The static `prune_vertices_of_symmetry_fans(h)` (0xa67f50) of the first bond `h` of an end star d node. O(n·i)
    /// for n flagged nodes and i bond items of their type classes.
    ///
    /// 1. The end E (the g node of `h`) must be a line. X is the axis (slot 287 of the d node of `h`). If X is
    ///    symmetric to a node about E (`symmetric_to(X, E)`, [`Self::symmetric_to`]), the result is 0.
    /// 2. A `DCM2_auto_reset_flag` F flags the identicals of E, then of X (`set_flag_on_identicals`,
    ///    [`Self::flag_identicals_in_order`]).
    /// 3. The chain of the fan: with L0 = E and L1 = X, L(k+1) = `symmetric_to(L(k−1), L(k))`. A null node or a node
    ///    with F stops the chain. Else the identicals of the node get F.
    /// 4. The search of the vertex ([`Self::fan_vertex`]): a node of a type class between two flagged classes, with
    ///    an active COINCIDENT item to each.
    /// 5. With a vertex V, each active COINCIDENT bond of V to a node with F, with a d node that is not one of the two
    ///    d nodes of the vertex, gets `prune(14)` (0xa6874c) and a constraint loop.
    ///
    /// Measured: in each probed call with a line end, step 1 gives null. In `x2_comsol_mirror`, `b4s_symmetric_lines`,
    /// and the COMSOL seed 2538 of the class "agree", L2 is the other end of the star (a line), and L3 is null. The
    /// flagged type classes have active COINCIDENT items (the calls of slot 262 at 0xa68521 and 0xa6856a), but no
    /// vertex. In 49 generated models (for example the COMSOL seeds 2330, 3041, and 3067) the search finds a vertex
    /// (a point), and no bond of step 5 gets a prune. In 4 CAD models (for example the seeds 352, 7047, and 8162)
    /// L3 is not null, and L4 is null or has F (no call at 0xa681ff).
    ///
    /// # Panics
    ///
    /// For an L7 (`DCM2_fan_of_symmetry_lines::flagging_fan`, 0xa81660), and for a bond of step 5: task B.4. Also as
    /// [`Self::symmetric_to`] and [`Self::fan_vertex`].
    pub(in crate::system) fn prune_vertices_of_symmetry_fans(&mut self, h: Id<Bond>) -> bool {
        let end = self.bonds[h].g_node;
        if self.geometry(end).kind != GeometryKind::LINE {
            return false;
        }
        let axis = self.star_axis(self.bonds[h].d_node);
        if self.symmetric_to(axis, end).is_some() {
            return false;
        }
        let mut flagged = Vec::new();
        self.flag_identicals_in_order(end, &mut flagged);
        self.flag_identicals_in_order(axis, &mut flagged);
        let (mut previous, mut line) = (end, axis);
        for call in 1..=FAN_CHAIN {
            let Some((next, _)) = self.symmetric_to(previous, line) else {
                break;
            };
            if flagged.contains(&next) {
                break;
            }
            assert!(
                call < FAN_CHAIN,
                "DCM2_fan_of_symmetry_lines::flagging_fan (0xa81660) of a fan of seven lines in \
                 prune_vertices_of_symmetry_fans (0xa67f50) comes with task B.4"
            );
            self.flag_identicals_in_order(next, &mut flagged);
            (previous, line) = (line, next);
        }
        let Some(vertex) = self.fan_vertex(&flagged) else {
            return false;
        };
        for k in self.active_stack(vertex.node, ConstraintKind::COINCIDENT) {
            let d = self.bonds[k].d_node;
            assert!(
                !flagged.contains(&self.other_node(k)) || d == vertex.first || d == vertex.second,
                "the prune of a COINCIDENT at the vertex of a symmetry fan in prune_vertices_of_symmetry_fans \
                 (0xa6874c) comes with task B.4"
            );
        }
        false
    }

    /// The search of the vertex of `prune_vertices_of_symmetry_fans` (0xa67f50, decompiled lines 268 thru 364) for
    /// the nodes `flagged` of the flag F, in the sequence of their flags. O(n·i) for n nodes and i bond items.
    ///
    /// `DCM2_auto_reset_flag::examine(i)` (0x330ad0) gives the item i of the stack of F from its top: thus the walk
    /// reads `flagged` from its end. A `DCM2_flag` G first flags the type class ([`Self::node_type_class`]) of each
    /// node. Then, for each node N: the class T of N loses G. For each item A of T from the head that
    /// [`Self::fan_item_partner`] accepts, with T2 the class of the other item of A: the first item B of T2 from the
    /// head that the same test accepts, and whose other item C is in a class with G, gives the vertex: the g node of
    /// the bond of B, with the d nodes of A and C. The last loop takes G from all the classes.
    ///
    /// # Panics
    ///
    /// For a flagged node with no type class: the original reads a null pointer then.
    fn fan_vertex(&self, flagged: &[Id<GNode>]) -> Option<FanVertex> {
        let class_of = |g: Id<GNode>| {
            self.node_type_class(g).expect(
                "a flagged node of prune_vertices_of_symmetry_fans (0xa67f50) has a type class: the original reads its \
                 vtable",
            )
        };
        let mut marked: HashSet<_> = flagged.iter().map(|&g| class_of(g)).collect();
        for &g in flagged.iter().rev() {
            let class = class_of(g);
            marked.remove(&class);
            for &a in &self.type_classes.class(class).items {
                let Some(other) = self.fan_item_partner(a) else {
                    continue;
                };
                let middle = self.fan_item(other).class;
                for &b in &self.type_classes.class(middle).items {
                    let Some(c) = self.fan_item_partner(b) else {
                        continue;
                    };
                    if marked.contains(&self.fan_item(c).class) {
                        return Some(FanVertex {
                            node: self.bonds[self.fan_item(b).bond].g_node,
                            first: self.bonds[self.fan_item(a).bond].d_node,
                            second: self.bonds[self.fan_item(c).bond].d_node,
                        });
                    }
                }
            }
        }
        None
    }

    /// The bond item `t` of a class. O(1).
    ///
    /// # Panics
    ///
    /// If the item is erased.
    fn fan_item(&self, t: Id<TcItem>) -> &TcItem {
        self.type_classes
            .item(t)
            .expect("an item of the list +104 of a type class is not erased")
    }

    /// The item test of [`Self::fan_vertex`]: the other item (+80) of the bond item `t`, if `t` is active (+52 is
    /// 0), if the d node of its bond is a COINCIDENT, and if slot 262 of that d node (`internal_to_set`,
    /// [`Self::internal_to_set`]) is false. Else `None`. O(1).
    ///
    /// # Panics
    ///
    /// For an accepted item with no other item: the original reads a null pointer then.
    fn fan_item_partner(&self, t: Id<TcItem>) -> Option<Id<TcItem>> {
        let item = self.fan_item(t);
        let d = self.bonds[item.bond].d_node;
        if item.passive || self.d_nodes[d].kind != ConstraintKind::COINCIDENT || self.internal_to_set(d) {
            return None;
        }
        Some(
            item.partner
                .expect("a bond item of a COINCIDENT has the item of the other end (+80)"),
        )
    }

    /// The static `prune_coi_on_self_symmetric_circle(d)` (0xa69010) of the type 41 d node `d`. O(c·b) for c
    /// COINCIDENT bonds of gact and b bonds of the axis.
    ///
    /// 1. gact (slot 282) must be a point. Its active COINCIDENT bonds (`store_all_active(6)`, 0xa690cf) and all the
    ///    COINCIDENT bonds of the axis (slot 287, `store_all_bonds(6)`, 0xa6913b) must not be empty.
    /// 2. For each bond of gact from the top of its stack, to a circle C (the type 2 or 12): if C is coincident to
    ///    goth (slot 283, `coincident_to(goth, &h29, null)`, 0xa69207), if C has a concentric point P
    ///    (`concentric_point(false)`, 0xa69219), and if a bond of the stack of the axis goes to the class of P
    ///    (`coincident_to(P, &h30, stack)`, 0xa6923c): `DCM2_active_through_ladder(h30)` (0xa69260,
    ///    [`Self::active_through_ladder`]) decides if the d node of h29 gets `prune(14)` (0xa6928a, slot 58).
    /// 3. After the prune, with `collect_constraint_loops(1)`, the loop "prune_coi_on_self_symmetric_circle": `d`,
    ///    the d nodes of the bond of gact, of h30, and of h29, and the path of the position from C to P
    ///    (`add_path`). The result is `true` if a prune acted.
    ///
    /// Measured: in `x2_comsol_mirror` and in 7 of the 67 COMSOL models of the class "agree" (for example the seeds
    /// 5563, 5995, and 11216), the two stacks are not empty, and no bond of gact goes to a circle. In 100
    /// generated models a bond goes to a circle (the call at 0xa69207). Only in the COMSOL seed 4905 that circle is
    /// coincident to goth, its concentric point has a bond from the axis, and the prune acts. Then the over-defined
    /// statuses of the loop agree with the original.
    ///
    /// # Panics
    ///
    /// As [`Self::active_through_ladder`] and the prune of the d node (slot 58).
    pub(in crate::system) fn prune_coi_on_self_symmetric_circle(&mut self, d: Id<DNode>) -> bool {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        if self.geometry(gact).kind != GeometryKind::POINT {
            return false;
        }
        let points = self.active_stack(gact, ConstraintKind::COINCIDENT);
        if points.is_empty() {
            return false;
        }
        let on_axis = self.all_bonds_stack(axis, ConstraintKind::COINCIDENT);
        if on_axis.is_empty() {
            return false;
        }
        let mut pruned = false;
        for h in points {
            let circle = self.other_node(h);
            if !circle_kind(self.geometry(circle).kind) {
                continue;
            }
            let Some(h29) = self.coincident_bond_to(circle, goth) else {
                continue;
            };
            let Some(centre) = self.concentric_point(circle, false) else {
                continue;
            };
            let Some(h30) = self.coincident_bond_in(&on_axis, centre) else {
                continue;
            };
            if !self.active_through_ladder(h30) {
                continue;
            }
            let coincident = self.bonds[h29].d_node;
            let _ = self.prune_d_node(coincident, NodeStatus::Pruned);
            let p = self.partition_of(gact);
            if self.collect_constraint_loops(p, 1) {
                let mut members = vec![d, self.bonds[h].d_node, self.bonds[h30].d_node, coincident];
                members.extend(self.equivalence_path(circle, centre, GComp::POSITION));
                self.partitions[p].plan.self_symmetric_circle_loops.push(members);
            }
            pruned = true;
        }
        pruned
    }

    /// `DCM2_active_through_ladder(h, null)` (0xa81d00): `true` if the bond `h` (a COINCIDENT of the axis X to a point
    /// P) is active through a ladder of symmetry stars. O(s·b) for s SYMMETRY bonds of the walk and b bonds of the
    /// stack.
    ///
    /// The stack S has the COINCIDENT bonds of P (`store_all_bonds(6)`, passive bonds also) to a line, pushed in the
    /// read order of the bonds of P, thus read in the opposite order. The walk starts at the other bond h' of the d
    /// node of `h` (`travel_ladder_recursively`, 0xa81a00, which the constructor has unrolled three times): an
    /// active h' (+52 is 0) gives `true`. Else the type class of the other node N of h' (X) gets a flag (a class with
    /// the flag gives `false`). For each active SYMMETRY bond of N (`store_all_active(40)`, from the top): if a bond
    /// of S goes to the axis of its star (slot 287, `coincident_to` with S) and is active, and a bond k of S goes to
    /// the star partner, the walk continues from k. The flag of the type classes (an auto reset flag) goes at the
    /// end.
    ///
    /// # Panics
    ///
    /// If a node of the walk has no type class (the original reads +32 of a null class).
    fn active_through_ladder(&self, h: Id<Bond>) -> bool {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let point = self.bonds[pair].g_node;
        let stack: Vec<Id<Bond>> = self
            .all_bonds_stack(point, ConstraintKind::COINCIDENT)
            .into_iter()
            .filter(|&k| self.geometry(self.other_node(k)).kind == GeometryKind::LINE)
            .rev()
            .collect();
        let mut flagged = HashSet::new();
        self.travel_ladder_recursively(pair, &stack, &mut flagged)
    }

    /// `DCM2_active_through_ladder::travel_ladder_recursively(h, S)` (0xa81a00) with the flagged type classes
    /// `flagged`: the step of [`Self::active_through_ladder`] from the bond `h`. O(s·b).
    fn travel_ladder_recursively(&self, h: Id<Bond>, stack: &[Id<Bond>], flagged: &mut HashSet<Id<TypeClass>>) -> bool {
        if !self.bonds[h].passive {
            return true;
        }
        let other = self.other_node(h);
        let class = self
            .node_type_class(other)
            .expect("DCM2_active_through_ladder reads the type class (+32) of each node of the walk");
        if !flagged.insert(class) {
            return false;
        }
        for s in self.active_stack(other, ConstraintKind::SYMMETRY) {
            let axis = self
                .symmetry_axis(self.bonds[s].d_node)
                .expect("slot 287 of a SYMMETRY d node gives the axis of its star");
            if self
                .coincident_bond_in(stack, axis)
                .is_none_or(|k| self.bonds[k].passive)
            {
                continue;
            }
            let partner = self.star_partner(s);
            let Some(k) = self.coincident_bond_in(stack, partner) else {
                continue;
            };
            if self.travel_ladder_recursively(k, stack, flagged) {
                return true;
            }
        }
        false
    }

    /// The static `prune_symmetric_points_coi_to_self_symm_circle(d)` (0xa80b00) of the type 41 d node `d`. The
    /// result is always 0. O(c·b) for c COINCIDENT bonds of gact and b bonds of the axis or of its class.
    ///
    /// 1. gact (slot 282) must be a point.
    /// 2. With `use_type_classes` (the byte +16 of the global data of gact, option 1038100, or option 10510 more than
    ///    0), the body runs. Else all the COINCIDENT bonds of the axis (slot 287, `store_all_bonds(6)`, 0xa80d04) must
    ///    not be empty.
    /// 3. For each active COINCIDENT bond of gact (`store_all_active(6)`, 0xa80be7) from the top of the stack, to a
    ///    circle C (the type 2 or 12): if C is coincident to goth (slot 283, `coincident_to(goth, &h45, null)`,
    ///    0xa80d2e) and has a concentric point P (`concentric_point(false)`, 0xa80d40), the original looks for a
    ///    COINCIDENT from the axis to the class of P. With `use_type_classes`, the items of the type class of the axis
    ///    (`type_class`, 0xa80d70, [`Self::class_coincident_bond`]). Else the stack of step 2 (0xa8104a). A bond
    ///    flags four nodes, and `find_active_representative` (0xa80eee) decides the `prune(14)` (0xa80f08).
    ///
    /// Measured: in each measured call, `use_type_classes` is true (no call at 0xa80d04). In `x2_comsol_mirror` (option
    /// 10510 is 1, the reads at 0xa80ca6 and 0xa80cdc) and in the recorded scenarios, no bond of gact goes to a
    /// circle. In 100 generated models (for example the COMSOL seeds 1421, 10212, and 10214), a bond goes
    /// to a circle, and the circle is not coincident to goth (no call at 0xa80d40).
    ///
    /// # Panics
    ///
    /// For the bond of step 3 (`DCM2_auto_reset_flag` at 0xa80df7): task B.4.
    pub(in crate::system) fn prune_symmetric_points_coi_to_self_symm_circle(&mut self, d: Id<DNode>) -> bool {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        if self.geometry(gact).kind != GeometryKind::POINT {
            return false;
        }
        let classes = self.use_type_classes();
        let on_axis = if classes {
            Vec::new()
        } else {
            self.all_bonds_stack(axis, ConstraintKind::COINCIDENT)
        };
        if !classes && on_axis.is_empty() {
            return false;
        }
        for h in self.active_stack(gact, ConstraintKind::COINCIDENT) {
            let circle = self.other_node(h);
            if !circle_kind(self.geometry(circle).kind) || self.coincident_bond_to(circle, goth).is_none() {
                continue;
            }
            let Some(centre) = self.concentric_point(circle, false) else {
                continue;
            };
            let found = if self.use_type_classes() {
                self.class_coincident_bond(axis, centre)
            } else {
                self.coincident_bond_in(&on_axis, centre)
            };
            assert!(
                found.is_none(),
                "find_active_representative (0xa80eee) and the prune of the COINCIDENT of a circle in \
                 prune_symmetric_points_coi_to_self_symm_circle (0xa80df7) come with task B.4"
            );
        }
        false
    }

    /// The class test of `prune_symmetric_points_coi_to_self_symm_circle` (0xa80b00, decompiled lines 133 thru 153):
    /// the bond of the first item of the type class of `line` (`DCM2_g_node::type_class`, 0xb39120) from the head,
    /// also a passive item, whose d node is a COINCIDENT to a node with the identity class (+144, more than 0) of
    /// `point`. O(i) for i items of the class.
    ///
    /// # Panics
    ///
    /// For a line with no type class: the original reads a null pointer then.
    fn class_coincident_bond(&self, line: Id<GNode>, point: Id<GNode>) -> Option<Id<Bond>> {
        let class = self.node_type_class(line).expect(
            "the axis of prune_symmetric_points_coi_to_self_symm_circle (0xa80b00) has a type class: the original \
             reads its item list (+104)",
        );
        let wanted = self.g_nodes[point].identity_class;
        self.type_classes.class(class).items.iter().find_map(|&t| {
            let h = self.fan_item(t).bond;
            let c = self.g_nodes[self.other_node(h)].identity_class;
            (self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT && c > 0 && c == wanted).then_some(h)
        })
    }

    /// The static `prune_symmetric_lines_coi_to_self_symm_point(d)` (0xa807c0) of the type 41 d node `d`. O(m·n) in
    /// the COINCIDENT bonds of the two ends.
    ///
    /// 1. gact (slot 282) must be a line, and all the COINCIDENT bonds of the axis (slot 287, `store_all_bonds(6)`,
    ///    0xa80854) must not be empty.
    /// 2. P is the intersection point of gact and goth (slot 283, `intersection_point`, 0xa808b0,
    ///    [`Self::intersection_point`]), with h22 the COINCIDENT of gact and P and h23 the COINCIDENT of goth. If P
    ///    is not null and a bond h24 of the stack of the axis goes to the class of P (`coincident_to(P, &h24,
    ///    stack)`, 0xa808cb), a `DCM2_auto_reset_flag` flags the d nodes of h22 and h23, the star of `d` (slot 279),
    ///    and the d node of h24.
    /// 3. If `find_active_representative` of the other bond of h24 (+64, 0xa809cb,
    ///    [`Self::find_active_representative`]) is `true`, the d node of h22 gets `prune(14)` (0xa809ec,
    ///    [`Self::prune_d_node`]). With `collect_constraint_loops(1)`, the loop
    ///    "prune_symmetric_lines_coi_to_self_symm_point" gets the d nodes of h22, h23, and h24, and `d` (the
    ///    loop is in [`super::super::plan::PlanState::symmetry_identical_loops`]). The result is the result of
    ///    `find_active_representative`.
    ///
    /// Measured: in `b4s_symmetric_lines` the stack of the axis is empty. In `x2_comsol_mirror`, in the COMSOL seed
    /// 2538 of the class "agree", and in the other generated models with a line gact, the intersection point is null,
    /// except in 5 CAD models (for example the seeds 7375, 7751, and 8203). In these, no bond of the axis goes to the
    /// class of P (no call at 0xa808e4). In the CAD model of the seed 27006, a bond goes to the class of P.
    pub(in crate::system) fn prune_symmetric_lines_coi_to_self_symm_point(&mut self, d: Id<DNode>) -> bool {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        if self.geometry(gact).kind != GeometryKind::LINE {
            return false;
        }
        let on_axis = self.all_bonds_stack(axis, ConstraintKind::COINCIDENT);
        if on_axis.is_empty() {
            return false;
        }
        let Some((point, h22, h23)) = self.intersection_point(gact, goth) else {
            return false;
        };
        let Some(h24) = self.coincident_bond_in(&on_axis, point) else {
            return false;
        };
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star");
        let [d22, d23, d24] = [h22, h23, h24].map(|h| self.bonds[h].d_node);
        let mut flags = RepresentativeFlags {
            d_nodes: HashSet::from([d22, d23, d24]),
            stars: HashSet::from([star]),
        };
        let pair = self.bonds[h24]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        if !self.find_active_representative(pair, &mut flags) {
            return false;
        }
        self.prune_d_node(d22, crate::model::status::NodeStatus::Pruned);
        let p = self.partition_of(point);
        if self.collect_constraint_loops(p, 1) {
            self.partitions[p]
                .plan
                .symmetry_identical_loops
                .push(vec![d22, d23, d24, d]);
        }
        true
    }

    /// The static `find_active_representative(h, flag)` (0xa7fd20): `true` if `h` is active (+52 is 0), or if a
    /// chain of symmetric COINCIDENT bonds from `h` gets to an active bond. O(s·b) for each bond of the chain, with s
    /// SYMMETRY bonds and b COINCIDENT bonds.
    ///
    /// With A the node of `h` and B the node of its other bond (+64), for a passive `h`:
    ///
    /// 1. For each active SYMMETRY bond k of A (`store_all_active(40)`, from the top) whose star (slot 279 of its d
    ///    node) has no flag: Q is the star partner of k and X the axis (slot 287). If `symmetric_to(B, X)` gives a
    ///    node S, and `all_coincident_to(Q, S, &d, &c, null)` ([`Self::all_coincident_bond`]) gives a bond c whose d
    ///    node has no flag, that d node gets the flag. If the function of c gives `true`, the result is `true`.
    /// 2. Then the same for each active SYMMETRY bond k of B, with Q its star partner: `symmetric_to(A, X, &d)` must
    ///    give a node S and a d node (a node that is symmetric to itself has no d node), and the bond c is
    ///    `all_coincident_to(S, Q, &d, &c, null)`.
    /// 3. Else the result is `false`.
    fn find_active_representative(&self, h: Id<Bond>, flags: &mut RepresentativeFlags) -> bool {
        if !self.bonds[h].passive {
            return true;
        }
        let a = self.bonds[h].g_node;
        let b = self.other_node(h);
        for k in self.active_stack(a, ConstraintKind::SYMMETRY) {
            let kd = self.bonds[k].d_node;
            if self.symmetry_star_of_d(kd).is_some_and(|s| flags.stars.contains(&s)) {
                continue;
            }
            let partner = self.star_partner(k);
            let Some((s, _)) = self.symmetric_to(b, self.star_axis(kd)) else {
                continue;
            };
            let Some(c) = self.all_coincident_bond(partner, s) else {
                continue;
            };
            if flags.d_nodes.insert(self.bonds[c].d_node) && self.find_active_representative(c, flags) {
                return true;
            }
        }
        for k in self.active_stack(b, ConstraintKind::SYMMETRY) {
            let kd = self.bonds[k].d_node;
            if self.symmetry_star_of_d(kd).is_some_and(|s| flags.stars.contains(&s)) {
                continue;
            }
            let partner = self.star_partner(k);
            let Some((s, Some(_))) = self.symmetric_to(a, self.star_axis(kd)) else {
                continue;
            };
            let Some(c) = self.all_coincident_bond(s, partner) else {
                continue;
            };
            if flags.d_nodes.insert(self.bonds[c].d_node) && self.find_active_representative(c, flags) {
                return true;
            }
        }
        false
    }

    /// The static `prune_tan_on_self_symmetric_circle(h)` (0xa80070) of the first bond `h` of an end star d node.
    /// O(t) in the TANGENT bonds of the end.
    ///
    /// 1. The end (the g node of `h`) must be a circle (the type 2 or 12).
    /// 2. For each active TANGENT bond of the end (`store_all_active(7)`, 0xa800e4) from the top of the stack, to a
    ///    circle C with a concentric point (`concentric_point(false)`, 0xa80165): if the help point test of its d
    ///    node ([`Self::ladder_help_points_test`]) is true, the original walks the rungs of the tangents
    ///    (`DCM2_tangents_on_self_sym_circle::next_rung`, 0xa80439), which can prune.
    ///
    /// Measured: in all the measured models, no end is a circle (no call in the function).
    ///
    /// # Panics
    ///
    /// For the TANGENT of step 2 with the test true: task B.4.
    pub(in crate::system) fn prune_tan_on_self_symmetric_circle(&mut self, h: Id<Bond>) -> bool {
        let end = self.bonds[h].g_node;
        if !circle_kind(self.geometry(end).kind) {
            return false;
        }
        for t in self.active_stack(end, ConstraintKind::TANGENT) {
            let circle = self.other_node(t);
            if !circle_kind(self.geometry(circle).kind) || self.concentric_point(circle, false).is_none() {
                continue;
            }
            assert!(
                !self.ladder_help_points_test(self.bonds[t].d_node),
                "DCM2_tangents_on_self_sym_circle::next_rung (0xa80439) of a TANGENT to a self-symmetric circle in \
                 prune_tan_on_self_symmetric_circle (0xa80070) comes with task B.4"
            );
        }
        false
    }

    /// The static `prune_extra_sym_case_1(d)` (0xa6a700) of the type 41 d node `d`. O(c·b) for c COINCIDENT bonds of
    /// the ends and b bonds of their centres.
    ///
    /// 1. gact (slot 282) must be a point, and the circle count of its global data (+12) must be more than 1.
    /// 2. One stack gets the active COINCIDENT bonds of gact, then of goth (`store_all_active(6)`, 0xa6a79f and
    ///    0xa6a7b1). It must have more than 1 bond.
    /// 3. For each bond from the top of the stack, to a circle C (the type 2 or 12) with a concentric point P
    ///    (`concentric_point(false)`, 0xa6a885) that is coincident to the axis (slot 287, `coincident_to`, 0xa6a8a3):
    ///    for each active COINCIDENT bond of P (0xa6a8f8, more than 1 bond) to a circle C2 that is not in the
    ///    identity class of C and that is tangent to the axis (`tangent_to(C2, axis)`, 0xa6a9c5,
    ///    [`Self::tangent_to`]), more tests (0xa6a9ea thru 0xa6ab7a) can give `prune(14)` (0xa6acf8) and
    ///    `DCM2_prune_repeated_constraint`.
    ///
    /// Measured: in `x2_comsol_mirror` the stack of step 2 has 1 bond or less. In 166 generated models the stack
    /// has more bonds (the call at 0xa6a7cb), and in 45 of them a circle has a concentric
    /// point. Only in the COMSOL seeds 3151 and 11421 that point is coincident to the axis, and the original does not
    /// call `tangent_to`.
    ///
    /// # Panics
    ///
    /// For a circle C2 of step 3: task B.4.
    pub(in crate::system) fn prune_extra_sym_case_1(&mut self, d: Id<DNode>) -> bool {
        let (gact, goth, axis) = self.symmetry_star_nodes(d);
        let circles = self.partitions[self.partition_of(gact)].global_data.circles;
        if self.geometry(gact).kind != GeometryKind::POINT || circles <= 1 {
            return false;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(gact, ConstraintKind::COINCIDENT, None, &mut stack);
        self.store_active_bonds_of_kind(goth, ConstraintKind::COINCIDENT, None, &mut stack);
        if stack.len() <= 1 {
            return false;
        }
        for &h in stack.iter().rev() {
            let circle = self.other_node(h);
            if !circle_kind(self.geometry(circle).kind) {
                continue;
            }
            let Some(centre) = self.concentric_point(circle, false) else {
                continue;
            };
            if !self.coincident_to(centre, axis) {
                continue;
            }
            let around = self.active_stack(centre, ConstraintKind::COINCIDENT);
            if around.len() <= 1 {
                continue;
            }
            let class = self.g_nodes[circle].identity_class;
            assert!(
                around.iter().all(|&k| {
                    let other = self.other_node(k);
                    !circle_kind(self.geometry(other).kind)
                        || (class > 0 && self.g_nodes[other].identity_class == class)
                        || !self.tangent_to(other, axis)
                }),
                "the prunes of a circle tangent to the axis in prune_extra_sym_case_1 (0xa6a9ea thru 0xa6ad8d) come \
                 with task B.4"
            );
        }
        false
    }

    /// The static `prune_misc_case_14(h)` (0xa4e740) of the first bond `h` of the gact star d node. O(c²·b) in the
    /// COINCIDENT bonds of gact, of its lines, and of goth.
    ///
    /// 1. gact (the g node of `h`) must be a point. goth is its star partner (`DCM2_h_node::star_partner`, 0xa4e7d1).
    /// 2. For each active COINCIDENT bond of gact (`store_all_active(6)`, 0xa4e805) from the top of the stack, to a
    ///    line L: for each active COINCIDENT bond of L (0xa4e8ed) to a point P that is not in the identity class of
    ///    gact or of goth: M = `line_through_points(P, goth)` (0xa4e98b, [`Self::line_through_points`]). M must not
    ///    be null and not in the class of L.
    /// 3. L2 = `parallel_line_to(goth, L)` (0xa4e9cb) and M2 = `parallel_line_to(gact, M)` (0xa4e9ee,
    ///    [`Self::parallel_line_to`]) must not be null. X = `intersection_point(M2, L2)` (0xa4ea1c) must not be null,
    ///    and `symmetry_between(P, X)` (0xa4ea42, [`Self::symmetry_between`]) must give a bond.
    /// 4. Then `intersection_point(axis, axis of that bond)` (0xa4ea7c). If it is not null, more tests can give the
    ///    three prunes and constraint loops of the function.
    ///
    /// Measured: in `x2_comsol_mirror` and in 7 of the 67 COMSOL models of the class "agree" (for example the seeds
    /// 5563, 5995, and 11216), M is null in each call. In 3 generated models (for example the COMSOL seeds 4693 and
    /// 16654) the original calls `parallel_line_to`.
    ///
    /// # Panics
    ///
    /// For an intersection point of the two axes in step 4: task B.4.
    pub(in crate::system) fn prune_misc_case_14(&mut self, h: Id<Bond>) -> bool {
        let gact = self.bonds[h].g_node;
        if self.geometry(gact).kind != GeometryKind::POINT {
            return false;
        }
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("the gact bond of a type 41 d node is a bond of a symmetry star");
        let goth = self
            .star_partner_of(star, gact)
            .expect("gact has a star partner (DCM2_h_node::star_partner, 0xa4e7d1)");
        let axis = self.star_third_node(star);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h1 in self.active_stack(gact, ConstraintKind::COINCIDENT) {
            let line = self.other_node(h1);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for h2 in self.active_stack(line, ConstraintKind::COINCIDENT) {
                let point = self.other_node(h2);
                let c = class(point);
                if self.geometry(point).kind != GeometryKind::POINT || (c > 0 && (class(gact) == c || class(goth) == c))
                {
                    continue;
                }
                let Some(through) = self.line_through_points(point, goth) else {
                    continue;
                };
                if class(line) > 0 && class(through) == class(line) {
                    continue;
                }
                let Some((l2, _)) = self.parallel_line_to(goth, line) else {
                    continue;
                };
                let Some((m2, _)) = self.parallel_line_to(gact, through) else {
                    continue;
                };
                let Some((x, ..)) = self.intersection_point(m2, l2) else {
                    continue;
                };
                let Some(hs) = self.symmetry_between(point, x) else {
                    continue;
                };
                let other_axis = self.star_axis(self.bonds[hs].d_node);
                assert!(
                    self.intersection_point(axis, other_axis).is_none(),
                    "the intersection of two symmetry axes and the prunes of prune_misc_case_14 (0xa4ea7c) come with \
                     task B.4"
                );
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The property bit 1 of a CONCENTRIC (d +284), which `concentric_point` walks through
    const CONCENTRIC_PROPERTY: i32 = 2;

    /// A model with the shapes 1, 2, … (the application ids), a SYMMETRIC 100 of the nodes 1 and 2 about the node
    /// 3 with its star, and the active constraints (type, a, b) with the ids 101, … Each node gets its own identity
    /// class (its id). The property bits of a constraint are 0, or the bit 1 for a CONCENTRIC. The result has the
    /// system, the g nodes, and the type 41 d node of the star.
    fn model(shapes: &[Shape], constraints: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        s.app.dimensions.insert(100, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).unwrap())
            .collect();
        let d = s.add_d3(AppPtr::from_addr(100), g[0], g[1], g[2]).expect("a SYMMETRIC");
        for (a, &(kind, x, y)) in (101..).zip(constraints) {
            s.app.dimensions.insert(a, (kind, 0.0));
            let c = s.add_d(AppPtr::from_addr(a), g[x - 1], g[y - 1]).expect("a constraint");
            s.activate(c);
            s.d_nodes[c].properties = if kind == DType::Concentric {
                CONCENTRIC_PROPERTY
            } else {
                0
            };
        }
        s.prepare_symmetric_for_resolve(d, true);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        let axis = s
            .active_bonds(g[2])
            .into_iter()
            .map(|h| s.bonds[h].d_node)
            .find(|&x| s.d_nodes[x].kind == ConstraintKind::AXIS_SYMMETRY)
            .expect("the type 41 d node of the star");
        (s, g, axis)
    }

    /// The lines 1 and 2 symmetric about the line 3, the point 4 on the lines 1 and 2, and the point 5 on the line 3
    fn lines(more: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let shapes = [
            Shape::Line([0.0, 1.0], [1.0, 1.0]),
            Shape::Line([0.0, -1.0], [1.0, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Point([2.0, 1.0]),
            Shape::Point([3.0, 0.0]),
        ];
        let mut constraints = vec![
            (DType::Coincident, 4, 1),
            (DType::Coincident, 4, 2),
            (DType::Coincident, 5, 3),
        ];
        constraints.extend_from_slice(more);
        model(&shapes, &constraints)
    }

    /// The points 1 and 2 symmetric about the line 3, the circle 4 through the points 1 and 2, the centre 5 of the
    /// circle 4 (a CONCENTRIC) on the line 3, and the circle 6
    fn circles(more: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let shapes = [
            Shape::Point([0.0, 1.0]),
            Shape::Point([0.0, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([1.0, 0.0], 1.5),
            Shape::Point([1.0, 0.0]),
            Shape::Circle([1.0, 1.0], 1.0),
        ];
        let mut constraints = vec![
            (DType::Coincident, 1, 4),
            (DType::Coincident, 2, 4),
            (DType::Concentric, 5, 4),
            (DType::Coincident, 5, 3),
        ];
        constraints.extend_from_slice(more);
        model(&shapes, &constraints)
    }

    /// The points 1 and 2 symmetric about the line 3, the line 4 through the point 1 and the point 5, and the line 6
    fn points(more: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let shapes = [
            Shape::Point([0.0, 1.0]),
            Shape::Point([0.0, -1.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Point([2.0, 1.0]),
            Shape::Line([2.0, 1.0], [-2.0, -2.0]),
        ];
        let mut constraints = vec![(DType::Coincident, 1, 4), (DType::Coincident, 5, 4)];
        constraints.extend_from_slice(more);
        model(&shapes, &constraints)
    }

    #[test]
    fn symmetric_lines_with_a_common_point_off_the_axis_give_no_prune() {
        let (mut s, _, d) = lines(&[]);
        let [h0, h1] = s.symmetry_end_bonds(d);
        assert!(!s.prune_symmetric_lines_coi_to_self_symm_point(d));
        assert!(!s.prune_coi_on_self_symmetric_circle(d), "gact is not a point");
        assert!(!s.prune_symmetric_points_coi_to_self_symm_circle(d));
        assert!(!s.prune_extra_sym_case_1(d));
        assert!(!s.prune_misc_case_14(h0));
        assert!(!s.prune_tan_on_self_symmetric_circle(h0), "the end is not a circle");
        assert!(!s.prune_tan_on_self_symmetric_circle(h1));
    }

    #[test]
    fn the_common_point_of_symmetric_lines_on_the_axis_prunes_the_coincident_of_gact() {
        let (mut s, g, d) = lines(&[(DType::Coincident, 4, 3)]);
        let (gact, goth, _) = s.symmetry_star_nodes(d);
        let (point, h22, h23) = s.intersection_point(gact, goth).expect("the point 4");
        assert_eq!(point, g[3]);
        assert!(
            !s.bonds[h22].passive,
            "the bond on the point is active: its own representative"
        );
        assert!(s.prune_symmetric_lines_coi_to_self_symm_point(d));
        assert!(s.bonds[h22].passive, "prune(14) of the d node of h22");
        assert!(!s.bonds[h23].passive);
    }

    #[test]
    fn a_fan_of_two_symmetric_lines_ends_at_the_other_end() {
        let (s, g, d) = lines(&[]);
        let [h0, _] = s.symmetry_end_bonds(d);
        let end = s.bonds[h0].g_node;
        let axis = s.star_axis(s.bonds[h0].d_node);
        assert_eq!((end, axis), (g[0], g[2]));
        assert_eq!(s.symmetric_to(axis, end), None, "step 1");
        let (l2, _) = s.symmetric_to(end, axis).expect("L2");
        assert_eq!(l2, g[1]);
        assert_eq!(s.symmetric_to(axis, l2), None, "no L3");
    }

    /// [`lines`] with the type classes of `initialise_type_classes(0, …)` with two empty lists
    fn lines_with_classes(more: &[(DType, usize, usize)]) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g, d) = lines(more);
        let main = s.main;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        (s, g, d)
    }

    #[test]
    fn the_vertex_of_a_fan_is_the_common_point_of_its_lines() {
        let (mut s, g, d) = lines_with_classes(&[]);
        let [h0, h1] = s.symmetry_end_bonds(d);
        let flagged = [g[0], g[2], g[1]];
        let vertex = s.fan_vertex(&flagged).expect("the point 4");
        assert_eq!(vertex.node, g[3]);
        let coincident = |x: Id<GNode>| s.bonds[s.coincident_bond_to(g[3], x).unwrap()].d_node;
        assert_eq!((vertex.first, vertex.second), (coincident(g[1]), coincident(g[0])));
        // The two bonds of the vertex are the bonds of the vertex items: no prune.
        assert!(!s.prune_vertices_of_symmetry_fans(h0));
        assert!(!s.prune_vertices_of_symmetry_fans(h1));
        // With the lines 1 and 3 only, the class of the line 3 has no item to the class of the point 4.
        assert!(s.fan_vertex(&[g[0], g[2]]).is_none());
    }

    #[test]
    #[should_panic(expected = "the prune of a COINCIDENT at the vertex of a symmetry fan")]
    fn a_third_line_of_the_fan_through_the_vertex_stops_the_rule() {
        let (mut s, _, d) = lines_with_classes(&[(DType::Coincident, 4, 3)]);
        let [h0, _] = s.symmetry_end_bonds(d);
        s.prune_vertices_of_symmetry_fans(h0);
    }

    #[test]
    fn a_point_on_the_two_ends_with_no_line_through_goth_gives_no_prune() {
        let (mut s, _, d) = points(&[]);
        let [h0, _] = s.symmetry_end_bonds(d);
        assert!(!s.prune_misc_case_14(h0));
        assert!(!s.prune_coi_on_self_symmetric_circle(d), "no circle");
        assert!(!s.prune_symmetric_points_coi_to_self_symm_circle(d));
        assert!(!s.prune_symmetric_lines_coi_to_self_symm_point(d), "gact is not a line");
    }

    /// The line 6 goes through goth and the point 5 of the line 4 of gact, but goth has no line parallel to the line
    /// 4 (`parallel_line_to`), thus no prune. A line 7 of goth parallel to the line 4 and no line of gact parallel to
    /// the line 6 also give no prune.
    #[test]
    fn a_line_through_goth_with_no_parallel_lines_gives_no_misc_case_14() {
        let (mut s, g, d) = points(&[(DType::Coincident, 5, 6), (DType::Coincident, 2, 6)]);
        let [h0, _] = s.symmetry_end_bonds(d);
        assert!(!s.prune_misc_case_14(h0));
        s.app.shapes.insert(7, Shape::Line([0.0, -1.0], [1.0, 0.0]));
        let line = s.add_g(AppPtr::from_addr(7)).unwrap();
        s.g_nodes[line].identity_class = 7;
        s.app.dimensions.insert(110, (DType::Coincident, 0.0));
        let c = s.add_d(AppPtr::from_addr(110), g[1], line).unwrap();
        s.activate(c);
        s.g_nodes[line].classes[0] = 3;
        s.g_nodes[g[3]].classes[0] = 3;
        assert_eq!(s.parallel_line_to(g[1], g[3]).map(|x| x.0), Some(line));
        assert_eq!(s.parallel_line_to(g[0], g[5]), None);
        assert!(!s.prune_misc_case_14(h0));
    }

    #[test]
    fn a_circle_through_the_two_ends_with_its_centre_on_the_axis_prunes_the_coincident_of_goth() {
        let (mut s, _, d) = circles(&[]);
        let (gact, goth, _) = s.symmetry_star_nodes(d);
        let circle = s
            .active_stack(gact, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|h| s.other_node(h))
            .find(|&c| super::circle_kind(s.geometry(c).kind))
            .expect("a circle on gact");
        let h29 = s
            .coincident_bond_to(circle, goth)
            .expect("the COINCIDENT of the circle and goth");
        assert!(!s.bonds[h29].passive);
        // The COINCIDENT of the axis and the centre is active, thus the ladder walk gives `true` at its first bond.
        assert!(s.prune_coi_on_self_symmetric_circle(d));
        assert!(s.bonds[h29].passive);
    }

    #[test]
    fn a_circle_whose_centre_is_off_the_axis_gives_no_prune() {
        let (mut s, g, d) = circles(&[]);
        // The centre 5 gets the identity class 0: no bond of the axis goes to its class.
        s.g_nodes[g[4]].identity_class = 0;
        assert!(!s.prune_coi_on_self_symmetric_circle(d));
        assert!(!s.prune_extra_sym_case_1(d));
        let _ = s.globals.options.set_key(10_510, 0, || false);
        assert!(!s.prune_symmetric_points_coi_to_self_symm_circle(d));
    }

    #[test]
    fn the_centre_on_the_axis_with_one_bond_gives_no_prune_in_extra_case_1() {
        let (mut s, g, d) = circles(&[]);
        let p = s.partition_of(g[0]);
        s.partitions[p].global_data.circles = 2;
        assert!(!s.prune_extra_sym_case_1(d));
        // A second circle on the centre that is not tangent to the axis also gives no prune.
        let (mut s, g, d) = circles(&[(DType::Coincident, 5, 6)]);
        let p = s.partition_of(g[0]);
        s.partitions[p].global_data.circles = 2;
        assert!(!s.prune_extra_sym_case_1(d));
    }

    #[test]
    #[should_panic(expected = "a circle tangent to the axis in prune_extra_sym_case_1")]
    fn a_circle_on_the_centre_tangent_to_the_axis_stops_extra_case_1() {
        let (mut s, g, d) = circles(&[(DType::Coincident, 5, 6), (DType::Tangent, 6, 3)]);
        let p = s.partition_of(g[0]);
        s.partitions[p].global_data.circles = 2;
        s.prune_extra_sym_case_1(d);
    }

    /// The circles 1 and 2 symmetric about the line 3, the circle 4 tangent to the circle 1, and the centre 5 of the
    /// circle 4 (a CONCENTRIC)
    fn tangent_circles() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let shapes = [
            Shape::Circle([0.5, 1.0], 0.25),
            Shape::Circle([0.5, -1.0], 0.25),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Circle([1.0, 1.0], 0.25),
            Shape::Point([1.0, 1.0]),
        ];
        model(&shapes, &[(DType::Tangent, 4, 1), (DType::Concentric, 5, 4)])
    }

    #[test]
    #[should_panic(expected = "prune_tan_on_self_symmetric_circle (0xa80070)")]
    fn a_tangent_circle_with_a_centre_stops_the_tangent_rule() {
        let (mut s, g, d) = tangent_circles();
        let [h0, _] = s.symmetry_end_bonds(d);
        assert_eq!(s.bonds[h0].g_node, g[0]);
        s.prune_tan_on_self_symmetric_circle(h0);
    }

    #[test]
    fn the_other_end_with_no_tangent_gives_no_prune_in_the_tangent_rule() {
        let (mut s, g, d) = tangent_circles();
        let [_, h1] = s.symmetry_end_bonds(d);
        assert_eq!(s.bonds[h1].g_node, g[1]);
        assert!(!s.prune_tan_on_self_symmetric_circle(h1));
    }

    /// [`circles`] with the type classes of `initialise_type_classes(0, …)` with two empty lists
    fn circles_with_classes() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let (mut s, g, d) = circles(&[]);
        let main = s.main;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        (s, g, d)
    }

    #[test]
    #[should_panic(expected = "prune_symmetric_points_coi_to_self_symm_circle (0xa80df7)")]
    fn the_class_of_the_axis_with_a_coincident_to_the_centre_stops_the_rule() {
        let (mut s, g, d) = circles_with_classes();
        assert!(s.use_type_classes());
        assert!(s.class_coincident_bond(g[2], g[4]).is_some());
        s.prune_symmetric_points_coi_to_self_symm_circle(d);
    }

    #[test]
    fn the_class_of_the_axis_with_no_coincident_to_the_centre_gives_no_prune() {
        let (mut s, g, d) = circles_with_classes();
        s.g_nodes[g[4]].identity_class = 0;
        assert_eq!(s.class_coincident_bond(g[2], g[4]), None);
        assert!(!s.prune_symmetric_points_coi_to_self_symm_circle(d));
    }

    #[test]
    #[should_panic(expected = "prune_symmetric_points_coi_to_self_symm_circle (0xa80df7)")]
    fn the_symmetric_points_on_a_circle_with_its_centre_on_the_axis_stop_the_rule() {
        let (mut s, _, d) = circles(&[]);
        // Option 10510 (equivalence processing) 0: the rule reads the stack of the axis, not the type classes.
        let _ = s.globals.options.set_key(10_510, 0, || false);
        assert!(!s.use_type_classes());
        s.prune_symmetric_points_coi_to_self_symm_circle(d);
    }
}
