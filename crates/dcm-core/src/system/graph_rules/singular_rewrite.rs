//! `DCM2_rewrite_singular_cases_p1(system)` (0x92a3d0, decompiled line 1085 of `prune_overconstrained`, 0x644410):
//! the rewrites of the singular configurations of points and circles (`DCM2_rewrite_singular`).
//!
//! The rule walks the unknown list from the head. Each point (the type 0) gets the three point cases, and each
//! circle (the types 2 and 12) gets the two circle cases. The result is `true` if a case changes the graph. The
//! rewrite object holds the manager globals, the global data, the g node, and the system (refer to
//! `DCM2_rewrite_singular::execute`, 0x92a2f0, which has the same steps).
//!
//! - `process_point_case_1` (0x927320): a point with rigid DISTANCE d nodes to a fixed line and to a fixed circle in
//!   a singular configuration (the geometry solver of the two bonds) gets a fixed internal line.
//! - `process_point_case_2` (0x9260d0): a point that is COINCIDENT to a line and has a rigid DISTANCE to a parallel
//!   line. `replace_point_distances` (0x925650) replaces the DISTANCE d nodes from the points of one line to the other
//!   line by one DISTANCE between the two lines.
//! - `process_point_case_3` (0x926620): three points with rigid DISTANCE d nodes whose values give a degenerate
//!   triangle get a common line.
//! - `process_circle_case_1` (0x929c20): two circles that are TANGENT and COINCIDENT to a fixed point get a fixed
//!   internal line through the point.
//! - `process_circle_case_2` (0x928140): `DCM2_rewrite_singular_circle_case_2::rewrite` (0x92af60) of a circle with an
//!   internal equal distance.
//!
//! `DCM2_rewrite_singular_cases_2(system)` (0x92a5a0, decompiled line 1102 of `prune_overconstrained`) walks the
//! unknown list again, and gives each equal size `process_equal_distance` (0x929450): two hes nodes between a point
//! and a line of two parallel lines get a new internal equal distance.
//!
//! Measured with `callgrind` on the `matrix` scenarios of the seeds 0 thru 799 (task C.1mi): the walks of the point
//! cases 1 and 3 and of the circle case 1 get to their last tests, but no act of a case runs. The walk of the point
//! case 2 gets to `same_direction_class` in 15 scenarios.

use std::collections::HashSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::NodeStatus;
use crate::system::move_evaluate::G_MOVED;
use crate::system::nodes::{Bond, DNode, GNode, VNode};
use crate::system::type_classes::{FcState, GComp, TcItem, TypeClass};
use crate::system::{Partition, System};

/// The constraint type DISTANCE
const DISTANCE: i32 = 0;
/// The constraint type PERPENDICULAR
const PERPENDICULAR: i32 = 5;
/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;
/// The constraint type TANGENT
const TANGENT: i32 = 7;

/// A group of `get_ed_stacks` (0x9279e0): the lines L1 and L2 of two hes nodes between a point and a line, the point
/// P1 of the first hes node, and the half spaces of the two lines in their dimension data (+92 or +96).
#[derive(Clone, Copy, Debug)]
struct SingularEdGroup {
    /// The lines L1 and L2
    lines: [Id<GNode>; 2],
    /// The point P1 of the first hes node
    point: Id<GNode>,
    /// The half spaces of the line ends of the two hes nodes
    half_spaces: [i32; 2],
}
/// The bit 1 of the d node flag word +296: the d node is between two fixed geometries
const D_BETWEEN_FIXED: u32 = 2;
/// The rigidity `DCM_DIMENSION_RIGID` of a `DCM2_dimension`
const RIGID: i32 = 1;
/// The `DCM_alignment` ANTI_ALIGN of `DCM2_g_node::relative_alignment`
const ANTI_ALIGN: i32 = 3;
/// The `DCM_alignment` ALIGN of `DCM2_g_node::relative_alignment`
const ALIGN: i32 = 2;

impl<F: Application> System<F> {
    /// `DCM2_rewrite_singular_cases_p1(system)` (0x92a3d0) of the partition `p`. The result is `true` if a case
    /// changes the graph. O(n · c) for n nodes of the unknown list and c the cost of the cases.
    ///
    /// The walk reads the next node of the list after the cases. The new internal lines of the cases go to the head
    /// of the unknown list, thus the walk does not get to them, and the walk of a copy of the list is the same walk.
    ///
    /// - A point: the cases 1, 2, and 3 in this sequence. The case 3 runs also after a result `true`.
    /// - A circle: slot 270 (`equal_dist`) of a circle is the base function, which gives null. Then the circle
    ///   cases 1 and 2.
    ///
    /// # Panics
    ///
    /// As the cases.
    pub(crate) fn rewrite_singular_cases_p1(&mut self, p: Id<Partition>) -> bool {
        let unknown = crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut result = false;
        for g in unknown {
            let kind = self.geometry(g).kind.0;
            if kind == 0 {
                let first = self.singular_point_case_1(g);
                let second = self.singular_point_case_2(p, g);
                let third = self.singular_point_case_3(g);
                result |= first || second || third;
            } else if kind == 2 || kind == 12 {
                assert!(
                    !self.is_equal_dist(g),
                    "DCM2_rewrite_singular::process_equal_distance (0x929450) of a circle with slot 270 comes with \
                     task B.4"
                );
                let first = self.singular_circle_case_1(g);
                let second = self.singular_circle_case_2(p, g);
                result |= first || second;
            }
        }
        result
    }

    /// `DCM2_rewrite_singular_cases_2(system)` (0x92a5a0, decompiled line 1102 of `prune_overconstrained`) of the
    /// partition `p`. The result is `true` if a case changes the graph. O(n · c) for n nodes of the unknown list and c
    /// the cost of the cases.
    ///
    /// The rule walks the unknown list from the head, and reads the next node after the cases (the new nodes go into
    /// the system dimension list). Only a node with slot 270 (`equal_dist`) acts: an equal size gets
    /// `process_equal_distance` ([`Self::singular_equal_distance`]). The geometry type of an equal size is not 0, 2,
    /// or 12, thus the point and circle cases of the rule do not occur.
    pub(crate) fn rewrite_singular_cases_2(&mut self, p: Id<Partition>) -> bool {
        let unknown = crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut result = false;
        for g in unknown {
            // A case can erase an equal size of a later node of the walk (a merge of two sizes): the walk of the live
            // list of the original does not get to it.
            if !self.g_nodes.contains(g) {
                continue;
            }
            if self.is_equal_dist(g) && self.singular_equal_distance(p, g) {
                result = true;
            }
        }
        result
    }

    /// `DCM2_rewrite_singular::process_equal_distance()` (0x929450) of the equal size `g`. The result is `true` if
    /// the function makes an internal equal distance. O(h²·b) for h active hes nodes and b bonds.
    ///
    /// With two active hes nodes or more, `get_ed_stacks` (0x9279e0, [`Self::singular_ed_groups`]) gives the groups.
    /// For each group from the last one (the top of the stack): if `equal_distance_with(L1, L2, L1, P1)` is `false`,
    /// a new `DCM2_equal_distance_d_node(null, L1, L2, L1, P1, D)` (0x463fa0) in the system dimension list D: its
    /// dimension data gets the half spaces +92 = h1 and +96 = h2, and its internal dimension data (`new_dd_from_hps`)
    /// the half space +92 = h1. Then slot 39 (`just_constructed`), slot 51 (`initialise(false, true, false)`), and
    /// slot 89 (`prepare_for_resolve(true, null, null)`). Measured with `gdb` in the `matrix` sessions of the seeds 19
    /// and 65: 378 and 1,864 calls of the function, and no make.
    ///
    /// # Panics
    ///
    /// As [`Self::prepare_equal_distance_for_resolve`].
    fn singular_equal_distance(&mut self, p: Id<Partition>, g: Id<GNode>) -> bool {
        if self.equal_size(g).active <= 1 {
            return false;
        }
        let groups = self.singular_ed_groups(g);
        let list = self.partitions[p].system_dimensions;
        let mut result = false;
        for group in groups.into_iter().rev() {
            let SingularEdGroup {
                lines: [l1, l2],
                point,
                half_spaces: [h1, h2],
            } = group;
            if self.equal_distance_with(l1, l2, l1, point) {
                continue;
            }
            let d = self.construct_plain_d_node(l1, l2, ConstraintKind::EQUAL_DISTANCE, list);
            self.d_nodes[d].extra = [Some(l1), Some(point)];
            let mut internal = self.new_dd_from_hps(AppPtr::NULL, ConstraintKind::EQUAL_DISTANCE, l1, point);
            internal.half_spaces[0] = h1;
            self.d_nodes[d].internal = Some(Box::new(internal));
            self.d_nodes[d].data.half_spaces = [h1, h2];
            self.just_constructed(d);
            self.initialise_d_node_with(d, Some(false));
            self.prepare_equal_distance_for_resolve(d, true);
            result = true;
        }
        result
    }

    /// `DCM2_rewrite_singular::get_ed_stacks(stack, half_spaces, &n)` (0x9279e0) of the equal size `g`: the groups
    /// from the bottom of the stack. O(h²·b) for h active hes nodes and b bonds.
    ///
    /// For each active hes node H1 (`DCM2_equal_size_util::get_next_hes`, from the head) between a point P1 (the
    /// component 512, `DCM2_h_node::applies_to`) and a line L1 (1025), and each later active hes node H2 between a
    /// point P2 and a line L2: L1 and L2 must be parallel (`DCM2_g_node::parallel`, the class +148), the pairs (L1,
    /// L2) and (P1, P2) must not have one identity class (+144, more than 0), P1 must be coincident to L2 and P2 to L1
    /// (`coincident_to`), and `equal_distance_with(L1, L2, L1, P1)` must be `false`. Then the stack gets L1, L2, L1,
    /// and P1, and the half spaces get the half space of L1 in H1, of L2 in H2, of L1 in H1, and of P1 in H1.
    fn singular_ed_groups(&self, g: Id<GNode>) -> Vec<SingularEdGroup> {
        let es = self.equal_size(g);
        let hes = es.hes[..es.active].to_vec();
        let id = |x: Id<GNode>| self.g_nodes[x].identity_class;
        let one_class = |a: Id<GNode>, b: Id<GNode>| id(a) > 0 && id(a) == id(b);
        let parallel = |a: Id<GNode>, b: Id<GNode>| {
            let c = self.g_nodes[a].classes[0];
            c != 0 && self.g_nodes[b].classes[0] == c
        };
        let mut groups = Vec::new();
        for (i, &d1) in hes.iter().enumerate() {
            let Some((p1, l1, h1)) = self.singular_point_line(d1) else {
                continue;
            };
            for &d2 in &hes[i + 1..] {
                let Some((p2, l2, h2)) = self.singular_point_line(d2) else {
                    continue;
                };
                if parallel(l1, l2)
                    && !one_class(l1, l2)
                    && !one_class(p1, p2)
                    && self.coincident_to(p1, l2)
                    && self.coincident_to(p2, l1)
                    && !self.equal_distance_with(l1, l2, l1, p1)
                {
                    groups.push(SingularEdGroup {
                        lines: [l1, l2],
                        point: p1,
                        half_spaces: [h1, h2],
                    });
                }
            }
        }
        groups
    }

    /// The point P, the line L, and the half space of L of the hes d node `d` between a point (the component 512 of
    /// its bond) and a line (1025), or `None`. The half spaces of the dimension data are +92 for the first bond and
    /// +96 for its pair. O(1).
    fn singular_point_line(&self, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>, i32)> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let half_spaces = self.d_nodes[d].data.half_spaces;
        let (point, line, half_space) = match (self.applies_to(h1), self.applies_to(h2)) {
            (GComp::POSITION, GComp::LINE) => (h1, h2, half_spaces[1]),
            (GComp::LINE, GComp::POSITION) => (h2, h1, half_spaces[0]),
            _ => return None,
        };
        Some((self.bonds[point].g_node, self.bonds[line].g_node, half_space))
    }

    /// The bond items of the class `c` from the head (the list +104). O(b) for b items (the copy).
    fn singular_items(&self, c: Id<TypeClass>) -> Vec<Id<TcItem>> {
        self.type_classes.class(c).items.clone()
    }

    /// The next item after `t` in the circular list of the class `c`, or `None` if the next item is the head. The
    /// original reads the next link (+16) of `t` and compares it with the head that it reads again. O(b) for b items.
    ///
    /// # Panics
    ///
    /// If `t` is no longer in the list of `c`: the original reads the link of an erased item.
    fn singular_next_item(&self, c: Id<TypeClass>, t: Id<TcItem>) -> Option<Id<TcItem>> {
        let items = &self.type_classes.class(c).items;
        let at = items.iter().position(|&x| x == t).unwrap_or_else(|| {
            panic!("DCM2_rewrite_singular (0x92a3d0) reads the next item of a bond item that left its type class")
        });
        items.get(at + 1).copied()
    }

    /// The class at the other end of the item `t` (+80 → +8 → +24). O(1).
    ///
    /// # Panics
    ///
    /// For an item with no other item: the original reads a null pointer.
    fn singular_partner(&self, t: Id<TcItem>) -> Id<TypeClass> {
        self.other_end_class(t)
            .expect("a bond item of DCM2_rewrite_singular (0x92a3d0) has the item of the other end")
    }

    /// The d node of the bond of the item `t` (+64 → +56). O(1).
    fn singular_d(&self, t: Id<TcItem>) -> Id<DNode> {
        self.bonds[self.type_classes.items[t].bond].d_node
    }

    /// The g node at the other end of the bond `h` (+64 → +8 → +24). O(1).
    fn singular_pair_g(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (+64)");
        self.bonds[pair].g_node
    }

    /// The test of the d nodes that the cases read: the two bonds are active (`DCM2_type_class::active_dnode`,
    /// 0xb353f0: +52 of the bond +120 and of its pair +64), or slot 263 (`within_set`), or the bit 1 of +296 (between
    /// fixed geometries), or `in_parallel_with_dependence(false)` (0x408ab0). O(b) for the last test.
    fn singular_d_used(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair (+64)");
        let active = !self.bonds[first].passive && !self.bonds[pair].passive;
        active
            || self.within_set(d)
            || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0
            || self.in_parallel_with_dependence(d)
    }

    /// Slot 75 of a d node (`DCM2_d_node::fixed_value`, 0x400a10): the rigid bit (+232 bit 0), or a type that is not a
    /// dimension (`DCM2_v_node::a_dimension`). O(1).
    fn singular_fixed_value(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].rigid || !crate::numeric::cache::a_dimension(self.d_nodes[d].kind)
    }

    /// The static `rigid_bond(item)` (0x9255a0): the d node of the item is used ([`Self::singular_d_used`]), has no
    /// equal size (slot 77), has a fixed value (slot 75), has no variable (+128), and the class of the other end has
    /// no contradiction. O(n) for the variable test.
    fn singular_rigid_bond(&self, t: Id<TcItem>) -> bool {
        let d = self.singular_d(t);
        if !self.singular_d_used(d)
            || self.equal_size_of_d(d).is_some()
            || !self.singular_fixed_value(d)
            || self.dimension_has_variable(d)
        {
            return false;
        }
        self.other_end_class(t)
            .is_some_and(|c| !self.type_classes.class(c).includes_contradiction())
    }

    /// [`Self::singular_class_constrained`] for the callers outside of this rule (`existing_bond` of the between-fixed
    /// bonds). O(b) for b items, plus the offset step.
    pub(crate) fn type_class_constrained(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
        a3: bool,
        a4: bool,
        a5: bool,
    ) -> Option<Id<Bond>> {
        self.singular_class_constrained(this, a1, kind, a3, a4, a5)
    }

    /// `DCM2_type_class::constrained(a1, kind, a3, a4, a5)` (0xb34370) of `this`: the bond of the first item from the
    /// head whose other end is `a1` and whose d node has the type `kind`. O(b) for b items, plus the offset step.
    ///
    /// With `a3`, the d node must be used ([`Self::singular_d_used`]). With `a5`, a COINCIDENT item of a class that is
    /// not a point class first gets `offset_constrained` ([`Self::singular_offset_constrained`]), whose result returns
    /// at once. With `a4`, a dimension type must be rigid.
    fn singular_class_constrained(
        &self,
        this: Id<TypeClass>,
        a1: Id<TypeClass>,
        kind: i32,
        a3: bool,
        a4: bool,
        a5: bool,
    ) -> Option<Id<Bond>> {
        let point_class = self.type_classes.class(this).kind() == GComp::POSITION;
        for t in self.singular_items(this) {
            if self.other_end_class(t) != Some(a1) {
                continue;
            }
            let d = self.singular_d(t);
            if a3 && !self.singular_d_used(d) {
                continue;
            }
            let t_kind = self.d_nodes[d].kind;
            if t_kind.0 == COINCIDENT && a5 && !point_class {
                if let Some(h) = self.singular_offset_constrained(t, a1, kind, a3, a4) {
                    return Some(h);
                }
            }
            if t_kind.0 == kind && (!a4 || !crate::numeric::cache::a_dimension(t_kind) || self.d_nodes[d].rigid) {
                return Some(self.type_classes.items[t].bond);
            }
        }
        None
    }

    /// `DCM2_type_class::offset_constrained(item, a2, kind, a4, a5)` (0xb34830) of the class of the item `t`: the
    /// class C of the other end of `t` must not be a point class, and the g node of the other end or the g node of `t`
    /// must be an offset node (slot 12 of its node data, `offset_node`). Then `constrained(a2, kind, a4, a5, false)`
    /// of C. O(b) for b items of C.
    fn singular_offset_constrained(
        &self,
        t: Id<TcItem>,
        a2: Id<TypeClass>,
        kind: i32,
        a4: bool,
        a5: bool,
    ) -> Option<Id<Bond>> {
        let c = self.singular_partner(t);
        if self.type_classes.class(c).kind() == GComp::POSITION {
            return None;
        }
        let h = self.type_classes.items[t].bond;
        let offset = |g: Id<GNode>| self.g_nodes[g].offset_parent.is_some();
        if !offset(self.singular_pair_g(h)) && !offset(self.bonds[h].g_node) {
            return None;
        }
        self.singular_class_constrained(c, a2, kind, a4, a5, false)
    }

    /// `DCM2_type_class::same_direction_class(a1)` (0xb33cd0): `DCM2_g_node::same_direction_class` (0x27d7a0) of the
    /// first members (+80 → +56) of the two classes. Two directed nodes with two direction classes compare the
    /// classes, and else the two nodes. A node that is not directed gives `false`. O(1).
    ///
    /// # Panics
    ///
    /// If the make of the type classes of a member stopped: the direction class is not known.
    fn singular_same_direction_class(&self, a: Id<TypeClass>, b: Id<TypeClass>) -> bool {
        let first = |c: Id<TypeClass>| {
            *self
                .type_classes
                .class(c)
                .members
                .first()
                .expect("a type class of DCM2_rewrite_singular (0x92a3d0) has a member")
        };
        let (ga, gb) = (first(a), first(b));
        if !self.directed(ga) || !self.directed(gb) {
            return false;
        }
        let class = |g: Id<GNode>| self.direction_class(g).unwrap_or_else(|e| panic!("{e}"));
        match (class(ga), class(gb)) {
            (Some(x), Some(y)) => x == y,
            _ => ga == gb,
        }
    }

    /// `DCM2_type_class::type_class(comp)` (0xb33f30) of `c`: the class of the component `comp` of the first member of
    /// `c` in the active tt of the partition of the member, or `None`. O(1).
    fn singular_sub_class(&self, c: Id<TypeClass>, comp: GComp) -> Option<Id<TypeClass>> {
        let class = self.type_classes.class(c);
        if !class.kind().has_sub_component(comp) {
            return None;
        }
        let &first = class.members.first()?;
        let tt = self.active_tt(self.partition_of(first));
        self.type_classes.type_class(first, comp, tt)
    }

    /// `DCM2_g_node::line_class()` (0xb373e0) of `g`: the class of the line entry (1025) of the type nodes of `g` in
    /// the active tt. O(1).
    fn singular_line_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes.type_class(g, GComp::LINE, tt)
    }

    /// `DCM2_g_node::relative_alignment(a1)` (0x3b9700) of `g` in the active tt of its partition. O(1).
    ///
    /// # Panics
    ///
    /// If the direction alignment table has a case that the port does not have.
    fn singular_relative_alignment(&self, g: Id<GNode>, a1: Id<GNode>) -> i32 {
        let p = self.partition_of(g);
        let tt = self.active_tt(p);
        self.relative_alignment(p, tt, g, a1).unwrap_or_else(|e| panic!("{e}"))
    }

    /// `DCM2_h_node::half_space()` (0x61de90) of the bond `h`: the half space +92 of the dimension data of its d node
    /// for the first bond (+120), else +96. O(1).
    fn singular_half_space(&self, h: Id<Bond>) -> i32 {
        let node = &self.d_nodes[self.bonds[h].d_node];
        node.data.half_spaces[usize::from(node.bonds[0] != h)]
    }

    /// `DCM2_rewrite_singular::process_point_case_1()` (0x927320) of the point `g`. O(b²) for b items of the class
    /// of `g`.
    ///
    /// The class of `g` (`DCM2_g_node::type_class()`) must exist and must not be fixed (the state 3). The walk of its
    /// items from the head looks for an item whose d node is a rigid DISTANCE with its two bonds active, to a fixed
    /// line class (1025, the state 3). Then the walk of the items from the head looks for an item of the same kind to
    /// a fixed circle class (514). For such two items, the original loads the two bonds into a `DCM2_geometry_solver`
    /// and reads its s index: a singular configuration gets a fixed internal line through the point.
    ///
    /// # Panics
    ///
    /// For such two items: the geometry solver of the case comes with task B.4.
    fn singular_point_case_1(&self, g: Id<GNode>) -> bool {
        let Some(c) = self.node_type_class(g) else {
            return false;
        };
        if self.type_classes.class(c).state == FcState::Fixed {
            return false;
        }
        let fixed_item = |s: &Self, t: Id<TcItem>, comp: GComp| -> bool {
            let d = s.singular_d(t);
            let node = &s.d_nodes[d];
            let first = node.bonds[0];
            let pair = s.bonds[first].pair.expect("a bond of a d node has a pair (+64)");
            if node.kind.0 != DISTANCE || !node.rigid || s.bonds[first].passive || s.bonds[pair].passive {
                return false;
            }
            let other = s.type_classes.class(s.singular_partner(t));
            other.kind() == comp && other.state == FcState::Fixed
        };
        let mut next = self.singular_items(c).first().copied();
        while let Some(t4) = next {
            if fixed_item(self, t4, GComp::LINE) {
                for t10 in self.singular_items(c) {
                    assert!(
                        !fixed_item(self, t10, GComp::CIRCLE),
                        "the geometry solver of DCM2_rewrite_singular::process_point_case_1 (0x927320) for a point \
                         with rigid DISTANCE d nodes to a fixed line and to a fixed circle comes with task B.4"
                    );
                }
            }
            next = self.singular_next_item(c, t4);
        }
        false
    }

    /// `DCM2_rewrite_singular::process_point_case_2()` (0x9260d0) of the point `g`. The result is `true` if
    /// [`Self::replace_point_distances`] gives `true`. O(b² · r) for b items of the class of `g` and r the cost of
    /// that function.
    ///
    /// 1. The last command of the partition (+2800) 4 or 7 gives `false`. The class C of `g` must exist and must not
    ///    be fixed (the state 3).
    /// 2. Each item of C from the head whose d node is a used COINCIDENT ([`Self::singular_d_used`]) to a line class L
    ///    (1025) with no contradiction: each other item of C from the head whose d node is a used rigid DISTANCE with
    ///    no equal size (slot 77), to a line class M with no contradiction, with the direction class of L
    ///    (`same_direction_class`), M not L, and M new in a flagged set of the walk of L. Then, if no call gave
    ///    `true`, [`Self::replace_point_distances`] of L and M.
    fn singular_point_case_2(&mut self, p: Id<Partition>, g: Id<GNode>) -> bool {
        if matches!(self.partitions[p].last_command, 4 | 7) {
            return false;
        }
        let Some(c4) = self.node_type_class(g) else {
            return false;
        };
        if self.type_classes.class(c4).state == FcState::Fixed {
            return false;
        }
        let mut result = false;
        let mut next = self.singular_items(c4).first().copied();
        while let Some(t7) = next {
            let d8 = self.singular_d(t7);
            if self.d_nodes[d8].kind.0 == COINCIDENT && self.singular_d_used(d8) {
                let l = self.singular_partner(t7);
                let class = self.type_classes.class(l);
                if class.kind() == GComp::LINE && !class.includes_contradiction() {
                    result = self.singular_point_case_2_lines(p, c4, t7, l, result);
                }
            }
            next = self.singular_next_item(c4, t7);
        }
        result
    }

    /// The walk of the DISTANCE items of [`Self::singular_point_case_2`] for the COINCIDENT item `t7` of the class
    /// `c4` to the line class `l`. `result` is the result of the earlier calls. O(b · r).
    fn singular_point_case_2_lines(
        &mut self,
        p: Id<Partition>,
        c4: Id<TypeClass>,
        t7: Id<TcItem>,
        l: Id<TypeClass>,
        mut result: bool,
    ) -> bool {
        let mut flagged: HashSet<Id<TypeClass>> = HashSet::new();
        let mut next = self.singular_items(c4).first().copied();
        while let Some(t11) = next {
            if t11 != t7 {
                let d12 = self.singular_d(t11);
                let node = &self.d_nodes[d12];
                if node.kind.0 == DISTANCE
                    && self.singular_d_used(d12)
                    && self.equal_size_of_d(d12).is_none()
                    && self.d_nodes[d12].rigid
                {
                    let m = self.singular_partner(t11);
                    let class = self.type_classes.class(m);
                    if !class.includes_contradiction()
                        && class.kind() == GComp::LINE
                        && self.singular_same_direction_class(l, m)
                        && l != m
                        && flagged.insert(m)
                        && !result
                    {
                        result = self.replace_point_distances(p, l, m);
                    }
                }
            }
            next = self.singular_next_item(c4, t11);
        }
        result
    }

    /// `DCM2_rewrite_singular::replace_point_distances(a1, a2)` (0x925650) of the two parallel line classes `a1` and
    /// `a2`. The result is `true` if the function prunes d nodes. O(b · c) for b items of the two classes and c items
    /// of the point classes.
    ///
    /// 1. E is the bond of `constrained(a2, DISTANCE, true, true, true)` of `a1` (an existing rigid DISTANCE of the
    ///    two classes). With E: the half spaces s1 (of E) and s2 (of its pair), the g nodes A (of E) and B (of its
    ///    pair), the value v (slot 95 of its d node), and the bit `NOT_NEGATIVE` of its dimension data.
    /// 2. The walk of the items of `a1` with the other class `a2`, then of `a2` with `a1`, each from the head. An
    ///    active item whose d node is a DISTANCE with no equal size, to a point class Q with no contradiction that has
    ///    an active COINCIDENT item to the other class (slot 32 with `true`, the bond k):
    ///    - A d node that is not rigid gives `force_contradicted` of `a1` and of `a2` (0xb32a30), and `false`.
    ///    - The value of the d node must be within the linear resolution of v (`ja`), with the same bit
    ///      `NOT_NEGATIVE`. Else `false`. The first such d node gives v and the bit if there is no E.
    ///    - With no A, A and B are the line of the item and the line of the pair of k (for `a2`, B and A).
    ///    - A half space s of the bond of the item that is not 0 must agree with s1 (for `a1`) or s2 (for `a2`) by
    ///      the relative alignment of A (or B) and the line of the item: ALIGN with the same half space, or
    ///      ANTI_ALIGN with the other half space. Else `false`. With s1 (or s2) at 0, it becomes s, or the other
    ///      half space for ANTI_ALIGN.
    ///    - The bond of the item and k go onto the two stacks.
    /// 3. With no bond on the stack, the result is `false`. Else, with no E: the rigid DISTANCE of A and B with the
    ///    value v (`make_constraint(A, B, DISTANCE, system_dimension_list, null, false, dimension, true, NOT_SPECIFIED,
    ///    3, false)`), the bit `NOT_NEGATIVE`, the half spaces s1 and s2 (+92, +96), and `DCM2_dynamic_root_update`.
    /// 4. Each bond of the stack from the top: slot 58 (`prune(14)`) of its d node and the constraint loop
    ///    "process_point_case_2(implied)" with the new DISTANCE, else "process_point_case_2(occ)" with the d node of E
    ///    (`collect_constraint_loops(0)`). The result is `true`.
    ///
    /// # Panics
    ///
    /// For the paths of `collect_constraint_loops(2)` (`add_auto_paths`, task K.5), and as the readers of the classes.
    fn replace_point_distances(&mut self, p: Id<Partition>, a1: Id<TypeClass>, a2: Id<TypeClass>) -> bool {
        let existing = self.singular_class_constrained(a1, a2, DISTANCE, true, true, true);
        let mut s1 = 0;
        let mut s2 = 0;
        let mut line_a: Option<Id<GNode>> = None;
        let mut line_b: Option<Id<GNode>> = None;
        let mut value = 0.0;
        let mut not_negative = false;
        let mut have = false;
        if let Some(e) = existing {
            let d = self.bonds[e].d_node;
            let pair = self.bonds[e].pair.expect("a bond of a d node has a pair (+64)");
            s1 = self.singular_half_space(e);
            line_a = Some(self.bonds[e].g_node);
            s2 = self.singular_half_space(pair);
            line_b = Some(self.bonds[pair].g_node);
            value = self.solved_value(d);
            have = true;
            not_negative = self.d_nodes[d].data.flags & flags::NOT_NEGATIVE != 0;
        }
        let linear = self.globals.resolutions.linear;
        let mut distances: Vec<Id<Bond>> = Vec::new();
        let mut coincidents: Vec<Id<Bond>> = Vec::new();
        for side in 0..2 {
            let (this, other) = if side == 0 { (a1, a2) } else { (a2, a1) };
            let mut next = self.singular_items(this).first().copied();
            while let Some(t) = next {
                next = self.singular_next_item(this, t);
                let item = &self.type_classes.items[t];
                let h = item.bond;
                let d = self.bonds[h].d_node;
                if item.passive || self.d_nodes[d].kind.0 != DISTANCE || self.equal_size_of_d(d).is_some() {
                    continue;
                }
                let q = self.singular_partner(t);
                let class = self.type_classes.class(q);
                if class.includes_contradiction() || class.kind() != GComp::POSITION {
                    continue;
                }
                let Some(k) = self.coincident_bond(q, other, true) else {
                    continue;
                };
                if !self.d_nodes[d].rigid {
                    self.overdefine_class(a1);
                    self.overdefine_class(a2);
                    return false;
                }
                let v = self.solved_value(d);
                let bit = self.d_nodes[d].data.flags & flags::NOT_NEGATIVE != 0;
                if have {
                    // `comisd |v0 − v|, r` with `ja` (0x925b6f): a NaN does not stop.
                    if (value - v).abs() > linear || not_negative != bit {
                        return false;
                    }
                } else {
                    not_negative = bit;
                    value = v;
                }
                if line_a.is_none() {
                    let (own, far) = (self.bonds[h].g_node, self.singular_pair_g(k));
                    if side == 1 {
                        line_b = Some(own);
                        line_a = Some(far);
                    } else {
                        line_a = Some(own);
                        line_b = Some(far);
                    }
                }
                let s = self.singular_half_space(h);
                if s != 0 {
                    let own = self.bonds[h].g_node;
                    let (reference, target) = if side == 1 {
                        (line_b.expect("B is set with A"), &mut s2)
                    } else {
                        (line_a.expect("A is set"), &mut s1)
                    };
                    let alignment = self.singular_relative_alignment(reference, own);
                    if *target == 0 {
                        *target = if alignment == ANTI_ALIGN {
                            i32::from(s == 1) + 1
                        } else {
                            s
                        };
                    } else if !(alignment == ALIGN && *target == s) && (alignment != ANTI_ALIGN || *target == s) {
                        return false;
                    }
                }
                distances.push(h);
                coincidents.push(k);
                have = true;
            }
        }
        if distances.is_empty() {
            return false;
        }
        let made = if existing.is_none() {
            let (a, b) = (
                line_a.expect("A is set with a bond on the stack"),
                line_b.expect("B is set with a bond on the stack"),
            );
            Some(self.make_singular_distance(p, a, b, value, not_negative, [s1, s2]))
        } else {
            None
        };
        while let Some(h) = distances.pop() {
            let d = self.bonds[h].d_node;
            self.prune_d_node(d, NodeStatus::Pruned);
            let k = coincidents
                .pop()
                .expect("the two stacks of replace_point_distances (0x925650) have the same size");
            if !self.collect_constraint_loops(p, 0) {
                continue;
            }
            let mut members = vec![VNode::D(d)];
            if let Some(c) = made {
                // With `collect_constraint_loops(2)`, the loop also gets `add_path` of the two lines (1), the d node
                // of k, and `add_auto_paths` at the end.
                assert!(
                    !self.collect_constraint_loops(p, 2),
                    "add_auto_paths (0x317f60) of the loop of replace_point_distances (0x925650) comes with task K.5"
                );
                members.push(VNode::D(c));
            } else {
                let e = existing.expect("the occ loop has the existing DISTANCE");
                members.push(VNode::D(self.bonds[k].d_node));
                members.push(VNode::D(self.bonds[e].d_node));
            }
            self.partitions[p].plan.singular_loops.push(members);
        }
        true
    }

    /// The new DISTANCE of step 3 of [`Self::replace_point_distances`] between the lines `a` and `b`. O(1) plus the
    /// type classes and the root update.
    ///
    /// `make_constraint(a, b, DISTANCE, system_dimension_list, null, false, dimension, true, NOT_SPECIFIED, 3,
    /// false)` (0x5f0ff0) with a `DCM2_dimension(DISTANCE, value, RIGID)`: the d node constructor with the dimension
    /// at the head of the list, slot 39 (`just_constructed`), and slot 51 (`initialise(0, true, false)`), which calls
    /// slot 38 (`set_rigidity`) and slot 210 (the type classes). a5 is false and the alignment is not specified, thus
    /// no other step follows. Then the bit `NOT_NEGATIVE` of the dimension data (+120), the half spaces (+92, +96),
    /// and `DCM2_dynamic_root_update` (0x43a300).
    fn make_singular_distance(
        &mut self,
        p: Id<Partition>,
        a: Id<GNode>,
        b: Id<GNode>,
        value: f64,
        not_negative: bool,
        half_spaces: [i32; 2],
    ) -> Id<DNode> {
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_internal_d_node(a, b, ConstraintKind::DISTANCE, list, Some(value));
        self.d_nodes[d].data.rigidity = RIGID;
        self.just_constructed(d);
        self.initialise_new_d_node(d);
        self.set_rigidity(VNode::D(d));
        self.update_type_classes_of_new_d(p, d);
        let data = &mut self.d_nodes[d].data;
        if not_negative {
            data.flags |= flags::NOT_NEGATIVE;
        } else {
            data.flags &= !flags::NOT_NEGATIVE;
        }
        data.half_spaces = half_spaces;
        self.d_dynamic_root_update(d);
        d
    }

    /// `DCM2_rewrite_singular::process_point_case_3()` (0x926620) of the point `g`. O(b³ · c) for b items of the
    /// classes and c the cost of the line tests.
    ///
    /// The class P of `g` must exist and have no contradiction. Each item of P from the head with a rigid bond
    /// (`rigid_bond`) whose d node is a DISTANCE to a point, to a class Q that has no common line with P
    /// (`mutual_coincident(Q, 1025, null, true)`, slot 47): each other item of P from the head with a rigid bond
    /// whose d node is a DISTANCE to a point, to a class R that is not Q, gets [`Self::singular_point_case_3_third`].
    /// A third DISTANCE whose three values give a degenerate triangle is the act of the case.
    ///
    /// # Panics
    ///
    /// For the act (`find_common_line`, the COINCIDENT d nodes to the common line, and the prune): task B.4.
    fn singular_point_case_3(&self, g: Id<GNode>) -> bool {
        let Some(c49) = self.node_type_class(g) else {
            return false;
        };
        if self.type_classes.class(c49).includes_contradiction() {
            return false;
        }
        let point_distance = |s: &Self, t: Id<TcItem>| -> bool {
            let h = s.type_classes.items[t].bond;
            s.singular_rigid_bond(t)
                && s.d_nodes[s.bonds[h].d_node].kind.0 == DISTANCE
                && s.geometry(s.singular_pair_g(h)).kind == GeometryKind::POINT
        };
        let mut next = self.singular_items(c49).first().copied();
        while let Some(t50) = next {
            if point_distance(self, t50) {
                let q = self.singular_partner(t50);
                let h50 = self.type_classes.items[t50].bond;
                if self.mutual_coincident_classes(c49, q, GComp::LINE, true).is_empty() {
                    let mut inner = self.singular_items(c49).first().copied();
                    while let Some(t4) = inner {
                        if point_distance(self, t4) && self.singular_partner(t4) != q {
                            let degenerate = self.singular_point_case_3_third(q, h50, t4);
                            assert!(
                                !degenerate,
                                "the act of DCM2_rewrite_singular::process_point_case_3 (0x926620) for three points \
                                 with DISTANCE values of a degenerate triangle comes with task B.4"
                            );
                        }
                        inner = self.singular_next_item(c49, t4);
                    }
                }
            }
            next = self.singular_next_item(c49, t50);
        }
        false
    }

    /// The search of the third DISTANCE of [`Self::singular_point_case_3`] from the class R of the item `t4` (the
    /// DISTANCE of P to R) back to the class Q (the DISTANCE `h50` of P to Q), and the test of the triangle. The result
    /// is `true` for a degenerate triangle. O(b³) for b items of the classes.
    ///
    /// Each item of R from the head with a rigid bond:
    ///
    /// - A DISTANCE to Q is the third DISTANCE.
    /// - A COINCIDENT to a line class L with a COINCIDENT item of Q to L (`constrained(L, COINCIDENT, true, false,
    ///   true)` of Q): the COINCIDENT item c1 of R to a line of the direction class of L or perpendicular to it
    ///   (`line_coi_and_ang(R, dir L, false)`) with the line class M of its far end, and the COINCIDENT item c2 of Q to a
    ///   line of the direction class of M (`line_coi_and_ang(Q, dir M, true)`) with the line class N of its far end.
    ///   Then the items of M from the head with a rigid bond: a DISTANCE to N is the third DISTANCE. A COINCIDENT to a
    ///   point class S: each item of S with a rigid bond whose d node is a DISTANCE to a point of the class T, with a
    ///   COINCIDENT item of T to N, a common line class K of S and T (slot 47, the top of the stack), and a
    ///   PERPENDICULAR of the direction classes of K and M: the DISTANCE of S to T is the third DISTANCE.
    ///
    /// With the values u (of `h50`), v (of `t4`), and w (of the third DISTANCE, `DCM2_d_node::value`, slot 95) and the
    /// linear resolution r, the triangle is degenerate if r > |u − v − w|, r > |v − u − w|, or r > |w − u − v| (`ja`).
    fn singular_point_case_3_third(&self, q: Id<TypeClass>, h50: Id<Bond>, t4: Id<TcItem>) -> bool {
        let r = self.singular_partner(t4);
        let h4 = self.type_classes.items[t4].bond;
        let mut third: Option<Id<Bond>> = None;
        let mut next = self.singular_items(r).first().copied();
        while let Some(t9) = next {
            if self.singular_rigid_bond(t9) {
                let h9 = self.type_classes.items[t9].bond;
                let d10 = self.bonds[h9].d_node;
                let c11 = self.singular_partner(t9);
                match self.d_nodes[d10].kind.0 {
                    DISTANCE if c11 == q => {
                        third = Some(h9);
                        break;
                    }
                    COINCIDENT if self.type_classes.class(c11).kind() == GComp::LINE => {
                        if let Some(h) = self.singular_point_case_3_lines(q, r, c11) {
                            third = Some(h);
                            break;
                        }
                    }
                    _ => {}
                }
            }
            next = self.singular_next_item(r, t9);
        }
        let Some(h18) = third else {
            return false;
        };
        let u = self.solved_value(self.bonds[h50].d_node);
        let v = self.solved_value(self.bonds[h4].d_node);
        let w = self.solved_value(self.bonds[h18].d_node);
        let linear = self.globals.resolutions.linear;
        linear > (u - v - w).abs() || linear > (v - u - w).abs() || linear > (w - u - v).abs()
    }

    /// The COINCIDENT step of [`Self::singular_point_case_3_third`] for the COINCIDENT item of R to the line class
    /// `l`: the third DISTANCE through the lines, or `None`. O(b²).
    fn singular_point_case_3_lines(&self, q: Id<TypeClass>, r: Id<TypeClass>, l: Id<TypeClass>) -> Option<Id<Bond>> {
        self.singular_class_constrained(q, l, COINCIDENT, true, false, true)?;
        let dir_l = self.singular_sub_class(l, GComp::DIRECTION);
        let c1 = self.singular_line_coi_and_ang(r, dir_l, false)?;
        let m = self
            .singular_line_class(self.singular_pair_g(c1))
            .expect("process_point_case_3 (0x926620) reads the line class M of the far line");
        let dir_m = self.singular_sub_class(m, GComp::DIRECTION);
        let c2 = self.singular_line_coi_and_ang(q, dir_m, true)?;
        let n = self.singular_line_class(self.singular_pair_g(c2));
        let mut next = self.singular_items(m).first().copied();
        while let Some(t17) = next {
            if self.singular_rigid_bond(t17) {
                let h17 = self.type_classes.items[t17].bond;
                let s = self.singular_partner(t17);
                match self.d_nodes[self.bonds[h17].d_node].kind.0 {
                    DISTANCE if Some(s) == n => return Some(h17),
                    COINCIDENT if self.type_classes.class(s).kind() == GComp::POSITION => {
                        if let Some(h) = self.singular_point_case_3_points(s, n, m) {
                            return Some(h);
                        }
                    }
                    _ => {}
                }
            }
            next = self.singular_next_item(m, t17);
        }
        None
    }

    /// The point step of [`Self::singular_point_case_3_lines`] for the point class `s` COINCIDENT to the line class
    /// `m`, with the line class `n`. O(b²).
    fn singular_point_case_3_points(
        &self,
        s: Id<TypeClass>,
        n: Option<Id<TypeClass>>,
        m: Id<TypeClass>,
    ) -> Option<Id<Bond>> {
        let mut next = self.singular_items(s).first().copied();
        while let Some(t21) = next {
            next = self.singular_next_item(s, t21);
            let h21 = self.type_classes.items[t21].bond;
            if !self.singular_rigid_bond(t21)
                || self.d_nodes[self.bonds[h21].d_node].kind.0 != DISTANCE
                || self.geometry(self.singular_pair_g(h21)).kind != GeometryKind::POINT
            {
                continue;
            }
            let t = self.singular_partner(t21);
            // A null class N matches no item.
            let Some(n) = n else {
                continue;
            };
            if self
                .singular_class_constrained(t, n, COINCIDENT, true, false, true)
                .is_none()
            {
                continue;
            }
            let Some(common) = self.mutual_coincident_classes(s, t, GComp::LINE, true).first().copied() else {
                continue;
            };
            let dir_k = self
                .singular_sub_class(common.class, GComp::DIRECTION)
                .expect("process_point_case_3 (0x926620) reads the direction class of the common line");
            let dir_m = self
                .singular_sub_class(m, GComp::DIRECTION)
                .expect("process_point_case_3 (0x926620) reads the direction class of M");
            if self
                .singular_class_constrained(dir_k, dir_m, PERPENDICULAR, true, false, true)
                .is_some()
            {
                return Some(h21);
            }
        }
        None
    }

    /// The static `line_coi_and_ang(a1, a2, a3)` (0x925410): the bond of the first item of `a1` from the head with a
    /// rigid bond (`rigid_bond`) whose d node is a COINCIDENT to a line, whose line has the direction class `a2`
    /// (with `a3`), or whose direction class D is perpendicular to `a2` (`constrained(a2, PERPENDICULAR, true, false,
    /// true)` of D, without `a3`, also for D = `a2`). O(b²).
    ///
    /// # Panics
    ///
    /// For a line with no direction class without `a3`: the original reads a null class.
    fn singular_line_coi_and_ang(&self, a1: Id<TypeClass>, a2: Option<Id<TypeClass>>, a3: bool) -> Option<Id<Bond>> {
        let mut next = self.singular_items(a1).first().copied();
        while let Some(t) = next {
            next = self.singular_next_item(a1, t);
            if !self.singular_rigid_bond(t) {
                continue;
            }
            let h = self.type_classes.items[t].bond;
            if self.d_nodes[self.bonds[h].d_node].kind.0 != COINCIDENT
                || self.geometry(self.singular_pair_g(h)).kind != GeometryKind::LINE
            {
                continue;
            }
            let dir = self.singular_sub_class(self.singular_partner(t), GComp::DIRECTION);
            if a3 {
                if dir == a2 {
                    return Some(h);
                }
                continue;
            }
            let (dir, a2) = (
                dir.expect("line_coi_and_ang (0x925410) reads the direction class of a line"),
                a2.expect("line_coi_and_ang (0x925410) reads the direction class a2"),
            );
            if self
                .singular_class_constrained(dir, a2, PERPENDICULAR, true, false, true)
                .is_some()
            {
                return Some(h);
            }
        }
        None
    }

    /// The static `coi_to_a_fixed_point(g, a2)` (0x925140): `true` if a point at the other end of an active COINCIDENT
    /// bond of `g` (`store_all_active(6)`, from the top) is in a fixed set (`fixed_set`). With `a2`, a point of the
    /// identity class (+144, more than 0) of `a2` does not count. O(b · n).
    fn singular_coi_to_a_fixed_point(&self, g: Id<GNode>, a2: Option<Id<GNode>>) -> bool {
        self.active_stack(g, ConstraintKind::COINCIDENT).into_iter().any(|h| {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                return false;
            }
            if let Some(a2) = a2 {
                let class = self.g_nodes[a2].identity_class;
                if class > 0 && class == self.g_nodes[point].identity_class {
                    return false;
                }
            }
            self.fixed_set_node(point, None).is_some()
        })
    }

    /// `true` if `g` is in a fixed set, is dragged directly, or has the bit 5 of +488 ([`G_MOVED`]). O(n).
    fn singular_held(&self, g: Id<GNode>) -> bool {
        self.fixed_set_node(g, None).is_some()
            || self.being_dragged_directly(g, false)
            || self.g_nodes[g].flags & G_MOVED != 0
    }

    /// `DCM2_rewrite_singular::process_circle_case_1()` (0x929c20) of the circle `g`. O(b² · n).
    ///
    /// The circle must not be in a fixed set, dragged directly, or moved (the bit 5 of +488), and must be COINCIDENT
    /// to a point in a fixed set ([`Self::singular_coi_to_a_fixed_point`]). Then each active TANGENT bond of the
    /// circle (`store_all_active(7)`, from the top) to a circle E (the type 2) of a different identity class:
    ///
    /// 1. E must not be held ([`Self::singular_held`]), and the two circles must have an intersection point P
    ///    (`intersection_point`) that is not held.
    /// 2. E and the circle must be COINCIDENT to a fixed point of a different identity class from P.
    /// 3. The TANGENT must not have a specified alignment (the flag 0x40 of its dimension data), and its circle root of
    ///    the chirality 1 must not be `DCM2_dm_circle_root_tangent_outside`.
    /// 4. No tangent line of the circle or of E goes through P (`there_is_a_tangent_line`, 0x929ba0).
    ///
    /// Then the original makes a fixed internal line through P, with a COINCIDENT of P and two TANGENT d nodes.
    ///
    /// # Panics
    ///
    /// For a TANGENT that passes the steps 1 to 3: `there_is_a_tangent_line_on_symmetric_ladder` (0x9297c0) and the
    /// act come with task B.4.
    fn singular_circle_case_1(&self, g: Id<GNode>) -> bool {
        if self.singular_held(g) || !self.singular_coi_to_a_fixed_point(g, None) {
            return false;
        }
        for h in self.active_stack(g, ConstraintKind::TANGENT) {
            let e = self.other_node(h);
            if self.geometry(e).kind.0 != 2 {
                continue;
            }
            let class = self.g_nodes[e].identity_class;
            if class > 0 && self.g_nodes[g].identity_class == class {
                continue;
            }
            if self.singular_held(e) {
                continue;
            }
            let Some((point, _, _)) = self.intersection_point(g, e) else {
                continue;
            };
            if !self.singular_coi_to_a_fixed_point(e, Some(point))
                || !self.singular_coi_to_a_fixed_point(g, Some(point))
                || self.singular_held(point)
            {
                continue;
            }
            let tangent = self.bonds[h].d_node;
            let node = &self.d_nodes[tangent];
            if node.data.flags & flags::ALIGNMENT_SPECIFIED != 0
                || crate::measure::roots::CircleRoot(node.circle_roots[1]).tangent_outside()
            {
                continue;
            }
            panic!(
                "there_is_a_tangent_line (0x929ba0) and the act of DCM2_rewrite_singular::process_circle_case_1 \
                 (0x929c20) for two TANGENT circles COINCIDENT to a fixed point come with task B.4"
            );
        }
        false
    }

    /// `DCM2_rewrite_singular::process_circle_case_2()` (0x928140) of the circle `g` in the partition `p`: the circle
    /// must not be dragged directly or moved (the bit 5 of +488). Then `DCM2_rewrite_singular_circle_case_2::rewrite(g,
    /// D)` (0x92af60) with D the system dimension list. O(t·c·b²) for t TANGENT items, c concentric circles, and b
    /// items of a class.
    ///
    /// The rewrite acts only with [`Self::use_type_classes`]. Each stack of the original gets the bonds of the items
    /// from the head of the list, and the walks read the stacks from the top: the port reads the lists from the tail.
    ///
    /// 1. With no internal equal distance of the class of `g` to a different class ([`Self::singular_ed_items`]), the
    ///    result is `false`. C is the concentric point of `g` (`concentric_point(true)`).
    /// 2. The circles: the active internal DISTANCE items of the class of `g` to a circle concentric to `g`, from the
    ///    top, give the circle once for each class (`get_all_active<DCM2_equal_dist_and_conc_circle>`, 0x92a790, and
    ///    a flagged set). The walk reads the circles in the sequence of their first occurrence from the top.
    /// 3. For each active TANGENT item of the class of `g` to a line L (from the top, 0x92ad70) whose class has an
    ///    internal equal distance: the axis A is the line of the top COINCIDENT item of the class of C to a line
    ///    (0x92ab80) if it is perpendicular to L (`DCM2_g_node::perpendicular`), else none. The original tests only
    ///    that item.
    /// 4. For each circle K: the first internal equal distance E of the class of `g` whose other end has the identity
    ///    class (+144) of K, and the first internal equal distance F of the class of L whose equal size (slot 76) has
    ///    the identity class of the equal size of E. The other end M of F must be a line, and the classes of K and M
    ///    must not have a TANGENT (`constrained(7, true, false, true)`, 0xb34370).
    /// 5. For each active COINCIDENT item of the class of K to a point P (from the top, 0x92a990): the classes of M
    ///    and P must have a COINCIDENT X (`constrained(6, true, false, true)`), and the class of P must have an
    ///    internal equal distance to a point. Then C becomes a new concentric point if it is null
    ///    (`make_concentric_point`). With no A, A is a new internal line ([`Self::singular_axis_line`]). A gets a
    ///    COINCIDENT to C and to P if their classes are not constrained, and a PERPENDICULAR to M if the two lines are
    ///    not perpendicular (`make_constraint`, 0x5f12d0). X gets slot 58 (`prune(14)`).
    ///
    /// The result is `true` if the rewrite makes a line or a d node.
    ///
    /// # Panics
    ///
    /// For a node with no type class: the original reads the items of a null class. Also for the panics of the
    /// called functions.
    fn singular_circle_case_2(&mut self, p: Id<Partition>, g: Id<GNode>) -> bool {
        if self.being_dragged_directly(g, false) || self.g_nodes[g].flags & G_MOVED != 0 || !self.use_type_classes() {
            return false;
        }
        let c = self.singular_class_of(g);
        if self.singular_ed_items(c).is_empty() {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let mut centre = self.concentric_point(g, true);
        let circles = self.singular_concentric_circles(g, c);
        let mut result = false;
        for t in self.singular_items_of(c, TANGENT, GeometryKind::LINE).into_iter().rev() {
            let line = self.singular_pair_g(self.type_classes.items[t].bond);
            let lc = self.singular_class_of(line);
            if self.singular_ed_items(lc).is_empty() {
                continue;
            }
            let mut axis = centre.and_then(|point| {
                let k = self.singular_class_of(point);
                let first = *self.singular_items_of(k, COINCIDENT, GeometryKind::LINE).last()?;
                let a = self.singular_pair_g(self.type_classes.items[first].bond);
                self.perpendicular(a, line).then_some(a)
            });
            for &circle in &circles {
                let Some(m) = self.singular_equal_size_line(c, lc, circle) else {
                    continue;
                };
                let (kc, mc) = (self.singular_class_of(circle), self.singular_class_of(m));
                if self
                    .singular_class_constrained(kc, mc, TANGENT, true, false, true)
                    .is_some()
                {
                    continue;
                }
                for q in self
                    .singular_items_of(kc, COINCIDENT, GeometryKind::POINT)
                    .into_iter()
                    .rev()
                {
                    let point = self.singular_pair_g(self.type_classes.items[q].bond);
                    let pc = self.singular_class_of(point);
                    let mc = self.singular_class_of(m);
                    let Some(x) = self.singular_class_constrained(mc, pc, COINCIDENT, true, false, true) else {
                        continue;
                    };
                    let to_point = self.singular_ed_items(pc).into_iter().any(|s| {
                        let other = self.singular_pair_g(self.type_classes.items[s].bond);
                        self.geometry(other).kind == GeometryKind::POINT
                    });
                    if !to_point {
                        continue;
                    }
                    let centre_point = match centre {
                        Some(point) => point,
                        None => {
                            let point = self.make_concentric_point(g, list);
                            centre = Some(point);
                            point
                        }
                    };
                    let a = match axis {
                        Some(a) => a,
                        None => {
                            let a = self.singular_axis_line(centre_point, m);
                            axis = Some(a);
                            result = true;
                            a
                        }
                    };
                    let (cc, ac) = (self.singular_class_of(centre_point), self.singular_class_of(a));
                    if self
                        .singular_class_constrained(cc, ac, COINCIDENT, true, false, true)
                        .is_none()
                    {
                        self.singular_make_constraint(p, centre_point, a, ConstraintKind::COINCIDENT);
                        result = true;
                    }
                    let (pc, ac) = (self.singular_class_of(point), self.singular_class_of(a));
                    if self
                        .singular_class_constrained(pc, ac, COINCIDENT, true, false, true)
                        .is_none()
                    {
                        self.singular_make_constraint(p, point, a, ConstraintKind::COINCIDENT);
                        result = true;
                    }
                    if !self.perpendicular(m, a) {
                        self.singular_make_constraint(p, m, a, ConstraintKind::PERPENDICULAR);
                        result = true;
                    }
                    let _ = self.prune_d_node(self.bonds[x].d_node, NodeStatus::Pruned);
                }
            }
        }
        result
    }

    /// The type class of `g` (`DCM2_g_node::type_class`) in the rewrite of the circle case 2. O(1).
    ///
    /// # Panics
    ///
    /// For a node with no type class: the original reads the items of a null class.
    fn singular_class_of(&self, g: Id<GNode>) -> Id<TypeClass> {
        self.node_type_class(g)
            .expect("DCM2_rewrite_singular_circle_case_2::rewrite (0x92af60) reads the type class of a node")
    }

    /// `DCM2_type_class::active_dnode(d)` (0xb353f0): the first bond of `d` and its pair are active. O(1).
    fn singular_active_dnode(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair (+64)");
        !self.bonds[first].passive && !self.bonds[pair].passive
    }

    /// The items of the class `c` from the head, of an active d node (`active_dnode`) that is an internal equal
    /// distance to a different class: the stacks of the rewrite of the circle case 2. O(b) for b items.
    fn singular_ed_items(&self, c: Id<TypeClass>) -> Vec<Id<TcItem>> {
        self.singular_items(c)
            .into_iter()
            .filter(|&t| {
                let d = self.singular_d(t);
                self.singular_active_dnode(d)
                    && self.an_internal_equal_distance(d)
                    && self.other_end_class(t) != Some(c)
            })
            .collect()
    }

    /// `DCM2_type_class::get_all_active` with a `DCM2_tangent_line_hnode_filter` (0x92ad70), a
    /// `DCM2_coincident_line_hnode_filter` (0x92ab80), or a `DCM2_coincident_point_hnode_filter` (0x92a990) of the
    /// class `c`: the items from the head of an active d node of the type `kind`, whose other end has the geometry
    /// type `other` and a different class. O(b) for b items.
    fn singular_items_of(&self, c: Id<TypeClass>, kind: i32, other: GeometryKind) -> Vec<Id<TcItem>> {
        self.singular_items(c)
            .into_iter()
            .filter(|&t| {
                let d = self.singular_d(t);
                self.singular_active_dnode(d)
                    && self.d_nodes[d].kind.0 == kind
                    && self
                        .geometry(self.singular_pair_g(self.type_classes.items[t].bond))
                        .kind
                        == other
                    && self.other_end_class(t) != Some(c)
            })
            .collect()
    }

    /// The circles of the step 2 of [`Self::singular_circle_case_2`]: `get_all_active<DCM2_equal_dist_and_conc_circle>`
    /// (0x92a790) of the class `c` of the circle `g`, then the walk from the top with a flagged set of the classes
    /// (`DCM2_flagged_nodes_base::push`, 0x500660, gives `true` for a class with no flag). Each circle with a new class
    /// goes onto a second stack, and the result is that stack from the top. O(b·k) for b items and k classes.
    fn singular_concentric_circles(&self, g: Id<GNode>, c: Id<TypeClass>) -> Vec<Id<GNode>> {
        let mut flagged = Vec::new();
        let mut pushed = Vec::new();
        for t in self.singular_items(c).into_iter().rev() {
            let d = self.singular_d(t);
            let other = self.singular_pair_g(self.type_classes.items[t].bond);
            if self.singular_active_dnode(d)
                && self.an_internal_equal_distance(d)
                && matches!(self.geometry(other).kind.0, 2 | 12)
                && self.concentric(g, other)
                && self.other_end_class(t) != Some(c)
            {
                let k = self.singular_class_of(other);
                if !flagged.contains(&k) {
                    flagged.push(k);
                    pushed.push(other);
                }
            }
        }
        pushed.reverse();
        pushed
    }

    /// The step 4 of [`Self::singular_circle_case_2`] for the circle `circle`: the line M at the other end of the
    /// equal distance F of the class `lc` of L, or `None`. `c` is the class of the circle of the rewrite. O(b) for b
    /// items.
    fn singular_equal_size_line(&self, c: Id<TypeClass>, lc: Id<TypeClass>, circle: Id<GNode>) -> Option<Id<GNode>> {
        let identity = self.g_nodes[circle].identity_class;
        let e = self.singular_ed_items(c).into_iter().rev().find(|&s| {
            let k = self.g_nodes[self.singular_pair_g(self.type_classes.items[s].bond)].identity_class;
            k > 0 && k == identity
        })?;
        let size = self
            .equal_size_of_d(self.singular_d(e))
            .expect("an internal equal distance has its equal size (slot 76)");
        let size_class = self.g_nodes[size].identity_class;
        let f = self.singular_ed_items(lc).into_iter().rev().find(|&u| {
            let k = self
                .equal_size_of_d(self.singular_d(u))
                .map_or(0, |s| self.g_nodes[s].identity_class);
            k > 0 && k == size_class
        })?;
        let m = self.singular_pair_g(self.type_classes.items[f].bond);
        (self.geometry(m).kind == GeometryKind::LINE).then_some(m)
    }

    /// The axis of the rewrite of the circle case 2 (0x92af60): with d the direction of the line `m` (slot 172,
    /// `direction(true, true)`), `DCM2_new_internal_line((d.y, −d.x), position of C, 0, U)` (0x662a70) with C the
    /// concentric point `centre` (slot 169 with `true`) and U the unknown list of its partition. The line gets its type
    /// classes if the tables can change (`DCM2_g_node::initialise`), the identity class (+144) +2508 + 1, and the
    /// parallel class (+148) +2512 + 1. O(m) in the members of the new classes.
    fn singular_axis_line(&mut self, centre: Id<GNode>, m: Id<GNode>) -> Id<GNode> {
        let p = self.partition_of(centre);
        let view = self.bond_globals().view;
        let d = self.bond_geometry(m).line_direction(&view, true, true);
        let position = self.bond_geometry(centre).value(&view);
        let unknown = self.partitions[p].unknown;
        let line = self.new_internal_line(d3u::geom::Vec2::new(d.y, -d.x), position, 0, unknown);
        if self.modify_type_classes(p) {
            self.create_new_type_classes_of_node(p, line, 0);
            self.create_new_type_classes_of_node(p, line, 1);
        }
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, parallel) = (plan.identity_count, plan.class_counts.0);
        self.g_nodes[line].identity_class = identity;
        self.g_nodes[line].classes[0] = parallel;
        line
    }

    /// `DCM2_g_node::make_constraint(kind, g2, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on `g1` with D
    /// the system dimension list of `p`: [`Self::make_constraint`], the alignment (slot 258), and slot 210 of the
    /// initialise. A PERPENDICULAR then gets `update_parallel_class(g2, −class of g1)`. O(b·(m + b)) for b items and m
    /// members of the classes.
    fn singular_make_constraint(&mut self, p: Id<Partition>, g1: Id<GNode>, g2: Id<GNode>, kind: ConstraintKind) {
        let list = self.partitions[p].system_dimensions;
        let d = self.make_constraint(g1, g2, kind, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        if kind == ConstraintKind::PERPENDICULAR {
            let class = self.g_nodes[g1].classes[0];
            self.update_parallel_class(p, g2, class.wrapping_neg());
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::test_app::{Shape, TestApp};

    /// The lines 1 (y = 0) and 2 (y = 1) with a PARALLEL, the point 3 on the line 1 and the point 4 on the line 2,
    /// and the rigid DISTANCE d nodes of the value `value` of the point 3 to the line 2 and of the point 4 to the line
    /// 1, with the type classes. Return the system, the two lines, and the two DISTANCE d nodes.
    fn parallel_lines(value: f64) -> (System<TestApp>, [Id<GNode>; 2], [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Point([0.0, 0.0]));
        app.shapes.insert(4, Shape::Point([2.0, 1.0]));
        let rows = [
            (1, 2, DType::Parallel, 0.0),
            (3, 1, DType::Coincident, 0.0),
            (4, 2, DType::Coincident, 0.0),
            (3, 2, DType::Distance, value),
            (4, 1, DType::Distance, value),
        ];
        for (i, &(_, _, kind, v)) in rows.iter().enumerate() {
            app.dimensions.insert(10 + i, (kind, v));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d: Vec<_> = rows
            .iter()
            .enumerate()
            .map(|(i, &(a, b, _, _))| {
                s.add_d(AppPtr::from_addr(10 + i), g[a - 1], g[b - 1])
                    .expect("a d node")
            })
            .collect();
        let main = s.main;
        s.initialise_nodes(main, false);
        s.d_nodes[d[3]].rigid = true;
        s.d_nodes[d[4]].rigid = true;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        (s, [g[0], g[1]], [d[3], d[4]])
    }

    #[test]
    fn the_distances_of_the_points_become_one_distance_of_the_two_lines() {
        let (mut s, lines, distances) = parallel_lines(1.0);
        let main = s.main;
        assert!(s.rewrite_singular_cases_p1(main), "the point case 2 acts");
        let list = s.partitions[main].system_dimensions;
        let made = nodes_of(&s.d_nodes, &s.d_lists, list)
            .into_iter()
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::DISTANCE)
            .expect("the new DISTANCE");
        let [h1, h2] = s.d_nodes[made].bonds;
        let ends = [s.bonds[h1].g_node, s.bonds[h2].g_node];
        assert!(
            ends == lines || ends == [lines[1], lines[0]],
            "a DISTANCE of the two lines"
        );
        assert!(s.d_nodes[made].rigid, "a rigid DISTANCE");
        assert!((s.d_nodes[made].data.value - 1.0).abs() < 1.0e-12);
        for d in distances {
            assert!(s.bonds[s.d_nodes[d].bonds[0]].passive, "the pruned DISTANCE of a point");
        }
    }

    #[test]
    fn different_values_change_nothing() {
        let (mut s, _, distances) = parallel_lines(1.0);
        s.d_nodes[distances[1]].data.value = 1.5;
        let main = s.main;
        assert!(!s.rewrite_singular_cases_p1(main));
        let list = s.partitions[main].system_dimensions;
        assert!(s.d_lists[list].head().is_none(), "no new d node");
        for d in distances {
            assert!(!s.bonds[s.d_nodes[d].bonds[0]].passive);
        }
    }
}
