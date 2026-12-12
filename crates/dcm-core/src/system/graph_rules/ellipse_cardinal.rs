//! `DCM2_process_ellipse_cardinal_points` (0x454620, decompiled lines 997 and 1660 of `prune_overconstrained`) with
//! the class `DCM2_ellipse_cardinal`.
//!
//! A cardinal point of an ellipse is a point on the ellipse (an active COINCIDENT) with a fixed help parameter at
//! 0, π/2, π, or 3π/2. The two points at 0 and π are on the major axis, and the two points at π/2 and 3π/2 are on the
//! minor axis. The rule implies the PARALLEL or PERPENDICULAR of a line through such points and the ellipse, and
//! prunes such a constraint if the graph has it already.
//!
//! With an ellipse count (global data +16) more than 0, the rule walks the g nodes of `unknown_list` from the head.
//! Each ellipse (the type 3 or 19) with no parametric extension (slots 108 and 109 of the geometry, null in the port)
//! gets a `DCM2_ellipse_cardinal` ([`Cardinal`]), and `DCM2_ellipse_cardinal::process` (0x454600) if it has a
//! cardinal point. The result is `true` if the sum of the results of `process` is more than 0. At the line 997 the
//! list D is the system dimension list (the imply form). At the line 1660 D is null (the prune form): the original
//! first walks the type classes for the t nodes, if [`System::use_t_nodes`] is `true`.
//!
//! The parts with a port: `collect_cardinal_points` (0x453140), `process` (0x454070), `imply_case_5` (0x451340),
//! `imply_case_10` (0x452040), `prune_case_7` (0x4517a0), `prune_case_2` (0x4511a0), the prune form of
//! `imply_case_8` (0x451960), the tests of `prune_case_9` (0x451c30) up to its first `equal_distance_with`, and the
//! collect of the concentric ellipses of `imply_equal_radius_case_1` (0x4535d0). The other parts stop with a named
//! panic where they can act: the CONCENTRIC of `imply_case_8`, the prune of `prune_case_9`, the cases 11 to 15 (four
//! cardinal points in the prune form), a second ellipse with a cardinal point in `imply_equal_radius_case_1`, and a
//! constraint loop.
//!
//! Measured with `gdb` in the `wide` model of the seed 15345: five calls of `process`. The first (the imply form)
//! makes a PARALLEL of a line through the points at 0 and π and the ellipse in `imply_case_5` (0x451649). The
//! `make_constraint` of the PARALLEL calls `update_type_classes`, whose `DCM2_dir_type_class::satisfied` reads the
//! line directions. The fifth call (the prune form) prunes the COINCIDENT of the point at 0 and the line in
//! `imply_case_5` (0x45167c).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::{Partition, System};

/// The bit 1 of d +296: a d node between two fixed geometries.
const D_BETWEEN_FIXED: u32 = 2;
/// The four cardinal parameters of `collect_cardinal_points` (0x453140): 0, π/2 (`dbl_B879B0`), π (0xB879C0), and
/// 3π/2 (`dbl_B8FA18`, the bits 0x4012D97C7F3321D2).
const CARDINAL_PARAMETERS: [f64; 4] = [
    0.0,
    std::f64::consts::FRAC_PI_2,
    std::f64::consts::PI,
    f64::from_bits(0x4012_d97c_7f33_21d2),
];
/// The mask of the four cardinal points.
const ALL_POINTS: u32 = 15;

/// `true` for the circle types 2 and 12.
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// The data of a `DCM2_ellipse_cardinal` (0x453570): the ellipse, the concentric point of its offset base, the list
/// D, and the four cardinal points with their COINCIDENT bonds on the ellipse.
#[derive(Clone, Copy, Debug)]
struct Cardinal {
    /// The ellipse (+8)
    ellipse: Id<GNode>,
    /// `concentric_point(false)` of the offset base of the ellipse (+16)
    centre: Option<Id<GNode>>,
    /// The mask of the cardinal points (+24): the bit i for the point i
    mask: u32,
    /// The list D (+32): the system dimension list in the imply form, `None` in the prune form
    list: Option<Id<NodeList<DNode>>>,
    /// The cardinal points (+40 to +64)
    points: [Option<Id<GNode>>; 4],
    /// The COINCIDENT bonds of the cardinal points on the ellipse (+72 to +96)
    bonds: [Option<Id<Bond>>; 4],
}

impl Cardinal {
    /// The cardinal point `i`. Call it only for a bit of the mask.
    fn point(&self, i: usize) -> Id<GNode> {
        self.points[i].expect("a bit of the mask of DCM2_ellipse_cardinal has its cardinal point")
    }

    /// `true` if the mask has the bit of the point `i`.
    const fn has(&self, i: usize) -> bool {
        self.mask & (1 << i) != 0
    }
}

impl<F: Application> System<F> {
    /// `DCM2_process_ellipse_cardinal_points(global, unknown_list, list)` (0x454620) of the partition `p`. With
    /// `imply`, the list D is the system dimension list (the decompiled line 997), else it is null (line 1660). The
    /// result is `true` if a call of `process` gives a result more than 0. O(n · b⁴) for n nodes and b bonds of a node.
    ///
    /// # Panics
    ///
    /// For the panics of the walk of the type classes in the prune form with t nodes
    /// ([`Self::cardinal_class_walk`]), and for the panics of the parts.
    pub(crate) fn process_ellipse_cardinal_points(&mut self, p: Id<Partition>, imply: bool) -> bool {
        if self.partitions[p].global_data.ellipses == 0 {
            return false;
        }
        let list = imply.then(|| self.partitions[p].system_dimensions);
        if list.is_none() && self.use_type_classes() && self.use_t_nodes(p) {
            self.cardinal_class_walk(p);
        }
        let mut count = 0;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind.0 & !0x10 != GeometryKind::ELLIPSE.0 {
                continue;
            }
            let c = self.cardinal(g, list);
            if c.mask != 0 {
                count += self.cardinal_process(p, &c);
            }
        }
        count > 0
    }

    /// The walk of the type classes of `DCM2_process_ellipse_cardinal_points` (0x454620, the decompiled lines 92 thru
    /// 372) in the prune form, with the type classes and `use_t_nodes`. O(c·m·b) for c classes with m members and b
    /// bonds.
    ///
    /// For each class E of the types table of the ellipses (the index 4) of the active tt, from the head, that is not
    /// empty and has no contradiction: D is the direction class of E (`DCM2_type_class::type_class(1)`, 0xb33f30) and
    /// R its perpendicular class (slot 30). If D or R has more than one member, the walk reads each member of E (the
    /// list +80, from the head) and its bonds from the head, up to the first passive bond (+52). A d node of the type 40
    /// (SYMMETRY) starts the rules `prune_equal_direction_at_tangency` and `prune_ell_ell_tan_at_tangency` of its
    /// star (slot 221, then slot 288). Each other bond does nothing.
    ///
    /// Measured with `gdb` in the `feat` session of the seed 2952: `DCM2_star_node::gact_node` (the first call of the
    /// two rules) does not occur, thus the walk changes nothing there.
    ///
    /// # Panics
    ///
    /// For a SYMMETRY bond of a member: the two rules (with `DCM2_t_node::my_ted_star_d`, the ted stars, and
    /// `DCM2_symmetric_ellipse_parameters`) have no port. For an ellipse class with no direction class: the original
    /// reads a null class there.
    fn cardinal_class_walk(&self, p: Id<Partition>) {
        use crate::system::type_classes::{GComp, TypeClass};
        let tt = self.active_tt(p);
        let tc = &self.type_classes;
        let Some(tables) = tc.tables.get(&(p, tt)) else {
            return;
        };
        let index = GComp::ELLIPSE.index().expect("the ellipses have a types table");
        // `DCM2_type_class::type_class(comp)` (0xb33f30): the class of the first member for a sub component.
        let sub = |c: Id<TypeClass>, comp: GComp| {
            let class = tc.class(c);
            let &first = class.members.first()?;
            if !class.kind().has_sub_component(comp) {
                return None;
            }
            tc.type_class_unchecked(first, comp, class.tt)
        };
        let many = |c: Id<TypeClass>| tc.class(c).members.len() > 1;
        for &e in &tables.classes[index] {
            let class = tc.class(e);
            if class.members.is_empty() || class.includes_contradiction() {
                continue;
            }
            let dir = sub(e, GComp::DIRECTION).expect("an ellipse class has a direction class");
            if !many(dir) && !tc.class(dir).perpendicular.is_some_and(many) {
                continue;
            }
            for &m in &class.members {
                for h in self.active_bonds(m) {
                    if self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::SYMMETRY {
                        crate::system::t_nodes::t_node_stop(
                            "prune_equal_direction_at_tangency and prune_ell_ell_tan_at_tangency (a SYMMETRY bond of \
                             a member of an ellipse class) of DCM2_process_ellipse_cardinal_points",
                            0x45_4620,
                        );
                    }
                }
            }
        }
    }

    /// The constructor of `DCM2_ellipse_cardinal(e, list)` (0x453570) with `collect_cardinal_points` (0x453140). O(b)
    /// in the COINCIDENT bonds of `e`.
    ///
    /// 1. The walk of `store_all_active(COINCIDENT)` of `e` from the top, until the mask is 15. A point P with a fixed
    ///    help parameter (`DCM2_h_node::has_fixed_parameter`) becomes the first free cardinal point i for which
    ///    `parameter_at(h, t_i)` is `true`, in the sequence 0, π/2, π, and 3π/2.
    /// 2. If two of the centre and the four points have the same identity class (+144, more than 0), the mask and
    ///    the points become 0.
    fn cardinal(&self, e: Id<GNode>, list: Option<Id<NodeList<DNode>>>) -> Cardinal {
        let centre = self.concentric_point(self.offset_base(e), false);
        let mut c = Cardinal {
            ellipse: e,
            centre,
            mask: 0,
            list,
            points: [None; 4],
            bonds: [None; 4],
        };
        for h in self.active_stack(e, ConstraintKind::COINCIDENT) {
            if c.mask == ALL_POINTS {
                break;
            }
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT || !self.has_fixed_parameter(h) {
                continue;
            }
            let slot = (0..4).find(|&i| c.points[i].is_none() && self.parameter_at(h, CARDINAL_PARAMETERS[i]));
            if let Some(i) = slot {
                c.mask |= 1 << i;
                c.points[i] = Some(point);
                c.bonds[i] = Some(h);
            }
        }
        if c.mask != 0 {
            let nodes: Vec<Id<GNode>> = std::iter::once(c.centre).chain(c.points).flatten().collect();
            let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
            let same = nodes
                .iter()
                .enumerate()
                .any(|(i, &a)| nodes[i + 1..].iter().any(|&b| class(a) > 0 && class(a) == class(b)));
            if same {
                c.mask = 0;
                c.points = [None; 4];
                c.bonds = [None; 4];
            }
        }
        c
    }

    /// `DCM2_ellipse_cardinal::process()` (0x454070) of `c`: the number of the new constraints. O(b⁴) for b bonds of
    /// a node.
    ///
    /// 1. The prune form only: for each cardinal point i, `prune_case_7(i)` while its flag is `true`, and
    ///    `prune_case_9(P_i)` while its flag is `true`. Then `prune_case_2` on the two points of an axis and a third
    ///    point, while its flag is `true`: (P0, P2, P1), (P0, P2, P3), (P1, P3, P0), and (P1, P3, P2). With the four
    ///    points, the cases 11 to 15.
    /// 2. `imply_case_10(i)` for each point i while its flag is `true`, with PERPENDICULAR for the points 0 and 2 and
    ///    PARALLEL for the points 1 and 3.
    /// 3. With P0 and P2: `imply_case_5(P0, P2, PARALLEL)` and `imply_case_8(P0, P2)`. With P0 or P2 and the centre:
    ///    `imply_case_5(P, centre, PARALLEL)` for each of the two points. Then the same for P1 and P3 with
    ///    PERPENDICULAR.
    /// 4. `imply_equal_radius_case_1`.
    fn cardinal_process(&mut self, p: Id<Partition>, c: &Cardinal) -> i32 {
        if c.list.is_none() {
            self.cardinal_prune_cases(c);
        }
        let mut go = true;
        let mut count = 0;
        for i in 0..4 {
            if !go {
                break;
            }
            if c.has(i) {
                let kind = if i & 1 == 0 {
                    ConstraintKind::PERPENDICULAR
                } else {
                    ConstraintKind::PARALLEL
                };
                count += self.cardinal_imply_case_10(p, c, i, kind, &mut go);
            }
        }
        for (first, second, kind) in [(0, 2, ConstraintKind::PARALLEL), (1, 3, ConstraintKind::PERPENDICULAR)] {
            if c.has(first) && c.has(second) {
                count += self.cardinal_imply_case_5(p, c, c.point(first), c.point(second), kind);
                count += self.cardinal_imply_case_8(c, c.point(first), c.point(second));
            }
            if (c.has(first) || c.has(second))
                && let Some(centre) = c.centre
            {
                for point in [c.points[first], c.points[second]].into_iter().flatten() {
                    count += self.cardinal_imply_case_5(p, c, point, centre, kind);
                }
            }
        }
        count + self.cardinal_imply_equal_radius_case_1(c)
    }

    /// The prune part of [`Self::cardinal_process`] (step 1). O(b⁴) for b bonds of a node.
    fn cardinal_prune_cases(&mut self, c: &Cardinal) {
        let (mut f7, mut f9) = (true, true);
        for i in 0..4 {
            if !c.has(i) {
                continue;
            }
            if f7 {
                self.cardinal_prune_case_7(c, i, &mut f7);
            }
            if f9 {
                self.cardinal_prune_case_9(c, c.point(i), &mut f9);
            }
            if !f7 && !f9 {
                break;
            }
        }
        let mut go = true;
        for (a, b, thirds) in [(0, 2, [1, 3]), (1, 3, [0, 2])] {
            if !(c.has(a) && c.has(b)) {
                continue;
            }
            for third in thirds {
                if go && c.has(third) {
                    self.cardinal_prune_case_2(c, c.point(a), c.point(b), c.point(third), &mut go);
                }
            }
        }
        assert!(
            c.mask != ALL_POINTS,
            "prune_case_11 to prune_case_15 of DCM2_ellipse_cardinal (0x452530 thru 0x452e70) come with task C.1he"
        );
    }

    /// The prune of a d node in the rule: slot 58 (`DCM2_d_node::prune(14)`, 0x4145f0) or
    /// `prune_with_t_nodes(1, PRUNED)` (0x407d90), then `DCM2_prune_repeated_constraint(d, second, null, false,
    /// false)` (0x8e70d0) and `DCM2_prune_repeated_equal_distance(d, second, false)` (0x8e63f0). O(L·b²).
    ///
    /// # Panics
    ///
    /// For a d node with a helper object (+288): its slot 58 is not the base function.
    fn cardinal_prune(&mut self, d: Id<DNode>, second: Option<Id<DNode>>, with_t_nodes: bool) {
        assert!(
            self.d_nodes[d].equal.is_none(),
            "DCM2_d_node::prune (0x4145f0) of a d node with a helper object (+288) in DCM2_ellipse_cardinal comes with \
             task B.4"
        );
        if with_t_nodes {
            self.prune_with_t_nodes(d, NodeStatus::Pruned);
        } else {
            self.prune_without_t_nodes(d, NodeStatus::Pruned);
        }
        let _ = self.prune_repeated_constraint_with(d, second, false, false);
        let hits: Vec<Id<DNode>> = second.into_iter().collect();
        self.prune_repeated_equal_distance_with_hits(d, &hits);
    }

    /// `make_constraint(a, kind, b, D, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) for a PARALLEL or a
    /// PERPENDICULAR: `make_constraint` (0x5f0ff0) with slot 210 (`update_type_classes`), then
    /// `update_parallel_class(b, ±class of a)`. O(n) in the g nodes of the partition.
    fn cardinal_make(
        &mut self,
        p: Id<Partition>,
        a: Id<GNode>,
        kind: ConstraintKind,
        b: Id<GNode>,
        list: Id<NodeList<DNode>>,
    ) {
        let d = self.make_constraint(a, b, kind, list);
        self.update_type_classes_of_new_d(p, d);
        let class = self.g_nodes[a].classes[0];
        let class = if kind == ConstraintKind::PERPENDICULAR {
            class.wrapping_neg()
        } else {
            class
        };
        self.update_parallel_class(p, b, class);
    }

    /// `DCM2_g_node::direction_class()` (0xb37320) of `g` in the rule.
    ///
    /// # Panics
    ///
    /// If the make of the types tables of the partition stopped.
    fn cardinal_direction_class(&self, g: Id<GNode>) -> Option<Id<crate::system::type_classes::TypeClass>> {
        self.direction_class(g)
            .unwrap_or_else(|e| panic!("DCM2_ellipse_cardinal stops at {e}"))
    }

    /// `true` if slot 36 (`can_be_merged`, for a PARALLEL) or slot 34 (`can_be_perpendicular`) of the direction class
    /// `this` gives `true` for `other`.
    ///
    /// # Panics
    ///
    /// For a null `other` (the original reads a null pointer), and for the errors of the two slots.
    fn cardinal_class_test(
        &mut self,
        kind: ConstraintKind,
        this: Id<crate::system::type_classes::TypeClass>,
        other: Option<Id<crate::system::type_classes::TypeClass>>,
    ) -> bool {
        let other = other.expect("DCM2_ellipse_cardinal reads the direction class of a node with no direction class");
        let result = if kind == ConstraintKind::PARALLEL {
            self.can_be_merged(this, other)
        } else {
            self.can_be_perpendicular(this, other)
        };
        result.unwrap_or_else(|e| panic!("DCM2_ellipse_cardinal stops at {e}"))
    }

    /// `DCM2_ellipse_cardinal::imply_case_5(a1, a2, kind)` (0x451340): the result is 1 for a new constraint, else 0.
    /// O(b²) in the COINCIDENT bonds of the two points.
    ///
    /// For each COINCIDENT h1 of `a1` (from the top) to a line L, and each COINCIDENT h2 of `a2` (from the top) to a
    /// node of the identity class of L (+144, more than 0): if the direction class of the ellipse is null or slot 36
    /// (PARALLEL) or slot 34 (PERPENDICULAR) of it gives `true` for the direction class of L:
    ///
    /// - If L is not parallel and not perpendicular to the offset base B of the ellipse, the imply form with
    ///   `allowed_implication(L, B)` makes the constraint `kind` of L and B. The result is 1.
    /// - Else (L is parallel or perpendicular to B, for the two kinds), the prune form prunes the d node of h1 with
    ///   the second d node of h2, and the walk goes to the next h1.
    fn cardinal_imply_case_5(
        &mut self,
        p: Id<Partition>,
        c: &Cardinal,
        a1: Id<GNode>,
        a2: Id<GNode>,
        kind: ConstraintKind,
    ) -> i32 {
        let own = self.cardinal_direction_class(c.ellipse);
        let first = self.active_stack(a1, ConstraintKind::COINCIDENT);
        let second = self.active_stack(a2, ConstraintKind::COINCIDENT);
        let base = self.offset_base(c.ellipse);
        for h1 in first {
            let line = self.other_node(h1);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for &h2 in &second {
                let class = self.g_nodes[line].identity_class;
                if class <= 0 {
                    break;
                }
                if self.g_nodes[self.other_node(h2)].identity_class != class {
                    continue;
                }
                let line_class = self.cardinal_direction_class(line);
                if let Some(own) = own
                    && !self.cardinal_class_test(kind, own, line_class)
                {
                    continue;
                }
                if !self.g_parallel(line, base) && !self.perpendicular(line, base) {
                    if let Some(list) = c.list
                        && self.allowed_implication(line, base)
                    {
                        self.cardinal_make(p, line, kind, base, list);
                        return 1;
                    }
                    continue;
                }
                if c.list.is_none() {
                    let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
                    self.cardinal_prune(d1, Some(d2), false);
                    break;
                }
            }
        }
        0
    }

    /// `DCM2_ellipse_cardinal::imply_case_10(i, kind, &go)` (0x452040): the result is 1 for a new constraint, else 0.
    /// O(b²) in the bonds of the point and of the ellipse.
    ///
    /// S is `store_all_active(TANGENT)` of the ellipse. With no TANGENT, `go` becomes `false` and the result is 0.
    /// Else `go` is `true`. For each COINCIDENT h of the cardinal point P_i (from the top) to a line L, and each
    /// TANGENT k of S (from the top) to a node of the identity class of L (+144, more than 0), with B the offset base
    /// of the ellipse:
    ///
    /// - The prune form: if L is parallel or perpendicular to B, and the d node of k is not between fixed geometries,
    ///   that d node gets `prune_with_t_nodes(1, PRUNED)` and the two repeated prunes. The result is 0.
    /// - The imply form: if L is not parallel and not perpendicular to B, with `allowed_implication(L, B)`, and if L
    ///   has no direction class or slot 36 (PARALLEL) or slot 34 (PERPENDICULAR) of its direction class gives `true`
    ///   for the class of B, the rule makes the constraint `kind` of L and B. The result is 1.
    ///
    /// # Panics
    ///
    /// For the constraint loop of the make (`collect_constraint_loops(2)`, "ellipse_cardinal::imply_case_ten").
    fn cardinal_imply_case_10(
        &mut self,
        p: Id<Partition>,
        c: &Cardinal,
        i: usize,
        kind: ConstraintKind,
        go: &mut bool,
    ) -> i32 {
        let tangents = self.active_stack(c.ellipse, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            *go = false;
            return 0;
        }
        *go = true;
        for h in self.active_stack(c.point(i), ConstraintKind::COINCIDENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for &k in &tangents {
                let class = self.g_nodes[self.other_node(k)].identity_class;
                if class <= 0 || class != self.g_nodes[line].identity_class {
                    continue;
                }
                let base = self.offset_base(c.ellipse);
                let related = self.g_parallel(line, base) || self.perpendicular(line, base);
                let Some(list) = c.list else {
                    let d = self.bonds[k].d_node;
                    if related && self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 {
                        self.cardinal_prune(d, None, true);
                        return 0;
                    }
                    continue;
                };
                if related || !self.allowed_implication(line, base) {
                    continue;
                }
                let line_class = self.cardinal_direction_class(line);
                let base_class = self.cardinal_direction_class(base);
                if let Some(line_class) = line_class
                    && !self.cardinal_class_test(kind, line_class, base_class)
                {
                    continue;
                }
                self.cardinal_make(p, line, kind, base, list);
                assert!(
                    !self.collect_constraint_loops(p, 2),
                    "the constraint loop of DCM2_ellipse_cardinal::imply_case_10 (0x452040) comes with task C.1he"
                );
                return 1;
            }
        }
        0
    }

    /// `DCM2_ellipse_cardinal::imply_case_8(a1, a2)` (0x451960): the result is 1 for a new CONCENTRIC, else 0. O(b²)
    /// in the bonds of the two points and of the ellipse.
    ///
    /// The imply form needs a TANGENT of the ellipse (`store_all_active(TANGENT)`). For each COINCIDENT h of `a1`
    /// (from the top) to a circle C (the type 2 or 12) with a COINCIDENT of `a2` to the identity class of C
    /// (`coincident_to(a2, C, &d)`), with B the offset base of the ellipse:
    ///
    /// - The prune form: if B and C are concentric, d gets slot 58 (`prune(14)`) and the two repeated prunes. The
    ///   result is 0.
    /// - The imply form: if B and C are not concentric, with `allowed_implication(B, C)` and an identity class of C
    ///   more than 0, the rule makes the CONCENTRIC of C and B. The loop of 0x451b59 compares the class of C with
    ///   itself, thus it ends at its first item.
    ///
    /// # Panics
    ///
    /// For the make of the CONCENTRIC: the walk of the concentric classes (+152) of `make_constraint` (0x5f12d0) has
    /// no port.
    fn cardinal_imply_case_8(&mut self, c: &Cardinal, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let first = self.active_stack(a1, ConstraintKind::COINCIDENT);
        if c.list.is_some() && self.active_stack(c.ellipse, ConstraintKind::TANGENT).is_empty() {
            return 0;
        }
        let base = self.offset_base(c.ellipse);
        for h in first {
            let circle = self.other_node(h);
            if !is_circle(self.geometry(circle).kind) {
                continue;
            }
            let Some(d) = self.coincident_d_node(a2, circle) else {
                continue;
            };
            let concentric = self.concentric(base, circle);
            if c.list.is_none() {
                if concentric {
                    self.cardinal_prune(d, None, false);
                    return 0;
                }
                continue;
            }
            assert!(
                concentric || !self.allowed_implication(base, circle) || self.g_nodes[circle].identity_class <= 0,
                "the CONCENTRIC of DCM2_ellipse_cardinal::imply_case_8 (0x451960) comes with task C.1he"
            );
        }
        0
    }

    /// `DCM2_ellipse_cardinal::prune_case_7(i, &go)` (0x4517a0). O(b²) in the TANGENT bonds of the ellipse.
    ///
    /// S is `store_all_active(TANGENT)` of the ellipse, and `go` becomes `true` if S has an item. For each TANGENT h
    /// of S (from the top) to a circle C (the type 2 or 12) that is concentric with the offset base of the ellipse,
    /// with a COINCIDENT of the cardinal point P_i to the identity class of C: if h has no help parameter
    /// (`DCM2_h_node::has_parameter`), or if it has the equal parameter of the bond of P_i
    /// (`DCM2_h_node::equal_parameter`, 0x85a9c0), the d node of h gets `prune_with_t_nodes(1, PRUNED)` and the two
    /// repeated prunes, and the walk stops.
    fn cardinal_prune_case_7(&mut self, c: &Cardinal, i: usize, go: &mut bool) {
        let tangents = self.active_stack(c.ellipse, ConstraintKind::TANGENT);
        *go = !tangents.is_empty();
        let point = c.point(i);
        let bond = c.bonds[i].expect("a cardinal point has its bond");
        for h in tangents {
            let circle = self.other_node(h);
            if !is_circle(self.geometry(circle).kind) {
                continue;
            }
            let base = self.offset_base(c.ellipse);
            if !self.concentric(circle, base) || !self.coincident_to(point, circle) {
                continue;
            }
            if !self.has_parameter(h) || self.h_equal_parameter(h, bond) {
                let d = self.bonds[h].d_node;
                self.cardinal_prune(d, None, true);
                break;
            }
        }
    }

    /// `DCM2_h_node::equal_parameter(a1)` (0x85a9c0) of the bond `h`. A bond with a t node (+80), or a partition with
    /// `use_t_nodes`, gives `DCM2_t_node::t_identical` of the two t nodes, or `false` if a bond has no t node. Else the
    /// p nodes of the two bonds
    /// (`DCM2_g_node::parameter_node`), and `DCM2_p_node_util::equal_parameter_or_fixed` (0x856990) of them. O(b) in
    /// the bonds of the geometries of the two d nodes.
    ///
    /// The second function gives `true` if the two p nodes have the same equal parameter class (`find_equal_para`
    /// on the two ends of the d node of each p node, with all the bonds). Else, if the two p nodes are fixed (+248 is
    /// 0), the result is slot 85 (`parameter_values_equal`) of the geometry of the first p node with the two values.
    pub(crate) fn h_equal_parameter(&self, h: Id<Bond>, other: Id<Bond>) -> bool {
        // A t node of `h` (+80), or `use_t_nodes`: two t nodes that are `t_identical`, else `false`.
        if self.bonds[h].t_node.is_some() || self.use_t_nodes(self.partition_of(self.bonds[h].g_node)) {
            return match (self.bonds[h].t_node, self.bonds[other].t_node) {
                (Some(a), Some(b)) => self.t_identical(a, b),
                _ => false,
            };
        }
        let (Some(&a), Some(&b)) = (self.p_nodes.by_bond.get(&h), self.p_nodes.by_bond.get(&other)) else {
            return false;
        };
        let class = |pn| {
            let d = self.bonds[self.p_nodes.nodes[pn].bond].d_node;
            let [h1, h2] = self.d_nodes[d].bonds;
            self.find_equal_para(self.bonds[h1].g_node, self.bonds[h2].g_node, pn, false)
        };
        if let Some(first) = class(a)
            && class(b) == Some(first)
        {
            return true;
        }
        let fixed = crate::system::nodes::FixedState::FIXED;
        if self.p_nodes.nodes[a].fixed != fixed || self.p_nodes.nodes[b].fixed != fixed {
            return false;
        }
        let g = self.bonds[self.p_nodes.nodes[a].bond].g_node;
        let (va, vb) = (self.p_node_parameter_value(a), self.p_node_parameter_value(b));
        self.parameter_values_equal(g, vb, va)
    }

    /// `DCM2_ellipse_cardinal::prune_case_9(a1, &go)` (0x451c30). O(b³) in the bonds of the walks.
    ///
    /// With no centre or no internal equal distance of the centre (`any_equal_distances`), `go` becomes `false`.
    /// Else `go` is `true`, and with an equal distance of `a1`: for each COINCIDENT of `a1` (from the top) to a line L
    /// that is parallel or perpendicular to the ellipse, each COINCIDENT of the centre to a line M parallel to L, and
    /// each COINCIDENT of L to a point Q that is not in the identity class of `a1`, the function calls
    /// `equal_distance_with(a1, Q, centre)` (0x464aa0). That function first reads `any_equal_distances(a1, Q)`.
    ///
    /// # Panics
    ///
    /// If `a1` has an equal distance to the class of Q: the rest of `equal_distance_with` and the prune have no port.
    fn cardinal_prune_case_9(&mut self, c: &Cardinal, a1: Id<GNode>, go: &mut bool) {
        let Some(centre) = c.centre.filter(|&g| self.any_equal_distances(g)) else {
            *go = false;
            return;
        };
        *go = true;
        if !self.any_equal_distances(a1) {
            return;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for h in self.active_stack(a1, ConstraintKind::COINCIDENT) {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE
                || !(self.g_parallel(line, c.ellipse) || self.perpendicular(line, c.ellipse))
            {
                continue;
            }
            for k in self.active_stack(centre, ConstraintKind::COINCIDENT) {
                let m = self.other_node(k);
                if self.geometry(m).kind != GeometryKind::LINE || !self.g_parallel(line, m) {
                    continue;
                }
                for j in self.active_stack(line, ConstraintKind::COINCIDENT) {
                    let q = self.other_node(j);
                    if self.geometry(q).kind != GeometryKind::POINT || (class(q) > 0 && class(q) == class(a1)) {
                        continue;
                    }
                    assert!(
                        self.equal_distance_to(a1, q).is_none(),
                        "equal_distance_with (0x464aa0) in DCM2_ellipse_cardinal::prune_case_9 (0x451c30) comes with \
                         task C.1he"
                    );
                }
            }
        }
    }

    /// `DCM2_ellipse_cardinal::prune_case_2(a1, a2, a3, &go)` (0x4511a0). O(b²) in the bonds of the walks.
    ///
    /// S is `store_all_active(TANGENT)` of the ellipse. With no TANGENT, `go` becomes `false`. Else `go` is `true`,
    /// and with the line through `a1` and `a2` (`line_through_points(a2, null, null, true)`, 0x5f18d0): the first
    /// TANGENT of S (from the top) to a line T with a COINCIDENT of `a3` to the identity class of T, that is parallel
    /// to the line through the points, and whose d node is not between fixed geometries, gets slot 58 (`prune(14)`)
    /// and the two repeated prunes.
    fn cardinal_prune_case_2(&mut self, c: &Cardinal, a1: Id<GNode>, a2: Id<GNode>, a3: Id<GNode>, go: &mut bool) {
        let tangents = self.active_stack(c.ellipse, ConstraintKind::TANGENT);
        if tangents.is_empty() {
            *go = false;
            return;
        }
        *go = true;
        let Some(through) = self.line_through_points(a1, a2) else {
            return;
        };
        for h in tangents {
            let tangent = self.other_node(h);
            if self.geometry(tangent).kind != GeometryKind::LINE
                || !self.coincident_to(a3, tangent)
                || !self.g_parallel(through, tangent)
            {
                continue;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_BETWEEN_FIXED == 0 {
                self.cardinal_prune(d, None, false);
                break;
            }
        }
    }

    /// The first part of `DCM2_ellipse_cardinal::imply_equal_radius_case_1()` (0x4535d0): the result is 0. O(n·b²) in
    /// the identicals and the CONCENTRIC bonds.
    ///
    /// The stack holds the identicals of the ellipse (`stack_identicals`), then the ellipses with a CONCENTRIC to the
    /// ellipse, and the ellipses with a CONCENTRIC to a point with a CONCENTRIC to the ellipse (each not in the
    /// identity class of the ellipse). The walk reads the stack from the top. Each node that is not the ellipse gets
    /// a `DCM2_ellipse_cardinal` with the list D. With no cardinal point, the walk goes to the next node.
    ///
    /// # Panics
    ///
    /// For a second ellipse with a cardinal point: the compares of the cardinal points and the acts of the function
    /// (a PARALLEL, an EQUAL_MAJOR_RADIUS, an EQUAL_MINOR_RADIUS, or a prune) have no port.
    fn cardinal_imply_equal_radius_case_1(&mut self, c: &Cardinal) -> i32 {
        let e = c.ellipse;
        let own = self.g_nodes[e].identity_class;
        let other_class = |s: &Self, g: Id<GNode>| {
            let class = s.g_nodes[g].identity_class;
            class <= 0 || class != own
        };
        let mut stack = self.stack_identicals(e);
        for h in self.active_stack(e, ConstraintKind::CONCENTRIC) {
            let g = self.other_node(h);
            let kind = self.geometry(g).kind;
            if kind == GeometryKind::ELLIPSE {
                if other_class(self, g) {
                    stack.push(g);
                }
            } else if kind == GeometryKind::POINT {
                for k in self.active_stack(g, ConstraintKind::CONCENTRIC) {
                    let x = self.other_node(k);
                    if self.geometry(x).kind == GeometryKind::ELLIPSE && other_class(self, x) {
                        stack.push(x);
                    }
                }
            }
        }
        for &g in stack.iter().rev() {
            if g == e {
                continue;
            }
            let other = self.cardinal(g, c.list);
            assert!(
                other.mask == 0,
                "DCM2_ellipse_cardinal::imply_equal_radius_case_1 (0x4535d0) with a second ellipse with a cardinal \
                 point comes with task C.1he"
            );
        }
        0
    }
}
