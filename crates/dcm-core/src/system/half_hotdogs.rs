//! The rule `DCM2_imply_half_hotdogs` (0xa0e6c0, decompiled line 1498 of `prune_overconstrained`) with its loop
//! function `add_constraint_loop` (0x9fb1f0).
//!
//! A "half hotdog" is a circle C that is TANGENT to a line L, with lines M through its centre. A second circle E that
//! is TANGENT to L at the same side, with its centre on a line M, gives:
//!
//! - With the radius freedom of C: M is parallel to L (a PARALLEL of M and L).
//! - With a different radius freedom, and M parallel to L: the same radius (an EQUAL_RADIUS of C and E).
//!
//! A circle F with the radius freedom of C, with its centre on a line M parallel to L, and with no TANGENT to L, gets a
//! TANGENT to L with a help point, and the lines that are TANGENT to C and to F at the same side become one line.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::prune_late_guards::st_implied_parallel_case_1;
use super::type_classes::internal_freedom::RADIUS;
use super::type_classes::{FcState, GComp, InternalFreedom, TypeClass};
use super::zero_tangent_triangle::st_zero_tangent_triangle;
use super::{Partition, System};
use crate::measure::dimension_points::gm_projected_point;
use crate::model::arena::Id;
use crate::model::help_vector::VectorEnd;
use crate::model::kinds::{ConstraintKind, GeometryKind};

/// The index of the types table of the circles (the mask 514, the table at +40 of the types tables)
const CIRCLE_TABLE: usize = 3;

/// The three flagged sets of one walk of [`System::imply_half_hotdogs`] (`DCM2_flagged_nodes`, each in the sequence
/// of its pushes).
#[derive(Debug, Default)]
struct HotdogFlags {
    /// The circle classes of the walk (the first set): the rule never clears it
    circles: Vec<Id<TypeClass>>,
    /// The line classes that are COINCIDENT to the centre class of the circle class of the walk (the second set)
    lines: Vec<Id<TypeClass>>,
    /// The point classes that are COINCIDENT to a line class of `lines` (the third set)
    points: Vec<Id<TypeClass>>,
}

/// The data of one TANGENT item of a circle class C to a line class in [`System::imply_half_hotdogs`].
#[derive(Clone, Copy, Debug)]
struct HalfHotdog {
    /// The partition
    p: Id<Partition>,
    /// The bond of C of the TANGENT (v69)
    h: Id<Bond>,
    /// The class of the bond `h` (v65)
    circle: Id<TypeClass>,
    /// The centre class of `circle` (v66)
    centre: Id<TypeClass>,
    /// The radius freedom of `circle` (v70)
    freedom: Id<InternalFreedom>,
    /// The class of the other bond of the TANGENT: the line class L (v67)
    line: Id<TypeClass>,
    /// The direction class of L (v59)
    direction: Option<Id<TypeClass>>,
}

/// `true` if the absolute value of `v` is less than the linear resolution `linear`: `linear > |v|` (`comisd` with
/// `ja`, thus a NaN gives `false`). O(1).
fn too_small(linear: f64, v: f64) -> bool {
    linear > v.abs()
}

/// The stop of the port at a make of [`System::imply_half_hotdogs`]. The tests before each make agree with the
/// original, and the make after the stop is the port of the original, but the sessions after the make do not agree.
///
/// Measured with `gdb` (0xa0f763 and 0xa0f941, 2026-12-04): the CAD model 31895 makes the EQUAL_RADIUS in each
/// evaluation, and the COMSOL model 14899 makes the PARALLEL in the same calls of the rule as the port. Then in
/// 31895 the first solve gives other bits (1 ULP) for the dimension points, and in 14899 `resolve_more` goes to the
/// level of three bonds of a circle (0x9152d0), which the original does not call in that evaluation. Thus each make
/// stays a named stop until these differences have a root cause.
///
/// # Panics
///
/// Always.
fn stop_at_half_hotdog_make(what: &str) {
    panic!(
        "{what} of two circles with a common tangent line of DCM2_imply_half_hotdogs (0xa0e6c0): the sessions after \
         the make do not agree (task C.1gp)"
    );
}

impl<F: Application> System<F> {
    /// `DCM2_imply_half_hotdogs(system)` (0xa0e6c0). The result is `true` if the rule makes a constraint. O(c·b²)
    /// for c circle classes with b bond items, plus the makes.
    ///
    /// With `use_type_classes`, the rule walks the circle classes (the table +40 of the active types tables) from the
    /// head. It reads the next class from the list after each class. A class C is a candidate if it has members, if
    /// C and its centre class (`type_class(512)`) have no contradiction, and if the radius freedom of C
    /// (`DCM2_type_class::internal_freedom(RADIUS)`) is not contradicted and not fixed at a value less than the linear
    /// resolution. C goes into the first flagged set, and the second and the third set become empty.
    ///
    /// Then each active TANGENT item of C from the head, to a line class L with no contradiction (also of the
    /// direction class of L), with a radius of the circle of the bond that is not less than the linear resolution:
    ///
    /// 1. At the first such item: the second set gets the line classes M of the active COINCIDENT items of the
    ///    centre class P of C (M and its direction class with no contradiction), and the third set gets the point
    ///    classes of the active COINCIDENT items of each M.
    /// 2. The acts of the PARALLEL and of the EQUAL_RADIUS ([`Self::half_hotdog_tangents`]).
    /// 3. The act of the TANGENT ([`Self::half_hotdog_new_tangents`]).
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes. It then runs
    /// the guard [`Self::guard_imply_half_hotdogs`] of the graph, and the result is `false`.
    ///
    /// # Panics
    ///
    /// At each make: the sessions after the make do not agree (`stop_at_half_hotdog_make`, task C.1gp). For a class
    /// or an item that a make erases, and for the panics of the callees.
    pub(crate) fn imply_half_hotdogs(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            self.guard_imply_half_hotdogs(p);
            return false;
        }
        let linear = self.globals.resolutions.linear;
        let mut flags = HotdogFlags::default();
        let mut result = false;
        let mut next = self.type_classes.classes_of(p, tt, CIRCLE_TABLE).first().copied();
        while let Some(c) = next {
            if self.half_hotdog_candidate(c, linear) {
                let centre = self
                    .class_type_class(c, GComp::POSITION)
                    .expect("a candidate has a centre class");
                flags.lines.clear();
                flags.points.clear();
                if !flags.circles.contains(&c) {
                    flags.circles.push(c);
                }
                let mut first = true;
                let mut next_item = self.type_classes.class(c).items.first().copied();
                while let Some(t) = next_item {
                    if let Some(h) = self.half_hotdog_tangent_item(t, linear) {
                        if first {
                            self.collect_half_hotdog_lines(centre, &mut flags);
                            first = false;
                        }
                        let data = self.half_hotdog_data(p, h);
                        let tangents = self.half_hotdog_tangents(&data, &flags, linear);
                        let new_tangents = self.half_hotdog_new_tangents(data, &flags, linear);
                        result |= tangents || new_tangents;
                    }
                    let items = &self.type_classes.class(c).items;
                    let at = items.iter().position(|&x| x == t).unwrap_or_else(|| {
                        panic!("DCM2_imply_half_hotdogs (0xa0e6c0) after a make that erases its bond item")
                    });
                    next_item = items.get(at + 1).copied();
                }
            }
            let classes = self.type_classes.classes_of(p, tt, CIRCLE_TABLE);
            let at = classes.iter().position(|&x| x == c).unwrap_or_else(|| {
                panic!("DCM2_imply_half_hotdogs (0xa0e6c0) after a make that erases its circle class")
            });
            next = classes.get(at + 1).copied();
        }
        result
    }

    /// The tests of the circle class `c` before its items in [`Self::imply_half_hotdogs`]. O(1).
    fn half_hotdog_candidate(&self, c: Id<TypeClass>, linear: f64) -> bool {
        let class = self.type_classes.class(c);
        if class.members.is_empty() || class.includes_contradiction() {
            return false;
        }
        let Some(centre) = self.class_type_class(c, GComp::POSITION) else {
            return false;
        };
        if self.type_classes.class(centre).includes_contradiction() {
            return false;
        }
        let Some(f) = self.class_internal_freedom(c) else {
            return false;
        };
        let value = &self.type_classes.freedoms[f].value;
        value.state != FcState::Contradicted && !(value.state == FcState::Fixed && too_small(linear, value.values[0]))
    }

    /// The bond of the item `t` of a circle class if the item is an active TANGENT to a line class L, with no
    /// contradiction of L and of its direction class, and with a radius of the circle of the bond (slot 54) that is
    /// not less than the linear resolution. Else `None`. O(1).
    fn half_hotdog_tangent_item(&self, t: Id<super::type_classes::TcItem>, linear: f64) -> Option<Id<Bond>> {
        let item = self.type_classes.item(t)?;
        if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind != ConstraintKind::TANGENT {
            return None;
        }
        let line = self.item_partner_class(t)?;
        let class = self.type_classes.class(line);
        if class.kind() != GComp::LINE || class.includes_contradiction() {
            return None;
        }
        let direction = self.class_type_class(line, GComp::DIRECTION);
        if direction.is_some_and(|x| self.type_classes.class(x).includes_contradiction()) {
            return None;
        }
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(self.bonds[item.bond].g_node).radius(&view);
        (!too_small(linear, radius)).then_some(item.bond)
    }

    /// Step 1 of [`Self::imply_half_hotdogs`]: the line classes of the second set and the point classes of the third
    /// set for the centre class `centre`. O(b²) for b items.
    fn collect_half_hotdog_lines(&self, centre: Id<TypeClass>, flags: &mut HotdogFlags) {
        for t in self.active_coincident_partners(centre, GComp::LINE) {
            let class = self.type_classes.class(t);
            let direction = self.class_type_class(t, GComp::DIRECTION);
            if class.includes_contradiction()
                || direction.is_some_and(|x| self.type_classes.class(x).includes_contradiction())
            {
                continue;
            }
            if !flags.lines.contains(&t) {
                flags.lines.push(t);
            }
            for point in self.active_coincident_partners(t, GComp::POSITION) {
                if !flags.points.contains(&point) {
                    flags.points.push(point);
                }
            }
        }
    }

    /// The classes of the kind `kind` at the other end of the active COINCIDENT items of `class`, from the head (the
    /// walk goes on after a passive item). O(b) for b items.
    fn active_coincident_partners(&self, class: Id<TypeClass>, kind: GComp) -> Vec<Id<TypeClass>> {
        self.type_classes
            .class(class)
            .items
            .iter()
            .filter(|&&t| {
                let item = &self.type_classes.items[t];
                !item.passive && self.d_nodes[self.bonds[item.bond].d_node].kind == ConstraintKind::COINCIDENT
            })
            .filter_map(|&t| self.item_partner_class(t))
            .filter(|&x| self.type_classes.class(x).kind() == kind)
            .collect()
    }

    /// The class of the other item of the d node of the item `t` (+80, then its class), or `None` for an item with no
    /// other item. O(1).
    fn item_partner_class(&self, t: Id<super::type_classes::TcItem>) -> Option<Id<TypeClass>> {
        let partner = self.type_classes.items[t].partner?;
        self.type_classes.items.get(partner).map(|o| o.class)
    }

    /// `DCM2_type_class::type_class(comp)` (0xb33f30) of the class `c`: the class of the component `comp` of the
    /// first member of `c` in the tt of `c`, if the kind of `c` has `comp`. Else `None`. O(1).
    fn class_type_class(&self, c: Id<TypeClass>, comp: GComp) -> Option<Id<TypeClass>> {
        let class = self.type_classes.class(c);
        if !class.kind().has_sub_component(comp) {
            return None;
        }
        let &first = class.members.first()?;
        self.type_classes.type_class(first, comp, class.tt)
    }

    /// `DCM2_type_class::internal_freedom(RADIUS)` (0xb35230) of the class `c`: the radius freedom of the first
    /// member of `c`. O(1).
    fn class_internal_freedom(&self, c: Id<TypeClass>) -> Option<Id<InternalFreedom>> {
        let class = self.type_classes.class(c);
        let &first = class.members.first()?;
        self.internal_freedom_of(first, RADIUS, class.tt)
    }

    /// The data of the TANGENT bond `h` of a circle to a line in [`Self::imply_half_hotdogs`]. O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no type class, a circle class with no centre class or no radius freedom.
    fn half_hotdog_data(&self, p: Id<Partition>, h: Id<Bond>) -> HalfHotdog {
        let tt = self.active_tt(p);
        let circle = self
            .bond_type_class(h, tt)
            .expect("DCM2_imply_half_hotdogs (0xa0e6c0): the TANGENT bond of the circle has a type class");
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let line = self
            .bond_type_class(pair, tt)
            .expect("DCM2_imply_half_hotdogs (0xa0e6c0): the TANGENT bond of the line has a type class");
        HalfHotdog {
            p,
            h,
            circle,
            centre: self
                .class_type_class(circle, GComp::POSITION)
                .expect("DCM2_imply_half_hotdogs (0xa0e6c0): the circle class has a centre class"),
            freedom: self
                .class_internal_freedom(circle)
                .expect("DCM2_imply_half_hotdogs (0xa0e6c0): the circle class has a radius freedom"),
            line,
            direction: self.class_type_class(line, GComp::DIRECTION),
        }
    }

    /// The first class M of the second set (in the sequence of the pushes) with an active COINCIDENT item to the
    /// class `point` (slot 32, `coincident(point, true, null, &h)`), and the bond h of the item. O(m·b) for m lines
    /// and b items.
    fn half_hotdog_line_through(&self, flags: &HotdogFlags, point: Id<TypeClass>) -> Option<(Id<TypeClass>, Id<Bond>)> {
        flags
            .lines
            .iter()
            .find_map(|&m| self.coincident_bond(m, point, true).map(|k| (m, k)))
    }

    /// Step 2 of [`Self::imply_half_hotdogs`] (decompiled lines 238 to 393) for the TANGENT `data`. The result is
    /// `true` if the step makes a constraint. O(b·m·b) for b items of L and m lines.
    ///
    /// Each active TANGENT item of L from the head to a circle class E: E has no contradiction, the centre class Q
    /// of E is not the centre class of C and has no contradiction, the radius of the circle of the item of E (slot
    /// 54) is not less than the linear resolution, E is not in the first set, and Q is in the third set. Then
    /// `DCM2_st_implied_parallel_case_1` of the bond data of the two TANGENT bonds of the circles must be `true`.
    ///
    /// 1. E with the radius freedom of C: the first line class M of the second set through Q
    ///    ([`Self::half_hotdog_line_through`]) whose direction class is not the direction class of L. With
    ///    `allowed_implication` of the g nodes of M and of L and no contradiction of a PARALLEL: the PARALLEL of M
    ///    and L (`make_constraint(4)`, 0x5f12d0) and the loop.
    /// 2. Else, a radius freedom of E that is not contradicted and not fixed at a value less than the linear
    ///    resolution: the first M through Q, with the direction class of L. With `allowed_implication` of C and E and
    ///    no contradiction of an EQUAL_RADIUS: the EQUAL_RADIUS of C and E (`make_constraint(12)`, 0x5f12d0) and the
    ///    loop.
    ///
    /// Measured with `gdb` (0xa0f763) in the CAD model 31895: the EQUAL_RADIUS of the case 2, one time in each
    /// evaluation.
    fn half_hotdog_tangents(&mut self, data: &HalfHotdog, flags: &HotdogFlags, linear: f64) -> bool {
        let mut result = false;
        let mut next = self.type_classes.class(data.line).items.first().copied();
        while let Some(t) = next {
            if let Some((k, e, q)) = self.half_hotdog_other_tangent(data, flags, t, linear) {
                result |= self.half_hotdog_tangent_act(data, flags, k, e, q);
            }
            let items = &self.type_classes.class(data.line).items;
            let at = items.iter().position(|&x| x == t).unwrap_or_else(|| {
                panic!("DCM2_imply_half_hotdogs (0xa0e6c0) after a make that erases a bond item of the line")
            });
            next = items.get(at + 1).copied();
        }
        result
    }

    /// The tests of the item `t` of L in [`Self::half_hotdog_tangents`] up to the test of the side: the bond of L
    /// of the item, the class E, and its centre class Q. O(1) plus the bond data.
    fn half_hotdog_other_tangent(
        &self,
        data: &HalfHotdog,
        flags: &HotdogFlags,
        t: Id<super::type_classes::TcItem>,
        linear: f64,
    ) -> Option<(Id<Bond>, Id<TypeClass>, Id<TypeClass>)> {
        let item = &self.type_classes.items[t];
        if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind != ConstraintKind::TANGENT {
            return None;
        }
        let e = self.item_partner_class(t)?;
        let class = self.type_classes.class(e);
        if class.kind() != GComp::CIRCLE || class.includes_contradiction() {
            return None;
        }
        let q = self.class_type_class(e, GComp::POSITION)?;
        if q == data.centre || self.type_classes.class(q).includes_contradiction() {
            return None;
        }
        let k = item.bond;
        let pair = self.bonds[k].pair.expect("a bond of a d node has a pair");
        let view = self.bond_globals().view;
        let radius = self.bond_geometry(self.bonds[pair].g_node).radius(&view);
        if too_small(linear, radius) || flags.circles.contains(&e) || !flags.points.contains(&q) {
            return None;
        }
        let b1 = self.load_into_bond(data.h, false).0;
        let b2 = self.load_into_bond(pair, false).0;
        st_implied_parallel_case_1(&b1, &b2).then_some((k, e, q))
    }

    /// The act of [`Self::half_hotdog_tangents`] for the bond `k` of L of the TANGENT of the circle class `e` with
    /// the centre class `q`. The result is `true` if a constraint is made. O(m·b) plus the make.
    fn half_hotdog_tangent_act(
        &mut self,
        data: &HalfHotdog,
        flags: &HotdogFlags,
        k: Id<Bond>,
        e: Id<TypeClass>,
        q: Id<TypeClass>,
    ) -> bool {
        let linear = self.globals.resolutions.linear;
        let other = self.class_internal_freedom(e);
        let pair = self.bonds[data.h].pair.expect("a bond of a d node has a pair");
        if other == Some(data.freedom) {
            let Some((m, through)) = self.half_hotdog_line_through(flags, q) else {
                return false;
            };
            if data.direction == self.class_type_class(m, GComp::DIRECTION) {
                return false;
            }
            let (l, line) = (self.bonds[pair].g_node, self.bonds[through].g_node);
            if !self.allowed_implication(line, l) || self.parallel_contradiction(line, l) {
                return false;
            }
            stop_at_half_hotdog_make("the PARALLEL of M and L");
            let list = self.partitions[data.p].system_dimensions;
            let d = self.make_unpruned_constraint(line, l, ConstraintKind::PARALLEL, list);
            self.set_alignment(d);
            self.update_type_classes_of_new_d(data.p, d);
            self.prune_new_identity(line, l, d);
            let class = self.g_nodes[line].classes[0];
            self.update_parallel_class(data.p, l, class);
            self.half_hotdog_loop(data, m, k, through);
            return true;
        }
        if let Some(f) = other {
            let value = &self.type_classes.freedoms[f].value;
            if value.state == FcState::Contradicted
                || (value.state == FcState::Fixed && too_small(linear, value.values[0]))
            {
                return false;
            }
        }
        let Some((m, through)) = self.half_hotdog_line_through(flags, q) else {
            return false;
        };
        if data.direction != self.class_type_class(m, GComp::DIRECTION) {
            return false;
        }
        let circle = self.bonds[data.h].g_node;
        let k_pair = self.bonds[k].pair.expect("a bond of a d node has a pair");
        let other_circle = self.bonds[k_pair].g_node;
        let tt = self.active_tt(data.p);
        if !self.allowed_implication(circle, other_circle) || self.equal_radius_contradiction(circle, other_circle, tt)
        {
            return false;
        }
        let list = self.partitions[data.p].system_dimensions;
        stop_at_half_hotdog_make("the EQUAL_RADIUS of C and E");
        let d = self.make_constraint(circle, other_circle, ConstraintKind::EQUAL_RADIUS, list);
        self.update_type_classes_of_new_d(data.p, d);
        let class = self.g_nodes[circle].classes[2];
        self.replace_class_on_ring(other_circle, 2, class);
        self.half_hotdog_loop(data, m, k, through);
        true
    }

    /// `add_constraint_loop(system, a2, a3, a4, a5)` (0x9fb1f0) after a make, with a2 the bond `data.h` of C, a3 the
    /// bond `k` of L of the other TANGENT, a4 the COINCIDENT bond of M to the centre class of C (slot 32 of M with
    /// `true`), and a5 the bond `through` of M to the other centre. O(n + b) for the paths.
    ///
    /// With `collect_constraint_loops(1)`, the loop "imply_half_hotdogs" gets `add` of the d nodes of a3, a2, a4,
    /// and a5, then the paths (each read after the make): the g node of a2 to the other g node of a4 (512), the other
    /// g nodes of a3 and of a5 (512), the other g node of a2 to the g node of a4 (1), the g node of a2 to the other g
    /// node of a3 (2), the other g node of a2 to the g node of a3 (1025 and 1), and the g nodes of a4 and of a5 (1025
    /// and 1).
    ///
    /// # Panics
    ///
    /// If M has no COINCIDENT item to the centre class of C (the original reads a null bond).
    fn half_hotdog_loop(&mut self, data: &HalfHotdog, m: Id<TypeClass>, k: Id<Bond>, through: Id<Bond>) {
        let p = data.p;
        if !self.collect_constraint_loops(p, 1) {
            return;
        }
        let a2 = data.h;
        let a4 = self
            .coincident_bond(m, data.centre, true)
            .expect("add_constraint_loop (0x9fb1f0): the line class M is COINCIDENT to the centre class of C");
        let g = |s: &Self, h: Id<Bond>| s.bonds[h].g_node;
        let other = |s: &Self, h: Id<Bond>| s.bond_partner_g(h);
        let mut members: Vec<Id<DNode>> = [k, a2, a4, through].iter().map(|&h| self.bonds[h].d_node).collect();
        let paths = [
            (g(self, a2), other(self, a4), GComp::POSITION),
            (other(self, k), other(self, through), GComp::POSITION),
            (other(self, a2), g(self, a4), GComp::DIRECTION),
            (g(self, a2), other(self, k), GComp(2)),
            (other(self, a2), g(self, k), GComp::LINE),
            (other(self, a2), g(self, k), GComp::DIRECTION),
            (g(self, a4), g(self, through), GComp::LINE),
            (g(self, a4), g(self, through), GComp::DIRECTION),
        ];
        for (from, to, comp) in paths {
            members.extend(self.equivalence_path(from, to, comp));
        }
        self.partitions[p].plan.half_hotdog_loops.push(members);
    }

    /// Step 3 of [`Self::imply_half_hotdogs`] (decompiled lines 425 to 640) for the TANGENT `data`: the members of
    /// the radius freedom of C. The result is `true` if the step makes a constraint. O(n·b) for n members and b items,
    /// plus the makes.
    ///
    /// Each member G of the radius freedom of C from the head, with the circle class F (`circle_class`) of the kind
    /// 514 with no contradiction, whose centre class Q is not the centre class of C, has no contradiction, and is in
    /// the third set. F must have no active TANGENT item to L (`DCM2_type_class::constrained(TANGENT, L, true)`), the
    /// radius of G (slot 54) must not be less than the linear resolution, and `allowed_implication(G, L)` must be
    /// `true` (a TANGENT causes no contradiction). The first line class M of the second set through Q must have the
    /// direction class of L. Then [`Self::half_hotdog_new_tangent`].
    fn half_hotdog_new_tangents(&mut self, mut data: HalfHotdog, flags: &HotdogFlags, linear: f64) -> bool {
        let mut result = false;
        let tt = self.active_tt(data.p);
        let mut next = self.type_classes.freedoms[data.freedom].members.first().map(|m| m.g);
        while let Some(g) = next {
            if let Some(f_class) = self.type_classes.type_class(g, GComp::CIRCLE, tt)
                && let Some((q, m, through)) = self.half_hotdog_new_tangent_tests(&data, flags, g, f_class, linear)
            {
                result = true;
                self.half_hotdog_new_tangent(&mut data, g, f_class, q, m, through);
            }
            let members = &self.type_classes.freedoms[data.freedom].members;
            let at = members.iter().position(|x| x.g == g).unwrap_or_else(|| {
                panic!("DCM2_imply_half_hotdogs (0xa0e6c0) after a make that moves a member of the radius freedom")
            });
            next = members.get(at + 1).map(|m| m.g);
        }
        result
    }

    /// The tests of the member `g` with the circle class `f_class` in [`Self::half_hotdog_new_tangents`]: the centre
    /// class Q of F, the line class M, and the COINCIDENT bond of M to Q, or `None`. O(m·b).
    fn half_hotdog_new_tangent_tests(
        &self,
        data: &HalfHotdog,
        flags: &HotdogFlags,
        g: Id<GNode>,
        f_class: Id<TypeClass>,
        linear: f64,
    ) -> Option<(Id<TypeClass>, Id<TypeClass>, Id<Bond>)> {
        let class = self.type_classes.class(f_class);
        if class.kind() != GComp::CIRCLE || class.includes_contradiction() {
            return None;
        }
        let q = self.class_type_class(f_class, GComp::POSITION)?;
        if q == data.centre || self.type_classes.class(q).includes_contradiction() || !flags.points.contains(&q) {
            return None;
        }
        if self
            .constrained_active(f_class, ConstraintKind::TANGENT, data.line)
            .is_some()
        {
            return None;
        }
        let view = self.bond_globals().view;
        // `linear <= |r|` (`comisd` with `jbe` to the skip): a NaN radius skips the member.
        let radius = self.bond_geometry(g).radius(&view).abs();
        if too_small(linear, radius) || radius.is_nan() {
            return None;
        }
        let l = self.bond_partner_g(data.h);
        if !self.allowed_implication(g, l) {
            return None;
        }
        let (m, through) = self.half_hotdog_line_through(flags, q)?;
        (data.direction == self.class_type_class(m, GComp::DIRECTION)).then_some((q, m, through))
    }

    /// `DCM2_type_class::constrained(kind, a2, true)` (0xb35350) of `this`: the bond of the first item from the head
    /// (the walk stops at the first passive item) whose other end is in `a2` and whose d node has the type `kind`.
    /// O(b) for b items.
    fn constrained_active(&self, this: Id<TypeClass>, kind: ConstraintKind, a2: Id<TypeClass>) -> Option<Id<Bond>> {
        for &t in &self.type_classes.class(this).items {
            let item = &self.type_classes.items[t];
            if item.passive {
                return None;
            }
            if self.item_partner_class(t) == Some(a2) && self.d_nodes[self.bonds[item.bond].d_node].kind == kind {
                return Some(item.bond);
            }
        }
        None
    }

    /// The act of [`Self::half_hotdog_new_tangents`] for the circle G with the class F, the centre class Q, and the
    /// line class M with its COINCIDENT bond `through` to Q. O(b²) for b items of F, plus the makes.
    ///
    /// 1. A `DCM2_help_point_dimension(TANGENT)` with a help point on G: with c the centre of the first member of the
    ///    class of C (slot 53), u = `D3U_normalise(gm_projected_point(c, L) − c)`, the help point is the centre of G
    ///    plus u times the radius of G (slot 29 of the help vector, `set_value`, in the present state).
    /// 2. `make_constraint(G, L, TANGENT, system_dimension_list, null, true, dimension, true, NOT_SPECIFIED, 3,
    ///    false)` (0x5f0ff0) with slot 210, then the loop ([`Self::half_hotdog_loop`]) with the bond of L of the new
    ///    TANGENT.
    /// 3. Each TANGENT item of F from the head (also the passive items) to a line N (the geometry type 1) whose line
    ///    class is new in a local flagged set and is not the line class of L: with the bond k of an active TANGENT
    ///    item of C to the class of N (`constrained(TANGENT, N, true)`), and `DCM2_st_zero_tangent_triangle` of k
    ///    with the bond of C, and of the bond of F of the item with the bond of G of the new TANGENT: the COINCIDENT
    ///    of N and L (`make_constraint(6)` with slot 210), and with `collect_constraint_loops(0)` the loop
    ///    "imply_half_hotdogs" of the COINCIDENT, the TANGENT of the item, the new TANGENT, and the path of N and L
    ///    (1025). Then the line class of L is read again from the bond of L of C.
    #[allow(clippy::too_many_arguments)]
    fn half_hotdog_new_tangent(
        &mut self,
        data: &mut HalfHotdog,
        g: Id<GNode>,
        f_class: Id<TypeClass>,
        q: Id<TypeClass>,
        m: Id<TypeClass>,
        through: Id<Bond>,
    ) {
        let _ = q;
        let p = data.p;
        let tt = self.active_tt(p);
        let l = self.bond_partner_g(data.h);
        let view = self.bond_globals().view;
        let first = self.type_classes.class(data.circle).members[0];
        let c = self.bond_geometry(first).value(&view);
        let (projected, _) = gm_projected_point(c, &self.bond_geometry(l), &view);
        let u = (projected - c).normalised();
        let gg = self.bond_geometry(g);
        let help: Vec2 = gg.value(&view) + u * gg.radius(&view);
        let list = self.partitions[p].system_dimensions;
        stop_at_half_hotdog_make("the TANGENT of F and L with a help point");
        let tangent = self.construct_plain_d_node(g, l, ConstraintKind::TANGENT, list);
        let kind = self.geometry(g).kind;
        let mut source = VectorEnd::new(kind).expect("a circle has a help vector");
        source.set_value(self.globals.apply_state, help);
        {
            let data = &mut self.d_nodes[tangent].data;
            data.help_points[0] = true;
            data.vectors[0] = VectorEnd::new(kind);
            data.vector_source[0] = Some(source);
        }
        self.just_constructed(tangent);
        self.initialise_new_d_node(tangent);
        self.update_type_classes_of_new_d(p, tangent);
        let [new_bond, new_pair] = self.d_nodes[tangent].bonds;
        self.half_hotdog_loop(data, m, new_pair, through);
        let own_line = self.class_type_class(data.line, GComp::LINE);
        let mut seen: Vec<Id<TypeClass>> = Vec::new();
        let mut next = self.type_classes.class(f_class).items.first().copied();
        while let Some(t) = next {
            let item_bond = self.type_classes.items[t].bond;
            if self.d_nodes[self.bonds[item_bond].d_node].kind == ConstraintKind::TANGENT {
                let n = self.bond_partner_g(item_bond);
                if self.geometry(n).kind == GeometryKind::LINE {
                    let n_class = self.type_classes.type_class(n, GComp::LINE, tt);
                    let new = n_class.is_some_and(|x| !seen.contains(&x));
                    if let Some(x) = n_class.filter(|_| new) {
                        seen.push(x);
                    }
                    if new && n_class != own_line {
                        let n_class = n_class.expect("a new class");
                        if let Some(k) = self.constrained_active(data.circle, ConstraintKind::TANGENT, n_class) {
                            // The original loads the bond data of the two TANGENT bonds of C and G (b94, b95)
                            // before the walk, and the bond data b96 and b97 before the two tests.
                            let second_test = {
                                let b94 = self.load_into_bond(data.h, false).0;
                                let b95 = self.load_into_bond(new_bond, false).0;
                                let b96 = self.load_into_bond(k, false).0;
                                let b97 = self.load_into_bond(item_bond, false).0;
                                st_zero_tangent_triangle(&b96, &b94) && st_zero_tangent_triangle(&b97, &b95)
                            };
                            if second_test {
                                self.half_hotdog_coincident(p, n, l, item_bond, tangent);
                                let pair = self.bonds[data.h].pair.expect("a bond of a d node has a pair");
                                data.line = self
                                    .bond_type_class(pair, tt)
                                    .expect("DCM2_imply_half_hotdogs (0xa0e6c0): the bond of L has a type class");
                            }
                        }
                    }
                }
            }
            let items = &self.type_classes.class(f_class).items;
            let at = items.iter().position(|&x| x == t).unwrap_or_else(|| {
                panic!("DCM2_imply_half_hotdogs (0xa0e6c0) after a make that erases a bond item of a circle")
            });
            next = items.get(at + 1).copied();
        }
    }

    /// The COINCIDENT of the lines N and L of step 3 of [`Self::half_hotdog_new_tangent`] with its loop: the TANGENT
    /// of the bond `item_bond` and the new TANGENT `tangent`. O(n + b) for the path.
    fn half_hotdog_coincident(
        &mut self,
        p: Id<Partition>,
        n: Id<GNode>,
        l: Id<GNode>,
        item_bond: Id<Bond>,
        tangent: Id<DNode>,
    ) {
        let q = self.partition_of(n);
        let list = self.partitions[q].system_dimensions;
        let d = self.make_unpruned_constraint(n, l, ConstraintKind::COINCIDENT, list);
        self.update_type_classes_of_new_d(q, d);
        self.prune_new_identity(n, l, d);
        if self.collect_constraint_loops(p, 0) {
            let mut members = vec![d, self.bonds[item_bond].d_node, tangent];
            let new_pair = self.d_nodes[tangent].bonds[1];
            let from = self.bond_partner_g(item_bond);
            let to = self.bonds[new_pair].g_node;
            members.extend(self.equivalence_path(from, to, GComp::LINE));
            self.partitions[p].plan.half_hotdog_loops.push(members);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::too_small;

    #[test]
    fn the_radius_test_of_the_rule_is_a_compare_with_ja() {
        assert!(too_small(1.0e-8, 0.0));
        assert!(too_small(1.0e-8, -1.0e-9), "the absolute value");
        assert!(!too_small(1.0e-8, 1.0e-8), "equal values are not too small");
        assert!(!too_small(1.0e-8, f64::NAN), "a NaN is not too small");
        assert!(!too_small(1.0e-8, 0.5));
    }
}
