//! `DCM2_imply_missing_rectangle_edges(system)` (0x8b5a10), the last rule of
//! `DCM2_constraints_implied_by_equal_distances` (0x8d03c0), and the line through two points of
//! `make_line_through_points` (0x888160, static) with its object `DCM2_ig_pp_line` (0x661e60).
//!
//! The rule reads two internal equal distances of one equal size between the points of two pos classes each. The
//! first pair of points is on a common line, and each point of the first pair is on a line perpendicular to the
//! common line. If each point of the second pair is on one of these two perpendicular lines, the second pair is the
//! opposite edge of a rectangle: the rule makes the missing COINCIDENT, or the missing PARALLEL to the common line.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode};
use super::type_classes::{GComp, TypeClass};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;

/// The classes and the bonds of one hes node of `DCM2_imply_missing_rectangle_edges` (0x8b5a10) after the reads of
/// its decompiled lines 127 thru 168: the first pair of points.
#[derive(Clone, Copy)]
struct FirstPair {
    /// The d node of the hes node (`v42`)
    hes: Id<DNode>,
    /// The first bond of the d node (`v9`, +120)
    bond: Id<Bond>,
    /// The pos class of the first bond (`v10`)
    a: Id<TypeClass>,
    /// The pos class of the pair of the first bond (`v40`)
    b: Id<TypeClass>,
    /// The bond at the common line of the COINCIDENT of A to it (`v45`)
    common_a: Id<Bond>,
    /// The bond at the common line of the COINCIDENT of B to it (`v46`)
    common_b: Id<Bond>,
    /// The direction class of the common line (`v32`)
    direction: Id<TypeClass>,
    /// The line class through A perpendicular to the common line (`v31`)
    perp_a: Id<TypeClass>,
    /// The bond at A of the COINCIDENT of A to that line (`v47`)
    perp_a_bond: Id<Bond>,
    /// The line class through B perpendicular to the common line (`v28`)
    perp_b: Id<TypeClass>,
    /// The bond at B of the COINCIDENT of B to that line (`v48`)
    perp_b_bond: Id<Bond>,
}

/// The second pair of points of one other hes node, at `LABEL_53` of 0x8b5a10.
#[derive(Clone, Copy)]
struct SecondPair {
    /// The d node of the other hes node (`v27`)
    hes: Id<DNode>,
    /// The bond of that d node at the class C (`v30`, the pair of the first bond after a swap)
    bond: Id<Bond>,
    /// The class C on the line of A (`v34`)
    c: Id<TypeClass>,
    /// The class D on the line of B (`v29`)
    d: Id<TypeClass>,
    /// The bond at C of the COINCIDENT of C to the line of A (`v50`)
    on_a: Id<Bond>,
    /// The bond at D of the COINCIDENT of D to the line of B (`v51`)
    on_b: Id<Bond>,
}

impl<F: Application> System<F> {
    /// `DCM2_imply_missing_rectangle_edges(system)` (0x8b5a10) for the partition `p`. The result is `true` if the rule
    /// makes a constraint or a line. O(n·h²·b) in the nodes of the unknown list, the active hes nodes of each equal
    /// size, and the bond items of the classes.
    ///
    /// The rule acts only with the type class gate (the manager globals byte +16, option 1038100, or option 10510
    /// above 0, [`Self::use_type_classes`]). Each equal size of the unknown list (slot 270, [`Self::is_equal_dist`]),
    /// from the head, whose type class (`DCM2_g_node::type_class`, 0xb39120) has no flag: the class gets the flag
    /// (a `DCM2_auto_reset_flag`), and each active hes node of the equal size (`DCM2_equal_size_util::get_next_hes`,
    /// from the head) gets [`Self::rectangle_first_pair`]. The walk reads the next field after the steps, and a new
    /// line goes to the head of the list, thus the walk does not get to it.
    ///
    /// # Panics
    ///
    /// For an equal size with identicals ([`Self::equal_size_util_counts`]), for types tables that are not complete,
    /// and as [`Self::rectangle_second_pair`].
    pub(crate) fn imply_missing_rectangle_edges(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        let mut flagged: HashSet<Result<Id<TypeClass>, Id<GNode>>> = HashSet::new();
        let mut result = false;
        for size in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.is_equal_dist(size) {
                continue;
            }
            let key = self.node_type_class(size).ok_or(size);
            if !flagged.insert(key) {
                continue;
            }
            let _ = self.equal_size_util_counts(size);
            for hes in self.active_hes(size) {
                let Some(first) = self.rectangle_first_pair(hes, tt) else {
                    continue;
                };
                let _ = self.equal_size_util_counts(size);
                for other in self.active_hes(size) {
                    if other != hes {
                        result |= self.rectangle_second_pair(p, tt, first, other);
                    }
                }
            }
        }
        result
    }

    /// The reads of decompiled lines 127 thru 168 of 0x8b5a10 for the hes d node `hes`, or `None` (the next hes node).
    /// O(b) in the bond items of the classes.
    ///
    /// 1. A and B are the classes of the first bond of `hes` and of its pair (`DCM2_h_node::type_class`, 0x61ef70).
    ///    Each must have the kind 512 and no contradiction (`includes_contradiction`, the state 5).
    /// 2. Slot 48 of A (`DCM2_pos_type_class::one_mutual_coincident(B, 1025, ...)`, 0xb309b0): the top entry of slot
    ///    47 (`mutual_coincident`, [`Self::mutual_coincident_classes`] with the active items only) gives the common
    ///    line class L and the pairs of the two bonds of the entry.
    /// 3. The direction class of L (`DCM2_type_class::type_class(1)`, 0xb340a0) must have a perpendicular class P
    ///    (slot 30, `DCM2_dir_type_class::perpendicular_class`, 0xaeb9e0, +120).
    /// 4. Slot 50 of A and of B (`DCM2_pos_type_class::parallel_coi_line(P)`, [`Self::parallel_coi_line`]) must give
    ///    two line classes with no contradiction.
    fn rectangle_first_pair(&self, hes: Id<DNode>, tt: u8) -> Option<FirstPair> {
        let bond = self.d_nodes[hes].bonds[0];
        let pair = self.bond_pair(bond);
        let a = self.rectangle_point_class(bond, tt)?;
        let b = self.rectangle_point_class(pair, tt)?;
        let top = self
            .mutual_coincident_classes(a, b, GComp::LINE, true)
            .first()
            .copied()?;
        let this_bond = top
            .this_bond
            .expect("slot 32 of the mutual coincident of one_mutual_coincident (0xb309b0) gives a bond");
        let direction = self.direction_class_of(top.class)?;
        let perpendicular = self.type_classes.classes[direction].perpendicular?;
        let (perp_a, perp_a_bond) = self.parallel_coi_line(a, perpendicular, tt)?;
        if self.type_classes.classes[perp_a].includes_contradiction() {
            return None;
        }
        let (perp_b, perp_b_bond) = self.parallel_coi_line(b, perpendicular, tt)?;
        if self.type_classes.classes[perp_b].includes_contradiction() {
            return None;
        }
        Some(FirstPair {
            hes,
            bond,
            a,
            b,
            common_a: self.bond_pair(this_bond),
            common_b: self.bond_pair(top.other_bond),
            direction,
            perp_a,
            perp_a_bond,
            perp_b,
            perp_b_bond,
        })
    }

    /// The steps of 0x8b5a10 from `LABEL_20` for the first pair `f` and the other hes d node `other`. The result is
    /// `true` if the steps make a constraint or a line (`v38`). O(b) in the bond items of the classes.
    ///
    /// 1. C and D are the classes of the first bond of `other` and of its pair: the kind 512, no contradiction, and
    ///    not A or B.
    /// 2. The walk of the active COINCIDENT items of C from the head (a passive item goes to the next item): the first
    ///    item to the line of A gives the bond c (`v50`), and D must have an active COINCIDENT to the line of B (slot
    ///    32, `coincident(line of B, true)`, [`Self::coincident_bond`]) with the bond d (`v51`). An item to the line of
    ///    B first gives d, then slot 32 of D to the line of A gives c, and C and D change places. No such item, or no
    ///    bond of slot 32, gives `false`.
    /// 3. Slot 50 of C with the direction class of the common line gives a line M through C parallel to the common
    ///    line: if D has no active COINCIDENT to M, M gets a COINCIDENT to the point of d. Else slot 50 of D gives such
    ///    a line M: M gets a COINCIDENT to the point of c. A COINCIDENT is made only with `allowed_implication` and
    ///    no `causes_tc_contradiction(COINCIDENT)`.
    /// 4. Else slot 48 of C (`one_mutual_coincident(D, 1025)`) gives the line through C and D, with the bonds of the
    ///    top entry. Else, if the linear resolution is not more than the distance of the points of c and d (slot 169,
    ///    `value(true)`), `make_line_through_points` ([`Self::make_line_through_points`]) makes the line, and the
    ///    result is `true`. Then the line gets a PARALLEL to the common line
    ///    (`make_constraint(PARALLEL, common line, null, null, null, NOT_SPECIFIED, false, true)`, 0x5f12d0,
    ///    [`Self::make_implied_parallel`]) with `allowed_implication` and no `causes_tc_contradiction(PARALLEL)`.
    /// 5. After a make of steps 3 and 4, if `collect_constraint_loops(1)` is true, a `DCM2_constraint_loop`
    ///    ("imply_missing_rectangle_edges") of the d nodes and paths of the two rectangles
    ///    ([`Self::rectangle_loop`]).
    ///
    /// # Panics
    ///
    /// For types tables that are not complete, and as [`Self::make_implied_parallel`] and
    /// [`Self::causes_coincident_contradiction`].
    fn rectangle_second_pair(&mut self, p: Id<Partition>, tt: u8, f: FirstPair, other: Id<DNode>) -> bool {
        let first = self.d_nodes[other].bonds[0];
        let Some(c) = self.rectangle_point_class(first, tt) else {
            return false;
        };
        if c == f.a || c == f.b {
            return false;
        }
        let Some(d) = self.rectangle_point_class(self.bond_pair(first), tt) else {
            return false;
        };
        if d == f.a || d == f.b {
            return false;
        }
        let Some(second) = self.rectangle_second_pair_bonds(f, other, first, c, d) else {
            return false;
        };
        let SecondPair { c, d, on_a, on_b, .. } = second;
        let list = self.partitions[p].system_dimensions;
        if let Some((line, at_c)) = self.parallel_coi_line(c, f.direction, tt) {
            if self.coincident_bond(d, line, true).is_some() {
                return false;
            }
            let (m, point) = (self.other_node(at_c), self.bonds[on_b].g_node);
            if !self.allowed_implication(m, point) || self.causes_coincident_contradiction(m, point) {
                return false;
            }
            let new = self.make_constraint(m, point, ConstraintKind::COINCIDENT, list);
            self.update_type_classes_of_new_d(p, new);
            let at_d = self.d_nodes[new].bonds[1];
            self.push_rectangle_loop(p, f, second, [at_c, at_d]);
            return true;
        }
        if let Some((_, at_d)) = self.parallel_coi_line(d, f.direction, tt) {
            let (m, point) = (self.other_node(at_d), self.bonds[on_a].g_node);
            if !self.allowed_implication(m, point) || self.causes_coincident_contradiction(m, point) {
                return false;
            }
            let new = self.make_constraint(m, point, ConstraintKind::COINCIDENT, list);
            self.update_type_classes_of_new_d(p, new);
            let at_c = self.d_nodes[new].bonds[1];
            self.push_rectangle_loop(p, f, second, [at_c, at_d]);
            return true;
        }
        let mut made = false;
        let [at_c, at_d] = if let Some(top) = self.mutual_coincident_classes(c, d, GComp::LINE, true).first() {
            let this_bond = top
                .this_bond
                .expect("slot 32 of the mutual coincident of one_mutual_coincident (0xb309b0) gives a bond");
            [this_bond, top.other_bond]
        } else {
            let view = self.bond_globals().view;
            let (pc, pd) = (self.bonds[on_a].g_node, self.bonds[on_b].g_node);
            let gap = self.bond_geometry(pc).value(&view) - self.bond_geometry(pd).value(&view);
            if self.globals.resolutions.linear > gap.length() {
                return false;
            }
            made = true;
            self.make_line_through_points(p, pc, pd)
        };
        let (m, common) = (self.other_node(at_c), self.bonds[f.common_a].g_node);
        if self.allowed_implication(m, common) && !self.causes_parallel_contradiction(p, m, common) {
            self.make_implied_parallel(p, m, common);
            self.push_rectangle_loop(p, f, second, [at_c, at_d]);
            made = true;
        }
        made
    }

    /// Step 2 of [`Self::rectangle_second_pair`] for the other hes d node `other` with the first bond `first` and the
    /// classes `c` and `d`: the second pair after the swap, or `None`. O(b) in the bond items of C and D.
    fn rectangle_second_pair_bonds(
        &self,
        f: FirstPair,
        other: Id<DNode>,
        first: Id<Bond>,
        c: Id<TypeClass>,
        d: Id<TypeClass>,
    ) -> Option<SecondPair> {
        for &t in &self.type_classes.classes[c].items {
            let item = &self.type_classes.items[t];
            if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind.0 != COINCIDENT {
                continue;
            }
            let end = self.other_end_class(t);
            if end == Some(f.perp_a) {
                let on_b = self.coincident_bond(d, f.perp_b, true)?;
                return Some(SecondPair {
                    hes: other,
                    bond: first,
                    c,
                    d,
                    on_a: item.bond,
                    on_b,
                });
            }
            if end == Some(f.perp_b) {
                let on_a = self.coincident_bond(d, f.perp_a, true)?;
                return Some(SecondPair {
                    hes: other,
                    bond: self.bond_pair(first),
                    c: d,
                    d: c,
                    on_a,
                    on_b: item.bond,
                });
            }
        }
        None
    }

    /// The class of the bond `h` (`DCM2_h_node::type_class`, 0x61ef70) if it has the kind 512 (a pos class) and no
    /// contradiction, else `None`. O(1).
    fn rectangle_point_class(&self, h: Id<Bond>, tt: u8) -> Option<Id<TypeClass>> {
        let class = self.bond_type_class(h, tt)?;
        let c = &self.type_classes.classes[class];
        (c.kind() == GComp::POSITION && !c.includes_contradiction()).then_some(class)
    }

    /// Slot 50: `DCM2_pos_type_class::parallel_coi_line(dir, &h)` (0xb33ff0) of the pos class `this`: the first
    /// active COINCIDENT item from the head (a passive item goes to the next item) whose pair bond has a line class
    /// (the kind 1025, `DCM2_h_node::type_class`) with the direction class `dir` (`DCM2_type_class::type_class(1)`).
    /// The result is that line class and the bond of the item (+64), or `None`. O(b) for b items.
    fn parallel_coi_line(&self, this: Id<TypeClass>, dir: Id<TypeClass>, tt: u8) -> Option<(Id<TypeClass>, Id<Bond>)> {
        self.type_classes.classes[this].items.iter().find_map(|&t| {
            let item = &self.type_classes.items[t];
            if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind.0 != COINCIDENT {
                return None;
            }
            let line = self.bond_type_class(self.bond_pair(item.bond), tt)?;
            (self.type_classes.classes[line].kind() == GComp::LINE && self.direction_class_of(line) == Some(dir))
                .then_some((line, item.bond))
        })
    }

    /// The static `make_line_through_points(a1, a2, system, &h1, &h2)` (0x888160) of the partition `p`: a new line L
    /// through the points `a1` and `a2` with a COINCIDENT to each. The result is the bonds at `a1` and at `a2` of the
    /// two COINCIDENT d nodes. O(n) in the members of the new classes.
    ///
    /// 1. `DCM2_new_internal_pp_line(a1, a2, depth of a1, unknown list)` (0x662b50): with p1 and p2 the values of the
    ///    two points (slot 50 with `true`), the line `DCM2_line(p1, D3U_normalise(p2 − p1))` at the head of the
    ///    unknown list ([`Self::new_internal_line`]). `DCM2_g_node::initialise` makes its type classes for the tt 0
    ///    and 1 with `modify_type_classes`. The object `DCM2_ig_pp_line` {a1, a2} goes to +336.
    /// 2. The identity class (+144) of L is +2508 + 1, and its parallel class (+148) is +2512 + 1.
    /// 3. `make_constraint(L, a1, COINCIDENT, null, null, true, null, true, NOT_SPECIFIED, 3, false)` (0x5f0ff0) at
    ///    the head of the system dimension list, then the same for `a2`.
    fn make_line_through_points(&mut self, p: Id<Partition>, a1: Id<GNode>, a2: Id<GNode>) -> [Id<Bond>; 2] {
        let line = self.new_internal_pp_line(p, a1, a2);
        let list = self.partitions[p].system_dimensions;
        [a1, a2].map(|point| {
            let d = self.make_constraint(line, point, ConstraintKind::COINCIDENT, list);
            self.update_type_classes_of_new_d(p, d);
            self.d_nodes[d].bonds[1]
        })
    }

    /// The steps 1 and 2 of [`Self::make_line_through_points`] for the points `a1` and `a2` of the partition `p`:
    /// `DCM2_new_internal_pp_line(a1, a2, depth of a1, unknown list)` (0x662b50), then the identity class (+2508 + 1)
    /// and the parallel class (+2512 + 1) of the new line. The result is the line. O(n) in the members of the new
    /// classes.
    pub(crate) fn new_internal_pp_line(&mut self, p: Id<Partition>, a1: Id<GNode>, a2: Id<GNode>) -> Id<GNode> {
        let view = self.bond_globals().view;
        let p1 = self.bond_geometry(a1).value(&view);
        let p2 = self.bond_geometry(a2).value(&view);
        let depth = self.g_nodes[a1].depth;
        let unknown = self.partitions[p].unknown;
        let line = self.new_internal_line((p2 - p1).normalised(), p1, depth, unknown);
        if self.modify_type_classes(p) {
            self.create_new_type_classes_of_node(p, line, 0);
            self.create_new_type_classes_of_node(p, line, 1);
        }
        self.g_nodes[line].pp_line = Some([a1, a2]);
        let plan = &mut self.partitions[p].plan;
        plan.identity_count += 1;
        plan.class_counts.0 += 1;
        let (identity, parallel) = (plan.identity_count, plan.class_counts.0);
        self.g_nodes[line].identity_class = identity;
        self.g_nodes[line].classes[0] = parallel;
        line
    }

    /// `DCM2_ig_pp_line::update_geometry(geometry)` (0x661e60) of the line `line` with the points `points`: if bit 5
    /// of the flag word +488 of the first point and then of the second point is clear, the line gets the position p1
    /// and the direction `D3U_normalise(p2 − p1)` of the values of the two points (slot 50 with `true`). O(1).
    pub fn update_pp_line(&mut self, line: Id<GNode>, [a1, a2]: [Id<GNode>; 2]) {
        let mask = super::drag_circle::G_NO_CONCENTRIC_UPDATE;
        if self.g_nodes[a1].flags & mask != 0 || self.g_nodes[a2].flags & mask != 0 {
            return;
        }
        let view = self.bond_globals().view;
        let p1 = self.bond_geometry(a1).value(&view);
        let p2 = self.bond_geometry(a2).value(&view);
        let direction = (p2 - p1).normalised();
        self.geometry_mut(line).cached = Some(GeometryValue::Line { point: p1, direction });
    }

    /// The `DCM2_constraint_loop` ("imply_missing_rectangle_edges", decompiled lines 370 thru 506 of 0x8b5a10) after a
    /// make, if `collect_constraint_loops(1)` is true. `made` holds the bonds at C and at D of their COINCIDENT d
    /// nodes to the new edge (`v52` and `v53`). Each `add_path(from, to, comp)` resolves at once
    /// ([`Self::equivalence_path`]). O(n + b) for each path.
    fn push_rectangle_loop(&mut self, p: Id<Partition>, f: FirstPair, s: SecondPair, made: [Id<Bond>; 2]) {
        if !self.collect_constraint_loops(p, 1) {
            return;
        }
        let g = |x: Id<Bond>| self.bonds[x].g_node;
        let d = |x: Id<Bond>| self.bonds[x].d_node;
        let pair = |x: Id<Bond>| self.bond_pair(x);
        let (pos, dir, line) = (GComp::POSITION, GComp::DIRECTION, GComp::LINE);
        let [at_c, at_d] = made;
        let mut members = vec![f.hes, d(f.common_a), d(f.common_b)];
        let path = |members: &mut Vec<Id<DNode>>, from: Id<GNode>, to: Id<GNode>, comp: GComp| {
            members.extend(self.equivalence_path(from, to, comp));
        };
        path(&mut members, g(f.common_a), g(f.common_b), line);
        path(&mut members, g(f.common_a), g(f.common_b), dir);
        path(&mut members, g(pair(f.common_a)), g(f.bond), pos);
        path(&mut members, g(pair(f.common_b)), g(pair(f.bond)), pos);
        members.push(d(f.perp_a_bond));
        path(&mut members, g(pair(f.common_a)), g(f.perp_a_bond), pos);
        path(&mut members, g(f.common_a), g(pair(f.perp_a_bond)), dir);
        members.push(d(f.perp_b_bond));
        path(&mut members, g(pair(f.common_b)), g(f.perp_b_bond), pos);
        path(&mut members, g(f.common_b), g(pair(f.perp_b_bond)), dir);
        path(&mut members, g(pair(f.perp_a_bond)), g(pair(f.perp_b_bond)), dir);
        members.push(d(s.on_a));
        path(&mut members, g(pair(s.on_a)), g(pair(f.perp_a_bond)), line);
        path(&mut members, g(pair(s.on_a)), g(pair(f.perp_a_bond)), dir);
        members.push(d(s.on_b));
        path(&mut members, g(pair(s.on_b)), g(pair(f.perp_b_bond)), line);
        path(&mut members, g(pair(s.on_b)), g(pair(f.perp_b_bond)), dir);
        members.push(s.hes);
        path(&mut members, g(s.bond), g(s.on_a), pos);
        path(&mut members, g(pair(s.bond)), g(s.on_b), pos);
        members.push(d(at_c));
        path(&mut members, g(at_c), g(s.on_a), pos);
        members.push(d(at_d));
        path(&mut members, g(at_d), g(s.on_b), pos);
        path(&mut members, g(pair(at_c)), g(pair(at_d)), line);
        path(&mut members, g(pair(at_c)), g(pair(at_d)), dir);
        path(&mut members, g(pair(at_c)), g(f.common_a), dir);
        self.partitions[p].plan.zero_triangle_loops.push(members);
    }
}

#[cfg(test)]
mod tests {
    use d3u::geom::Vec2;
    use dcm_types::AppPtr;

    use crate::model::geometry::GeometryValue;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// The line through the points (1, 1) and (4, 5) goes through the first point along the unit direction of the
    /// two points, with the next identity and parallel classes and a COINCIDENT to each point. The object of the line
    /// follows a new position of the second point.
    #[test]
    fn the_line_through_two_points_gets_its_coincidents_and_follows_the_points() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([1.0, 1.0]));
        s.app.shapes.insert(2, Shape::Point([4.0, 5.0]));
        let g: Vec<_> = (1..=2).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let main = s.main;
        let (identity, parallel) = (
            s.partitions[main].plan.identity_count,
            s.partitions[main].plan.class_counts.0,
        );
        let bonds = s.make_line_through_points(main, g[0], g[1]);
        let line = s.other_node(bonds[0]);
        assert_eq!(s.other_node(bonds[1]), line);
        assert_eq!(s.geometry(line).kind, GeometryKind::LINE);
        assert_eq!(s.g_nodes[line].pp_line, Some([g[0], g[1]]));
        assert_eq!(s.g_nodes[line].identity_class, identity + 1);
        assert_eq!(s.g_nodes[line].classes[0], parallel + 1);
        for (h, point) in bonds.iter().zip(&g) {
            assert_eq!(s.bonds[*h].g_node, *point);
            assert_eq!(s.d_nodes[s.bonds[*h].d_node].kind, ConstraintKind::COINCIDENT);
        }
        let expected = GeometryValue::Line {
            point: Vec2::new(1.0, 1.0),
            direction: Vec2::new(3.0, 4.0).normalised(),
        };
        assert_eq!(s.geometry(line).cached, Some(expected));
        s.geometry_mut(g[1]).cached = Some(GeometryValue::Point {
            position: Vec2::new(1.0, 3.0),
        });
        s.update_geometry_object(line);
        let moved = GeometryValue::Line {
            point: Vec2::new(1.0, 1.0),
            direction: Vec2::new(0.0, 1.0),
        };
        assert_eq!(s.geometry(line).cached, Some(moved));
    }
}
