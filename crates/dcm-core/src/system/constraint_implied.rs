//! `DCM2_constraint_implied` (constructor 0x3147d0, `implied` 0x315590): the test of the renormalised d nodes of a
//! two-point split of a rigid set with the option 10170 (task C.1ji).
//!
//! The object asks if the geometries of the model already fix the value of the renormalised d node D: two nodes that
//! are equivalent (by the component of each bond of D) to the two ends of D, that are fixed or in one rigid set, and
//! that have the measured value of D. Then `split_off_two_point` (0x965a60) prunes the two renormalised d nodes.
//!
//! Measured with `gdb` in the `wide` model of the seed 16158 (the two splits of the steps 20 and 22): D is a DISTANCE
//! between a point and a line (the components 512 and 1024) with the measured distance 0. `between_rigid` gives
//! `false`, the equal parameter test gives `false` for a DISTANCE, and `search_over_ladders` finds no rigid star.
//! Thus `implied` gives 0.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use super::type_classes::GComp;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The type bits of `stack_equivalent(comp, flagged)` (0x5f8800): only a node with such a type walks its bonds.
const EQUIVALENT_WALK_BITS: u32 = 0xF_047F;
/// The bit 0 of the d node flag word +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The bit 0 of the d node byte +298: a drag construction d node (slot 88).
const D_DRAG_CONSTRUCTION: u32 = 0x1_0000;
/// The bit 26 of the g node flags +488 (the bit 2 of the byte +491): `between_rigid` applies the move transform first.
const G_MOVE_TRANSFORM: u32 = 0x0400_0000;
/// The geometry type of a rigid set: `my_set(true)` (0x5f3c90) gives only such a set.
const RIGID_SET: i32 = 10;
/// The limit of the recursion of `search_over_ladders` (the counter +96).
const MAX_RECURSION: i32 = 10;

/// Panic for a branch of `DCM2_constraint_implied` that no measured model takes.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_constraint_implied comes with task C.1ji")
}

/// The state of a `DCM2_constraint_implied` (0x3147d0).
struct Implied {
    /// The components of the two bonds of the partner of D (+40 and +44), with 1025 as 1024
    comps: [GComp; 2],
    /// The measured value (+32)
    value: f64,
    /// A distance (+25), else an angle
    distance: bool,
    /// The recursion counter of `search_over_ladders` (+96)
    depth: i32,
    /// The nodes with the flag +48 of `search_over_ladders`
    searched: Vec<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// The constructor `DCM2_constraint_implied(gd, d, set)` (0x3147d0) and `implied()` (0x315590) for the
    /// renormalised d node `d` of a split of a set. O(n² · b) in the equivalent nodes of the two ends and their bonds.
    ///
    /// The constructor reads the renormalise partner S of `d` (slot 162). With the effective type 0 of S (slot 155),
    /// the two components are `applies_to` of the two bonds of S (1025 becomes 1024), and the value is
    /// [`Self::measured_distance`] of the two ends of S. An angle (slot 204) gives the components 1 and the measured
    /// angle. `implied` gives `false` if the measure failed. Else `true` if [`Self::implied_between_rigid`] of the two
    /// ends of `d`, or [`Self::implied_by_equal_parameter`], gives `true`. Else the result of
    /// [`Self::search_over_ladders`].
    ///
    /// # Panics
    ///
    /// For a partner that is not a distance and not an angle (`DCM2_d_node::directed_distance`), and where the called
    /// functions panic.
    pub(crate) fn constraint_implied(&self, d: Id<DNode>) -> bool {
        let source = self.split_nodes.renormalised.get(&d).map_or(d, |r| r.partner);
        let [h1, h2] = self.d_nodes[source].bonds;
        let (first, second) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (mut state, valid) = if self.d_effective_type(source) == ConstraintKind::DISTANCE {
            let comp = |h| {
                let c = self.applies_to(h);
                if c == GComp::LINE { GComp::LINE_OFFSET } else { c }
            };
            let comps = [comp(h1), comp(h2)];
            let measured = self.measured_distance(first, second, comps);
            let state = Implied {
                comps,
                value: measured.unwrap_or(0.0),
                distance: true,
                depth: 0,
                searched: Vec::new(),
            };
            (state, measured.is_some())
        } else if self.slot_204_angle(source) {
            let state = Implied {
                comps: [GComp::DIRECTION; 2],
                value: self.measured_angle(first, second),
                distance: false,
                depth: 0,
                searched: Vec::new(),
            };
            (state, true)
        } else {
            not_ported("DCM2_d_node::directed_distance in the constructor", 0x31_47d0)
        };
        if !valid {
            return false;
        }
        let [b1, b2] = self.d_nodes[d].bonds;
        let (a, b) = (self.bonds[b1].g_node, self.bonds[b2].g_node);
        self.implied_between_rigid(&state, a, b)
            || self.implied_by_equal_parameter(b1)
            || self.search_over_ladders(&mut state, b1)
    }

    /// `DCM2_constraint_implied::between_rigid(a, b)` (0x314990). O(n² · b) in the equivalent nodes.
    ///
    /// The nodes A that are equivalent to `a` by the first component, and the nodes B equivalent to `b` by the second
    /// ([`Self::implied_stack_equivalent`], in the sequence of the pushes). For each A that is fixed and not dragged
    /// (`fixed_not_dragged`) or in a rigid set (`my_set(true)`), and each B in the same rigid set as A, or with A and B
    /// both fixed and not dragged: a distance gives `true` if [`Self::measured_distance`] of A and B succeeds and
    /// differs from the value by less than the linear resolution. An angle only counts a warning ("Possible missing
    /// occ angle case").
    ///
    /// # Panics
    ///
    /// For a node with the bit 26 of +488 (`apply_move_transform`, 0x6ff020).
    fn implied_between_rigid(&self, state: &Implied, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (mut first, mut second) = (Vec::new(), Vec::new());
        self.implied_stack_equivalent(a, state.comps[0], &mut first);
        self.implied_stack_equivalent(b, state.comps[1], &mut second);
        let rigid_set = |g: Id<GNode>| self.my_set(g).filter(|&s| self.geometry(s).kind.0 == RIGID_SET);
        for &x in &first {
            let x_fixed = self.fixed_not_dragged(x);
            if !x_fixed && rigid_set(x).is_none() {
                continue;
            }
            for &y in &second {
                let same_set = rigid_set(y).is_some() && rigid_set(y) == rigid_set(x);
                let both_fixed = x_fixed && self.fixed_not_dragged(y);
                if !(same_set || both_fixed) {
                    continue;
                }
                if [x, y].iter().any(|&g| self.g_nodes[g].flags & G_MOVE_TRANSFORM != 0) {
                    not_ported("apply_move_transform in between_rigid", 0x31_4990);
                }
                if !state.distance {
                    continue;
                }
                if let Some(v) = self.measured_distance(x, y, state.comps)
                    && self.globals.resolutions.linear > (v - state.value).abs()
                {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_g_node::stack_equivalent(comp, flagged)` (0x5f8800) of `g`: `g` goes onto `stack` if it is not there.
    /// Then a node with a type bit of 0xF047F walks its active bonds: a drag construction d node (slot 88, the bit 0
    /// of the byte +298) goes to the next bond, and a d node that includes the equivalence of `comp`
    /// ([`Self::includes_equivalence`]) continues the walk at the other end. O(n · b).
    fn implied_stack_equivalent(&self, g: Id<GNode>, comp: GComp, stack: &mut Vec<Id<GNode>>) {
        if stack.contains(&g) {
            return;
        }
        stack.push(g);
        if self.geometry(g).type_bit & EQUIVALENT_WALK_BITS == 0 {
            return;
        }
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_DRAG_CONSTRUCTION != 0 {
                continue;
            }
            if self.includes_equivalence(d, comp, false) {
                self.implied_stack_equivalent(self.other_node(h), comp, stack);
            }
        }
    }

    /// `DCM2_d_node::includes_equivalence(comp, a2)` (0x27c120). O(1).
    ///
    /// The component of the first bond (`applies_to`) must include all bits of `comp`. Then, by `comp`:
    ///
    /// - 512 (the position): an identity (the bit 0 of +296) or a CONCENTRIC.
    /// - 1 (the direction): a PARALLEL gives `true`. Else a line at the first bond gives `false`, and an identity whose
    ///   first node has the type 3, 6, or 16 gives `true`. With `a2`, a directed first node gives `true` first.
    /// - 2: the types 12 and 44, else an identity. 4: the type 45, else an identity.
    /// - 6, 8, 9, 266, 514, 519, 520, 1024, 1025, 4353, 8193, 16385, 0x8000, and 0x30000: an identity.
    /// - 0x40000: the types 17 and 72.
    /// - Each other component gives `false`.
    ///
    /// # Panics
    ///
    /// For the components 647, 4481, 8321, and 16513 (`equivalence_constraining`).
    pub(crate) fn includes_equivalence(&self, d: Id<DNode>, comp: GComp, a2: bool) -> bool {
        let node = &self.d_nodes[d];
        let h1 = node.bonds[0];
        if self.applies_to(h1).0 & comp.0 != comp.0 {
            return false;
        }
        let identity = node.flags & D_IDENTITY != 0;
        match comp.0 {
            512 => identity || node.kind == ConstraintKind::CONCENTRIC,
            1 => {
                if node.kind == ConstraintKind::PARALLEL {
                    return true;
                }
                let kind = self.geometry(self.bonds[h1].g_node).kind;
                if kind == GeometryKind::LINE || !identity {
                    return false;
                }
                if a2 && super::effectively_fixed::directed(kind) {
                    return true;
                }
                matches!(kind.0, 3 | 6 | 16)
            }
            2 => node.kind.0 & !0x20 == 0xC || identity,
            4 => node.kind.0 == 45 || identity,
            6 | 8 | 9 | 266 | 514 | 519 | 520 | 1024 | 1025 | 4353 | 8193 | 16385 | 0x8000 | 0x3_0000 => identity,
            0x4_0000 => matches!(node.kind.0, 17 | 72),
            647 | 4481 | 8321 | 16513 => not_ported("equivalence_constraining in includes_equivalence", 0x27_c120),
            _ => false,
        }
    }

    /// `DCM2_geometry::measured_distance(b, &v, ca, cb)` (0x5cd2f0) of the geometries of `a` and `b` with the
    /// components `comps`. The result is the distance, or `None`. O(1).
    ///
    /// Two positions (512) give the length of the difference of their positions (slot 169, with the transform). A
    /// position and a line (1024 or 1025), in either sequence, give |(P − Q) × D| with P the position of the point, Q
    /// the position of the line, and D its direction (slot 172). Each other pair gives `None`.
    ///
    /// # Panics
    ///
    /// For a circle (514, `DCM2_gm_near_point`) and two lines (`DCM2_distance_between_lines`).
    fn measured_distance(&self, a: Id<GNode>, b: Id<GNode>, comps: [GComp; 2]) -> Option<f64> {
        let view = self.bond_globals().view;
        let line = |c: u32| matches!(c, 1024 | 1025);
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        let point_line = |point: &crate::construct::geometry::BondGeometry,
                          l: &crate::construct::geometry::BondGeometry| {
            let d = l.direction(&view);
            let q = l.value(&view);
            let p = point.value(&view);
            (p - q).cross(d).abs()
        };
        match (comps[0].0, comps[1].0) {
            (514, _) => not_ported("DCM2_gm_near_point in measured_distance", 0x5c_d2f0),
            (512, 512) => Some((ga.value(&view) - gb.value(&view)).length()),
            (512, c) if line(c) => Some(point_line(&ga, &gb)),
            (c, 512) if line(c) => Some(point_line(&gb, &ga)),
            (c, e) if line(c) && line(e) => not_ported("DCM2_distance_between_lines in measured_distance", 0x5c_d2f0),
            _ => None,
        }
    }

    /// `DCM2_constraint_implied::implied_by_equal_parameter(h)` (0x315310): `false` for a d node that is not a
    /// COINCIDENT. O(1) for that case.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT (the search of the TANGENT and COINCIDENT bonds with equal parameters).
    fn implied_by_equal_parameter(&self, h: Id<Bond>) -> bool {
        if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
            return false;
        }
        not_ported("implied_by_equal_parameter of a COINCIDENT", 0x31_5310)
    }

    /// `DCM2_constraint_implied::search_over_ladders(h)` (0x315030). O(n · b) in the equivalent nodes.
    ///
    /// The counter +96 increases, and more than 10 gives `false`. The node g of `h` with the flag +48 of the object
    /// gives `false`. Else the nodes that are equivalent to g by the first component get the flag
    /// ([`Self::implied_stack_equivalent`]). For each such node and each of its bonds, from the head, a d node with a
    /// rigid star (slot 280, `rigid_star_node`) can continue the search through the star. Each other d node goes to
    /// the next bond. The result is `false` if no star gives `true`.
    ///
    /// # Panics
    ///
    /// For a d node with a rigid star (`find_corresponding` and `find_implied_bond`).
    fn search_over_ladders(&self, state: &mut Implied, h: Id<Bond>) -> bool {
        state.depth += 1;
        if state.depth > MAX_RECURSION {
            return false;
        }
        let g = self.bonds[h].g_node;
        if state.searched.contains(&g) {
            return false;
        }
        let mut nodes = Vec::new();
        self.implied_stack_equivalent(g, state.comps[0], &mut nodes);
        for &x in &nodes {
            for b in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if self.rigid_star_data_of_d(self.bonds[b].d_node).is_some() {
                    not_ported("the rigid star of search_over_ladders", 0x31_5030);
                }
            }
        }
        state.searched.extend(nodes);
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A point at (1, 3), a line through (0, 1) along x, and a point at (4, -1). The result is the system and the
    /// three nodes.
    fn point_line_point() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.0, 3.0])),
            (2, Shape::Line([0.0, 1.0], [1.0, 0.0])),
            (3, Shape::Point([4.0, -1.0])),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        (s, g)
    }

    /// `measured_distance` (0x5cd2f0): two positions give their distance, a position and a line in either sequence
    /// give the distance of the point from the line, and a direction gives `None`.
    #[test]
    fn the_measured_distance_follows_the_components() {
        let (s, [p, l, q]) = point_line_point();
        let (pos, line) = (GComp::POSITION, GComp::LINE_OFFSET);
        assert_eq!(s.measured_distance(p, q, [pos, pos]), Some(5.0));
        assert_eq!(s.measured_distance(p, l, [pos, line]), Some(2.0));
        assert_eq!(s.measured_distance(l, q, [GComp::LINE, pos]), Some(2.0));
        assert_eq!(s.measured_distance(p, q, [GComp::DIRECTION, pos]), None);
    }

    /// A node with no bond is the only node that is equivalent to it, and a second walk does not push it again
    /// (`stack_equivalent`, 0x5f8800).
    #[test]
    fn a_node_with_no_bond_is_its_only_equivalent() {
        let (s, [p, ..]) = point_line_point();
        let mut stack = Vec::new();
        s.implied_stack_equivalent(p, GComp::POSITION, &mut stack);
        s.implied_stack_equivalent(p, GComp::POSITION, &mut stack);
        assert_eq!(stack, [p]);
    }
}
