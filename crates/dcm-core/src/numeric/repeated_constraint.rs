//! `DCM2_subdiagram::find_repeated_constraint(&h)` (0xaac2e0) and its `DCM2_repeated_constraint_finder` (constructor
//! 0xaab4d0): the search for a bond that repeats the constraint of a bond, for `find_nodes_in_subdiagram` (0x976200)
//! of the singular tangent rows.
//!
//! `find_repeated_constraint` keeps the bond `h` if `acceptable_bond` (0xaab5f0) accepts its d node. Else the finder
//! searches from the two ends of `h` (`find`, 0xaabe80): the bonds of the same type between nodes of the identity
//! classes of the two ends (`find_direct`, 0xaabb50), and then the images through the symmetry stars (the type 40)
//! and the pattern stars (the type 42) of the two ends.
//!
//! Measured with `gdb` in the `wide` sessions 1734, 3517, 6667, and 15049: each call with a passive COINCIDENT of a
//! point and a line goes to `find`, `flag_rung` gives 1, and `find_direct` gives a bond through
//! `find_coi_implied_by_pnodes` (0xaa5aa0). `between_effectively_fixed_case` (0xaab8c0) does not occur.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::allow_fixed::subdiagram_contains;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::p_node::PNode;

/// The symmetry star type (`DCM_SYMMETRIC` star d node, 40)
const SYMMETRY_STAR: ConstraintKind = ConstraintKind(40);
/// The pattern star type (42)
const PATTERN_STAR: ConstraintKind = ConstraintKind(42);
/// Bit 1 of the d node flag word +296: `acceptable_bond` accepts such a d node
const D_BIT_1: u32 = 2;
/// The bits 5 and 6 of the d node flag word +296, which `find_coi_implied_by_pnodes` needs on a d node
const D_BITS_5_6: u32 = 0x60;

/// Stop for a function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The state of a `DCM2_repeated_constraint_finder` (constructor 0xaab4d0) that the search reads: the bond (+8), the
/// type of its d node (+16), and the d nodes with the flag of the flagged nodes (+24). The shared h node stack
/// (+1120) and the four stacks of `between_effectively_fixed_case` are local vectors in the port.
struct Finder {
    /// The bond of the call (+8)
    h: Id<Bond>,
    /// The type of the d node of the bond (+16, the d node +236)
    kind: ConstraintKind,
    /// The d nodes that `flag_rung` gave the flag (`DCM2_flagged_nodes_base::push`, 0x500660)
    flagged: HashSet<Id<DNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::find_repeated_constraint(&h)` (0xaac2e0) of the subdiagram `s`: `h` if `acceptable_bond`
    /// accepts its d node, else the result of `find` from the node of `h` and the node of its other bond (+64).
    /// `None` is the result 0 of the original, which then does not change `h`. O(b²) in the bonds of the walk.
    ///
    /// # Panics
    ///
    /// Where [`Self::acceptable_bond`] and the search panic.
    #[must_use]
    pub fn find_repeated_constraint(&self, s: &Subdiagram, h: Id<Bond>) -> Option<Id<Bond>> {
        let d = self.bonds[h].d_node;
        if self.acceptable_bond(s, d) {
            return Some(h);
        }
        let mut finder = Finder {
            h,
            kind: self.d_nodes[d].kind,
            flagged: HashSet::new(),
        };
        self.rc_find(s, &mut finder, self.bonds[h].g_node, self.other_node(h))
    }

    /// `DCM2_repeated_constraint_finder::acceptable_bond(d)` (0xaab5f0) in the subdiagram `s`. O(f) in the fixed
    /// records.
    ///
    /// 1. Two active bonds (+52 is 0), slot 263 (`within_set`), bit 1 of +296, or `in_parallel_with_dependence(false)`
    ///    give `true`.
    /// 2. Out of the diagnostic mode (+177), with exactly one passive bond: the node of the passive bond as a fixed
    ///    record (the array +88, for the count +80) gives `true`. Then slot 13 of the subdiagram gives `true` for a
    ///    local subdiagram (`local_subdiagram`, 0x683300). Each other subdiagram class has the base
    ///    `contains_pp_symmetry` (0xaa34b0), which gives 0 (read with `gdb` in the vtables).
    /// 3. The node of the first bond (+120) and the node of its other bond (+64) as fixed records give `true`.
    /// 4. Else a fixed record with the identity class (+144, more than 0) of the first node, and a fixed record with
    ///    the identity class (more than 0) of the other node, give `true`. Each other case gives `false`.
    ///
    /// # Panics
    ///
    /// Where slot 263 panics (`lc_within_set`).
    #[must_use]
    pub fn acceptable_bond(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (p0, p1) = (self.bonds[b0].passive, self.bonds[b1].passive);
        if !p0 && !p1 {
            return true;
        }
        if self.lc_within_set(d) || self.d_nodes[d].flags & D_BIT_1 != 0 || self.in_parallel_with_dependence(d) {
            return true;
        }
        let (g0, g1) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        let fixed = |g: Id<GNode>| s.fixed.iter().any(|r| r.node == g);
        if !s.diagnostic && p0 != p1 {
            let passive_end = if p0 { g0 } else { g1 };
            if fixed(passive_end) || s.local {
                return true;
            }
        }
        if fixed(g0) && fixed(g1) {
            return true;
        }
        let class_fixed = |g: Id<GNode>| {
            let class = self.g_nodes[g].identity_class;
            class > 0 && s.fixed.iter().any(|r| self.g_nodes[r.node].identity_class == class)
        };
        class_fixed(g0) && class_fixed(g1)
    }

    /// `DCM2_repeated_constraint_finder::find(a1, a2)` (0xaabe80). O(b²) in the bonds of the walk.
    ///
    /// 1. `flag_rung` ([`Self::rc_flag_rung`]) that gives `false` gives `None`.
    /// 2. `find_direct` ([`Self::rc_find_direct`]) gives the result if it finds a bond.
    /// 3. Each star bond of `a1` (the types 40 and 42, `store_all_bonds`, from the top) with a d node that is not
    ///    passive (slot 106, the base `DCM2_d_node::passive` for each star d node class: the two bonds passive): for a
    ///    symmetry star, the image of `a2` (`symmetric_to`) gives `find(partner, image)`. For a pattern star with a
    ///    star partner, the image of `a2` (`patterned_to`), or `a2` itself if `a2` is self patterned, gives
    ///    `find(partner, image)`.
    /// 4. Each star bond of `a2` in the same way: if `a1` is its own image (`self_symmetric` or `self_patterned`),
    ///    `find(a1, partner)`.
    ///
    /// The first `find` that gives a bond gives the result. The stack budget of the system (+2672) is not in the port
    /// (as in `numeric/subdiagram.rs`).
    ///
    /// # Panics
    ///
    /// For a symmetry star bond with no star partner (the original reads the bonds of a null node), and where the
    /// callees panic.
    fn rc_find(&self, s: &Subdiagram, f: &mut Finder, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<Bond>> {
        if !self.rc_flag_rung(f, a1, a2) {
            return None;
        }
        if let Some(b) = self.rc_find_direct(s, f, a1, a2) {
            return Some(b);
        }
        let partner_of = |b: Id<Bond>, partner: Option<Id<GNode>>| {
            partner.unwrap_or_else(|| {
                panic!(
                    "a symmetry star bond {b:?} with no star partner in DCM2_repeated_constraint_finder::find \
                     (0xaabe80): the original reads the bonds of a null node"
                )
            })
        };
        for b in self.rc_star_bonds(a1) {
            let (star, partner) = self.star_and_partner(b);
            let kind = self.d_nodes[self.bonds[b].d_node].kind;
            if kind == PATTERN_STAR && partner.is_none() {
                continue;
            }
            let mut image = self.star_image(b, star, partner, a2);
            if image.is_none() && kind == PATTERN_STAR && self.self_patterned(a2, self.star_third_node(star)) {
                image = Some(a2);
            }
            if let Some(image) = image
                && let Some(found) = self.rc_find(s, f, partner_of(b, partner), image)
            {
                return Some(found);
            }
        }
        for b in self.rc_star_bonds(a2) {
            let (star, partner) = self.star_and_partner(b);
            let kind = self.d_nodes[self.bonds[b].d_node].kind;
            if kind == PATTERN_STAR && partner.is_none() {
                continue;
            }
            if self.star_self_image(b, star, a1)
                && let Some(found) = self.rc_find(s, f, a1, partner_of(b, partner))
            {
                return Some(found);
            }
        }
        None
    }

    /// The star bonds of `g` for `find` (0xaabe80): `store_all_bonds(g, 40, 42)` (0x5ecf80), from the top, without
    /// the bonds whose d node has two passive bonds. O(b) in the bonds of `g` and of its identicals.
    fn rc_star_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kinds(g, &[SYMMETRY_STAR, PATTERN_STAR], None, &mut stack);
        stack.reverse();
        stack.retain(|&b| !self.rc_d_passive(self.bonds[b].d_node));
        stack
    }

    /// Slot 106 (`passive`) of a d node: the base `DCM2_d_node::passive` (0x281430), the two bonds passive. O(1).
    fn rc_d_passive(&self, d: Id<DNode>) -> bool {
        let [b0, b1] = self.d_nodes[d].bonds;
        self.bonds[b0].passive && self.bonds[b1].passive
    }

    /// `DCM2_repeated_constraint_finder::flag_rung(a1, a2)` (0xaabd60): the bonds of the type of the finder of `a1`,
    /// and of the radius-only partner (slot 60) of `a2` if it has one (`store_all_bonds`, 0x5ecc80). The first bond
    /// from the top whose far node has the identity class (+144, more than 0) of `a2` or of the partner gives its d
    /// node to the flagged nodes: the result is `true` if the d node had no flag. With no such bond, `false`. O(b) in
    /// the bonds.
    fn rc_flag_rung(&self, f: &mut Finder, a1: Id<GNode>, a2: Id<GNode>) -> bool {
        let partner = self.rc_radius_only_partner(a2);
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(a1, f.kind, None, &mut stack);
        if let Some(partner) = partner {
            self.store_all_bonds_of_kind(partner, f.kind, None, &mut stack);
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        while let Some(b) = stack.pop() {
            let far = class(self.other_node(b));
            if far > 0 && (class(a2) == far || partner.is_some_and(|p| class(p) == far)) {
                return f.flagged.insert(self.bonds[b].d_node);
            }
        }
        false
    }

    /// Slot 60 (`radius_only_partner`) of `g`. O(1) for each level of the split.
    ///
    /// `DCM2_radius_g_node` (0x35c870) gives its parent (+528). The angular and the position child classes and each
    /// other class have the base (0x35cff0, read with `gdb` in the vtables): with split child data (+112), slot 60
    /// of the parent of the data (`DCM2_split_child_data::radius_only_partner`), else null. In the port, a node with
    /// split child data is a node that has a split parent ([`Self::split_parent`]).
    fn rc_radius_only_partner(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let node = &self.g_nodes[g];
        if node.original.is_some() && node.position.is_none() && node.angular.is_none() {
            return node.original;
        }
        self.split_parent(g)
            .and_then(|parent| self.rc_radius_only_partner(parent))
    }

    /// `DCM2_repeated_constraint_finder::find_direct(a1, a2)` (0xaabb50). O(b·f) in the bonds of `a1` and the fixed
    /// records.
    ///
    /// For each bond b of the type of the finder of `a1` (`store_all_bonds`, from the top) whose far node has the
    /// identity class (+144, more than 0) of `a2`:
    ///
    /// 1. If `acceptable_bond` accepts the d node of b: the node of the bond of the finder (+8), if it is a circle (the
    ///    types 2 and 12), needs a circle `a1` with the same equal radius class (`equal_radius(a1, false)`,
    ///    0x48d110). Then the node of the other bond of the bond of the finder, if it is a circle, needs the same with
    ///    `a2`. With the two tests, the result is b.
    /// 2. Else a passive d node (slot 106): for a COINCIDENT, `find_coi_implied_by_pnodes`
    ///    ([`Self::rc_coi_implied_by_pnodes`]) that gives `true` gives b. Then `between_effectively_fixed_case`
    ///    ([`Self::rc_between_effectively_fixed_case`]) that gives `true` gives b.
    ///
    /// # Panics
    ///
    /// Where the callees panic.
    fn rc_find_direct(&self, s: &Subdiagram, f: &Finder, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(a1, f.kind, None, &mut stack);
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind, GeometryKind::CIRCLE | GeometryKind(12));
        let radius_ok = |end: Id<GNode>, g: Id<GNode>| !circle(end) || (circle(g) && self.equal_radius_classes(end, g));
        let class = self.g_nodes[a2].identity_class;
        while let Some(b) = stack.pop() {
            let far = self.g_nodes[self.other_node(b)].identity_class;
            if far <= 0 || far != class {
                continue;
            }
            let d = self.bonds[b].d_node;
            if self.acceptable_bond(s, d)
                && radius_ok(self.bonds[f.h].g_node, a1)
                && radius_ok(self.other_node(f.h), a2)
            {
                return Some(b);
            }
            if !self.rc_d_passive(d) {
                continue;
            }
            if self.d_nodes[d].kind == ConstraintKind::COINCIDENT && self.rc_coi_implied_by_pnodes(s, d) {
                return Some(b);
            }
            if self.rc_between_effectively_fixed_case(b) {
                return Some(b);
            }
        }
        None
    }

    /// `DCM2_repeated_constraint_finder::between_effectively_fixed_case(b)` (0xaab8c0). O(b) in the bonds of the
    /// point.
    ///
    /// Only a point at the bond b and a line at its far end go on. Then the active symmetry star bonds of the point
    /// (`store_all_active(40)`) give the search. With no such bond, the result is `false`.
    ///
    /// # Panics
    ///
    /// For a point with an active symmetry star bond: the search through `coincident_to`, `self_symmetric`,
    /// `perpendicular`, and `stack_identicals` comes with task N.3 (part s).
    fn rc_between_effectively_fixed_case(&self, b: Id<Bond>) -> bool {
        let (point, line) = (self.bonds[b].g_node, self.other_node(b));
        if self.geometry(point).kind != GeometryKind::POINT || self.geometry(line).kind != GeometryKind::LINE {
            return false;
        }
        let mut stars = Vec::new();
        self.store_active_bonds_of_kind(point, SYMMETRY_STAR, None, &mut stars);
        if !stars.is_empty() {
            not_ported(
                "between_effectively_fixed_case with a symmetry star of the point",
                0xaa_b8c0,
                "N.3 (part s)",
            );
        }
        false
    }

    /// `find_coi_implied_by_pnodes(s, d)` (0xaa5aa0, static) for the COINCIDENT `d`. O(c·t·v) in the COINCIDENT and
    /// TANGENT bonds and the v records.
    ///
    /// The ends of `d` must be a point P and a curve C of the type 1, 2, or 12 (the first end is P if it is a point).
    /// Then the TANGENT bonds of C (stack T) and the COINCIDENT bonds of P (stack C), with `store_all_bonds`. For
    /// each bond c of the stack C, from the top:
    ///
    /// 1. The far node E of c must be of the type 3 to 6, and the d node of c must have one of the bits 5 and 6 of
    ///    +296.
    /// 2. The d node of c must be in the subdiagram (`subdiagram_contains`), or have bit 1 of +296, or be
    ///    `in_parallel_with_dependence(false)`.
    /// 3. The p node of E on the other bond of c (`DCM2_g_node::parameter_node`, 0x854f50) must exist.
    /// 4. For each bond t of the stack T, from the top: the far node of t has the identity class (more than 0) of E,
    ///    the d node of t has one of the bits 5 and 6, and is in the subdiagram or has bit 1. Then the p node of the
    ///    far node on the other bond of t and `equal_parameter_or_fixed` ([`Self::rc_equal_parameter_or_fixed`]) of
    ///    the two p nodes give `true`.
    ///
    /// Each other case gives `false`.
    fn rc_coi_implied_by_pnodes(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (mut point, mut curve) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        if self.geometry(point).kind != GeometryKind::POINT {
            if self.geometry(curve).kind != GeometryKind::POINT {
                return false;
            }
            std::mem::swap(&mut point, &mut curve);
        }
        if !matches!(self.geometry(curve).kind.0, 1 | 2 | 12) {
            return false;
        }
        let (mut tangents, mut coincidents) = (Vec::new(), Vec::new());
        self.store_all_bonds_of_kind(curve, ConstraintKind::TANGENT, None, &mut tangents);
        self.store_all_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut coincidents);
        let marked = |x: Id<DNode>| self.d_nodes[x].flags & D_BITS_5_6 != 0;
        let bit_1 = |x: Id<DNode>| self.d_nodes[x].flags & D_BIT_1 != 0;
        for &c in coincidents.iter().rev() {
            let ellipse = self.other_node(c);
            let dc = self.bonds[c].d_node;
            if !matches!(self.geometry(ellipse).kind.0, 3..=6) || !marked(dc) {
                continue;
            }
            if !subdiagram_contains(s, self, dc) && !bit_1(dc) && !self.in_parallel_with_dependence(dc) {
                continue;
            }
            let pair = self.bonds[c].pair.expect("a bond of a d node has the other bond (+64)");
            let Some(p1) = self.parameter_node_of_bond(ellipse, pair) else {
                continue;
            };
            let class = self.g_nodes[ellipse].identity_class;
            for &t in tangents.iter().rev() {
                let far = self.other_node(t);
                let dt = self.bonds[t].d_node;
                let own = self.g_nodes[far].identity_class;
                if own <= 0 || own != class || !marked(dt) || !(subdiagram_contains(s, self, dt) || bit_1(dt)) {
                    continue;
                }
                let pair = self.bonds[t].pair.expect("a bond of a d node has the other bond (+64)");
                if let Some(p2) = self.parameter_node_of_bond(far, pair)
                    && self.rc_equal_parameter_or_fixed(p1, p2)
                {
                    return true;
                }
            }
        }
        false
    }

    /// `DCM2_p_node_util::equal_parameter_or_fixed(a, b)` (0x856990). O(b) in the bonds of the ends.
    ///
    /// The equal parameter class of each p node is `find_equal_para` of the two ends of the d node of its bond (+112),
    /// with all the bonds. Two classes that are not null and the same give `true`. Else a p node that is not fixed
    /// (+248 is not 0) gives `false`.
    ///
    /// # Panics
    ///
    /// For two fixed p nodes: slot 85 of the geometry with the two parameter values comes with task B.2 (part p).
    fn rc_equal_parameter_or_fixed(&self, a: Id<PNode>, b: Id<PNode>) -> bool {
        let class = |p: Id<PNode>| {
            let d = self.bonds[self.p_nodes.nodes[p].bond].d_node;
            let [h1, h2] = self.d_nodes[d].bonds;
            self.find_equal_para(self.bonds[h1].g_node, self.bonds[h2].g_node, p, false)
        };
        if let Some(ca) = class(a)
            && class(b) == Some(ca)
        {
            return true;
        }
        if self.p_nodes.nodes[a].fixed != FixedState::FIXED || self.p_nodes.nodes[b].fixed != FixedState::FIXED {
            return false;
        }
        not_ported(
            "equal_parameter_or_fixed of two fixed p nodes (slot 85 of the geometry with the parameter values)",
            0x85_6990,
            "B.2 (part p)",
        )
    }
}
