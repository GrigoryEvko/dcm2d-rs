//! The helper functions of `DCM2_pre_resolve_general` (0x861a20, task B.4, part x): the `prg_*` functions, the store
//! of the active bonds of three types, and the pre-resolve of a star.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::{D_IDENTITY, PATTERN_STAR_BOND};
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::star::StarKind;

/// The geometry type bits of the nodes that are not geometries: a set, a star, or a pattern
const NOT_GEOMETRY: u32 = 0x0A70_3800;
/// The bit 0x20 of the g node flags (+488). A node with this bit is not suitable for a pre-resolve.
const NO_PRE_RESOLVE: u32 = 0x20;
/// The mask 0xFFFFCDFFFFFFEF0B of `prg_g_node_suitable_pre_resolve` (0x860170). An active bond of a type with its
/// bit set, or of a type more than 45, stops the pre-resolve. Thus only the types 2, 4 thru 7, 12, 41, 44, and 45
/// (and the supported star types) are permitted.
const NOT_SUITABLE_TYPES: u64 = 0xFFFF_CDFF_FFFF_EF0B;
/// The types of `prg_prune_type` (0x860420): the bits 2, 4, 5, and 7 of 0xB4
const PRUNE_TYPES: u32 = 0xB4;
/// The integer +48 that `prg_propagate_keep` (0x860590) writes into each node that it finds
pub(super) const KEEP_MARK: i32 = 1845;
/// The recursion budget of the system (+2672) at the start of the pre-resolve. The partition constructor writes
/// 400000, and the pre-resolve runs at the top level of the solve.
pub(super) const RECURSION_BUDGET: i32 = 400_000;
/// The part of the recursion budget that one level of `prg_propagate_keep` uses
const KEEP_LEVEL: i32 = 120;
/// The largest array of candidates (0x118 bytes) that gets the insertion sort of `DCM2_pre_resolve_general`
const INSERTION_SORT_LIMIT: usize = 35;

impl<F: Application> System<F> {
    /// `DCM2_g_node::external_dof()` (0x5e68f0): the freedoms of the geometry type of `g` (+24). O(1).
    ///
    /// The types 0 to 2 and 12 give 2. The types 3 to 10 give 3, and the type 11 gives 0. A type more than 12 gives 1
    /// for 18 to 21, and else 0. The tests are unsigned.
    #[must_use]
    pub fn external_dof(&self, g: Id<GNode>) -> i32 {
        let kind = self.geometry(g).kind.0 as u32;
        match kind {
            12 | 0..=2 => 2,
            13.. => i32::from(kind.wrapping_sub(18) <= 3),
            _ => 3 * i32::from(kind != 11),
        }
    }

    /// `true` if the geometry type of `g` is 2 or less, or 3 or less at the `level` 3 (the type test of
    /// `prg_prune_type` and of the candidates of `DCM2_pre_resolve_general`). The test is unsigned. O(1).
    #[must_use]
    pub fn prg_small_type(&self, g: Id<GNode>, level: i32) -> bool {
        let kind = self.geometry(g).kind.0 as u32;
        if level == 3 { kind <= 3 } else { kind <= 2 }
    }

    /// `prg_prune_type(d)` (0x860420): `true` for a d node between two geometries of a small type
    /// ([`Self::prg_small_type`]) with a type of the mask 0xB4 (2, 4, 5, or 7), or a COINCIDENT (6) between two
    /// different geometry types. O(1).
    #[must_use]
    pub fn prg_prune_type(&self, d: Id<DNode>, level: i32) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if !self.prg_small_type(g1, level) || !self.prg_small_type(g2, level) {
            return false;
        }
        let kind = self.d_nodes[d].kind.0 as u32;
        if kind == 6 {
            return self.geometry(g2).kind != self.geometry(g1).kind;
        }
        kind <= 7 && (PRUNE_TYPES >> kind) & 1 != 0
    }

    /// `prg_pre_resolvable_d_node(d)` (0x85fc70). O(b) in the bonds of the third node of the star.
    ///
    /// The result is [`Self::prg_pre_res_support`], except for the type 64 (`EQUAL_RELATIVE_TRANSFORM_END`). For
    /// that type, the third node of the star (the g node of the first bond of +544) gives slot 152
    /// (`relative_transform_node`), and `store_all_active(65)` gives its active bonds. The sum s of
    /// `external_dof` of the gact node of the star of each partner (slot 153, `equal_relative_transform_star`) less
    /// `external_dof` of the gact node of the star of `d` must be 3.0 or more (`comisd` with `setbe`). The sum includes
    /// the star of `d`. Thus the other stars must remove 3 or more freedoms.
    ///
    /// # Panics
    ///
    /// If the third node is not a relative transform node, or a partner is not an equal relative transform star. The
    /// original reads a null pointer there.
    #[must_use]
    pub fn prg_pre_resolvable_d_node(&self, d: Id<DNode>, level: i32) -> bool {
        let result = self.prg_pre_res_support(d, level);
        if !result || self.d_nodes[d].kind != ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END {
            return result;
        }
        let star = self
            .star_of_d(d)
            .expect("a supported d node of the type 64 is a star d node");
        let node = self.star_third_node(star);
        assert!(
            self.g_nodes[node].relative_transform.is_some(),
            "prg_pre_resolvable_d_node (0x85fc70) with a third node that is not a relative transform node reads null"
        );
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(node, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN, None, &mut bonds);
        let mut sum = 0.0_f64;
        for &h in bonds.iter().rev() {
            let partner = self.other_node(h);
            let other = self.g_nodes[partner]
                .star
                .as_ref()
                .filter(|data| data.kind == StarKind::EqualRelativeTransform)
                .map(|_| partner)
                .expect(
                    "prg_pre_resolvable_d_node (0x85fc70) with a partner that is not an equal relative transform star",
                );
            // The original adds `dof + sum`. The IEEE sum does not depend on the sequence of its two operands.
            sum += f64::from(self.external_dof(self.gact_node(other)));
        }
        let value = sum - f64::from(self.external_dof(self.gact_node(star)));
        crate::branch::jbe(3.0, value)
    }

    /// The tests of `prg_g_node_suitable_pre_resolve` (0x860170) on one node: a geometry (no type bit of 0xA703800)
    /// that is not fixed or frozen (+140 more than 1), not dragged directly, with no active radius bond, with no bit
    /// 0x20 of +488, with no set, with a resolving bias that is not 2, and with no cf list (+344). O(1).
    #[must_use]
    pub fn prg_free_node(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        // The unsigned test +140 <= 1 of the original.
        if self.geometry(g).type_bit & NOT_GEOMETRY != 0 || (node.fixed.0 as u32) <= 1 {
            return false;
        }
        if self.being_dragged_directly(g, false) {
            return false;
        }
        if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0 {
            return false;
        }
        if node.flags & NO_PRE_RESOLVE != 0 || self.my_set(g).is_some() || self.resolving_bias_kind(g) == 2 {
            return false;
        }
        self.geometry_term_equation(g).is_none()
    }

    /// The bond test of `prg_g_node_suitable_pre_resolve` (0x860170) on one node: each active bond has a d node of
    /// [`Self::prg_pre_res_support`], or a type of 45 or less with no bit in 0xFFFFCDFFFFFFEF0B. O(b).
    #[must_use]
    pub fn prg_suitable_bonds(&self, g: Id<GNode>, level: i32) -> bool {
        self.active_bonds(g).into_iter().all(|h| {
            let d = self.bonds[h].d_node;
            if self.prg_pre_res_support(d, level) {
                return true;
            }
            let kind = self.d_nodes[d].kind.0 as u32;
            kind <= 45 && (NOT_SUITABLE_TYPES >> kind) & 1 == 0
        })
    }

    /// `prg_g_node_suitable_pre_resolve(g, flag)` (0x860170, the part after the type test of the caller). O(b) in
    /// the bonds of `g` and of its COINCIDENT partners.
    ///
    /// `g` must pass [`Self::prg_free_node`] and [`Self::prg_suitable_bonds`]. A point must also have a partner of
    /// the same two tests at each active COINCIDENT (6) to a line or a circle (the types 1 and 2).
    #[must_use]
    pub fn prg_g_node_suitable_pre_resolve(&self, g: Id<GNode>, level: i32) -> bool {
        if !self.prg_free_node(g) || !self.prg_suitable_bonds(g, level) {
            return false;
        }
        if self.geometry(g).kind.0 != 0 {
            return true;
        }
        self.active_bonds(g).into_iter().all(|h| {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                return true;
            }
            let partner = self.other_node(h);
            if !matches!(self.geometry(partner).kind.0, 1 | 2) {
                return true;
            }
            self.prg_free_node(partner) && self.prg_suitable_bonds(partner, level)
        })
    }

    /// `DCM2_g_node::store_all_active(t1, t2, t3, stack, d)` (0x5eb330): the active bonds of `g` with the type `t1`,
    /// `t2`, or `t3`, in the sequence of the pushes. The function continues on the other node of each identity bond
    /// (bit 0 of d +296), also with a passive pair, without the d node of that bond. A bond to a node of the same
    /// identity class (+144, more than 0) is not pushed. Different from 0x5ea880, an identity bond is never pushed.
    /// O(n + b) in the identicals.
    pub fn store_all_active_of_kinds(
        &self,
        g: Id<GNode>,
        kinds: [ConstraintKind; 3],
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let other = self.other_node(h);
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_all_active_of_kinds(other, kinds, Some(d), out);
            } else if kinds.contains(&self.d_nodes[d].kind)
                && (class <= 0 || self.g_nodes[other].identity_class != class)
            {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node::stack_all_identicals(stack)` (0x5fc4c0) in the pre-resolve: `g` and its identicals, in the
    /// sequence of the pushes. O(k·b) for k identicals with b bonds each.
    ///
    /// The function makes a new `DCM2_auto_reset_flag` (on the flag controller of the global data) and calls
    /// `DCM2_g_node_util::stack_identicals(g, flag, stack, null, true, true, false, false)` (0x606310): the node goes
    /// onto the stack and gets the flag. Then each bond of its bond list (+168), from the head and also a passive bond
    /// (a6 is true), with an identity d node (bit 0 of +296) continues on the other node of the bond if that node
    /// does not have the flag. The arguments a7 and a8 are false, thus no `system` test and no child nodes.
    pub fn prg_stack_all_identicals(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        self.prg_stack_identicals(g, &mut flagged, &mut stack);
        stack
    }

    /// The recursion of `DCM2_g_node_util::stack_identicals` (0x606310) for [`Self::prg_stack_all_identicals`]. The
    /// set `flagged` is the flag of the call. O(k·b).
    fn prg_stack_identicals(&self, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        flagged.insert(g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let other = self.other_node(h);
            if !flagged.contains(&other) {
                self.prg_stack_identicals(other, flagged, stack);
            }
        }
    }

    /// `prg_propagate_keep(g, stack, from)` (0x860590). The result is `false` only when the recursion budget becomes
    /// negative. O(n + b) in the nodes that the prune types connect.
    ///
    /// The budget (+2672) decreases by 120. A node with the integer +48 = 1845 gives `true`. Else the node gets
    /// 1845, and the shared stack gets its active bonds (`DCM2_g_node::store_all_active`, 0x5e85d0). The function
    /// examines them from the top of the stack: each bond that is not `from`, with a d node of
    /// [`Self::prg_prune_type`], continues on the other node, with the pair of the bond as `from`. A `false` result
    /// stops the loop. The lock of the stack then removes the bonds, and the budget increases by 120.
    ///
    /// # Panics
    ///
    /// If the budget becomes negative: the overflow byte +2676 comes with task B.4.
    pub fn prg_propagate_keep(&mut self, g: Id<GNode>, from: Option<Id<Bond>>, level: i32, budget: &mut i32) -> bool {
        *budget -= KEEP_LEVEL;
        assert!(
            *budget >= 0,
            "the recursion budget of prg_propagate_keep (0x860590) and the byte +2676 come with task B.4"
        );
        if self.g_nodes[g].number == KEEP_MARK {
            *budget += KEEP_LEVEL;
            return true;
        }
        self.g_nodes[g].number = KEEP_MARK;
        let mut bonds = Vec::new();
        self.store_active_bonds(g, None, &mut bonds);
        let mut result = true;
        for &h in bonds.iter().rev() {
            if Some(h) == from || !self.prg_prune_type(self.bonds[h].d_node, level) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if !self.prg_propagate_keep(other, Some(pair), level, budget) {
                result = false;
                break;
            }
        }
        *budget += KEEP_LEVEL;
        result
    }

    /// `DCM2_do_pre_resolve(g, roots)` (0x8615e0): [`Self::do_pre_resolve_g`], and with `roots` then
    /// `DCM2_g_node::calculate_roots(null, 0, 0, false)` (0x902f60). That function makes a `DCM2_apply_transforms`
    /// with the state 0 around `DCM2_roots::calculate`. O(b) in the bonds of `g`.
    pub fn do_pre_resolve_g_with_roots(&mut self, g: Id<GNode>, roots: bool) {
        self.do_pre_resolve_g(g);
        if roots {
            let saved = self.globals.apply_state;
            self.globals.apply_state = ApplyState(0);
            let _ = self.calculate_roots(g, 0);
            self.globals.apply_state = saved;
        }
    }

    /// `DCM2_star_d_node::pre_resolve_and_passify(g, &next)` (slot 185, 0x861720) of a star d node `d`. The result is
    /// the next node. O(1).
    ///
    /// 1. `DCM2_do_pre_resolve(star, false)` of the star (slot 279), then `DCM2_do_pre_resolve(d)` of d1, d2, and d3
    ///    (+528, +536, +544 of the star).
    /// 2. The passify of the bond of `d` on the star (the pair of the first bond), of the first bond of d3, and of the
    ///    first bond of d1 if `d` is d2, else of d2.
    /// 3. The next node is the g node of the last bond of step 2.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node.
    pub fn pre_resolve_and_passify(&mut self, d: Id<DNode>) -> Id<GNode> {
        let star = self
            .star_of_d(d)
            .expect("pre_resolve_and_passify (0x861720) of a d node that is not a star d node");
        let [d1, d2, d3] = self.star_d_nodes(star);
        self.do_pre_resolve_g(star);
        for x in [d1, d2, d3] {
            self.do_pre_resolve_d(x);
        }
        let pair = self.bonds[self.d_nodes[d].bonds[0]]
            .pair
            .expect("a bond of a d node has a pair");
        self.passify_bond(pair);
        self.passify_bond(self.d_nodes[d3].bonds[0]);
        let last = if d == d2 {
            self.d_nodes[d1].bonds[0]
        } else {
            self.d_nodes[d2].bonds[0]
        };
        self.passify_bond(last);
        self.bonds[last].g_node
    }

    /// `DCM2_d_node::pre_resolve_and_passify(g, &next)` (slot 185, 0x8617c0) of a d node `d` that is not a star d
    /// node. The result is the next node. O(1), plus the move of the bond.
    ///
    /// `DCM2_do_pre_resolve(d)` ([`Self::do_pre_resolve_d`]). Then, if `g` is the end of the first bond (+120), the
    /// second bond (+64 of the first) becomes passive. Else the first bond becomes passive. The next node is the end
    /// of the passive bond.
    pub fn d_pre_resolve_and_passify(&mut self, d: Id<DNode>, g: Id<GNode>) -> Id<GNode> {
        self.do_pre_resolve_d(d);
        let first = self.d_nodes[d].bonds[0];
        let h = if self.bonds[first].g_node == g {
            self.bonds[first].pair.expect("a bond of a d node has a pair")
        } else {
            first
        };
        self.passify_bond(h);
        self.bonds[h].g_node
    }

    /// The s index test of a point with one bond in `DCM2_pre_resolve_general` (0x861a20, decompiled lines 1617 thru
    /// 1651): `load_into_bond(b, h, null, false)` (slot 326), a `DCM2_geometry_solver` with the bond, and
    /// `s_index(true)`. The result is [`crate::resolve::s_index::SIndex::resolvable`]. O(1).
    ///
    /// The original also calls `singular` if the byte +104 of the g2 globals of the geometry (+8) is set. The port
    /// keeps no such byte (refer to `DerivativeContext::g2_byte_104`), thus the byte is 0.
    pub fn prg_bond_resolvable(&self, h: Id<Bond>) -> bool {
        let (b, _) = self.load_into_bond(h, false);
        let mut solver = GeometrySolver::new(vec![b]);
        solver.s_index(true).resolvable()
    }

    /// `prg_order_fn(a, b)` (0x85fe20): `true` if `a` comes before `b` in the sort of the candidates of
    /// `DCM2_pre_resolve_general`. O(b) in the active bonds of the two nodes.
    ///
    /// 1. If the integers +48 differ, the result is `true` if the integer of `b` is 1845 (the mark of
    ///    [`Self::prg_propagate_keep`]).
    /// 2. With n the active count of the bond list (+168, then +16) and k the number of bonds of the type 42 in the
    ///    first n bonds from the head: if n − k differs, the result is `true` if n − k of `b` is larger. Then k = 1 for
    ///    `a` and k = 2 for `b` gives `false`, and k = 2 for `a` and k = 1 for `b` gives `true`.
    /// 3. The bonds of the type 42 of the same first n bonds with slot 107 (`satisfied(1, 0, 0)`,
    ///    [`Self::star_satisfied`]), for `a` and then for `b`: if their numbers differ, the result is `true` if the
    ///    number of `b` is larger (decompiled lines 158 thru 206).
    /// 4. With p = slot 169 (`value(true)`) of the geometry, read for `a` and then `b` (once for x and once for y):
    ///    `a.x > b.x` gives `true`, then `b.x > a.x` gives `false`, and the same for y (`comisd` with `ja`, thus a NaN
    ///    goes to the next test).
    /// 5. Else the result is `true` if slot 22 (`creation_number`, 0x5e5290) of `a` is larger.
    ///
    /// # Panics
    ///
    /// As [`Self::star_satisfied`], and as `creation_number` for a geometry with a type bit of 0xA703800 (task B.5).
    #[must_use]
    pub fn prg_order(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (int_a, int_b) = (self.g_nodes[a].number, self.g_nodes[b].number);
        if int_a != int_b {
            return int_b == KEEP_MARK;
        }
        let (bonds_a, bonds_b) = (self.prg_active_bonds(a), self.prg_active_bonds(b));
        let stars = |bonds: &[Id<Bond>]| -> i32 {
            let n = bonds
                .iter()
                .filter(|&&h| self.d_nodes[self.bonds[h].d_node].kind == PATTERN_STAR_BOND)
                .count();
            i32::try_from(n).expect("a bond list holds less than 2^31 bonds")
        };
        let (k_a, k_b) = (stars(&bonds_a), stars(&bonds_b));
        let len = |bonds: &[Id<Bond>]| i32::try_from(bonds.len()).expect("a bond list holds less than 2^31 bonds");
        let (n_a, n_b) = (len(&bonds_a) - k_a, len(&bonds_b) - k_b);
        if n_b != n_a {
            return n_b > n_a;
        }
        if k_a == 1 && k_b == 2 {
            return false;
        }
        if k_b == 1 && k_a == 2 {
            return true;
        }
        let satisfied = |bonds: &[Id<Bond>]| -> usize {
            bonds
                .iter()
                .map(|&h| self.bonds[h].d_node)
                .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_BOND && self.star_satisfied(d))
                .count()
        };
        let (s_a, s_b) = (satisfied(&bonds_a), satisfied(&bonds_b));
        if s_a != s_b {
            return s_b > s_a;
        }
        let view = self.bond_globals().view;
        let value = |g: Id<GNode>| self.bond_geometry(g).value(&view);
        let (xa, xb) = (value(a).x, value(b).x);
        if xa > xb {
            return true;
        }
        if xb > xa {
            return false;
        }
        let (ya, yb) = (value(a).y, value(b).y);
        if ya > yb {
            return true;
        }
        if yb > ya {
            return false;
        }
        let number = |g: Id<GNode>| {
            self.creation_number(g)
                .unwrap_or_else(|cause| panic!("prg_order_fn (0x85fe20): {cause}"))
        };
        number(a) > number(b)
    }

    /// The first n bonds of the bond list of `g` from the head, with n the active count (+16 of the list), as
    /// `prg_order_fn` (0x85fe20) walks them. The active bonds are at the head of the list. O(b) in the bonds of `g`.
    fn prg_active_bonds(&self, g: Id<GNode>) -> Vec<Id<Bond>> {
        let n = usize::try_from(self.g_nodes[g].bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .take(n)
            .collect()
    }

    /// The sort of the candidates of `DCM2_pre_resolve_general` with `prg_order_fn` (0x862300 thru 0x863545). The
    /// stack `candidates` is in the sequence of the pushes, thus its last item is the top. O(n²) comparisons in the n
    /// candidates.
    ///
    /// The original stack grows down in memory: the array from the top to the bottom is the reverse of `candidates`.
    /// An array of 2 to 35 items (0x118 bytes or less) gets the insertion sort at 0x863500: each item from the second
    /// moves back while `prg_order_fn(item, previous)` is true. Then the loop of the candidates reads the array from
    /// the top.
    ///
    /// Measured with `gdb` in the first two solves of `x2_comsol_mirror` (22 and 23 candidates): the sorted arrays
    /// start with the nodes with the integer 0 and the smallest number of active bonds, and end with the nodes with
    /// the integer 1845.
    ///
    /// # Panics
    ///
    /// For more than 35 candidates: the quick sort with the random pivots (0x863573) comes with task B.4. Also as
    /// [`Self::prg_order`].
    pub fn prg_sort_candidates(&self, candidates: &mut [Id<GNode>]) {
        assert!(
            candidates.len() <= INSERTION_SORT_LIMIT,
            "the quick sort of {} candidates with prg_order_fn (0x863573) in DCM2_pre_resolve_general comes with task \
             B.4",
            candidates.len()
        );
        candidates.reverse();
        for i in 1..candidates.len() {
            let item = candidates[i];
            let mut j = i;
            while j > 0 && self.prg_order(item, candidates[j - 1]) {
                candidates[j] = candidates[j - 1];
                j -= 1;
            }
            candidates[j] = item;
        }
        candidates.reverse();
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The model of [`scenario`]: the system, the seven points, the relative transform node, and the three d nodes
    pub(crate) type Model = (System<TestApp>, Vec<Id<GNode>>, Id<GNode>, [Id<DNode>; 3]);

    /// The model of `p4_relative_transform` before the solve: the points 1 thru 7 (1 thru 5 fixed), the distance 23
    /// from 1 to 7, the relative transform 10, and the EQUAL_RELATIVE_TRANSFORM d nodes 20 (1, 2), 21 (3, 4), and 22
    /// (5, 6), each with its star.
    pub(crate) fn scenario() -> Model {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let points = [
            [0.0, 0.0],
            [1.0, 2.0],
            [3.0, 0.0],
            [4.0, 2.0],
            [0.0, 3.0],
            [1.25, 4.75],
            [-1.5, -2.5],
        ];
        for (a, p) in (1..).zip(points) {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        s.app
            .relative_transforms
            .insert(10, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        for a in 20..=22 {
            s.app.dimensions.insert(a, (DType::EqualRelativeTransform, 0.0));
        }
        s.app.dimensions.insert(23, (DType::Distance, 2.0));
        let g: Vec<Id<GNode>> = (1..=6)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        for &x in &g[..5] {
            s.fix(x);
        }
        let mut g = g;
        g.push(s.add_g(AppPtr::from_addr(7)).expect("a point"));
        let _ = s.add_d(AppPtr::from_addr(23), g[0], g[6]).expect("a distance");
        let node = s.add_relative_transform(AppPtr::from_addr(10)).expect("a node");
        let d = [(20, 0, 1), (21, 2, 3), (22, 4, 5)]
            .map(|(a, i, j)| s.add_d3(AppPtr::from_addr(a), g[i], g[j], node).expect("a d node"));
        for x in d {
            s.activate(x);
        }
        (s, g, node, d)
    }

    /// The points 1 (0, 0) and 2 (1, 2) with a DISTANCE between them, and the points 3 (1, 0), 4 (1, 0), and 5 (1, 5)
    /// with no bond, in this sequence of creation.
    fn order_points() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let points = [[0.0, 0.0], [1.0, 2.0], [1.0, 0.0], [1.0, 0.0], [1.0, 5.0]];
        for (a, p) in (1..).zip(points) {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        s.app.dimensions.insert(10, (DType::Distance, 2.0));
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        let _ = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        (s, g)
    }

    #[test]
    fn the_order_puts_the_keep_mark_last_then_compares_the_bonds_the_positions_and_the_creation() {
        let (mut s, g) = order_points();
        s.g_nodes[g[0]].number = super::KEEP_MARK;
        assert!(s.prg_order(g[1], g[0]), "the mark 1845 comes last");
        assert!(!s.prg_order(g[0], g[1]));
        s.g_nodes[g[0]].number = 0;
        assert!(s.prg_order(g[2], g[0]), "no bond comes before one bond");
        assert!(!s.prg_order(g[0], g[2]));
        assert!(s.prg_order(g[1], g[0]), "the same bonds: the larger x comes first");
        assert!(!s.prg_order(g[0], g[1]));
        assert!(s.prg_order(g[4], g[2]), "the same x: the larger y comes first");
        assert!(!s.prg_order(g[2], g[4]));
        assert!(
            s.prg_order(g[3], g[2]),
            "the same position: the larger creation number comes first"
        );
        assert!(!s.prg_order(g[2], g[3]));
        assert!(!s.prg_order(g[2], g[2]));
    }

    #[test]
    fn the_sort_gives_the_first_node_of_the_order_at_the_top_of_the_stack() {
        let (s, g) = order_points();
        let mut candidates = g.clone();
        s.prg_sort_candidates(&mut candidates);
        let pops: Vec<Id<GNode>> = candidates.iter().rev().copied().collect();
        assert_eq!(pops, [g[4], g[3], g[2], g[1], g[0]]);
        let mut one = vec![g[0]];
        s.prg_sort_candidates(&mut one);
        assert_eq!(one, [g[0]]);
    }

    #[test]
    #[should_panic(expected = "the quick sort of 36 candidates with prg_order_fn (0x863573)")]
    fn more_than_35_candidates_stop_at_the_quick_sort() {
        let (s, g) = order_points();
        let mut candidates: Vec<Id<GNode>> = g.iter().copied().cycle().take(36).collect();
        s.prg_sort_candidates(&mut candidates);
    }

    #[test]
    fn the_external_freedoms_of_the_types() {
        let (mut s, g, node, _) = scenario();
        assert_eq!(s.external_dof(g[0]), 2, "a point");
        assert_eq!(s.external_dof(node), 0, "the type 26 is not 18 to 21");
        for (kind, dof) in [(1, 2), (3, 3), (11, 0), (12, 2), (18, 1), (21, 1), (22, 0)] {
            s.geometry_mut(g[0]).kind = crate::model::kinds::GeometryKind(kind);
            assert_eq!(s.external_dof(g[0]), dof, "the type {kind}");
        }
    }

    #[test]
    fn a_star_end_is_not_a_prune_type_and_a_parallel_between_points_is() {
        let (s, g, _, d) = scenario();
        let star = s.equal_relative_transform_d(d[0]).and_then(|x| x.star).expect("a star");
        let [d1, _, _] = s.star_d_nodes(star);
        assert!(!s.prg_prune_type(d1, 3), "the star is not a small type");
        let distance = s.bonds[nodes_of_bonds(&s, g[6])[0]].d_node;
        assert!(!s.prg_prune_type(distance, 3), "the type 0 is not in 0xB4");
    }

    /// The bonds of the full list of `g`.
    fn nodes_of_bonds(s: &System<TestApp>, g: Id<GNode>) -> Vec<Id<crate::system::nodes::Bond>> {
        crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
    }

    #[test]
    fn the_end_of_a_free_point_is_pre_resolvable_because_the_other_stars_remove_4_freedoms() {
        let (s, _, _, d) = scenario();
        let star = s.equal_relative_transform_d(d[2]).and_then(|x| x.star).expect("a star");
        let [d1, d2, d3] = s.star_d_nodes(star);
        assert!(s.prg_pre_resolvable_d_node(d2, 3), "3 · 2 − 2 = 4 is 3 or more");
        assert!(s.prg_pre_resolvable_d_node(d1, 3));
        assert!(!s.prg_pre_resolvable_d_node(d3, 0), "the type 65 has no support");
        assert!(!s.prg_pre_resolvable_d_node(d[2], 3), "the type 30 has no support");
    }

    #[test]
    fn only_the_free_point_of_a_star_is_suitable() {
        let (s, g, node, _) = scenario();
        let suitable: Vec<bool> = g.iter().map(|&x| s.prg_g_node_suitable_pre_resolve(x, 3)).collect();
        assert_eq!(
            suitable,
            [false, false, false, false, false, true, false],
            "a DISTANCE stops the point 7"
        );
        assert!(
            !s.prg_g_node_suitable_pre_resolve(node, 3),
            "the type 65 is not permitted"
        );
    }

    #[test]
    fn the_store_of_three_types_finds_the_star_end_of_the_free_point() {
        let (s, g, _, _) = scenario();
        let kinds = [
            ConstraintKind(42),
            ConstraintKind(40),
            ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END,
        ];
        let mut out = Vec::new();
        s.store_all_active_of_kinds(g[5], kinds, None, &mut out);
        assert_eq!(out.len(), 1);
        let d = s.bonds[out[0]].d_node;
        assert_eq!(s.d_nodes[d].kind, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END);
        out.clear();
        s.store_all_active_of_kinds(g[6], kinds, None, &mut out);
        assert!(out.is_empty(), "the point 7 has only the distance");
    }

    #[test]
    fn the_keep_marks_the_node_and_stops_at_a_marked_node() {
        let (mut s, g, _, _) = scenario();
        let mut budget = super::RECURSION_BUDGET;
        assert!(s.prg_propagate_keep(g[6], None, 3, &mut budget));
        assert_eq!(budget, super::RECURSION_BUDGET, "the budget comes back");
        assert_eq!(s.g_nodes[g[6]].number, super::KEEP_MARK);
        assert_eq!(s.g_nodes[g[0]].number, 0, "a DISTANCE is not a prune type");
        assert!(s.prg_propagate_keep(g[6], None, 3, &mut budget));
    }

    #[test]
    #[should_panic(expected = "prg_propagate_keep (0x860590)")]
    fn the_keep_stops_at_a_negative_budget() {
        let (mut s, g, _, _) = scenario();
        let mut budget = 100;
        let _ = s.prg_propagate_keep(g[0], None, 3, &mut budget);
    }

    #[test]
    fn the_s_index_of_a_star_end_is_resolvable() {
        let (s, g, _, _) = scenario();
        let mut out = Vec::new();
        let kinds = [ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END; 3];
        s.store_all_active_of_kinds(g[5], kinds, None, &mut out);
        assert!(s.prg_bond_resolvable(out[0]));
    }

    #[test]
    fn the_pre_resolve_of_the_end_of_d2_passifies_three_bonds_and_gives_the_other_end() {
        let (mut s, g, node, d) = scenario();
        let star = s.equal_relative_transform_d(d[2]).and_then(|x| x.star).expect("a star");
        let [d1, d2, d3] = s.star_d_nodes(star);
        let next = s.pre_resolve_and_passify(d2);
        assert_eq!(next, g[4]);
        let passive = [d1, d2, d3].map(|x| s.d_nodes[x].bonds.map(|h| s.bonds[h].passive));
        assert_eq!(passive, [[true, false], [false, true], [true, false]]);
        assert_eq!(s.bonds[s.d_nodes[d3].bonds[0]].g_node, node);
        assert!(s.g_nodes[star].flags & 0x8000 != 0, "the star is pre-resolved");
    }

    /// The pre-resolve of a COINCIDENT from its second end passifies the first bond, and from its first end the
    /// second bond. Each gives the end of the passive bond and the status 11.
    #[test]
    fn the_pre_resolve_of_a_plain_d_node_passifies_the_bond_of_the_other_end() {
        let mut m = crate::system::pre_resolve_general::pruned::tests::mirror();
        let [a, a2, l, l2, ..] = m.g;
        let [own, mirrored, _] = m.coincident;
        assert_eq!(m.s.d_pre_resolve_and_passify(own, l), a);
        assert_eq!(m.s.d_nodes[own].bonds.map(|h| m.s.bonds[h].passive), [true, false]);
        assert_eq!(m.s.d_status(own), 11);
        assert_eq!(m.s.d_pre_resolve_and_passify(mirrored, a2), l2);
        assert_eq!(m.s.d_nodes[mirrored].bonds.map(|h| m.s.bonds[h].passive), [false, true]);
    }
}
