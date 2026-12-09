//! The pin rule `DCM2_constraints_implied_by_pin(global, unknown, dims, sys_dims, d_fixed_ne)` (0x84ea50, decompiled
//! line 1038 of `prune_overconstrained`), with its parts `DCM2_concentric_pins` (0x847d10), `DCM2_tangent_pins`
//! (0x848620), and the pin ladder of `imply_simple_constraints` (0x84c9c0, `DCM2_pin_ladder::run` 0x84bd80).
//!
//! A pin hub is a g node with a pin hub (slot 264): a linear or a circular pattern node, or a relative transform node.
//! A pin is a bond of the type 42 (a star d node of a pattern star) or 64 (`EQUAL_RELATIVE_TRANSFORM_END`) whose d node
//! gives the hub (slot 289).
//!
//! # The measured path (`gdb` in `x2_comsol_pattern`)
//!
//! The rule runs in 14 prunes with a PATTERNED count (+80) of 5, 10, or 12, the type 30 count (+168) 0, two circles
//! or none, and the TANGENT count (+44) 0. In each run:
//!
//! - `DCM2_self_pattern_triangles` (0x7f2e50) gives `false` and makes no node (refer to the module
//!   `self_pattern_triangles`).
//! - [`System::concentric_pins`] gives `false`. With two circles, the only hub with circle ends (the linear pattern of
//!   the Array) gives two calls of `process_int`: refer to the function.
//! - [`System::tangent_pins`] gives `false`: each of the three hubs returns at the TANGENT count.
//! - `DCM2_spline_cp_ip_pin` (0x7d7be0) and `DCM2_conic_cp_pin` (0x7d8230) give `false`, and `DCM2_ert_diamonds`
//!   (0x951a40) gives `false`.
//! - The pin ladder of [`System::imply_simple_constraints`] on `dimension_list` makes one COINCIDENT in 5 of the 14
//!   runs (the creation numbers 294, 425, 582, 783, and 953), and the rule gives `true` (the rules start again). On
//!   `system_dimension_list` the ladders make nothing. `DCM2_d_node::just_constructed` (0x412f50) runs one time in
//!   each of these 5 runs and in no other run, thus the parts that the port does not have make no d node.
//!
//! At abort 4125 (step 1219), the ladder of the COINCIDENT c151 (the point n51, the line n52) takes the pin of the
//! point to the hub of the Array (the partner n53, the multiplier 1). The line is self-pinned (it is parallel to the
//! pattern), thus the other side of the ladder is the line. The classes 53 and 52 are not in the visited pairs,
//! `constrained_by_type` and `equivalent_by_type` give no constraint, `allowed_implication` gives `true`, and
//! `help_point_combination` gives 0. Thus `make_constraint` makes the COINCIDENT c294 of n53 and n52 in
//! `system_dimension_list`: 1 row, the status 0, the flag word +296 = 0, the internal statuses 1, 1, 1. Slot 210 runs
//! with (1, 1), and `modify_type_classes` gives `true`. `collect_constraint_loops(2)` gives `false`. The ladder of
//! the next level finds the pair of the classes 51 and 52 in the visited pairs and stops. The port makes the same d
//! node: the creation number 294 on the geometries 53 and 52, 1 row, the flag word 0, and the statuses 1, 1, 1
//! (compared with a temporary print of the port).
//!
//! The recursion budget (+2672) is not ported: the measured ladders have two levels.

use std::collections::{BTreeSet, HashSet};

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word (+296): an identity d node
const D_IDENTITY: u32 = 1;
/// The geometry type bits (+28) that stop the make of an implied constraint in the pin ladder (0x84c79e and 0x84c7b9)
const LADDER_TYPE_BITS: u32 = 0xF_0078;
/// The constraint type 65, the second type of the bonds that `DCM2_concentric_pins` walks on a hub
const TYPE_65: ConstraintKind = ConstraintKind(65);

/// The fields of a `DCM2_pin_ladder` (0x84bc90) that `run` reads.
#[derive(Debug)]
struct PinLadder {
    /// The d node of the ladder (+8)
    d: Id<DNode>,
    /// Its constraint type (+32)
    kind: ConstraintKind,
    /// Its class number (+36, `DCM2_d_node::class_number`)
    class: i32,
    /// The list of the new d nodes (+16): the system dimension list (+144) of the partition
    list: Id<NodeList<DNode>>,
    /// The partition of the prune
    p: Id<Partition>,
    /// The tree of the visited pairs of identity classes (+56, `D3U_rbtree<DCM2_int_pair, int>`), each pair with the
    /// lower class first
    visited: BTreeSet<(i32, i32)>,
}

/// The pair of two identity classes with the lower class first (`_mm_min_epi32` and `_mm_max_epi32` at 0x84bdb6). O(1).
fn class_pair(a: i32, b: i32) -> (i32, i32) {
    if a <= b { (a, b) } else { (b, a) }
}

impl<F: Application> System<F> {
    /// `DCM2_constraints_implied_by_pin(global, unknown, dims, sys_dims, d_fixed_ne)` (0x84ea50): a rule of the
    /// prune. The result is `true` if a part makes a constraint (the rules start again). O(n + d) for the lists, plus
    /// the ladders.
    ///
    /// The function returns `false` if the counts +80 (PATTERNED) and +168 (EQUAL_RELATIVE_TRANSFORM) of the global
    /// data are 0. Else it stacks the pattern nodes of `unknown_list` and calls these parts:
    ///
    /// 1. `DCM2_self_pattern_triangles(stack, sys_dims)` (0x7f2e50, the module `self_pattern_triangles`). A result
    ///    `true` returns `true` at once.
    /// 2. `concentric_pins` (0x847d10) and `tangent_pins` (0x848620) of this module.
    /// 3. `DCM2_spline_cp_ip_pin(unknown, false)` (0x7d7be0) and `DCM2_conic_cp_pin(unknown)` (0x7d8230): refer to
    ///    `guard_spline_and_conic_pins` of this module.
    /// 4. [`Self::ert_diamonds`].
    /// 5. With one flag (a `DCM2_auto_reset_flag`), [`Self::imply_simple_constraints`] on `dimension_list` and on
    ///    `system_dimension_list`, and with the manager globals byte +19 (`use_best_code`) also on `fixed_ne` (the
    ///    list "d_fixed_ne" of `prune_overconstrained`). The result of the third call goes into the result with an
    ///    "or".
    ///
    /// # Panics
    ///
    /// Where the parts panic.
    pub fn constraints_implied_by_pin(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.patterned + data.type_30 == 0 {
            return false;
        }
        if self.self_pattern_triangles(p) {
            return true;
        }
        let concentric = self.concentric_pins(p);
        let tangent = self.tangent_pins(p);
        self.guard_spline_and_conic_pins(p);
        // `v22` of the decompiled code: `true` if a part of the step 2 or 3 made a constraint.
        let pins = concentric || tangent;
        let diamonds = self.ert_diamonds(p);
        let mut flagged = HashSet::new();
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        let first = self.imply_simple_constraints(p, dimensions, &mut flagged);
        let second = self.imply_simple_constraints(p, system, &mut flagged);
        let third = self.globals.use_best_code && self.imply_simple_constraints(p, fixed_ne, &mut flagged);
        first || pins || diamonds || second || third
    }

    /// Slot 264 of a g node (`pin_hub`): the node itself for a linear (16) or a circular (17) pattern node
    /// (`DCM2_pin_hub::pin_hub`, 0x7a54f0) and for a relative transform node. Null for each other node (the base
    /// function `DCM2_g_node::pin_hub`, 0x2774e0). O(1).
    #[must_use]
    pub(crate) fn pin_hub_of_g(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        let pattern = matches!(
            self.geometry(g).kind,
            GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
        );
        (pattern || self.g_nodes[g].relative_transform.is_some()).then_some(g)
    }

    /// `true` for a pattern node of the type 16 or 17. O(1).
    pub(super) fn is_pattern_hub(&self, hub: Id<GNode>) -> bool {
        matches!(
            self.geometry(hub).kind,
            GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
        )
    }

    /// Slot 289 of a d node (`pin_hub`). Null for a plain d node. O(1).
    ///
    /// - A star d node of a pattern star (the type 42, `DCM2_pattern_d_node::pin_hub` 0x7bd900): the pattern node of
    ///   the star, which is the g node of the first bond of the third star d node (+544).
    /// - A star d node of an equal relative transform star (the types 64 and 65, `DCM2_ert_d_node::pin_hub`,
    ///   0x94b920): slot 152 (`relative_transform_node`) of the g node of the first bond of the third star d node. That
    ///   slot gives the node itself only for a relative transform node.
    ///
    /// Measured in `p4_relative_transform` (`DCM2_prune_part_pins`): the pins of the types 64 and 65 give the
    /// relative transform node g8.
    pub(crate) fn pin_hub_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let kind = self.d_nodes[d].kind;
        if kind == ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END || kind == TYPE_65 {
            let star = self.ert_star_of_d(d)?;
            let third = self.star_third_node(star);
            return self.g_nodes[third].relative_transform.is_some().then_some(third);
        }
        if kind != PATTERN_STAR_D {
            return None;
        }
        let star = self.pattern_star_of_d(d)?;
        Some(self.star_third_node(star))
    }

    /// [`Self::pin_hub_of_d`] in a rule whose path of a relative transform pin has no port. O(1).
    ///
    /// # Panics
    ///
    /// For a pin of the types 64 and 65 in the function `caller` at `address`: task B.4.
    pub(super) fn pattern_pin_hub_of_d(&self, d: Id<DNode>, caller: &str, address: u32) -> Option<Id<GNode>> {
        let kind = self.d_nodes[d].kind;
        assert!(
            kind != ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END && kind != TYPE_65,
            "the relative transform pin of {caller} ({address:#x}) comes with task B.4"
        );
        self.pin_hub_of_d(d)
    }

    /// `DCM2_h_node::star_partner()` (0x61dd70) of a pin `h`: slot 277 of its d node (`DCM2_star_d_node::star_partner`,
    /// 0x9caef0, also for a star d node of an equal relative transform star), the partner of the g node of `h` in the
    /// star (`DCM2_star_node::partner`, 0x9ccee0). O(1).
    pub(super) fn pin_partner(&self, h: Id<Bond>) -> Option<Id<GNode>> {
        let d = self.bonds[h].d_node;
        let star = self.pattern_star_of_d(d).or_else(|| self.ert_star_of_d(d))?;
        self.star_partner_of(star, self.bonds[h].g_node)
    }

    /// Slot 294 of a pin `d` (`pin_multiplier(a, b)`). O(1).
    ///
    /// - A pattern pin (`DCM2_pattern_d_node::pin_multiplier`, 0x7bef20): slot 293 (`pattern_multiplier`, 0x7be5b0),
    ///   which is the signed multiplier of the PATTERNED d node of the star ([`Self::signed_pattern_multiplier`]).
    /// - A relative transform pin (`DCM2_ert_d_node::pin_multiplier`, 0x94be60): 1 if `a` is the first end of the
    ///   star (`gact_node`) and `b` is the second end (`goth_node`), else −1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star or of an equal relative transform star.
    pub(super) fn pin_multiplier(&self, d: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if let Some(star) = self.ert_star_of_d(d) {
            let order = a == self.gact_node(star) && b == self.goth_node(star);
            return if order { 1 } else { -1 };
        }
        let origin = self
            .pattern_star_origin(d)
            .unwrap_or_else(|| panic!("pin_multiplier (0x7bef20) of the d node {d:?}, which is not a pattern pin"));
        self.signed_pattern_multiplier(origin, a, b)
    }

    /// Slot 367 of a hub (`equal_multipliers(a, b, false)`). O(1).
    ///
    /// - A linear pattern node (`DCM2_pattern_node::equal_multipliers`, 0x37ea60) and a relative transform node
    ///   (`DCM2_relative_transform_node::equal_multipliers`, 0x94d3d0): `a == b`.
    /// - A circular pattern node (`DCM2_circular_pattern_node::equal_multipliers`, 0x79dab0): with the count +540
    ///   at 0, `a == b`. Else refer to [`Self::equal_multipliers_half`]. Measured in `p4_circular_pattern` (the
    ///   centre test of `DCM2_prune_part_pins`): +540 is 0.
    pub(crate) fn equal_multipliers(&self, hub: Id<GNode>, a: i32, b: i32) -> bool {
        self.equal_multipliers_half(hub, a, b, false)
    }

    /// Slot 367 of a hub (`equal_multipliers(a, b, half)`). O(|a| / n + |b| / n) for a circular count n, else O(1).
    ///
    /// The circular pattern node (0x79dab0) with the count n (+540) not 0: each negative multiplier gets n until it is
    /// 0 or more. The result is `a % n == b % n`. If the two are not equal, `half` is set, and n is even, b % n
    /// becomes (b + n / 2) % n before the compare. Each other hub, and a count of 0, gives `a == b`.
    pub(crate) fn equal_multipliers_half(&self, hub: Id<GNode>, a: i32, b: i32, half: bool) -> bool {
        if self.geometry(hub).kind != GeometryKind::CIRCULAR_PATTERN {
            return a == b;
        }
        let n = self.g_nodes[hub].pattern.as_ref().map_or(0, |data| data.int_540);
        if n == 0 {
            return a == b;
        }
        let (mut a, mut b) = (a, b);
        while a < 0 {
            a = a.wrapping_add(n);
        }
        while b < 0 {
            b = b.wrapping_add(n);
        }
        let x = a % n;
        let mut y = b % n;
        if x != y && half && n & 1 == 0 {
            y = b.wrapping_add(n / 2) % n;
        }
        x == y
    }

    /// `DCM2_g_node::self_pinned(hub)` (0x8460a0): [`Self::self_patterned`] for a pattern hub. O(1).
    ///
    /// # Panics
    ///
    /// For a relative transform hub (`self_erted`): task B.4.
    pub(super) fn self_pinned(&self, g: Id<GNode>, hub: Id<GNode>) -> bool {
        if self.is_pattern_hub(hub) {
            return self.self_patterned(g, hub);
        }
        assert!(
            self.g_nodes[hub].relative_transform.is_none(),
            "DCM2_g_node::self_erted of DCM2_g_node::self_pinned (0x8460a0) comes with task B.4"
        );
        false
    }

    /// `DCM2_g_node::pinned_to(hub, m)` (0x846120): [`Self::patterned_to`] for a pattern hub. O(b) for the bonds that
    /// the search walks.
    ///
    /// # Panics
    ///
    /// For a relative transform hub with m = ±1 (`ert_to`): task B.4.
    pub(super) fn pinned_to(&self, g: Id<GNode>, hub: Id<GNode>, m: i32) -> Option<Id<GNode>> {
        if self.is_pattern_hub(hub) {
            return self.patterned_to(g, hub, m);
        }
        assert!(
            m != 1 && m != -1,
            "DCM2_g_node::ert_to of DCM2_g_node::pinned_to (0x846120) comes with task B.4"
        );
        None
    }

    /// `DCM2_g_node::patterned_to(pattern, m)` (0x7bf040): `DCM2_pattern_search(pattern, scope 2, component 0)` and
    /// `find(g, m, null, null, null)` (0x80c680). The result is the node at the multiplier `m` from `g`. O(b) for the
    /// bonds of the nodes that the search walks.
    ///
    /// `recursive_find` (0x80c440) flags each node one time. `find_direct_solution` (0x80bf70) gives the node itself
    /// for the multiplier 0, or the partner of a pin of the pattern at the target. `find_indirect_solution` (0x80c1f0)
    /// goes on along each identity d node (the multiplier 0) and each pin of the pattern. The scope 2 reads no passive
    /// state, and the component 0 reads no star component.
    ///
    /// Measured with `gdb` at abort 4125 of `x2_comsol_pattern`: 6 searches with the targets 1 and −1, with 9 calls of
    /// `recursive_find` and the identity steps of the lines n10, n16, and n70 and of the points n12 and n51. Each search
    /// gives null.
    ///
    /// # Panics
    ///
    /// Where the search finds a node: task B.4. No scenario gives it.
    fn patterned_to(&self, g: Id<GNode>, pattern: Id<GNode>, m: i32) -> Option<Id<GNode>> {
        let found = self.patterned_to_node(g, pattern, m);
        assert!(
            found.is_none(),
            "the node that DCM2_pattern_search::find (0x80c680) of DCM2_g_node::patterned_to (0x7bf040) finds comes \
             with task B.4"
        );
        found
    }

    /// The search of `DCM2_g_node::patterned_to(pattern, m)` (0x7bf040) with its result: the node at the multiplier
    /// `m` from `g`, or `None`. [`Self::recursive_pattern_find`] starts at `g` with the multiplier 0 and a new flag.
    /// O(b) for the bonds of the nodes that the search walks.
    pub(crate) fn patterned_to_node(&self, g: Id<GNode>, pattern: Id<GNode>, m: i32) -> Option<Id<GNode>> {
        let mut visited = HashSet::new();
        self.recursive_pattern_find(pattern, m, g, 0, None, &mut visited)
    }

    /// `DCM2_pattern_search::recursive_find(g, m, exclude)` (0x80c440) with the target `target`. O(b) for the bonds
    /// of the nodes that it walks.
    fn recursive_pattern_find(
        &self,
        pattern: Id<GNode>,
        target: i32,
        g: Id<GNode>,
        m: i32,
        exclude: Option<Id<DNode>>,
        visited: &mut HashSet<Id<GNode>>,
    ) -> Option<Id<GNode>> {
        if !visited.insert(g) {
            return None;
        }
        // `find_direct_solution` (0x80bf70)
        if self.equal_multipliers(pattern, m, target) {
            return Some(g);
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            if self.d_ignore(d) || self.d_nodes[d].kind != PATTERN_STAR_D || self.pin_hub_of_d(d) != Some(pattern) {
                continue;
            }
            let partner = self
                .pin_partner(h)
                .expect("slot 293 of find_direct_solution reads the partner");
            let step = self.pin_multiplier(d, g, partner);
            if self.equal_multipliers(pattern, m.wrapping_add(step), target) {
                return Some(partner);
            }
        }
        // `find_indirect_solution` (0x80c1f0)
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude || self.d_ignore(d) {
                continue;
            }
            let (next, step) = if self.d_nodes[d].flags & D_IDENTITY != 0 {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                (Some(self.bonds[pair].g_node), 0)
            } else if self.d_nodes[d].kind == PATTERN_STAR_D && self.pin_hub_of_d(d) == Some(pattern) {
                let partner = self.pin_partner(h);
                let step = partner.map_or(0, |partner| self.pin_multiplier(d, g, partner));
                (partner, step)
            } else {
                continue;
            };
            if let Some(next) = next
                && let Some(found) =
                    self.recursive_pattern_find(pattern, target, next, m.wrapping_add(step), Some(d), visited)
            {
                return Some(found);
            }
        }
        None
    }

    /// `stack_pin_hubs(unknown_list, stack)` (0x846770): the pin hubs of `unknown_list`, in the sequence of the pops of
    /// the stack (the last node of the list first). O(n).
    fn pin_hubs(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        let mut hubs: Vec<_> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter_map(|g| self.pin_hub_of_g(g))
            .collect();
        hubs.reverse();
        hubs
    }

    /// `DCM2_concentric_pins(circles, ellipses, unknown_list, false)` (0x847d10). The result is `false`: each path that
    /// can make a pin stops with a named panic. O(h·b) for h hubs and b bonds.
    ///
    /// The function returns at once if the circle count (+12) plus the ellipse count (+16) is 0. For each hub of
    /// [`Self::pin_hubs`], with a new flag: each bond of the full bond list of the hub with the type 42, 64, or 65
    /// gives the ends of its star (`star_orig_gact` and `star_orig_goth`, slots 282 and 283). Each end that is a
    /// circle (the types 2 and 12) with no flag gets [`Self::concentric_pin_process`].
    ///
    /// Measured with `gdb` at abort 4125 of `x2_comsol_pattern`: the hub of the Array gives the circle n9 and then the
    /// circle n59.
    ///
    /// # Panics
    ///
    /// For a circle at an end of a bond of the type 64 or 65 (the relative transform pins, task C.1jj), and where
    /// [`Self::concentric_pin_process`] panics: task B.4.
    fn concentric_pins(&self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.circles + data.ellipses == 0 {
            return false;
        }
        let mut result = false;
        for hub in self.pin_hubs(p) {
            let mut flagged = HashSet::new();
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[hub].bonds) {
                let d = self.bonds[h].d_node;
                let kind = self.d_nodes[d].kind;
                if kind == ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END || kind == TYPE_65 {
                    // The types 64 and 65 take the same ends (slots 282 and 283 of the star d node). Measured in
                    // the API model of the seed 1101: the ends of the relative transform hub are points.
                    let ends = [self.star_orig_gact(d), self.star_orig_goth(d)];
                    assert!(
                        ends.iter().all(|&end| !matches!(self.geometry(end).kind.0, 2 | 12)),
                        "the concentric pin of a circle at an end of a relative transform pin in DCM2_concentric_pins \
                         (0x847d10, process_int 0x8468a0) comes with task C.1jj"
                    );
                    continue;
                }
                let Some(star) = self.pattern_star_of_d(d).filter(|_| kind == PATTERN_STAR_D) else {
                    continue;
                };
                for end in [self.gact_node(star), self.goth_node(star)] {
                    if matches!(self.geometry(end).kind.0, 2 | 12) && !flagged.contains(&end) {
                        result |= self.concentric_pin_process(hub, end, &mut flagged);
                    }
                }
            }
        }
        result
    }

    /// `DCM2_concentric_pin::process_int(g)` (0x8468a0, the clone of 0x847780) on the circle `g` of the hub `hub`.
    /// O(b) in the active bonds of `g`.
    ///
    /// The circle gets the flag. For each active bond of `g` whose d node has the pin hub `hub` (slot 289), the
    /// partner of the bond (`star_partner`) must be a circle for the next tests: the concentric points of the two
    /// circles (`concentric_point(false)`, [`Self::concentric_point`]). Two different points can give a pin of the
    /// points (`pinned` and `make_pinned`, 0x846a50). Then a partner with no flag gets the function again.
    ///
    /// Measured with `gdb` at abort 4125 of `x2_comsol_pattern`: the circle n9 has no active pin (its star bond is
    /// passive). The circle n59 has the pin n261 to the partner n9. n59 has no concentric point, and n9 has one, thus
    /// no pin. n9 has the flag, thus the function stops.
    ///
    /// # Panics
    ///
    /// For two different concentric points (the pin of the points): task B.4. No scenario gives them. Also at the end
    /// of the recursion budget +2672 (5000 levels).
    fn concentric_pin_process(&self, hub: Id<GNode>, g: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) -> bool {
        flagged.insert(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.pattern_pin_hub_of_d(d, "DCM2_concentric_pin::process_int", 0x84_68a0) != Some(hub) {
                continue;
            }
            let partner = self
                .pin_partner(h)
                .expect("process_int (0x8468a0) reads the type of the partner of a pin");
            if !matches!(self.geometry(partner).kind.0, 2 | 12) {
                continue;
            }
            let (a, b) = (self.concentric_point(g, false), self.concentric_point(partner, false));
            assert!(
                !(a.is_some() && b.is_some() && a != b),
                "the pin of the concentric points of DCM2_concentric_pin::process_int (0x846a50) comes with task B.4"
            );
            if !flagged.contains(&partner) {
                // The recursion at 0x846a1d. Each level takes 80 of the recursion budget +2672 (400000).
                assert!(
                    flagged.len() < 5000,
                    "the recursion budget (+2672) of DCM2_concentric_pin::process_int (0x8468a0) comes with task B.4"
                );
                let _ = self.concentric_pin_process(hub, partner, flagged);
            }
        }
        false
    }

    /// `DCM2_tangent_pins(circles, unknown_list, false)` (0x848620). The result is the OR of the results of
    /// [`Self::tangent_pin_process`] for each hub of [`Self::pin_hubs`]. O(h) for h hubs, plus the walks.
    ///
    /// The function returns at once if the circle count (+12) is 1 or less. Measured: the three hubs of
    /// `x2_comsol_pattern` return at the TANGENT count.
    ///
    /// # Panics
    ///
    /// As [`Self::tangent_pin_process`].
    fn tangent_pins(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.circles <= 1 {
            return false;
        }
        let mut result = false;
        for hub in self.pin_hubs(p) {
            result |= self.tangent_pin_process(p, hub);
        }
        result
    }

    /// `DCM2_tangent_pin::process()` (0x8480f0) of the hub `hub` with the byte +8 false. The result is `true` if the
    /// function makes a pin. O(b·(c1 + c2·c1)) for the b active bonds of the hub and the c COINCIDENT bonds of the
    /// two ends of each pin.
    ///
    /// 1. The result is `false` if the circle count (+12) or the TANGENT count (+44) of the global data is 0, or if
    ///    the hub is not a linear pattern node (slot 137, `linear_pattern_node`). R is the reference of the pattern
    ///    (slot 369, [`Self::pattern_reference`]).
    /// 2. For each active bond of the hub (the active count at the start) whose d node has the type 42: the ends A
    ///    (`gact_node`) and B (`goth_node`) of its pattern star. A must be a point. S1 and S2 are the active COINCIDENT
    ///    bonds of A and B (`store_all_active(6)`). The bond goes to the next if S1 or S2 is empty.
    /// 3. From the top of S1: the first partner L that is a line (the type 1), in the parallel class of R
    ///    (`DCM2_g_node::parallel`, [`Self::same_parallel_class`]), and coincident to B (`coincident_to` with S2). With no
    ///    L, the next bond.
    /// 4. m is slot 293 of the d node (`pattern_multiplier(A, B)`).
    /// 5. For each partner C1 of S1 from the top that is a circle (the types 2 and 12) with a TANGENT bond T1 to L
    ///    (`tangent_to`), and for each partner C2 of S2 from the top that is a circle with a TANGENT bond T2 to L and
    ///    `equal_radius(C2, C1, false)`: if the bond data of T1 and T2 (`DCM2_collect_bond_data`) are on the same side
    ///    (`DCM2_st_same_circle_line_tangent_side`), and if `pinned(C1, C2, hub)` is `false`: `make_pinned(C1, C2, hub,
    ///    m)`, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For a type 42 d node with no pattern star, and at `DCM2_st_same_circle_line_tangent_side` (0xa88490, the help
    /// points of the bond data): task B.4.
    fn tangent_pin_process(&self, p: Id<Partition>, hub: Id<GNode>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.circles == 0 || data.tangents == 0 || self.geometry(hub).kind != GeometryKind::LINEAR_PATTERN {
            return false;
        }
        let reference = self.pattern_reference(hub);
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let coincident_bonds = |g: Id<GNode>| {
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut bonds);
            bonds.reverse();
            bonds
        };
        for h in self.active_bonds(hub) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("slot 279 of a type 42 d node in DCM2_tangent_pin::process (0x8480f0) gives its star");
            let a = self.gact_node(star);
            if self.geometry(a).kind != GeometryKind::POINT {
                continue;
            }
            let b = self.goth_node(star);
            let first = coincident_bonds(a);
            if first.is_empty() {
                continue;
            }
            let second = coincident_bonds(b);
            if second.is_empty() {
                continue;
            }
            let line = first.iter().map(|&h1| self.other_node(h1)).find(|&l| {
                self.geometry(l).kind == GeometryKind::LINE
                    && self.same_parallel_class(l, reference)
                    && self.coincident_to(b, l)
            });
            let Some(line) = line else {
                continue;
            };
            let _multiplier = self.pin_multiplier(d, a, b);
            for &h1 in &first {
                let c1 = self.other_node(h1);
                if !circle(c1) {
                    continue;
                }
                let Some(t1) = self.tangent_bond_to(c1, line) else {
                    continue;
                };
                for &h2 in &second {
                    let c2 = self.other_node(h2);
                    if !circle(c2) || self.tangent_bond_to(c2, line).is_none() || !self.equal_radius_classes(c2, c1) {
                        continue;
                    }
                    let _ = t1;
                    panic!(
                        "DCM2_st_same_circle_line_tangent_side (0xa88490) of DCM2_tangent_pin::process (0x8480f0) \
                         comes with task B.4"
                    );
                }
            }
        }
        false
    }

    /// The guard of `DCM2_spline_cp_ip_pin(unknown_list, false)` (0x7d7be0) and `DCM2_conic_cp_pin(unknown_list)`
    /// (0x7d8230). O(n).
    ///
    /// The two parts walk the active rigid stars of `unknown_list`. They act only if the two ends of a star have
    /// spline data (slot 59) or conic data (slot 69), which only a spline or a conic has. Measured: they give `false` in
    /// `x2_comsol_pattern`.
    ///
    /// # Panics
    ///
    /// For a rigid star with an end that is not a point, a line, or a circle: task B.4.
    pub(super) fn guard_spline_and_conic_pins(&self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.g_nodes[g].rigid_star.is_none() {
                continue;
            }
            for end in [self.gact_node(g), self.goth_node(g)] {
                assert!(
                    matches!(self.geometry(end).kind.0, 0..=2 | 12),
                    "DCM2_spline_cp_ip_pin (0x7d7be0) and DCM2_conic_cp_pin (0x7d8230) for a star with a curve end come \
                     with task B.4"
                );
            }
        }
    }

    /// `imply_simple_constraints(list, flag, stack)` (0x84c9c0). The result is `true` if a pin ladder makes a
    /// constraint. O(d) for d d nodes, plus the ladders.
    ///
    /// For each d node of the list from the head (the new d nodes go to the head of `system_dimension_list`, thus the
    /// walk does not see them): a d node with the flag of `flagged`, an identity d node (bit 0 of +296), and a d node
    /// with a passive first bond go to the next node. An internal equal distance between two points or lines, and a
    /// CONCENTRIC (2) or the types 4 thru 7, get the test of their two geometries g1 and g2: if their identity classes
    /// (+144) are not the same positive value, and if no geometry has a pin hub (slot 264), a `DCM2_pin_ladder`
    /// (0x84bc90) runs (`DCM2_pin_ladder::run`, 0x84bd80).
    pub fn imply_simple_constraints(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        flagged: &mut HashSet<Id<DNode>>,
    ) -> bool {
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if flagged.contains(&d) || node.flags & D_IDENTITY != 0 || self.bonds[h1].passive {
                continue;
            }
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let candidate = if self.an_internal_equal_distance(d) {
                self.geometry(g1).kind.0 <= 1 && self.geometry(g2).kind.0 <= 1
            } else {
                matches!(node.kind.0, 2 | 4..=7)
            };
            if !candidate {
                continue;
            }
            let class = self.g_nodes[g1].identity_class;
            if (class > 0 && class == self.g_nodes[g2].identity_class)
                || self.pin_hub_of_g(g1).is_some()
                || self.pin_hub_of_g(g2).is_some()
            {
                continue;
            }
            let mut ladder = PinLadder {
                d,
                kind: self.d_nodes[d].kind,
                class: self.class_number(d),
                list: self.partitions[p].system_dimensions,
                p,
                visited: BTreeSet::new(),
            };
            result |= self.pin_ladder_run(&mut ladder, g1, g2, flagged);
        }
        result
    }

    /// The pins of `g` (`DCM2_shared_h_node_stack::store_all_active_pin`, 0x96af00, which is
    /// `store_all_active(42, 64, stack, null)`, 0x5eaf30), in the sequence of the pushes. O(n + b) in the identicals.
    ///
    /// Different from the function with one type, an identity bond always continues on the other node, without the d
    /// node of that bond. A bond to a node of the same identity class (+144, more than 0) is not pushed.
    pub(super) fn pin_bonds(&self, g: Id<GNode>, exclude: Option<Id<DNode>>, out: &mut Vec<Id<Bond>>) {
        self.store_active_of_two_kinds(
            g,
            [PATTERN_STAR_D, ConstraintKind::EQUAL_RELATIVE_TRANSFORM_END],
            exclude,
            out,
        );
    }

    /// `DCM2_g_node::store_all_active(t1, t2, stack, d)` (0x5eaf30): the active bonds of `g` with the type `t1` or
    /// `t2`, in the sequence of the pushes. An identity bond always continues on the other node, without the d node
    /// of that bond, and is never pushed. A bond to a node of the same identity class (+144, more than 0) is not
    /// pushed. O(n + b) in the identicals.
    pub(crate) fn store_active_of_two_kinds(
        &self,
        g: Id<GNode>,
        kinds: [ConstraintKind; 2],
        exclude: Option<Id<DNode>>,
        out: &mut Vec<Id<Bond>>,
    ) {
        let class = self.g_nodes[g].identity_class;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(d) == exclude {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 {
                self.store_active_of_two_kinds(other, kinds, Some(d), out);
            } else if kinds.contains(&self.d_nodes[d].kind)
                && (class <= 0 || self.g_nodes[other].identity_class != class)
            {
                out.push(h);
            }
        }
    }

    /// `DCM2_g_node_util::constrained_by_type(a, kind, b, class)` (0x608980): the active bond of `a` of the type `kind`
    /// (`store_all_active`, from the last push) with the class number `class` whose other end has the positive
    /// identity class of `b`. O(n + b) in the identicals of `a`.
    pub(super) fn constrained_by_type(
        &self,
        a: Id<GNode>,
        kind: ConstraintKind,
        b: Id<GNode>,
        class: i32,
    ) -> Option<Id<Bond>> {
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(a, kind, None, &mut bonds);
        let target = self.g_nodes[b].identity_class;
        bonds.into_iter().rev().find(|&h| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.g_nodes[self.bonds[pair].g_node].identity_class;
            self.class_number(self.bonds[h].d_node) == class && other > 0 && other == target
        })
    }

    /// `DCM2_g_node::equivalent_by_type(b, kind)` (0x48cf10) of `a`: the parallel class (+148) for PARALLEL (4), the
    /// opposite parallel class for PERPENDICULAR (5), and the concentric class (+152) for CONCENTRIC (2). A class of 0
    /// and each other type give `false`. O(1).
    pub(super) fn equivalent_by_type(&self, a: Id<GNode>, b: Id<GNode>, kind: ConstraintKind) -> bool {
        let (x, y) = (self.g_nodes[a].classes, self.g_nodes[b].classes);
        match kind.0 {
            4 => x[0] != 0 && y[0] == x[0],
            5 => x[0] != 0 && y[0].wrapping_add(x[0]) == 0,
            2 => x[1] != 0 && y[1] == x[1],
            _ => false,
        }
    }

    /// `DCM2_pin_ladder::run(depth, a2, a3)` (0x84bd80). The result is `true` if the ladder makes a constraint. O(p²)
    /// for p pins at each level, plus the levels.
    ///
    /// 1. The pair of the identity classes of a2 and a3 goes into the visited pairs.
    /// 2. The pins of a2 and of a3 ([`Self::pin_bonds`]). The shared stacks give them from the last push.
    /// 3. While `other_ladder_side_sp` finds a pin of a3 whose hub pins a2 to itself, the step of the ladder on a2 and
    ///    the partner of that pin.
    /// 4. For each pin of a2: a linear hub skips the types 0, 4, and 5, and a circular hub skips the type 0. With the
    ///    partner of the pin and its multiplier m, `other_ladder_side` gives the node of the other side of a3 at m.
    ///    Then the step of the ladder on the partner and that node.
    fn pin_ladder_run(
        &mut self,
        ladder: &mut PinLadder,
        a2: Id<GNode>,
        a3: Id<GNode>,
        flagged: &mut HashSet<Id<DNode>>,
    ) -> bool {
        ladder.visited.insert(class_pair(
            self.g_nodes[a2].identity_class,
            self.g_nodes[a3].identity_class,
        ));
        let (mut pins2, mut pins3) = (Vec::new(), Vec::new());
        self.pin_bonds(a2, None, &mut pins2);
        self.pin_bonds(a3, None, &mut pins3);
        pins2.reverse();
        pins3.reverse();
        let mut result = false;
        let mut next = 0;
        while let Some(partner) = self.other_ladder_side_sp(ladder, a2, &pins3, &mut next) {
            result |= self.pin_ladder_step(ladder, (a2, a3), (a2, partner), flagged);
        }
        for &h in &pins2 {
            let d = self.bonds[h].d_node;
            let hub = self
                .pattern_pin_hub_of_d(d, "DCM2_pin_ladder::run", 0x84_bd80)
                .expect("a pin has a hub");
            let skip = match self.geometry(hub).kind {
                GeometryKind::LINEAR_PATTERN => matches!(ladder.kind.0, 0 | 4 | 5),
                GeometryKind::CIRCULAR_PATTERN => ladder.kind.0 == 0,
                _ => false,
            };
            if skip {
                continue;
            }
            let Some(partner) = self.pin_partner(h) else {
                continue;
            };
            let m = self.pin_multiplier(d, self.bonds[h].g_node, partner);
            if let Some(other) = self.other_ladder_side(a3, hub, m, &pins3) {
                result |= self.pin_ladder_step(ladder, (a2, a3), (partner, other), flagged);
            }
        }
        result
    }

    /// `DCM2_pin_ladder::other_ladder_side_sp(a2, a3, ...)` (0x846c70): from the index `next`, the first pin of a3 with
    /// the class number of the ladder whose hub pins a2 to itself ([`Self::self_pinned`]). The result is the partner
    /// of that pin, and `next` becomes the index after it. O(p) in the pins of a3.
    fn other_ladder_side_sp(
        &self,
        ladder: &PinLadder,
        a2: Id<GNode>,
        pins3: &[Id<Bond>],
        next: &mut usize,
    ) -> Option<Id<GNode>> {
        while let Some(&h) = pins3.get(*next) {
            *next += 1;
            let d = self.bonds[h].d_node;
            if self.class_number(d) != ladder.class {
                continue;
            }
            let hub = self
                .pattern_pin_hub_of_d(d, "DCM2_pin_ladder::other_ladder_side_sp", 0x84_6c70)
                .expect("a pin has a hub");
            if self.self_pinned(a2, hub) {
                return Some(
                    self.pin_partner(h)
                        .expect("the ladder step of other_ladder_side_sp reads the partner"),
                );
            }
        }
        None
    }

    /// `DCM2_pin_ladder::other_ladder_side(a3, hub, m, ...)` (0x846d90): a3 itself if the hub pins it to itself. Else
    /// the partner of the first pin of a3 on the hub with an equal multiplier (slot 367), or else
    /// [`Self::pinned_to`]. O(p) in the pins of a3, plus the search.
    fn other_ladder_side(&self, a3: Id<GNode>, hub: Id<GNode>, m: i32, pins3: &[Id<Bond>]) -> Option<Id<GNode>> {
        if self.self_pinned(a3, hub) {
            return Some(a3);
        }
        for &h in pins3 {
            let d = self.bonds[h].d_node;
            if self.pattern_pin_hub_of_d(d, "DCM2_pin_ladder::other_ladder_side", 0x84_6d90) != Some(hub) {
                continue;
            }
            let partner = self
                .pin_partner(h)
                .expect("slot 294 of other_ladder_side reads the partner");
            if self.equal_multipliers(hub, self.pin_multiplier(d, self.bonds[h].g_node, partner), m) {
                return Some(partner);
            }
        }
        self.pinned_to(a3, hub, m)
    }

    /// The step of `DCM2_pin_ladder::run` (0x84bd80, LABEL_16 of the decompiled code) on the nodes `x` and `y` of the
    /// next level, with the ends `a2` and `a3` of this level. The result is `true` if the step or the next level makes
    /// a constraint. O(1) plus the next level.
    ///
    /// 1. Two nodes of one positive identity class, or a visited pair of classes, stop the step.
    /// 2. `constrained_by_type(x, kind, y, class)` gives the constraint of the type of the ladder, if there is one.
    /// 3. With `equivalent_by_type(x, y, kind)`, that constraint gets the flag. Else, if one node is not fixed (+140)
    ///    and `allowed_implication(x, y)` is `true`: that constraint, or a new one, gets the flag. The new one needs
    ///    the help point combination 0 (or 1 and 3 with no help point class) and the type bits of a2 and a3 with no bit
    ///    of 0xF0078. It is `make_constraint(x, kind, y, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0), which
    ///    is [`Self::make_constraint`] (0x5f0ff0) and slot 210 ([`Self::update_type_classes_of_new_d`]).
    /// 4. The ladder runs on x and y at the next level.
    ///
    /// # Panics
    ///
    /// For PARALLEL and PERPENDICULAR (`conflicting_par_nos`), for an internal equal distance (`make_equal_distance`),
    /// for the types with class updates in 0x5f12d0 (all types but COINCIDENT), if `collect_constraint_loops(2)` is
    /// `true` (the loop "pin_ladder::run", task K.5), and for the equal t values of a t node in the global data: task
    /// B.4.
    fn pin_ladder_step(
        &mut self,
        ladder: &mut PinLadder,
        (a2, a3): (Id<GNode>, Id<GNode>),
        (x, y): (Id<GNode>, Id<GNode>),
        flagged: &mut HashSet<Id<DNode>>,
    ) -> bool {
        let (cx, cy) = (self.g_nodes[x].identity_class, self.g_nodes[y].identity_class);
        if (cx > 0 && cx == cy) || ladder.visited.contains(&class_pair(cx, cy)) {
            return false;
        }
        let kind = ladder.kind;
        let existing = self.constrained_by_type(x, kind, y, ladder.class);
        let mut made = false;
        if self.equivalent_by_type(x, y, kind) {
            if let Some(h) = existing {
                flagged.insert(self.bonds[h].d_node);
            }
        } else if (self.g_nodes[x].fixed.0 != 0 || self.g_nodes[y].fixed.0 != 0) && self.allowed_implication(x, y) {
            assert!(
                !matches!(kind.0, 4 | 5),
                "conflicting_par_nos (0x2b38f0) of DCM2_pin_ladder::run (0x84bd80) comes with task B.4"
            );
            let implied = if let Some(h) = existing {
                Some(self.bonds[h].d_node)
            } else {
                let combination = self.help_point_combination(ladder.d);
                let allowed = match combination {
                    0 => true,
                    1 | 3 => self.d_nodes[ladder.d].help_point_class == 0,
                    _ => false,
                };
                let bits = self.geometry(a2).type_bit | self.geometry(a3).type_bit;
                (allowed && bits & LADDER_TYPE_BITS == 0).then(|| {
                    made = true;
                    self.make_ladder_constraint(ladder, x, y)
                })
            };
            if let Some(e) = implied {
                // With `use_t_nodes` and a constraint bond h of a2 and a3 (decompiled lines 345 thru 392), the original
                // makes an equal t value only for a t node (+80) of h or of its pair (+64) that is not null. With the two
                // t nodes null, the branch does nothing.
                let t_node_of_constraint = self.constrained_by_type(a2, kind, a3, ladder.class).is_some_and(|h| {
                    self.bonds[h].t_node.is_some() || self.bonds[h].pair.is_some_and(|q| self.bonds[q].t_node.is_some())
                });
                assert!(
                    !t_node_of_constraint || !self.use_t_nodes(ladder.p),
                    "the equal t values of the t nodes of DCM2_pin_ladder::run (0x84bd80) come with task B.4"
                );
                flagged.insert(e);
            }
        }
        let next = self.pin_ladder_run(ladder, x, y, flagged);
        made || next
    }

    /// The new constraint of the step of the ladder: `make_constraint(x, kind, y, list, ...)` (0x5f12d0) with the type
    /// of the ladder in the system dimension list. O(1).
    fn make_ladder_constraint(&mut self, ladder: &PinLadder, x: Id<GNode>, y: Id<GNode>) -> Id<DNode> {
        assert!(
            !self.an_internal_equal_distance(ladder.d),
            "make_equal_distance (0x84c804) of DCM2_pin_ladder::run (0x84bd80) comes with task B.4"
        );
        assert!(
            ladder.kind == ConstraintKind::COINCIDENT,
            "the class updates of make_constraint (0x5f12d0) for the type {} come with task B.4",
            ladder.kind
        );
        let d = self.make_constraint(x, y, ladder.kind, ladder.list);
        self.update_type_classes_of_new_d(ladder.p, d);
        assert!(
            !self.collect_constraint_loops(ladder.p, 2),
            "the constraint loop pin_ladder::run (0x84bd80) comes with task K.5"
        );
        d
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashSet;

    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The ladder model: the line 1 with a linear pattern, the points 2 and 3, the line 4 parallel to the pattern, the
    /// PATTERNED d node 20 of the points 2 and 3 with the multiplier 2 (with its star), and the COINCIDENT 30 of the
    /// point 2 and the line 4. The identity classes are 1 thru 5, and the line 4 has the parallel class of the
    /// pattern. Then the point 3 at the multiplier 2 must be on the line 4, as the point n53 of c294 at abort 4125 of
    /// `x2_comsol_pattern`. The result is the system, the g nodes, and the COINCIDENT.
    fn ladder_model() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.shapes.insert(2, Shape::Point([0.0, 1.0]));
        s.app.shapes.insert(3, Shape::Point([2.0, 1.0]));
        s.app.shapes.insert(4, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.dimensions.insert(30, (DType::Coincident, 0.0));
        s.app.multipliers.insert(20, 2);
        let mut g: Vec<_> = (1..=4).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        g.push(pattern);
        let patterned = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a patterned dimension");
        let coincident = s.add_d(AppPtr::from_addr(30), g[1], g[3]).expect("a COINCIDENT");
        s.prepare_patterned_for_resolve(patterned, true);
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        s.g_nodes[g[3]].classes[0] = 7;
        s.g_nodes[pattern].classes[0] = 7;
        (s, g, coincident)
    }

    #[test]
    fn the_ladder_of_a_point_on_a_parallel_line_makes_the_coincident_of_the_patterned_point() {
        let (mut s, g, coincident) = ladder_model();
        let p = s.main;
        let (dimensions, system) = (s.partitions[p].dimensions, s.partitions[p].system_dimensions);
        let before = nodes_of(&s.d_nodes, &s.d_lists, system).len();
        let mut flagged = HashSet::new();
        assert!(s.imply_simple_constraints(p, dimensions, &mut flagged));
        let list = nodes_of(&s.d_nodes, &s.d_lists, system);
        assert_eq!(list.len(), before + 1, "one new d node");
        let new = list[0];
        let node = &s.d_nodes[new];
        let ends = node.bonds.map(|h| s.bonds[h].g_node);
        assert_eq!((node.kind, ends), (ConstraintKind::COINCIDENT, [g[2], g[3]]));
        assert_eq!((node.rows, node.status, node.flags), (1, 0, 0), "as c294");
        assert_eq!(flagged, HashSet::from([new]), "the ladder flags the new d node");
        assert!(!flagged.contains(&coincident));
        assert!(
            !s.imply_simple_constraints(p, system, &mut flagged),
            "the second list skips the new d node, and its other ladders make nothing"
        );
        assert_eq!(nodes_of(&s.d_nodes, &s.d_lists, system).len(), before + 1);
    }

    #[test]
    fn the_pin_rule_gives_true_with_the_ladder_and_false_with_no_patterned_count() {
        let (mut s, _, _) = ladder_model();
        let p = s.main;
        let fixed_ne = s.temporary_d_list(p);
        s.partitions[p].global_data.patterned = 0;
        assert!(!s.constraints_implied_by_pin(p, fixed_ne), "the rule returns at once");
        s.partitions[p].global_data.patterned = 1;
        assert!(
            s.constraints_implied_by_pin(p, fixed_ne),
            "the ladder makes the COINCIDENT"
        );
        assert!(!s.concentric_pins(p), "no circle");
        assert!(!s.tangent_pins(p), "no circle");
    }

    #[test]
    fn the_pins_and_the_hubs_of_the_ladder_model() {
        let (s, g, _) = ladder_model();
        assert_eq!(s.pin_hubs(s.main), [g[4]]);
        assert_eq!(s.pin_hub_of_g(g[1]), None);
        let mut pins = Vec::new();
        s.pin_bonds(g[1], None, &mut pins);
        assert_eq!(pins.len(), 1, "the star d node of the point 2");
        let d = s.bonds[pins[0]].d_node;
        assert_eq!(s.pin_hub_of_d(d), Some(g[4]));
        assert_eq!(s.pin_partner(pins[0]), Some(g[2]));
        assert_eq!(s.pin_multiplier(d, g[1], g[2]), 2);
        assert_eq!(s.pin_multiplier(d, g[2], g[1]), -2);
        assert!(s.self_pinned(g[3], g[4]), "the parallel line");
        assert!(!s.self_pinned(g[1], g[4]));
        assert!(!s.equivalent_by_type(g[2], g[3], ConstraintKind::COINCIDENT));
        assert!(s.equivalent_by_type(g[3], g[4], ConstraintKind::PARALLEL));
        assert_eq!(s.patterned_to(g[1], g[4], 5), None, "no node at the multiplier 5");
    }

    #[test]
    #[should_panic(expected = "the node that DCM2_pattern_search::find (0x80c680)")]
    fn the_pattern_search_stops_where_it_finds_a_node() {
        let (s, g, _) = ladder_model();
        let _ = s.patterned_to(g[1], g[4], 2);
    }

    #[test]
    fn the_tangent_pins_of_a_hub_with_no_circle_on_the_pinned_point_give_false() {
        let (mut s, _, _) = ladder_model();
        let p = s.main;
        s.partitions[p].global_data.circles = 2;
        assert!(!s.tangent_pins(p), "no TANGENT");
        s.partitions[p].global_data.tangents = 1;
        assert!(!s.tangent_pins(p), "no circle on the point of the pin");
    }

    /// Two circles 2 and 3 of a PATTERNED d node (with its star) of a linear pattern of the line 1, as c157 of
    /// `x2_comsol_pattern`. The result is the system, the two circles, and the pattern node.
    fn patterned_circles() -> (System<TestApp>, [Id<GNode>; 2], Id<GNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Line([0.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(2, Shape::Circle([0.0, 0.0], 0.2));
        s.app.shapes.insert(3, Shape::Circle([2.0, 2.0], 0.2));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 1);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a linear pattern");
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("a PATTERNED");
        s.prepare_patterned_for_resolve(d, true);
        let p = s.main;
        s.partitions[p].global_data.circles = 2;
        (s, [g[1], g[2]], pattern)
    }

    #[test]
    fn the_process_of_a_circle_with_a_flagged_partner_and_no_concentric_point_gives_false() {
        let (s, [a, b], pattern) = patterned_circles();
        let mut flagged = HashSet::from([a]);
        assert!(
            !s.concentric_pin_process(pattern, b, &mut flagged),
            "as n59 with n9 at abort 4125"
        );
        assert_eq!(flagged, HashSet::from([a, b]), "the circle gets the flag");
    }

    /// The first circle has the pin to its partner with no flag: the recursion gives the partner the flag. No circle
    /// has a concentric point, thus no pin of points.
    #[test]
    fn the_concentric_pins_recurse_to_a_partner_with_no_flag() {
        let (s, [a, b], pattern) = patterned_circles();
        let mut flagged = HashSet::new();
        assert!(!s.concentric_pin_process(pattern, a, &mut flagged));
        assert_eq!(flagged, HashSet::from([a, b]));
        assert!(!s.concentric_pins(s.main));
    }
}
