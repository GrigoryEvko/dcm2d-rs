//! The pin prune `DCM2_prune_implied_by_pin(unknown_list, "d_fixed_ne", dimension_list, system_dimension_list)`
//! (0x847600, decompiled line 1852 of `prune_overconstrained`, task B.4). The rule prunes a constraint that a pin of a
//! pattern repeats: the pin rule of the line 1038 (the module `pins`) makes such constraints, and this rule makes them
//! passive again in the same prune.
//!
//! The rule returns at once if the PATTERNED count (global data +80) plus the count of the type 30 (+168) is 0. Else:
//!
//! 1. The constructor of a `DCM2_bond_restorer` (0x7ef3b0): `process(false)`. Refer to
//!    [`System::bond_restorer_process`].
//! 2. `DCM2_prune_pattern_misc(unknown_list, true)` (0x7f51d0): not ported (refer to the end of this doc).
//! 3. `system_dimension_list` goes into a local list, which then has the opposite sequence. The port reads the list
//!    from its tail.
//! 4. `DCM2_prune_simple_constraints("d_fixed_ne", global)` (0x7e9970, [`System::pin_prune_fixed_ne`]) and
//!    `DCM2_prune_simple_constraints(unknown_list, dimension_list, local, global)` (0x7e9c80,
//!    [`System::pin_prune_simple_constraints`]).
//! 5. Only if the PATTERNED count or the relative transform count (+164) is not 0: `DCM2_prune_pattern_loops`
//!    (0x7dbd20, not ported), `DCM2_spline_cp_ip_pin(unknown_list, true)` (0x7d7be0, the guard of the module `pins`),
//!    `DCM2_prune_patt_spline_deriv` (0x7d8650, [`System::guard_patt_spline_deriv`]), and
//!    `DCM2_prune_pattern_misc(unknown_list, false)` (its linear pattern branch in the module `pattern_misc`). The
//!    result of `DCM2_spline_cp_ip_pin` is the result of the rule, and the caller does not read it.
//! 6. The local list goes back to `system_dimension_list` (the sequence of the entry), and the destructor of the
//!    bond restorer does `process(true)`.
//!
//! # The measured path (`gdb` in `x2_comsol_pattern`)
//!
//! The function runs 20 times. In the calls 1 to 9, 11, and 14 the two counts are 0. The calls 10, 12, and 15 (the
//! PATTERNED count 10) give the same path, with the creation numbers of their prune:
//!
//! - "d_fixed_ne" is empty. `dimension_list` has 37 d nodes and the local list 30. Each depth is 0 (no depth start
//!   and no dragged node), thus a key is 10 for a COINCIDENT with a line with the flag of
//!   [`System::self_patterned_flags`] and 0 for the others. The transform bias and the pattern master are 0.
//! - The heap gives 14 COINCIDENT d nodes: c10, c21, c151, c16, c12, c13, c17, c15, c19, c18, c14, c276, c277, and
//!   c267 (the last three come from the local list).
//! - For c151 (the point n51 and the line n52, with the pin hub n54), the line is self-pinned. Thus the pinned set of
//!   the point gives the point n53 at the multiplier 1, and `repeat_exists` gives the COINCIDENT c294 of n53 and n52
//!   (which the pin rule made). c294 has no p node, and it gets `prune_with_t_nodes(4, PRUNED)` (the status 14) and
//!   the bit 0x40000 of +296. Then `prune_all(n53, n52)` finds no other hub. The calls 12 and 15 prune c425 and c582
//!   in the same way.
//! - The other ladders find no repeat. `prune_symmetric` finds no symmetry star bond, and `prune_equal_distance`
//!   returns at its type test.
//!
//! In the calls 18 and 20 (the PATTERNED count 12 and one 2D pattern, +84), "d_fixed_ne" has two between-fixed
//! COINCIDENT d nodes, which get the ladder of 0x7e9970 with a second level (`prune_all`), the depths are not 0, and
//! one d node has the pattern master 3. The port stops before these calls, and the pattern master stops by name.
//!
//! # Not ported
//!
//! `DCM2_prune_pattern_misc` (0x7f51d0, with its cases, but for the linear pattern branch of the call with `false` in
//! the module `pattern_misc`) and `DCM2_prune_pattern_loops` (0x7dbd20, with
//! `DCM2_prune_pattern_loop::prune_loops` and `DCM2_2d_pattern_loop`) have no port and no guard. Measured with `gdb`,
//! `prune_pattern_misc` runs 18 times and `prune_pattern_loops` 9 times in `x2_comsol_pattern`, and the two bodies also
//! run in `p4_circular_pattern`, `p4_linear_pattern`, `p4_linear_pattern_numeric`, and `t4_patterns`. In each of these
//! calls they make no constraint, prune nothing, and change no bond. A guard at their entry stops these scenarios
//! where the rules do not act, and a guard at their act sites needs most of their tests.

use std::collections::{BTreeMap, BTreeSet, HashSet};

use dcm_frustum::app::Application;

use crate::model::NodeStatus;
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::numeric::cache::a_dimension;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word (+296): an identity d node
const D_IDENTITY: u32 = 1;
/// The bit 0x20 of +296 (a fixed parameter)
const D_FIXED_PARAMETER: u32 = 0x20;
/// Bit 1 of the d node flag word (+296): `prune_symmetric` puts a repeat with the bit into the hit d nodes with no prune
/// test
const D_SKIP_PRUNE: u32 = 2;
/// The bit 0x40000 of +296 that `prune_pinned_bonds` writes into a pruned repeat (0x84e23b)
const D_PIN_PRUNED: u32 = 0x4_0000;
/// The key that the flag of a self-patterned end adds in the heap of 0x7e9c80
const SELF_PATTERNED_KEY: i32 = 10;
/// The key that an alias parametric end tangent to the line takes from a point-line COINCIDENT (0x7ea04b)
const ALIAS_TANGENT_KEY: i32 = 20;
/// The type bits of the first end that let a d node of the local list go to the tests of its t node d nodes
const TED_TYPE_BITS: u32 = 0xF_047F;
/// The internal type 15, the second type of the store of the point-line test of 0x7e9c80
const TYPE_15: ConstraintKind = ConstraintKind(15);
/// The internal type 40: a star d node of a symmetry star
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);

/// One `DCM2_patt_con_d_heap_object` of the heaps of 0x7e9c80: the d node (+16), its key (+24), its transform bias
/// weight (+40), and the count of its pattern masters (+48). The byte +32 is not read.
#[derive(Debug)]
struct PattConItem {
    /// The d node
    d: Id<DNode>,
    /// The key. The original keeps it as a double and rounds it with `floor(key + 0.5)`, which gives the integer.
    key: i32,
    /// The transform bias weight (`transform_bias_weight`, refer to [`System::transform_bias_weight`])
    bias: f64,
    /// The count of the pattern masters (`n_pattern_master`)
    master: i32,
    /// The index in the heap
    index: i32,
}

impl HeapItem for PattConItem {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// The fields of one `DCM2_repeating_constraint` (0x8e3090) that the port reads: the ladder of one d node.
#[derive(Debug)]
struct Repeating {
    /// The partition of the d node
    p: Id<Partition>,
    /// The d node of the ladder (+32)
    d: Id<DNode>,
    /// Its constraint type (+40)
    kind: ConstraintKind,
    /// Its class number (+44)
    class: i32,
    /// The hit d nodes (`hit_dnodes`, +2160). The constructor puts the d node of the ladder into them.
    hits: HashSet<Id<DNode>>,
    /// The visited pairs of identity classes (+3272), each pair with the lower class first
    visited: BTreeSet<(i32, i32)>,
    /// The byte +3288: 1 from `DCM2_prune_repeated_constraint(d, d, ...)` (0x8e70d0), and the argument a3 of
    /// `DCM2_prune_repeated_constraint(d, stack, a3)` (0x8e72d0). The second side of a symmetric rung
    /// (`other_ladder_side`) uses it as the flag of `self_symmetric`.
    self_symmetry: bool,
    /// The byte +3289 (the argument a4 of `DCM2_prune_repeated_constraint`): `equal_distance_could_imply_equal_radius`
    /// tests the equal radii
    equal_radius_test: bool,
    /// The byte +3290 (the argument a5): `prune_all` calls `prune_equal_distance`
    equal_distance: bool,
    /// The d nodes that `prune_pinned_bonds` pruned, which get the flag of the caller (the argument a3)
    pruned: Vec<Id<DNode>>,
}

/// A `DCM2_constraint_loop` "DCM2_repeating_constraint::prune_symmetric" of the prune of a symmetric repeat
/// (0x8e6530): `add` of the ladder d node and of the repeat, the paths of the two bonds of the repeat, and for each d
/// node of the rung its `add` (the star of a star d node) and its path. The port keeps the d nodes of the calls, with
/// each `add_path` (0x318e10) resolved at the time of the rule.
#[derive(Clone, Debug)]
pub struct RepeatingSymmetricLoop {
    /// The d nodes of the calls, in their sequence
    pub members: Vec<Id<DNode>>,
}

/// The pair of two identity classes with the lower class first. O(1).
fn class_pair(a: i32, b: i32) -> (i32, i32) {
    if a <= b { (a, b) } else { (b, a) }
}

/// The help point test of the loops of 0x7e9970 and 0x7e9c80: the combination (compared as an unsigned value) is 1
/// or less, or 2 thru 4 with the help point class (+280) 0. The bonds of the port have no t node (+80), which also
/// pass the test. O(1).
fn help_points_pass(combination: i32, class: i32) -> bool {
    match u32::try_from(combination) {
        Ok(0 | 1) => true,
        Ok(2..=4) => class == 0,
        _ => false,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_prune_implied_by_pin(unknown_list, fixed_ne, dimension_list, system_dimension_list)` (0x847600) for the
    /// partition `p`. Refer to the module doc. O(d log d + d·L) for d d nodes and L the cost of a ladder.
    ///
    /// # Panics
    ///
    /// As [`Self::bond_restorer_process`], [`Self::pin_prune_fixed_ne`], [`Self::pin_prune_simple_constraints`],
    /// [`Self::guard_patt_spline_deriv`], and the guard of `DCM2_spline_cp_ip_pin` of the module `pins`.
    pub(in crate::system) fn prune_implied_by_pin(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) {
        let data = self.partitions[p].global_data;
        if self.g_lists[self.partitions[p].unknown].is_empty() || data.patterned + data.type_30 == 0 {
            return;
        }
        let _ = self.bond_restorer_process(p, false);
        let mut local = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].system_dimensions);
        local.reverse();
        self.pin_prune_fixed_ne(p, fixed_ne);
        self.pin_prune_simple_constraints(p, &local);
        if data.patterned != 0 || data.relative_transforms != 0 {
            // `DCM2_spline_cp_ip_pin(unknown_list, true)` returns at once with t nodes, and else acts only where the
            // guard of the module `pins` stops.
            if !self.use_t_nodes(p) {
                self.guard_spline_and_conic_pins(p);
            }
            self.guard_patt_spline_deriv(p);
            self.prune_pattern_misc_linear(p);
        }
        let _ = self.bond_restorer_process(p, true);
    }

    /// The bond restorer of `DCM2_prune_symmetry_implied_by_pattern(unknown_list, patterned)` (0x7fb140, decompiled line
    /// 1876 of `prune_overconstrained`): with a PATTERNED count (global data +80) that is not 0 and an unknown list
    /// that is not empty, `process(false)` at the start and `process(true)` at the end ([`Self::bond_restorer_process`]).
    /// The cases of the pattern trees between them have no port: in the measure they do not act (refer to the table of
    /// `prune_rules`). O(n·b³).
    ///
    /// # Panics
    ///
    /// As [`Self::bond_restorer_process`].
    pub(in crate::system) fn symmetry_implied_by_pattern_restorer(&mut self, p: Id<Partition>) {
        if self.partitions[p].global_data.patterned == 0 || self.g_lists[self.partitions[p].unknown].is_empty() {
            return;
        }
        let _ = self.bond_restorer_process(p, false);
        let _ = self.bond_restorer_process(p, true);
    }

    /// `DCM2_bond_restorer::process(prune)` (0x7ef2d0) of the unknown list of `p`. The constructor of the bond
    /// restorer (0x7ef3b0) calls it with `false`, and the destructor (0x7ef3c0) with `true` (`restore`, 0x7ef3f0,
    /// is not called by the users of the port). The result is `true` if a `case_1` acted. O(n·b³).
    ///
    /// For each circle (the types 2 and 12) of the unknown list, from the head, with no flag: the circle and its
    /// identicals get the flag (`set_flag_on_identicals`, [`Self::flag_active_identicals`]), and
    /// [`Self::bond_restorer_case_1`] runs.
    pub(crate) fn bond_restorer_process(&mut self, p: Id<Partition>, prune: bool) -> bool {
        let mut flagged = HashSet::new();
        let mut acted = false;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(self.geometry(g).kind.0, 2 | 12) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            acted |= self.bond_restorer_case_1(g, prune);
        }
        acted
    }

    /// `DCM2_bond_restorer::case_1(g, prune)` (0x7e18b0) of the circle `g`. O(b³).
    ///
    /// It needs a concentric point C of the circle (`concentric_point(false)`). For each active TANGENT bond of the
    /// circle to a line L1, from the top of the stack: the intersection point P of the circle and L1
    /// (`intersection_point`) must have more than two active COINCIDENT bonds. For each line L2 of these bonds, from
    /// the top of the stack, that is perpendicular to L1 (`DCM2_g_node::perpendicular`), the d node D of a COINCIDENT
    /// of C to L2 (`all_coincident_to(C, L2, &D)`, [`Self::all_coincident_d`]) acts by the passive state of its first
    /// bond (+120, +52):
    ///
    /// - With `prune` (the destructor): an active D gets slot 58 (`prune(14)`, [`Self::prune_d_node`]). The result
    ///   `true` of the slot makes the result `true`.
    /// - Else (the constructor): a passive D gets slot 203 (`unprune`, [`Self::unprune_d_node_any`]), and the result
    ///   is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_d_node`] and [`Self::unprune_d_node_any`].
    fn bond_restorer_case_1(&mut self, g: Id<GNode>, prune: bool) -> bool {
        let Some(centre) = self.concentric_point(g, false) else {
            return false;
        };
        let mut acted = false;
        let mut tangents = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
        for h in tangents.into_iter().rev() {
            let line = self.other_node(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let Some((point, _, _)) = self.intersection_point(g, line) else {
                continue;
            };
            let mut coincidents = Vec::new();
            self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut coincidents);
            if coincidents.len() <= 2 {
                continue;
            }
            for c in coincidents.into_iter().rev() {
                let other = self.other_node(c);
                if self.geometry(other).kind != GeometryKind::LINE || !self.perpendicular(other, line) {
                    continue;
                }
                let Some(d) = self.all_coincident_d(centre, other) else {
                    continue;
                };
                let passive = self.bonds[self.d_nodes[d].bonds[0]].passive;
                if prune {
                    if !passive && self.prune_d_node(d, NodeStatus::Pruned) {
                        acted = true;
                    }
                } else if passive {
                    self.unprune_d_node_any(d);
                    acted = true;
                }
            }
        }
        acted
    }

    /// The guard of `DCM2_prune_patt_spline_deriv(unknown_list, global)` (0x7d8650). O(n·b).
    ///
    /// The function walks the active bonds of the type 42 of each pattern node of `unknown_list`, and acts only on a star
    /// whose first end (slot 282) is a spline (the type 5).
    ///
    /// # Panics
    ///
    /// For such a star: task B.4.
    fn guard_patt_spline_deriv(&self, p: Id<Partition>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !self.is_pattern_hub(g) {
                continue;
            }
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                let Some(star) = self.pattern_star_of_d(d).filter(|_| self.d_nodes[d].kind.0 == 42) else {
                    continue;
                };
                assert!(
                    self.geometry(self.gact_node(star)).kind != GeometryKind::SPLINE,
                    "DCM2_prune_patt_spline_deriv (0x7d8650) of a pattern star of a spline comes with task B.4"
                );
            }
        }
    }

    /// `DCM2_prune_simple_constraints(fixed_ne, global)` (0x7e9970) on "d_fixed_ne". O(d·L).
    ///
    /// For each d node of the list from the head with an active first bond: a COINCIDENT with no bit 0 of +296 and a
    /// CONCENTRIC (the type 7) pass the help point test. A COINCIDENT between a point and a line also needs
    /// `DCM2_any_po_li_coincidents_between_unfixed::any_found` on the unknown list of the system (one value for the
    /// call, [`Self::point_line_coincident`]); the other COINCIDENT d nodes and the CONCENTRIC d nodes do not. Then a d
    /// node with no flag of this call gets `DCM2_prune_repeated_constraint(d, d, flag, false, true)`, which gives the
    /// flag to the d nodes that it prunes, and each such d node gets `DCM2_prune_repeated_equal_distance(d, d, false)`.
    ///
    /// Measured with `gdb` in the calls 18 and 20 of `x2_comsol_pattern` (refer to the module doc), where the two
    /// between-fixed COINCIDENT d nodes of a point and a line get the ladder.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_repeated_constraint`].
    fn pin_prune_fixed_ne(&mut self, p: Id<Partition>, fixed_ne: Id<NodeList<DNode>>) {
        let mut any_found: Option<bool> = None;
        let mut flagged = HashSet::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, fixed_ne) {
            let node = &self.d_nodes[d];
            let [h1, h2] = node.bonds;
            if self.bonds[h1].passive {
                continue;
            }
            let candidate = match node.kind.0 {
                6 if node.flags & D_IDENTITY != 0 => false,
                6 | 7 => help_points_pass(self.help_point_combination(d), node.help_point_class),
                _ => false,
            };
            if !candidate {
                continue;
            }
            if node.kind == ConstraintKind::COINCIDENT {
                let types = (
                    self.geometry(self.bonds[h1].g_node).kind.0,
                    self.geometry(self.bonds[h2].g_node).kind.0,
                );
                if matches!(types, (0, 1) | (1, 0)) && !*any_found.get_or_insert_with(|| self.point_line_coincident(p))
                {
                    continue;
                }
            }
            if !flagged.contains(&d) {
                flagged.extend(self.prune_repeated_constraint(d, false, true));
            }
            self.prune_repeated_equal_distance(d);
        }
    }

    /// The flag of the self-patterned nodes of 0x7e9c80 (decompiled lines 123 to 253): each point, line, and circle
    /// (the types 0 thru 2) of `unknown_list` that is self-patterned ([`Self::self_patterned`]) to a pattern node
    /// (the types 16 and 17) of the list gets the flag, with its active identicals (`set_flag_on_identicals`). O(n·k +
    /// b) for k pattern nodes.
    fn self_patterned_flags(&self, unknown: Id<NodeList<GNode>>) -> HashSet<Id<GNode>> {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, unknown);
        let patterns: Vec<_> = nodes.iter().copied().filter(|&g| self.is_pattern_hub(g)).collect();
        let mut flagged = HashSet::new();
        for &g in nodes.iter().rev() {
            if !(0..=2).contains(&self.geometry(g).kind.0) || flagged.contains(&g) {
                continue;
            }
            if patterns.iter().any(|&pattern| self.self_patterned(g, pattern)) {
                self.flag_active_identicals(g, &mut flagged);
            }
        }
        flagged
    }

    /// `DCM2_prune_simple_constraints(unknown_list, dimension_list, local, global)` (0x7e9c80). O(d log d + d·L +
    /// n·b).
    ///
    /// 1. The flag of [`Self::self_patterned_flags`].
    /// 2. For each d node of `dimension_list`, then of `local`, with an active first bond: if its type is a dimension
    ///    or its help point class (+280) is 1, the depth walk ([`Self::set_depth_from_dimensions`] with the flag) from
    ///    the g node of the first bond with the depth 1. If no d node starts a walk, each dragged node of
    ///    `unknown_list` (`being_dragged_directly(false)`) starts one.
    /// 3. The heaps on `patt_con_sort_fn` ([`Self::patt_con_greater`]). From `dimension_list`: the CONCENTRIC (7) and
    ///    the COINCIDENT d nodes with no bit 0 of +296 and an active first bond. The key is the depth of the first end,
    ///    or of the second end if it is less and not 0, with 10 more for an end with the flag. A COINCIDENT of a point
    ///    and a line takes 20 from the key if an active COINCIDENT or type 15 bond of the point goes to an alias
    ///    parametric that is tangent to the line. From `local`: the same types and the internal equal distances, which
    ///    go into a second heap, with the key of the depths with no flag.
    /// 4. `reset_int(unknown_list)`.
    /// 5. Each d node from the first heap, then from the second, with an active first bond and the help point test:
    ///    `DCM2_prune_repeated_constraint(d, d, null, true, false)` and `DCM2_prune_repeated_equal_distance(d, d,
    ///    true)`.
    ///
    /// # Panics
    ///
    /// For a d node of the local list with t node d nodes (the types 73 and 75 thru 77), as
    /// [`Self::guard_n_pattern_master`], and as [`Self::prune_repeated_constraint`].
    fn pin_prune_simple_constraints(&mut self, p: Id<Partition>, local: &[Id<DNode>]) {
        let (unknown, dimensions) = (self.partitions[p].unknown, self.partitions[p].dimensions);
        let flagged = self.self_patterned_flags(unknown);
        let first = nodes_of(&self.d_nodes, &self.d_lists, dimensions);
        let active = |s: &Self, d: Id<DNode>| !s.bonds[s.d_nodes[d].bonds[0]].passive;
        let mut started = false;
        for &d in first.iter().chain(local) {
            if active(self, d) && (a_dimension(self.d_nodes[d].kind) || self.d_nodes[d].help_point_class == 1) {
                let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                self.set_depth_from_dimensions(g, 1, Some(&flagged));
                started = true;
            }
        }
        if !started {
            for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
                if self.being_dragged_directly(g, false) {
                    self.set_depth_from_dimensions(g, 1, Some(&flagged));
                }
            }
        }
        let simple = |s: &Self, d: Id<DNode>| match s.d_nodes[d].kind.0 {
            7 => true,
            6 => s.d_nodes[d].flags & D_IDENTITY == 0,
            _ => false,
        };
        let mut items = Arena::new();
        let (mut heap, mut second) = (Heap::new(), Heap::new());
        for &d in &first {
            if !active(self, d) || !simple(self, d) {
                continue;
            }
            let key = self.patt_con_key(d, &flagged);
            let id = items.insert(self.patt_con_item(p, d, key));
            heap.insert(&mut items, id, |a, b| self.patt_con_greater(a, b));
        }
        for &d in local {
            if !active(self, d) {
                continue;
            }
            let internal = !simple(self, d) && self.an_internal_equal_distance(d);
            if !simple(self, d) && !internal {
                let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
                assert!(
                    self.geometry(g).type_bit & TED_TYPE_BITS == 0 || !matches!(self.d_nodes[d].kind.0, 73 | 75..=77),
                    "the t node d nodes (slots 223 and 238) of a d node of the type {} in DCM2_prune_simple_constraints \
                     (0x7e9c80) come with task B.4",
                    self.d_nodes[d].kind
                );
                continue;
            }
            let h = self.d_nodes[d].bonds[0];
            let (k1, k2) = (
                self.g_nodes[self.bonds[h].g_node].number,
                self.g_nodes[self.other_node(h)].number,
            );
            let key = if k2 == 0 || k2 >= k1 { k1 } else { k2 };
            let id = items.insert(self.patt_con_item(p, d, key));
            let target = if internal { &mut second } else { &mut heap };
            target.insert(&mut items, id, |a, b| self.patt_con_greater(a, b));
        }
        self.reset_int(unknown);
        for target in [&mut heap, &mut second] {
            while let Some(id) = target.remove_root(&mut items, |a, b| self.patt_con_greater(a, b)) {
                let d = items[id].d;
                let node = &self.d_nodes[d];
                if active(self, d) && help_points_pass(self.help_point_combination(d), node.help_point_class) {
                    self.prune_repeated_constraint(d, true, false);
                    self.prune_repeated_equal_distance(d);
                }
            }
        }
    }

    /// The key of a d node of `dimension_list` in 0x7e9c80 (decompiled lines 376 to 455). O(n + b) in the
    /// identicals of the point of a point-line COINCIDENT.
    fn patt_con_key(&self, d: Id<DNode>, flagged: &HashSet<Id<GNode>>) -> i32 {
        let h = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[h].g_node, self.other_node(h));
        let depth = |g: Id<GNode>| self.g_nodes[g].number + if flagged.contains(&g) { SELF_PATTERNED_KEY } else { 0 };
        let (k1, k2) = (depth(g1), depth(g2));
        let mut key = if k2 == 0 || k1 <= k2 { k1 } else { k2 };
        if self.d_nodes[d].kind == ConstraintKind::COINCIDENT {
            let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
            let pair = match (t1, t2) {
                (0, 1) => Some((g1, g2)),
                (1, 0) => Some((g2, g1)),
                _ => None,
            };
            if let Some((point, line)) = pair {
                let mut bonds = Vec::new();
                self.store_active_of_two_kinds(point, [ConstraintKind::COINCIDENT, TYPE_15], None, &mut bonds);
                let tangent = bonds.iter().rev().any(|&b| {
                    let other = self.other_node(b);
                    self.an_alias_parametric(other) && self.tangent_to(other, line)
                });
                if tangent {
                    key -= ALIAS_TANGENT_KEY;
                }
            }
        }
        key
    }

    /// A heap object of 0x7e9c80 for `d` with `key`: the transform bias weight ([`Self::transform_bias_weight`]) and
    /// the pattern master ([`Self::guard_n_pattern_master`]). O(n + b) in the identicals of the ends of `d`.
    fn patt_con_item(&self, p: Id<Partition>, d: Id<DNode>, key: i32) -> PattConItem {
        PattConItem {
            d,
            key,
            bias: self.transform_bias_weight(p, d),
            master: self.guard_n_pattern_master(p, d),
            index: -1,
        }
    }

    /// The static `transform_bias_weight(d)` (0x7c4a40). O(n + b) in the identicals of the ends of `d`.
    ///
    /// The result is 0.0 if the count of the biased nodes (global data +160) is 0. Else the function stacks the
    /// identicals of the first end and then of the second end in one stack (`DCM2_g_node::stack_identicals`, a new
    /// flag for each end, thus a node can occur two times). It reads the stack from its top. The result is the
    /// largest weight of the nodes with a resolving bias of the kind 2 (`DCM2_g_node::resolving_bias`, 0x5f60d0), or
    /// -1.0 if no node has that kind. The first such weight is the start value, and a later weight replaces it only if
    /// `comisd` with `jbe` finds it larger. Thus a NaN replaces nothing.
    fn transform_bias_weight(&self, p: Id<Partition>, d: Id<DNode>) -> f64 {
        if self.partitions[p].global_data.biased == 0 {
            return 0.0;
        }
        let h = self.d_nodes[d].bonds[0];
        let mut stack = self.stack_identicals(self.bonds[h].g_node);
        stack.extend(self.stack_identicals(self.other_node(h)));
        let mut best: Option<f64> = None;
        for &g in stack.iter().rev() {
            let bias = self.bias_of(g);
            if bias.kind.0 != 2 {
                continue;
            }
            if best.is_none_or(|w| bias.weight > w) {
                best = Some(bias.weight);
            }
        }
        best.unwrap_or(-1.0)
    }

    /// The static `n_pattern_master(d)` (0x7c31f0): 0 if the count of the 2D patterns (global data +84) is 0. O(b) in
    /// the bonds of the two ends of `d` and of their identical nodes.
    ///
    /// Else `store_all_bonds(PATT2D_INT)` (0x5ecc80) of the g node of the first bond of `d`, then of the second, onto
    /// one stack. Each bond of the stack counts if the identity class (+144) of the gact node of the star of its d node
    /// (slot 279) is more than 0 and is the class of one of the two ends of that d node.
    fn guard_n_pattern_master(&self, p: Id<Partition>, d: Id<DNode>) -> i32 {
        if self.partitions[p].global_data.patterns == 0 {
            return 0;
        }
        let mut stack = Vec::new();
        for h in self.d_nodes[d].bonds {
            let g = self.bonds[h].g_node;
            self.store_all_bonds_of_kind(g, ConstraintKind::PATT2D_INT, None, &mut stack);
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let count = stack
            .iter()
            .filter(|&&h| {
                let dd = self.bonds[h].d_node;
                let star = self
                    .pattern_2d_star_of_d(dd)
                    .expect("n_pattern_master (0x7c31f0): a PATT2D_INT d node has a 2D pattern star (slot 279)");
                let c = class(self.gact_node(star));
                let [b1, b2] = self.d_nodes[dd].bonds;
                c > 0 && (c == class(self.bonds[b1].g_node) || c == class(self.bonds[b2].g_node))
            })
            .count();
        i32::try_from(count).unwrap_or(i32::MAX)
    }

    /// `patt_con_sort_fn(a, b)` (0x7cc6e0), the comparison of the heaps (`a_greater_than_b`): `true` if `b` must stay
    /// nearer to the root. O(1).
    ///
    /// 1. If the transform bias weights differ by more than the angular resolution (manager globals +96 of the first
    ///    end of `a`, `comisd` with `ja`, thus a NaN difference goes on): `true` if the weight of `b` is more.
    /// 2. If the bit 0x20 of +296 of the two d nodes is different, the result is the bit of `b`.
    /// 3. If the help point classes (+280) are different and only one of them is 1 or 2: `true` if that is the class
    ///    of `b`.
    /// 4. Slot 304 of the ends (`rigid_copy_base`) is null for each node of the port, thus its test gives no result.
    /// 5. If the keys are different: `true` if the key of `a` is 0, else `false` if the key of `b` is 0, and else `true`
    ///    if the key of `a` is more.
    /// 6. If one d node is in `system_dimension_list` (slot 129) and the other is not, `true` for `a` in that list.
    /// 7. If a pattern master count is not 0: `true` if the count of `b` is more.
    /// 8. The object of the partition +3280 is null in the port: slot 141 (`relative_rank`) of the first ends gives 1.
    fn patt_con_greater(&self, a: &PattConItem, b: &PattConItem) -> bool {
        if (a.bias - b.bias).abs() > self.globals.resolutions.angular {
            return b.bias > a.bias;
        }
        let (da, db) = (&self.d_nodes[a.d], &self.d_nodes[b.d]);
        if (da.flags & D_FIXED_PARAMETER == 0) != (db.flags & D_FIXED_PARAMETER == 0) {
            return db.flags & D_FIXED_PARAMETER != 0;
        }
        let help = |c: i32| matches!(c, 1 | 2);
        let (ca, cb) = (da.help_point_class, db.help_point_class);
        if ca != cb && help(ca) != help(cb) {
            return help(cb);
        }
        if a.key != b.key {
            return a.key == 0 || (b.key != 0 && a.key > b.key);
        }
        let (sa, sb) = (self.d_system(a.d), self.d_system(b.d));
        if sa != sb {
            return sa;
        }
        if a.master != 0 || b.master != 0 {
            return b.master > a.master;
        }
        let (ga, gb) = (self.bonds[da.bonds[0]].g_node, self.bonds[db.bonds[0]].g_node);
        self.g_relative_rank(ga, gb) == 1
    }

    /// `DCM2_prune_repeated_constraint(d, d, flag, a4, a5)` (0x8e70d0): the ladder of the pins of `d`. The result is the
    /// d nodes that the ladder pruned (the flag `flag` of the caller). O(L).
    ///
    /// An EQUAL_DISTANCE (13) gives no ladder. Else a `DCM2_repeating_constraint` with `d` in its hit d nodes, and the
    /// pair of the classes of the two ends in the visited pairs. Then `prune_symmetric` (refer to
    /// [`Self::guard_prune_symmetric`]), `prune_equal_distance` if `a5` ([`Self::rc_prune_equal_distance`]), and
    /// `prune_all_pinned` ([`Self::rc_prune_all_pinned`]).
    ///
    /// # Panics
    ///
    /// For the types 73 and 75 thru 77 (`DCM2_ladder_base::propagate_teqd`), and as the parts: task B.4.
    fn prune_repeated_constraint(
        &mut self,
        d: Id<DNode>,
        equal_radius_test: bool,
        equal_distance: bool,
    ) -> Vec<Id<DNode>> {
        self.prune_repeated_constraint_with(d, Some(d), equal_radius_test, equal_distance)
    }

    /// `DCM2_prune_repeated_constraint(d, second, null, a4, a5)` (0x8e70d0): as [`Self::prune_repeated_constraint`],
    /// but the hit d nodes are `second` only (the constructor pushes the second argument, also a d node that is not
    /// `d`), or none for a null `second`. The result is the d nodes that the ladder pruned. O(L).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_repeated_constraint`].
    pub(crate) fn prune_repeated_constraint_with(
        &mut self,
        d: Id<DNode>,
        second: Option<Id<DNode>>,
        equal_radius_test: bool,
        equal_distance: bool,
    ) -> Vec<Id<DNode>> {
        let kind = self.d_nodes[d].kind;
        if kind.0 == 13 {
            return Vec::new();
        }
        assert!(
            !matches!(kind.0, 73 | 75..=77),
            "DCM2_ladder_base::propagate_teqd (0xb2ec80) of DCM2_prune_repeated_constraint (0x8e70d0) comes with task B.4"
        );
        let mut rc = Repeating {
            p: self.partition_of_d(d),
            d,
            kind,
            class: self.class_number(d),
            hits: second.into_iter().collect(),
            visited: BTreeSet::new(),
            self_symmetry: true,
            equal_radius_test,
            equal_distance,
            pruned: Vec::new(),
        };
        let h = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[h].g_node, self.other_node(h));
        rc.visited.insert(self.rc_pair(g1, g2));
        self.rc_prune_symmetric(&mut rc, g1, g2);
        if rc.equal_distance {
            self.rc_prune_equal_distance(&mut rc, g1, g2);
        }
        self.rc_prune_all_pinned(&mut rc, g1, g2, None);
        rc.pruned
    }

    /// `DCM2_prune_repeated_constraint(d, used, false)` (0x8e72d0), from `analyse_symmetry_ladders` of
    /// `DCM2_constrained_to_fixed`: the ladder of the pins of `d`, as [`Self::prune_repeated_constraint`], but the hit d
    /// nodes are the d nodes of `used` (not `d`), and the bytes +3289 and +3290 are 0 (no equal radius test and no
    /// `prune_equal_distance`). O(L).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_repeated_constraint`].
    pub(crate) fn prune_repeated_constraint_of_used(&mut self, d: Id<DNode>, used: &[Id<DNode>]) {
        self.prune_repeated_constraint_of_stack(d, used, false);
    }

    /// `DCM2_prune_repeated_constraint(d, used, a3)` (0x8e72d0): as [`Self::prune_repeated_constraint_of_used`], with
    /// `a3` in the self symmetry byte (+3288, `mov [rsp+0xce8], bl` at 0x8e7367). O(L).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_repeated_constraint`].
    pub(crate) fn prune_repeated_constraint_of_stack(&mut self, d: Id<DNode>, used: &[Id<DNode>], a3: bool) {
        let kind = self.d_nodes[d].kind;
        if kind.0 == 13 {
            return;
        }
        assert!(
            !matches!(kind.0, 73 | 75..=77),
            "DCM2_ladder_base::propagate_teqd (0xb2ec80) of DCM2_prune_repeated_constraint (0x8e72d0) comes with task B.4"
        );
        let mut rc = Repeating {
            p: self.partition_of_d(d),
            d,
            kind,
            class: self.class_number(d),
            hits: used.iter().copied().collect(),
            visited: BTreeSet::new(),
            self_symmetry: a3,
            equal_radius_test: false,
            equal_distance: false,
            pruned: Vec::new(),
        };
        let h = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[h].g_node, self.other_node(h));
        rc.visited.insert(self.rc_pair(g1, g2));
        self.rc_prune_symmetric(&mut rc, g1, g2);
        self.rc_prune_all_pinned(&mut rc, g1, g2, None);
    }

    /// `DCM2_prune_repeated_equal_distance(d, used)` (0x8e62a0), from `analyse_symmetry_ladders`: a new
    /// `DCM2_repeating_constraint` of `d` (`DCM2_ladder_base(d, null)`) whose hit d nodes are the d nodes of `used`,
    /// with no visited pair, and `prune_equal_distance` on the two ends of the first bond of `d`
    /// ([`Self::rc_prune_equal_distance`]). O(L·b²).
    ///
    /// # Panics
    ///
    /// As [`Self::rc_prune_equal_distance`].
    pub(crate) fn prune_repeated_equal_distance_of_used(&mut self, d: Id<DNode>, used: &[Id<DNode>]) {
        self.prune_repeated_equal_distance_with_hits(d, used);
    }

    /// `DCM2_prune_repeated_equal_distance(d, d, a3)` (0x8e63f0) of `DCM2_prune_simple_constraints`: as
    /// [`Self::prune_repeated_equal_distance_of_used`] with `d` as the only hit d node. The byte a3 (+3288) does not
    /// change `prune_equal_distance`. O(L·b²).
    ///
    /// # Panics
    ///
    /// As [`Self::rc_prune_equal_distance`].
    fn prune_repeated_equal_distance(&mut self, d: Id<DNode>) {
        self.prune_repeated_equal_distance_with_hits(d, &[d]);
    }

    /// The `DCM2_repeating_constraint` of `d` with the hit d nodes `hits`, and `prune_equal_distance` on the two ends
    /// of the first bond of `d`. O(L·b²).
    pub(crate) fn prune_repeated_equal_distance_with_hits(&mut self, d: Id<DNode>, hits: &[Id<DNode>]) {
        let mut rc = Repeating {
            p: self.partition_of_d(d),
            d,
            kind: self.d_nodes[d].kind,
            class: self.class_number(d),
            hits: hits.iter().copied().collect(),
            visited: BTreeSet::new(),
            self_symmetry: false,
            equal_radius_test: false,
            equal_distance: true,
            pruned: Vec::new(),
        };
        let h = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[h].g_node, self.other_node(h));
        self.rc_prune_equal_distance(&mut rc, g1, g2);
    }

    /// The pair of the identity classes (+144) of two nodes, with the lower class first. O(1).
    fn rc_pair(&self, a: Id<GNode>, b: Id<GNode>) -> (i32, i32) {
        class_pair(self.g_nodes[a].identity_class, self.g_nodes[b].identity_class)
    }

    /// `DCM2_repeating_constraint::prune_symmetric(a1, a2)` (0x8e6530): the symmetric rungs of the ladder. S1 and S2
    /// are the active symmetry star bonds of `a1` and `a2` (`store_all_active(40)` on the two shared stacks, read from
    /// their tops). O(L) for the rungs of the ladder.
    ///
    /// 1. The first rungs: each star bond of S2, in sequence, whose axis makes `a1` symmetric to itself
    ///    ([`Self::rc_other_ladder_side_ss`]). The sides are `a1` and the star partner of that bond.
    /// 2. The second rungs: for each star bond of S1, the sides are the star partner of that bond and the second
    ///    side of [`Self::rc_other_ladder_side`] with its axis (a bond with no second side is skipped).
    ///
    /// Each rung goes to [`Self::rc_symmetric_rung`].
    fn rc_prune_symmetric(&mut self, rc: &mut Repeating, a1: Id<GNode>, a2: Id<GNode>) {
        let s1 = self.star_stack(a1);
        let s2 = self.star_stack(a2);
        let mut index = 0;
        while let Some((own, star_bond)) = self.rc_other_ladder_side_ss(a1, &s2, &mut index) {
            let side2 = self.star_partner(star_bond);
            let axis = self.star_axis(self.bonds[star_bond].d_node);
            self.rc_symmetric_rung(rc, [a1, a2], [a1, side2], [own, Some(star_bond)], axis);
        }
        for &h in &s1 {
            let axis = self.star_axis(self.bonds[h].d_node);
            let side1 = self.star_partner(h);
            let Some((side2, out)) = self.rc_other_ladder_side(rc, a2, axis, &s2) else {
                continue;
            };
            self.rc_symmetric_rung(rc, [a1, a2], [side1, side2], [Some(h), out], axis);
        }
    }

    /// One rung of [`Self::rc_prune_symmetric`] (LABEL_8, 0x8e66b0 thru 0x8e6a20): the sides `side1` and `side2`
    /// (+407 and +408) and the two bonds of the rung (v66 and v67), whose d nodes are v6 and v7. `axis` (v65) is the
    /// axis (slot 287) of the star bond that gives the rung: the bond of `other_ladder_side_ss`, else the bond of the
    /// first side. O(L) for the next levels.
    ///
    /// 1. A rung whose sides have one positive class, or whose pair of classes is visited, does nothing.
    /// 2. With the byte +3289 and an internal equal distance as the ladder d node: two circles (the types 2 and 12)
    ///    `a2` and `side2` of classes that are not one positive class, with no active EQUAL_RADIUS between them
    ///    (`constrained_directly_to(12, true)`), stop the rung. Then the same test for `a1` and `side1`.
    /// 3. The repeat of the ladder constraint between the sides (`repeat_exists`, which is `constrained_by_type(side1,
    ///    type, side2, class)`) goes into the hit d nodes. A repeat with no bit 1 of +296 and no hit gets the prune
    ///    test first ([`Self::rc_prune_symmetric_repeat`]).
    /// 4. Each d node of the rung that is not of the type 40 goes into the hit d nodes. The pair of the classes of
    ///    the sides becomes visited, then `prune_symmetric`, `prune_equal_distance` with the byte +3290, and
    ///    `prune_all_pinned` on the sides. Then the two d nodes of the rung go out of the hit d nodes (the flag of
    ///    each one is reset, also for the type 40).
    ///
    /// # Panics
    ///
    /// As [`Self::rc_prune_symmetric_repeat`].
    fn rc_symmetric_rung(
        &mut self,
        rc: &mut Repeating,
        [a1, a2]: [Id<GNode>; 2],
        [side1, side2]: [Id<GNode>; 2],
        bonds: [Option<Id<Bond>>; 2],
        axis: Id<GNode>,
    ) {
        let rung = bonds.map(|x| x.map(|h| self.bonds[h].d_node));
        let (c1, c2) = (self.g_nodes[side1].identity_class, self.g_nodes[side2].identity_class);
        if (c1 > 0 && c1 == c2) || rc.visited.contains(&class_pair(c1, c2)) {
            return;
        }
        if rc.equal_radius_test && self.an_internal_equal_distance(rc.d) {
            let circle = |s: &Self, g: Id<GNode>| matches!(s.geometry(g).kind.0, 2 | 12);
            for (end, side) in [(a2, side2), (a1, side1)] {
                let class = self.g_nodes[end].identity_class;
                if circle(self, end)
                    && circle(self, side)
                    && (class <= 0 || class != self.g_nodes[side].identity_class)
                    && self
                        .constrained_directly_to(end, ConstraintKind::EQUAL_RADIUS, side, true)
                        .is_none()
                {
                    return;
                }
            }
        }
        if let Some(h) = self.constrained_by_type(side1, rc.kind, side2, rc.class) {
            let repeat = self.bonds[h].d_node;
            if self.d_nodes[repeat].flags & D_SKIP_PRUNE == 0 && !rc.hits.contains(&repeat) {
                self.rc_prune_symmetric_repeat(rc, h, bonds, [a1, a2], [side1, side2], axis);
            }
            rc.hits.insert(repeat);
        }
        for d in rung.into_iter().flatten() {
            if self.d_nodes[d].kind != SYMMETRY_STAR_D {
                rc.hits.insert(d);
            }
        }
        rc.visited.insert(self.rc_pair(side1, side2));
        self.rc_prune_symmetric(rc, side1, side2);
        if rc.equal_distance {
            self.rc_prune_equal_distance(rc, side1, side2);
        }
        self.rc_prune_all_pinned(rc, side1, side2, None);
        for d in rung.into_iter().flatten() {
            rc.hits.remove(&d);
        }
    }

    /// `DCM2_repeating_constraint::equal_distance_could_imply_tangent(R)` (0x8e2af0, static) of the d node `r`. O(b²)
    /// in the COINCIDENT bonds of the circle and of its centre.
    ///
    /// 1. `r` must be a TANGENT (the type 7) of a circle C (the type 2 or 12) and a line L, in one of the two sequences.
    ///    Else the result is `false`.
    /// 2. The centre P of C (`concentric_point(C, false)`) and an equal distance E of P to C
    ///    (`DCM2_g_node::any_equal_distances(P, C)`, 0x4649b0) must exist. S is the equal size of E: the g node of its
    ///    hes node (slot 76).
    /// 3. The stack Q of the active COINCIDENT bonds of C (`store_all_active(6)`, from the top) to a point that is
    ///    coincident to L (`coincident_to`) must not be empty.
    /// 4. Each active COINCIDENT bond of P (from the top) to a line M: if M is perpendicular to L
    ///    (`DCM2_g_node::perpendicular`), a point of Q that is coincident to M gives `true`. Else an equal distance of M
    ///    to L (`any_equal_distances(M, L)`) whose equal size has the identity class (+144, more than 0) of S gives
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For an equal distance with no equal size (slot 76 of a d node with no hes node).
    fn equal_distance_could_imply_tangent(&self, r: Id<DNode>) -> bool {
        if self.d_nodes[r].kind != ConstraintKind::TANGENT {
            return false;
        }
        let h = self.d_nodes[r].bonds[0];
        let (first, other) = (self.bonds[h].g_node, self.other_node(h));
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let (c, l) = if circle(other) && line(first) {
            (other, first)
        } else if line(other) && circle(first) {
            (first, other)
        } else {
            return false;
        };
        let Some(centre) = self.concentric_point(c, false) else {
            return false;
        };
        let size_of = |e: Id<DNode>| {
            self.equal_size_of_d(e)
                .expect("an equal distance of any_equal_distances (0x4649b0) has its equal size (slot 76)")
        };
        let Some(e) = self.equal_distance_to(centre, c) else {
            return false;
        };
        let size_class = self.g_nodes[size_of(e)].identity_class;
        let points: Vec<Id<GNode>> = self
            .active_stack(c, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|k| self.other_node(k))
            .filter(|&q| self.geometry(q).kind == GeometryKind::POINT && self.coincident_to(q, l))
            .collect();
        if points.is_empty() {
            return false;
        }
        self.active_stack(centre, ConstraintKind::COINCIDENT)
            .into_iter()
            .map(|k| self.other_node(k))
            .filter(|&m| line(m))
            .any(|m| {
                if self.perpendicular(m, l) {
                    return points.iter().any(|&q| self.coincident_to(q, m));
                }
                self.equal_distance_to(m, l).is_some_and(|e2| {
                    let class = self.g_nodes[size_of(e2)].identity_class;
                    class > 0 && class == size_class
                })
            })
    }

    /// The prune test of `prune_symmetric` (0x8e6530, `LABEL_81`, 0x8e6af0 thru 0x8e6e00) for the repeat bond `h` of
    /// a rung with the d nodes `rung`. O(1) plus the prune.
    ///
    /// With L the first bond of the ladder d node (+32 → +120), the repeat d node R gets
    /// `prune_with_t_nodes(4, PRUNED)` (0x407d90) if the three tests give `true`:
    ///
    /// 1. `DCM2_ladder_base::symmetric_help_points(L, h, A)` (0xa9df20, [`Self::symmetric_help_points`]).
    /// 2. `equal_distance_could_imply_tangent(R)` (0x8e2af0, [`Self::equal_distance_could_imply_tangent`]) is
    ///    `false`: it gives `false` at its start for a type that is not 7 (TANGENT).
    /// 3. `DCM2_ladder_base::prune_symmetric_parameters(L, h, d1, d2)` (0xa98690): with no t nodes (`use_t_nodes`
    ///    is `false`), the result is `true` unless bit 5 (0x20) of +296 of R is set, which calls
    ///    `prune_symmetric_pnode` (0xa980c0).
    ///
    /// Then, if `collect_constraint_loops(0)` is `true`, the constraint loop "DCM2_repeating_constraint::prune_symmetric"
    /// (0x8e6c4b thru 0x8e6e00) gets these calls after the prune ([`super::super::plan::PlanState`]):
    ///
    /// 1. `add` of the ladder d node (+32) and of R.
    /// 2. `add_path(side1, g(h), applies_to(h))` and `add_path(side2, g(h'), applies_to(h'))`, with h' the other bond of
    ///    R and g(x) the g node of the bond x. The sides are `sides` (+407 and +408).
    /// 3. For each bond b of the rung (v66, then v67) with the end a (`ends`, the arguments a1 and a2): `add` of its d
    ///    node (a star d node of a rigid star gives the third d node of its star), then `add_path(a, g(b),
    ///    applies_to(b))`.
    /// 4. With the two bonds: `add_path(x, y, 1024)` and `add_path(x, y, 1)`, with x and y the axis (slot 287) of a d
    ///    node of the type 40, else the other end of the bond.
    ///
    /// The paths read the graph after the prune of R ([`Self::equivalence_path`]).
    ///
    /// Measured with `gdb` in the CAD seeds 19942 and 16250 (5 and 3 calls): the ladder d node and the repeat are
    /// COINCIDENT d nodes with the help point class 0 and the flag word +296 0, `symmetric_help_points` gives 1,
    /// `equal_distance_could_imply_tangent` 0, `prune_symmetric_parameters` 1, and each repeat gets the prune.
    ///
    /// Measured with `gdb` in the CAD seed 18310: the original prunes the COINCIDENT d nodes of the application 53 and
    /// 52, from the ladders of the application 8 and 6. The heap of [`Self::pin_prune_simple_constraints`] gives these
    /// ladders first, because the line 50 is self patterned (the key 2 for the two repeats). The line 50 gets the
    /// parallel class of the pattern from the PARALLEL of `DCM2_imply_symmetry_identicals` (the module
    /// `symmetry_identicals`).
    ///
    /// # Panics
    ///
    /// For the paths of the three tests with t nodes, with the help point class 3, for the bit 0x20 of R
    /// (`prune_symmetric_pnode`): task B.4. As [`Self::symmetric_help_points`],
    /// [`Self::equal_distance_could_imply_tangent`], and [`Self::prune_d_node`] for a repeat with a helper object
    /// (+288).
    fn rc_prune_symmetric_repeat(
        &mut self,
        rc: &Repeating,
        h: Id<Bond>,
        bonds: [Option<Id<Bond>>; 2],
        ends: [Id<GNode>; 2],
        sides: [Id<GNode>; 2],
        axis: Id<GNode>,
    ) {
        let repeat = self.bonds[h].d_node;
        let ladder = self.d_nodes[rc.d].bonds[0];
        if !self.symmetric_help_points(rc.p, ladder, h, axis) {
            return;
        }
        if self.equal_distance_could_imply_tangent(repeat) {
            return;
        }
        assert!(
            !self.use_t_nodes(rc.p),
            "prune_symmetric_t_nodes (0xa984e0) of DCM2_ladder_base::prune_symmetric_parameters comes with task B.4"
        );
        assert!(
            self.d_nodes[repeat].flags & D_FIXED_PARAMETER == 0,
            "DCM2_ladder_base::prune_symmetric_pnode (0xa980c0) comes with task B.4"
        );
        // `prune_with_t_nodes` (0x407d90): no act for a d node between fixed geometries (bit 1 of +296), else slot 58
        // (`DCM2_d_node::prune`, 0x4145f0), which calls slot 13 of a helper object (+288).
        if self.d_nodes[repeat].flags & D_SKIP_PRUNE == 0 {
            self.prune_d_node(repeat, NodeStatus::Pruned);
        }
        if !self.collect_constraint_loops(rc.p, 0) {
            return;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
        let mut members = vec![rc.d, repeat];
        let path = |s: &Self, from: Id<GNode>, to: Id<GNode>, comp: GComp| s.equivalence_path(from, to, comp);
        members.extend(path(self, sides[0], self.bonds[h].g_node, self.applies_to(h)));
        members.extend(path(self, sides[1], self.bonds[pair].g_node, self.applies_to(pair)));
        for (end, bond) in ends.into_iter().zip(bonds) {
            let Some(bond) = bond else { continue };
            members.push(self.bonds[bond].d_node);
            members.extend(path(self, end, self.bonds[bond].g_node, self.applies_to(bond)));
        }
        if let [Some(b6), Some(b7)] = bonds {
            // v54 and v53: the axis (slot 287) of a star d node of the type 40, else the other end of the bond.
            let far = |s: &Self, b: Id<Bond>| {
                let d = s.bonds[b].d_node;
                if s.d_nodes[d].kind == SYMMETRY_STAR_D {
                    s.star_axis(d)
                } else {
                    s.other_node(b)
                }
            };
            let (from, to) = (far(self, b6), far(self, b7));
            members.extend(path(self, from, to, GComp::LINE_OFFSET));
            members.extend(path(self, from, to, GComp::DIRECTION));
        }
        self.partitions[rc.p]
            .plan
            .repeating_symmetric_loops
            .push(RepeatingSymmetricLoop { members });
    }

    /// `DCM2_ladder_base::symmetric_help_points(a1, a2, axis)` (0xa9df20) of the ladder bond `a1` and the repeat bond
    /// `a2` in `p`. O(1).
    ///
    /// With c1 and c2 the help point classes (+280, compared as unsigned values) of the d nodes of the two bonds:
    ///
    /// 1. c1 ≠ c2: `true` if `help_point_combination` (0x40af20) of the second d node is 0, else
    ///    [`Self::same_symmetric_hp`] of the two d nodes and `axis`.
    /// 2. Else `true` for c1 0 or 1, and `false` for c1 other than 3.
    /// 3. c1 = 3 with `use_t_nodes`: the compares of the type classes of the t nodes. Without: `false` unless bit 5
    ///    (0x20) of +296 of the first d node is set, then bit 5 of the second d node.
    ///
    /// # Panics
    ///
    /// For the t nodes of the class 3 (task B.4), and as [`Self::same_symmetric_hp`].
    pub(super) fn symmetric_help_points(&self, p: Id<Partition>, a1: Id<Bond>, a2: Id<Bond>, axis: Id<GNode>) -> bool {
        let (d1, d2) = (self.bonds[a1].d_node, self.bonds[a2].d_node);
        let unsigned = |d: Id<DNode>| u32::from_ne_bytes(self.d_nodes[d].help_point_class.to_ne_bytes());
        let c1 = unsigned(d1);
        if c1 != unsigned(d2) {
            if self.help_point_combination(d2) != 0 {
                return self.same_symmetric_hp(d1, d2, axis);
            }
            return true;
        }
        if c1 <= 1 {
            return true;
        }
        if c1 != 3 {
            return false;
        }
        assert!(
            !self.use_t_nodes(p),
            "the t nodes of DCM2_ladder_base::symmetric_help_points (0xa9df20) come with task B.4"
        );
        self.d_nodes[d1].flags & D_FIXED_PARAMETER != 0 && self.d_nodes[d2].flags & D_FIXED_PARAMETER != 0
    }

    /// The circle end of the d node `d` and the g node of its other end (`same_symmetric_hp`, 0xa9dc20): the node of
    /// the first bond (+120) if it is a circle (the types 2 and 12), else the node of the second bond if it is a
    /// circle. `None` if no end is a circle, or if the other end is not a point or a line (the type, compared as an
    /// unsigned value, is more than 1). O(1).
    fn circle_and_simple_end(&self, d: Id<DNode>) -> Option<(Id<GNode>, Id<GNode>)> {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (g0, g1) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let (c, other) = if circle(g0) {
            (g0, g1)
        } else if circle(g1) {
            (g1, g0)
        } else {
            return None;
        };
        let kind = u32::from_ne_bytes(self.geometry(other).kind.0.to_ne_bytes());
        (kind <= 1).then_some((c, other))
    }

    /// `DCM2_ladder_base::same_symmetric_hp(d1, d2, axis)` (0xa9dc20): `true` if the help point of `d2` on its circle
    /// is on the same side as the image of the help point of `d1` about `axis`. O(1).
    ///
    /// 1. `d1` and `d2` must each join a circle (c1, c2) and a point or a line ([`Self::circle_and_simple_end`]), and
    ///    each must have a help point on its circle (slot 16 of the dimension data, `enquire_help_point`). Else the
    ///    result is `false`.
    /// 2. p is the help point of `d2` on c2 (slot 3 with `true`). q is `vector(true)` of a new help point on c2
    ///    whose value is `build_symmetric_hp(c1, c2, axis, d1)` (0xa9d690, [`Self::build_symmetric_hp`]).
    /// 3. With c the centre of c2 (slot 53, `circle_centre(true)`, which is the value of slot 169 for a circle with
    ///    the manager globals byte +146 clear), n is the perpendicular (`operator!`: (y, −x)) of the unit vector of
    ///    p − c. If the other end of `d2` is a line, n is its direction (slot 52 with `true, true`).
    /// 4. a = (p − c) × n and b = (q − c) × n (`operator*`, the cross product). With L the linear resolution
    ///    (manager globals +88), the result is `true` if a and b are the two more than L, or the two less than L.
    fn same_symmetric_hp(&self, d1: Id<DNode>, d2: Id<DNode>, axis: Id<GNode>) -> bool {
        let Some((c1, _)) = self.circle_and_simple_end(d1) else {
            return false;
        };
        let Some((c2, other)) = self.circle_and_simple_end(d2) else {
            return false;
        };
        let ends = |d: Id<DNode>| self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        if self.dimension_vector(d1, c1, ends(d1)).is_none() {
            return false;
        }
        let Some(p) = self.dimension_vector(d2, c2, ends(d2)) else {
            return false;
        };
        let state = self.globals.apply_state;
        let mut hp = crate::model::help_vector::VectorEnd::new(self.geometry(c2).kind)
            .expect("a circle has a help vector (DCM2_help_point)");
        hp.set_value(state, self.build_symmetric_hp(c1, c2, axis, d1));
        let q = hp.vector(state, true);
        let view = self.bond_globals().view;
        let centre = self.bond_geometry(c2).value(&view);
        let u = (p - centre).normalised();
        let mut n = d3u::geom::Vec2::new(u.y, -u.x);
        if self.geometry(other).kind == GeometryKind::LINE {
            n = self.bond_geometry(other).line_direction(&view, true, true);
        }
        let a = (p - centre).cross(n);
        let b = (q - centre).cross(n);
        let l = self.globals.resolutions.linear;
        !((l <= a || l <= b) && (a <= l || b <= l))
    }

    /// `DCM2_repeating_constraint::other_ladder_side_ss(a1, &axis, &h1, &h2, s2, &index)` (0x8e2860): from `index`
    /// of `s2` (from its top), the first star bond of `a2` whose axis (slot 287) makes `a1` symmetric to itself
    /// (`self_symmetric(axis, false)`). The result is the bond of that test and the star bond. `index` gets the index
    /// after the star bond, and does not change if no bond agrees. O(s·b).
    fn rc_other_ladder_side_ss(
        &self,
        a1: Id<GNode>,
        s2: &[Id<Bond>],
        index: &mut usize,
    ) -> Option<(Option<Id<Bond>>, Id<Bond>)> {
        let mut i = *index;
        while let Some(&h) = s2.get(i) {
            i += 1;
            let axis = self.star_axis(self.bonds[h].d_node);
            if let Some(own) = self.ladder_self_symmetric(a1, axis, false) {
                *index = i;
                return Some((own, h));
            }
        }
        None
    }

    /// `DCM2_repeating_constraint::other_ladder_side(a2, axis, &h, s2)` (0x8e2970): the second side of a rung and
    /// the bond of its d node. `a2` itself if it is symmetric to itself about the axis (`self_symmetric` with the
    /// byte +3288, or `false` with "use best code" or option 17801). Else the star partner of the first star bond of
    /// `s2` (from its top) whose axis has the identity class of `axis` (more than 0). O(s·b).
    fn rc_other_ladder_side(
        &self,
        rc: &Repeating,
        a2: Id<GNode>,
        axis: Id<GNode>,
        s2: &[Id<Bond>],
    ) -> Option<(Id<GNode>, Option<Id<Bond>>)> {
        let flag = self.ladder_self_symmetry_flag() && rc.self_symmetry;
        if let Some(out) = self.ladder_self_symmetric(a2, axis, flag) {
            return Some((a2, out));
        }
        let class = self.g_nodes[axis].identity_class;
        s2.iter().find_map(|&h| {
            let c = self.g_nodes[self.star_axis(self.bonds[h].d_node)].identity_class;
            (c > 0 && c == class).then(|| (self.star_partner(h), Some(h)))
        })
    }

    /// `DCM2_repeating_constraint::prune_equal_distance(a1, a2)` (0x8e5dc0): the rungs of the ladder along the
    /// internal equal distances of `a1`. O(L·b²) for the L rungs and the b bonds of their ends.
    ///
    /// 1. The function returns unless `a1` is a line and `a2` is a line or a circle (the types 1, 2, and 12), or `a1` is
    ///    a circle and `a2` is a line. Then the pair of their classes goes into the visited pairs.
    /// 2. For each active DISTANCE bond of `a1` (`store_all_active(0)`, from the top) with an internal equal distance
    ///    d node (`an_internal_equal_distance`) and a partner X that does not have the positive class of `a2`: for each
    ///    active bond of X with the type of the ladder (+40, from the top) to a partner Y that does not have the
    ///    positive class of `a1`, if `equal_distance_with(a1, X, a2, Y)` ([`Self::equal_distance_with`]) and the d
    ///    node D of the bond is not a hit d node:
    ///    - If the pair of the classes of X and Y is a visited pair, the function returns.
    ///    - If D and the d node of the ladder (+32) are both internal equal distances, or both not, D gets slot 58
    ///      (`prune(14)`, [`Self::prg_prune_d_node`]). The original first calls `DCM2_g_node::concentric` for two
    ///      circles, and does not use the result.
    ///    - Then the function on X and Y.
    ///
    /// # Panics
    ///
    /// As [`Self::prg_prune_d_node`] (a d node with a helper object, task B.4).
    fn rc_prune_equal_distance(&mut self, rc: &mut Repeating, a1: Id<GNode>, a2: Id<GNode>) {
        let (t1, t2) = (self.geometry(a1).kind.0, self.geometry(a2).kind.0);
        let types = (t1 == 1 && matches!(t2, 1 | 2 | 12)) || (matches!(t1, 2 | 12) && t2 == 1);
        if !types {
            return;
        }
        rc.visited.insert(self.rc_pair(a1, a2));
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let mut distances = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::DISTANCE, None, &mut distances);
        for &h in distances.iter().rev() {
            if !self.an_internal_equal_distance(self.bonds[h].d_node) {
                continue;
            }
            let x = self.other_node(h);
            if class(self, x) > 0 && class(self, x) == class(self, a2) {
                continue;
            }
            let mut rungs = Vec::new();
            self.store_active_bonds_of_kind(x, rc.kind, None, &mut rungs);
            for &h2 in rungs.iter().rev() {
                let y = self.other_node(h2);
                if class(self, y) > 0 && class(self, y) == class(self, a1) {
                    continue;
                }
                let d = self.bonds[h2].d_node;
                if !self.equal_distance_with(a1, x, a2, y) || rc.hits.contains(&d) {
                    continue;
                }
                if rc.visited.contains(&self.rc_pair(x, y)) {
                    return;
                }
                if self.an_internal_equal_distance(d) == self.an_internal_equal_distance(rc.d) {
                    if self.an_internal_equal_dimension(d) {
                        let _ = self.ed_prune(d);
                    } else {
                        self.prg_prune_d_node(d);
                    }
                }
                self.rc_prune_equal_distance(rc, x, y);
            }
        }
    }

    /// `DCM2_g_node::equal_distance_with(a, b, c, d, null, null)` (0x464c00): `true` if an internal equal distance of
    /// `a` to a node of the class of `b` and one of `c` to a node of the class of `d` have the same equal size class.
    /// O(b1·b2) in the internal equal distances of `a` and `c`.
    ///
    /// S1 and S2 are the active bonds of `a` and `c` with internal equal distances (`store_all_active_equal_dist`).
    /// For each bond of S1 (from the top) whose partner has the positive identity class (+144) of `b`, and each bond
    /// of S2 (from the top) whose partner has the positive class of `d`: the result is `true` if the size classes
    /// (+544) of the equal sizes (slot 77) of the two d nodes are the same.
    ///
    /// # Panics
    ///
    /// For an internal equal distance with no equal size: the original reads a null pointer.
    pub(crate) fn equal_distance_with(&self, a: Id<GNode>, b: Id<GNode>, c: Id<GNode>, d: Id<GNode>) -> bool {
        let (mut s1, mut s2) = (Vec::new(), Vec::new());
        self.store_all_active_equal_dist(a, None, &mut s1);
        if s1.is_empty() {
            return false;
        }
        self.store_all_active_equal_dist(c, None, &mut s2);
        let in_class = |h: Id<Bond>, g: Id<GNode>| {
            let class = self.g_nodes[self.other_node(h)].identity_class;
            class > 0 && class == self.g_nodes[g].identity_class
        };
        let size_class = |h: Id<Bond>| {
            let size = self
                .equal_size_of_d(self.bonds[h].d_node)
                .expect("equal_distance_with (0x464c00) reads the equal size (slot 77) of an internal equal distance");
            self.g_nodes[size]
                .equal_size
                .as_ref()
                .expect("an equal size node has its data")
                .class
        };
        s1.iter().rev().filter(|&&h1| in_class(h1, b)).any(|&h1| {
            s2.iter()
                .rev()
                .any(|&h2| in_class(h2, d) && size_class(h1) == size_class(h2))
        })
    }

    /// `DCM2_repeating_constraint::prune_all_pinned(a1, a2, exclude, flag)` (0x84e980): `prune_pinned` for each hub of
    /// `collect_pins` (0x847010). O(L).
    ///
    /// `collect_pins` takes the pins of `a1` and then of `a2` (`store_all_active(42, 64)`), and from the last pin the
    /// hub of each (slot 289) that is not `exclude` and that it did not see. The result is the hubs from the last.
    fn rc_prune_all_pinned(&mut self, rc: &mut Repeating, a1: Id<GNode>, a2: Id<GNode>, exclude: Option<Id<GNode>>) {
        let mut pins = Vec::new();
        self.pin_bonds(a1, None, &mut pins);
        self.pin_bonds(a2, None, &mut pins);
        let mut seen = HashSet::new();
        let mut hubs = Vec::new();
        for &h in pins.iter().rev() {
            let hub = self.pattern_pin_hub_of_d(
                self.bonds[h].d_node,
                "DCM2_repeating_constraint::prune_all_pinned",
                0x84_e980,
            );
            if hub != exclude
                && let Some(hub) = hub
                && seen.insert(hub)
            {
                hubs.push(hub);
            }
        }
        for &hub in hubs.iter().rev() {
            self.rc_prune_pinned(rc, a1, a2, hub);
        }
    }

    /// `DCM2_repeating_constraint::prune_pinned(a1, a2, hub, flag)` (0x84e870): for each pair of
    /// [`Self::rc_prune_pinned_bonds`] whose classes are not a visited pair, `prune_all` on the pair
    /// ([`Self::rc_prune_all`]). O(L).
    fn rc_prune_pinned(&mut self, rc: &mut Repeating, a1: Id<GNode>, a2: Id<GNode>, hub: Id<GNode>) {
        for (x, y) in self.rc_prune_pinned_bonds(rc, a1, a2, hub) {
            if !rc.visited.contains(&self.rc_pair(x, y)) {
                self.rc_prune_all(rc, x, y, hub);
            }
        }
    }

    /// `DCM2_repeating_constraint::prune_all(a1, a2, hub, flag)` (0x8e6f30): the next level of the ladder. The pair
    /// goes into the visited pairs, then `prune_symmetric`, `prune_equal_distance` with the byte +3290, and
    /// `prune_all_pinned` with the hub `hub` excluded. O(L).
    fn rc_prune_all(&mut self, rc: &mut Repeating, a1: Id<GNode>, a2: Id<GNode>, hub: Id<GNode>) {
        rc.visited.insert(self.rc_pair(a1, a2));
        self.rc_prune_symmetric(rc, a1, a2);
        if rc.equal_distance {
            self.rc_prune_equal_distance(rc, a1, a2);
        }
        self.rc_prune_all_pinned(rc, a1, a2, Some(hub));
    }

    /// `DCM2_repeating_constraint::prune_pinned_bonds(a1, a2, hub, ...)` (0x84db00). The result is the pairs of the
    /// next level, from the last push. O(c·b) for c corresponding pairs.
    ///
    /// For each pair (x, y) of `find_corresponding_members` from the last ([`Self::rc_find_corresponding_members`]),
    /// with classes that are not one positive class: if the pair is not visited, the pair goes to the result, and
    /// before that the repeat of the ladder constraint between x and y (`repeat_exists`, which is
    /// `constrained_by_type(x, type, y, class)`) can get a prune. A repeat that is not a hit d node, with the same help
    /// points as the ladder d node (`DCM2_d_node_util::same_help_points`), no bit 0x20 of +296, a type that is not 17
    /// or 72, no p node, and consistent t nodes (no t node in the port) gets `prune_with_t_nodes(4, PRUNED)` and the
    /// bit 0x40000. Each repeat goes into the hit d nodes.
    ///
    /// A pair with `equal_distance_could_imply_equal_radius` ([`Self::equal_distance_could_imply_equal_radius`]) of
    /// (`a2`, y), then of (`a1`, x), is skipped: no repeat test and no push.
    ///
    /// # Panics
    ///
    /// For a repeat with p nodes (`find_pnodes`), and with t nodes: task B.4. As [`Self::prune_d_node`] for a repeat
    /// with a helper object (+288).
    fn rc_prune_pinned_bonds(
        &mut self,
        rc: &mut Repeating,
        a1: Id<GNode>,
        a2: Id<GNode>,
        hub: Id<GNode>,
    ) -> Vec<(Id<GNode>, Id<GNode>)> {
        let (mut xs, mut ys) = self.rc_find_corresponding_members(a1, a2, hub);
        let mut next = Vec::new();
        while let Some(x) = xs.pop() {
            let Some(y) = ys.pop() else {
                break;
            };
            let (cx, cy) = (self.g_nodes[x].identity_class, self.g_nodes[y].identity_class);
            if (cx > 0 && cx == cy) || rc.visited.contains(&class_pair(cx, cy)) {
                continue;
            }
            if self.equal_distance_could_imply_equal_radius(rc, a2, y)
                || self.equal_distance_could_imply_equal_radius(rc, a1, x)
            {
                continue;
            }
            if let Some(h) = self.constrained_by_type(x, rc.kind, y, rc.class) {
                let repeat = self.bonds[h].d_node;
                if !rc.hits.contains(&repeat) {
                    self.rc_prune_repeat(rc, repeat);
                }
                rc.hits.insert(repeat);
            }
            next.push((x, y));
        }
        next.reverse();
        next
    }

    /// `DCM2_repeating_constraint::equal_distance_could_imply_equal_radius(a, b)` (0x8e2ff0). O(b) in the bonds of
    /// `a`.
    ///
    /// The result is `false` without the byte +3289 (the equal radius test), for a ladder d node that is not an
    /// internal equal distance, and unless `a` and `b` are circles (the types 2 and 12) with classes that are not one
    /// positive class. For two such circles, the result is `true` if no active EQUAL_RADIUS joins them
    /// (`constrained_directly_to(a, EQUAL_RADIUS, b, true)` gives null).
    fn equal_distance_could_imply_equal_radius(&self, rc: &Repeating, a: Id<GNode>, b: Id<GNode>) -> bool {
        if !rc.equal_radius_test || !self.an_internal_equal_distance(rc.d) {
            return false;
        }
        let circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 2 | 12);
        let (ca, cb) = (self.g_nodes[a].identity_class, self.g_nodes[b].identity_class);
        circle(a)
            && circle(b)
            && (ca <= 0 || ca != cb)
            && self
                .constrained_directly_to(a, ConstraintKind::EQUAL_RADIUS, b, true)
                .is_none()
    }

    /// The prune of a repeat that is not a hit d node in `prune_pinned_bonds` (0x84dd80 thru 0x84e23b). O(1).
    fn rc_prune_repeat(&mut self, rc: &mut Repeating, repeat: Id<DNode>) {
        if !self.same_help_points(rc.d, repeat)
            || self.d_nodes[repeat].flags & D_FIXED_PARAMETER != 0
            || matches!(self.d_nodes[repeat].kind.0, 17 | 72)
        {
            return;
        }
        assert!(
            self.find_pnodes(repeat).iter().all(Option::is_none),
            "the p nodes of a repeat in DCM2_repeating_constraint::prune_pinned_bonds (0x84db00) come with task B.4"
        );
        // `t_nodes_consistent` (0x846f70) reads the t nodes (+80) of the two bonds of the d node of the ladder (+32). With
        // the two null, the result is 1 with no change, also with `use_t_nodes`.
        let t_node_of_d = self.d_nodes[rc.d].bonds.iter().any(|&h| self.bonds[h].t_node.is_some());
        assert!(
            !t_node_of_d,
            "t_nodes_consistent (0x846f70) of DCM2_repeating_constraint::prune_pinned_bonds with a t node comes with \
             task B.4"
        );
        // `prune_with_t_nodes` (0x407d90) calls slot 58: an internal distance prunes through its handler (+288).
        rc.pruned.push(repeat);
        self.prune_with_t_nodes(repeat, NodeStatus::Pruned);
        self.d_nodes[repeat].flags |= D_PIN_PRUNED;
    }

    /// `DCM2_repeating_constraint::find_corresponding_members(a1, a2, hub, s1, s2)` (0x84cfb0): the two stacks of the
    /// pairs of corresponding members, in the sequence of the pushes. O(c log c + n·b).
    ///
    /// - If `a1` is self-pinned to the hub ([`Self::self_pinned`]): `a1` with each pinned node of `a2`
    ///   ([`Self::rc_collect_pinned_nodes`], from the last).
    /// - Else, if `a2` is self-pinned: each pinned node of `a1` (from the last) with `a2`.
    /// - Else, for a linear pattern hub: the pinned nodes of `a2` (from the last) go into a map by their multiplier,
    ///   and a later node replaces an earlier one. Each pinned node of `a1` (from the last) whose multiplier is in the
    ///   map gives a pair with the node of the map.
    /// - Else, for a hub that is not of the types 16 and 26 (a circular pattern, for example), with N1 the pinned nodes
    ///   of `a1` and N2 those of `a2`, each read from the last: if N2 has fewer nodes than N1, each node x of N1 with
    ///   each node y of N2 gives the pair (x, y) if slot 367 (`equal_multipliers(m(x), m(y), false)`) is `true`. Else
    ///   each y of N2 with each x of N1 gives the pair (x, y) for `equal_multipliers(m(y), m(x), false)`.
    ///
    /// # Panics
    ///
    /// For the third case with a relative transform hub (the type 26, the map of the linear pattern): task B.4.
    fn rc_find_corresponding_members(
        &self,
        a1: Id<GNode>,
        a2: Id<GNode>,
        hub: Id<GNode>,
    ) -> (Vec<Id<GNode>>, Vec<Id<GNode>>) {
        let (mut xs, mut ys) = (Vec::new(), Vec::new());
        if self.self_pinned(a1, hub) {
            for &(n, _) in self.rc_collect_pinned_nodes(a2, hub).iter().rev() {
                xs.push(a1);
                ys.push(n);
            }
        } else if self.self_pinned(a2, hub) {
            for &(n, _) in self.rc_collect_pinned_nodes(a1, hub).iter().rev() {
                xs.push(n);
                ys.push(a2);
            }
        } else {
            let first = self.rc_collect_pinned_nodes(a1, hub);
            let second = self.rc_collect_pinned_nodes(a2, hub);
            let kind = self.geometry(hub).kind;
            if kind != GeometryKind::LINEAR_PATTERN && kind != GeometryKind::RELATIVE_TRANSFORM {
                // The decompiled lines 287 thru 376: the loop pops the larger stack and reads the other one from its
                // top for each popped node. The counts compare as 32-bit values.
                if second.len() < first.len() {
                    for &(x, mx) in first.iter().rev() {
                        for &(y, my) in second.iter().rev() {
                            if self.equal_multipliers(hub, mx, my) {
                                xs.push(x);
                                ys.push(y);
                            }
                        }
                    }
                } else {
                    for &(y, my) in second.iter().rev() {
                        for &(x, mx) in first.iter().rev() {
                            if self.equal_multipliers(hub, my, mx) {
                                ys.push(y);
                                xs.push(x);
                            }
                        }
                    }
                }
                return (xs, ys);
            }
            assert!(
                kind == GeometryKind::LINEAR_PATTERN,
                "find_corresponding_members (0x84cfb0) with a relative transform hub comes with task B.4"
            );
            let mut map = BTreeMap::new();
            for &(n, m) in second.iter().rev() {
                map.insert(m, n);
            }
            for &(n, m) in first.iter().rev() {
                if let Some(&y) = map.get(&m) {
                    xs.push(n);
                    ys.push(y);
                }
            }
        }
        (xs, ys)
    }

    /// `DCM2_repeating_constraint::collect_pinned_nodes(g, hub, nodes, multipliers)` (0x84cde0): with a new flag, the
    /// nodes of [`Self::rc_collect_pinned_set`] from the last, with their multipliers, except a multiplier that is
    /// equal to 0 (slot 367, `equal_multipliers(m, 0, false)`). The result is in the sequence of the pushes. O(n·b).
    fn rc_collect_pinned_nodes(&self, g: Id<GNode>, hub: Id<GNode>) -> Vec<(Id<GNode>, i32)> {
        let mut flag = HashSet::new();
        let set = self.rc_collect_pinned_set(g, hub, &mut flag);
        set.into_iter()
            .rev()
            .filter(|&(_, m)| !self.equal_multipliers(hub, m, 0))
            .collect()
    }

    /// `DCM2_repeating_constraint::collect_pinned_set(g, hub, flag, nodes, multipliers)` (0x848fc0): the nodes that
    /// the pins of the hub and the identity d nodes connect to `g`, with their multipliers relative to `g`, in the
    /// sequence of the pushes. O(n·b).
    ///
    /// `g` gets the flag, and a stack of (node, multiplier, base) starts with (`g`, 0, 0). For each node from the top
    /// of the stack: a node with a multiplier that is not its base goes to the result, and
    /// [`Self::rc_collect_pin_neighbours`] gives the next nodes, which go onto the stack in the opposite sequence (thus
    /// the first neighbour comes next).
    ///
    /// A circular pattern hub (the type 17) with an even count n (+540 of `circular_pattern_node`, slot 138) has the
    /// half count n / 2, else the half count is −1. With a half count, a line X of the stack with the multiplier m and
    /// the base b also goes to the result with the multiplier m + n / 2 if `relative_multiplier(m + n / 2, b)` (slot
    /// 368 of the hub) is not 0 and X has an active COINCIDENT to the concentric point of the reference of the pattern
    /// (`concentric_point(pattern_reference, false)` and `coincident_to(X, centre, null, null)`, 0x5f2150). Thus a line
    /// through the centre counts for its half turn too. The half count also goes to
    /// [`Self::rc_collect_pin_neighbours`].
    fn rc_collect_pinned_set(
        &self,
        g: Id<GNode>,
        hub: Id<GNode>,
        flag: &mut HashSet<Id<GNode>>,
    ) -> Vec<(Id<GNode>, i32)> {
        if !flag.insert(g) {
            return Vec::new();
        }
        let half = (self.geometry(hub).kind == GeometryKind::CIRCULAR_PATTERN)
            .then(|| self.g_nodes[hub].pattern.as_ref().map_or(0, |data| data.int_540))
            .filter(|&n| n != 0 && n & 1 == 0)
            .map(|n| n / 2);
        let mut stack = vec![(g, 0, 0)];
        let mut out = Vec::new();
        while let Some((x, m, base)) = stack.pop() {
            if base != m {
                out.push((x, m));
            }
            if let Some(half) = half
                && self.geometry(x).kind == GeometryKind::LINE
            {
                let turned = half.wrapping_add(m);
                if self.relative_multiplier(hub, turned, base) != 0
                    && let Some(centre) = self.concentric_point(self.pattern_reference(hub), false)
                    && self.coincident_to(x, centre)
                {
                    out.push((x, turned));
                }
            }
            let neighbours = self.rc_collect_pin_neighbours(x, hub, m, half, flag);
            stack.extend(neighbours.into_iter().rev());
        }
        out
    }

    /// `DCM2_repeating_constraint::collect_pin_neighbours(g, hub, m, half, flag, ...)` (0x848710): the next nodes of
    /// `g`, each with its multiplier and the base `m`, in the sequence of the pushes. `half` is the half count of a
    /// circular hub, or `None` for −1. O(b) in the bonds of `g`, plus the searches of `pinned_to`.
    ///
    /// For each active bond of `g` (the first +16 bonds of the list +168, [`Self::active_bonds`]), from the head:
    ///
    /// - An identity d node to a node with no flag: if `g` is self-pinned to the hub, nothing. Else the other node gets
    ///   the flag. With a half count, if the node of `pinned_to(g, hub, half)` (0x846120) has the identity class of
    ///   `g` (+144, more than 0), the multiplier is `m` plus the half count. Else it is `m`.
    /// - Else a pin (the types 42, 64, and 65) of the hub (slot 289) whose partner (`star_partner`) has no flag: the
    ///   partner gets the flag, with the multiplier `m` plus the pin multiplier (slot 294) of `g` and the partner.
    fn rc_collect_pin_neighbours(
        &self,
        g: Id<GNode>,
        hub: Id<GNode>,
        m: i32,
        half: Option<i32>,
        flag: &mut HashSet<Id<GNode>>,
    ) -> Vec<(Id<GNode>, i32, i32)> {
        let mut out = Vec::new();
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 && !flag.contains(&other) {
                if !self.self_pinned(g, hub) {
                    flag.insert(other);
                    let class = self.g_nodes[g].identity_class;
                    // A circular hub is a pattern hub, thus `pinned_to` is `patterned_to` (0x7bf040).
                    let turned = half.filter(|&n| {
                        self.patterned_to_node(g, hub, n)
                            .is_some_and(|x| class > 0 && self.g_nodes[x].identity_class == class)
                    });
                    out.push((other, m.wrapping_add(turned.unwrap_or(0)), m));
                }
                continue;
            }
            let caller = "DCM2_repeating_constraint::collect_pin_neighbours";
            if !matches!(self.d_nodes[d].kind.0, 42 | 64 | 65)
                || self.pattern_pin_hub_of_d(d, caller, 0x84_8710) != Some(hub)
            {
                continue;
            }
            let Some(partner) = self.pin_partner(h).filter(|x| !flag.contains(x)) else {
                continue;
            };
            let step = self.pin_multiplier(d, g, partner);
            flag.insert(partner);
            out.push((partner, m.wrapping_add(step), m));
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of the pin ladder of the module `pins`: the line 1 with a linear pattern, the points 2 and 3, the
    /// line 4 parallel to the pattern, the PATTERNED d node 20 of the points 2 and 3 with the multiplier 2, and the
    /// COINCIDENT 30 of the point 2 and the line 4. The result is the system, the g nodes (the pattern last), and
    /// the COINCIDENT.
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
        s.partitions[s.main].global_data.patterned = 1;
        let unknown = s.partitions[s.main].unknown;
        for &x in &g {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, x, Some(unknown), None);
        }
        (s, g, coincident)
    }

    /// The pin rule makes the COINCIDENT of the patterned point and the line, as c294 of `x2_comsol_pattern`. Then the
    /// ladder of the first COINCIDENT in the pin prune finds that repeat, and prunes it with the bit 0x40000.
    #[test]
    fn the_pin_prune_makes_the_implied_coincident_passive() {
        let (mut s, g, coincident) = ladder_model();
        let p = s.main;
        let (dimensions, system) = (s.partitions[p].dimensions, s.partitions[p].system_dimensions);
        let mut flagged = HashSet::new();
        assert!(s.imply_simple_constraints(p, dimensions, &mut flagged));
        let repeat = nodes_of(&s.d_nodes, &s.d_lists, system)[0];
        assert_eq!(s.d_nodes[repeat].bonds.map(|h| s.bonds[h].g_node), [g[2], g[3]]);
        let fixed_ne = s.temporary_d_list(p);
        s.prune_implied_by_pin(p, fixed_ne);
        let node = &s.d_nodes[repeat];
        assert!(node.s_status.contains(&(NodeStatus::Pruned as i32)), "the status 14");
        assert_eq!(node.flags, D_PIN_PRUNED);
        assert!(node.bonds.iter().all(|&h| s.bonds[h].passive));
        assert!(
            s.d_nodes[coincident].bonds.iter().all(|&h| !s.bonds[h].passive),
            "the d node of the ladder is a hit d node, and stays active"
        );
    }

    /// `prune_equal_distance` of two lines puts their pair into the visited pairs, and with no internal equal distance
    /// it prunes nothing. A point and a line give no pair.
    #[test]
    fn the_equal_distance_prune_of_two_lines_with_no_equal_distance_only_visits_the_pair() {
        let (mut s, g, coincident) = ladder_model();
        let mut rc = Repeating {
            p: s.main,
            d: coincident,
            kind: ConstraintKind::COINCIDENT,
            class: 0,
            hits: HashSet::from([coincident]),
            visited: BTreeSet::new(),
            self_symmetry: false,
            equal_radius_test: false,
            equal_distance: true,
            pruned: Vec::new(),
        };
        s.rc_prune_equal_distance(&mut rc, g[1], g[3]);
        assert!(rc.visited.is_empty(), "a point and a line");
        s.rc_prune_equal_distance(&mut rc, g[3], g[0]);
        assert_eq!(rc.visited, BTreeSet::from([(1, 4)]));
        assert!(!s.equal_distance_with(g[3], g[0], g[0], g[3]));
        assert!(s.d_nodes[coincident].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    /// With the PATTERNED count 0 and no relative transform, the rule returns at once.
    #[test]
    fn the_pin_prune_returns_with_no_pattern_count() {
        let (mut s, _, _) = ladder_model();
        let p = s.main;
        let (dimensions, system) = (s.partitions[p].dimensions, s.partitions[p].system_dimensions);
        let mut flagged = HashSet::new();
        assert!(s.imply_simple_constraints(p, dimensions, &mut flagged));
        s.partitions[p].global_data.patterned = 0;
        let fixed_ne = s.temporary_d_list(p);
        s.prune_implied_by_pin(p, fixed_ne);
        let repeat = nodes_of(&s.d_nodes, &s.d_lists, system)[0];
        assert!(s.d_nodes[repeat].bonds.iter().all(|&h| !s.bonds[h].passive));
    }

    /// The pinned set of the point 2 is the point 3 at the multiplier 2, and the pinned set of the line 4 (which is
    /// self-pinned) is empty.
    #[test]
    fn the_pinned_set_follows_the_pins_of_the_hub() {
        let (s, g, _) = ladder_model();
        let hub = g[4];
        assert_eq!(s.rc_collect_pinned_nodes(g[1], hub), [(g[2], 2)]);
        assert_eq!(s.rc_collect_pinned_nodes(g[2], hub), [(g[1], -2)]);
        assert!(s.self_pinned(g[3], hub));
        let (xs, ys) = s.rc_find_corresponding_members(g[1], g[3], hub);
        assert_eq!((xs, ys), (vec![g[2]], vec![g[3]]));
    }
}
