//! `DCM2_simplify_2d_patterns(unknown_list, system_dimension_list, patterned, global data)` (0x7df3d0): the rule of
//! `prune_overconstrained` (0x644410, decompiled line 1267) for the closed loops of linear patterns (task B.4).
//!
//! A closed loop is a rectangle of pattern stars: the stars of the pattern node P (the side 0), of a pattern node
//! perpendicular to P (the side 2), of a pattern node parallel to P (the side 1), and of a second perpendicular pattern
//! node (the side 3), back to an identical of the start. `DCM2_closed_2d_pattern::collect_loop` (0x7de640) looks for
//! such a loop from the gact of each star of P.
//!
//! Measured with `gdb` in `x2_comsol_pattern` and in the 58 CAD seeds of the generator that stopped at this rule
//! (size 30, the seeds 814 to 19944): 597 calls, 265 with more than 2 PATTERNED constraints, 555 direct calls of
//! `collect_loop` in each of the two walks, 224 identity recursions, and 10 star recursions. Each call gives 0.
//!
//! - Each direct call starts at the recursion budget 400000 (the system +2672). The deepest call has the budget 399784.
//! - In the CAD seeds, each other pattern node of a star has a value (slot 370), thus `collect_loop` takes no star.
//! - In `x2_comsol_pattern`, 20 stars have a pattern node with no value. 10 of them have the flag already. The other 10
//!   have P as their pattern node (the side 0, with no turn), and a star partner with a positive identity class that is
//!   not the class of the start. Thus `collect_loop` continues at the partner, and the closing test never occurs.
//!
//! The port has only these paths. Each other branch of the two functions stops with a named panic.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, GNode};
use super::super::pattern_star::PATTERN_STAR_D;
use super::super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The recursion budget of the system (+2672) at each direct call of `collect_loop`, measured with `gdb`. The partition
/// constructor (0x63f3eb) writes 400000, and each recursive function gives back its part at its exit.
const RECURSION_BUDGET: i32 = 400_000;
/// The part of [`RECURSION_BUDGET`] that one level of `collect_loop` uses (`lea edx, [rax-6Ch]` at 0x7de6a3).
const LEVEL_COST: i32 = 108;

/// The two subclasses of `DCM2_closed_2d_pattern` that the two walks of the rule make.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LoopKind {
    /// `DCM2_closed_2d_identicals` (vtable 0xd985f0): the first walk, which calls `replace` (0x7def00) for a loop
    Identicals,
    /// `DCM2_closed_2d_parallels` (vtable 0xd98618): the second walk, which calls `handle_loop` (0x7df2e0)
    Parallels,
}

/// The parts of a `DCM2_closed_2d_pattern` on the stack of the rule that the paths of the port read. The rule makes
/// one for each linear pattern node of each walk.
///
/// The original also has the reference of P (+16), the patterns of the four sides (+1112), their multiplier sums
/// (+1144), and the stop byte of the recursion budget (+1160). Only the branches that stop by name read them.
#[derive(Debug)]
struct ClosedLoop {
    /// The class of the object (its vtable)
    kind: LoopKind,
    /// The pattern node P of the walk: the side 0 (+1112). Each direct call starts with it.
    pattern: Id<GNode>,
    /// The start of the direct call (+8): the gact of the star
    start: Id<GNode>,
    /// The nodes with the flag of the object (`DCM2_flag` at +24): the g nodes and the stars that the direct calls of
    /// P took. The rule makes the flags free after the last direct call of P.
    flagged: HashSet<Id<GNode>>,
}

impl<F: Application> System<F> {
    /// `DCM2_simplify_2d_patterns(unknown_list, system_dimension_list, patterned, global data)` (0x7df3d0). The result
    /// is `true` if a loop makes a change. O(p·(n + b)) for the p linear pattern nodes of `unknown_list` and the n nodes
    /// and b bonds that their walks get to.
    ///
    /// The original returns 0 at once if the count of the PATTERNED constraints (global data +80, the third argument
    /// from `mov edx, [r15+50h]` at 0x645b78) is 2 or less. Else it does two walks of `unknown_list` from the head. Each
    /// walk takes each linear pattern node P (the geometry type 16) one time, with a new [`ClosedLoop`]: the first walk
    /// with `DCM2_closed_2d_identicals`, the second with `DCM2_closed_2d_parallels`.
    ///
    /// For P, `store_all_active(42, stack, null)` (0x5ea880) pushes the active bonds of the type 42 in the sequence of
    /// the list, and the walk pops them from the top. For each bond, `DCM2_h_node::pattern_star` gives the star, and
    /// `collect_loop` starts at its gact ([`Self::collect_closed_loop`]).
    ///
    /// # Panics
    ///
    /// - For a star of P with the flag of the object (the skip at 0x7df6a2): task B.4.
    /// - For a closed loop: `DCM2_closed_2d_pattern::replace` (0x7def00) in the first walk, and
    ///   `DCM2_closed_2d_parallels::handle_loop` (0x7df2e0) in the second walk (task B.4).
    /// - At the panics of [`Self::collect_closed_loop`].
    pub(crate) fn simplify_2d_patterns(&self, p: Id<Partition>) -> bool {
        let partition = &self.partitions[p];
        if partition.global_data.patterned <= 2 {
            return false;
        }
        let patterns: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, partition.unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).kind == GeometryKind::LINEAR_PATTERN)
            .collect();
        for kind in [LoopKind::Identicals, LoopKind::Parallels] {
            for &pattern in &patterns {
                self.closed_loops_of_pattern(kind, pattern);
            }
        }
        false
    }

    /// The walk of the rule for one linear pattern node `pattern` (0x7df5d0 thru 0x7df780 for the first walk). O(n + b)
    /// for the n nodes and b bonds that the walk gets to.
    ///
    /// # Panics
    ///
    /// As [`Self::simplify_2d_patterns`].
    fn closed_loops_of_pattern(&self, kind: LoopKind, pattern: Id<GNode>) {
        let mut lp = ClosedLoop {
            kind,
            pattern,
            start: pattern,
            flagged: HashSet::new(),
        };
        let mut stack: Vec<Id<Bond>> = Vec::new();
        self.store_active_bonds_of_kind(pattern, PATTERN_STAR_D, None, &mut stack);
        while let Some(h) = stack.pop() {
            let star = self.bond_pattern_star(h);
            assert!(
                !lp.flagged.contains(&star),
                "the skip of a pattern star with the flag in DCM2_simplify_2d_patterns (0x7df6a2) comes with task B.4"
            );
            let start = self.gact_node(star);
            lp.start = start;
            if self.collect_closed_loop(&mut lp, start, None, 0) {
                match lp.kind {
                    LoopKind::Identicals => panic!(
                        "DCM2_closed_2d_pattern::replace (0x7def00) of DCM2_simplify_2d_patterns comes with task B.4"
                    ),
                    LoopKind::Parallels => panic!(
                        "DCM2_closed_2d_parallels::handle_loop (0x7df2e0) of DCM2_simplify_2d_patterns comes with task \
                         B.4"
                    ),
                }
            }
        }
    }

    /// `DCM2_closed_2d_pattern::collect_loop(g, arrival, patterns, sums, side 0)` (0x7de640) at the recursion level
    /// `depth` (0 for a direct call). The result is `true` for a closed loop. O(n + b) for the n nodes and b bonds that
    /// the walk gets to.
    ///
    /// 1. `g` gets the flag of the object, and the level takes 108 from the recursion budget of the system.
    /// 2. For each active bond h of `g` (the first bonds of the full bond list +168, as many as its active count +16):
    ///    - If h is not `arrival` and is an identity bond (bit 0 of d +296), the walk continues at the other node, with
    ///      the pair of h as its arrival.
    ///    - Then, for a d node of the type 42: the pattern node Q of h (`DCM2_h_node::pattern_node`) must have no value
    ///      (slot 370, `value_dimensioned(null)`), and the star of h must have no flag. The star gets the flag. With Q
    ///      = P (the side 0 with no turn), the partner of the star (`DCM2_h_node::star_partner`) must not be in the
    ///      identity class (+144) of the start. Then the walk continues at the partner, with the pair of h (the bond on
    ///      the star) as its arrival.
    ///
    /// The original also calls slot 293 (`pattern_multiplier`) for the sum of the side 0. Only the closing test reads
    /// the sums.
    ///
    /// # Panics
    ///
    /// For each branch that no measured call takes (task B.4):
    ///
    /// - `g` has the flag of the object (the return at 0x7de66a).
    /// - The recursion budget becomes negative (0x7dea00).
    /// - Q is not a linear pattern node (0x7de781).
    /// - Q is not P: the turn of the loop with `valid_col` (0x7dec39).
    /// - The partner has an identity class of 0 or less (0x7de928).
    /// - The partner is in the identity class of the start: the closing test (0x7dec73).
    fn collect_closed_loop(&self, lp: &mut ClosedLoop, g: Id<GNode>, arrival: Option<Id<Bond>>, depth: i32) -> bool {
        assert!(
            !lp.flagged.contains(&g),
            "the return of DCM2_closed_2d_pattern::collect_loop (0x7de66a) at a node with the flag comes with task B.4"
        );
        assert!(
            RECURSION_BUDGET - (depth + 1) * LEVEL_COST >= 0,
            "the stop of DCM2_closed_2d_pattern::collect_loop (0x7dea00) at the recursion budget comes with task B.4"
        );
        lp.flagged.insert(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if Some(h) != arrival && self.d_nodes[d].flags & D_IDENTITY != 0 {
                let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                if self.collect_closed_loop(lp, self.bonds[pair].g_node, Some(pair), depth + 1) {
                    return true;
                }
            }
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let other = self
                .bond_pattern_node(h)
                .expect("a bond of the type 42 has a pattern node");
            assert!(
                self.geometry(other).kind == GeometryKind::LINEAR_PATTERN,
                "a star of a circular pattern in DCM2_closed_2d_pattern::collect_loop (0x7de781) comes with task B.4"
            );
            if self.pattern_value_dimensioned(other) > 0 {
                continue;
            }
            let star = self.bond_pattern_star(h);
            if !lp.flagged.insert(star) {
                continue;
            }
            let partner = self.pattern_star_partner(h);
            assert!(
                other == lp.pattern,
                "the turn of DCM2_closed_2d_pattern::collect_loop (0x7dec39) to another pattern node (valid_col of {:?}) \
                 comes with task B.4",
                lp.kind
            );
            let class = self.g_nodes[partner].identity_class;
            assert!(
                class > 0,
                "a star partner with no identity class in DCM2_closed_2d_pattern::collect_loop (0x7de928) comes with \
                 task B.4"
            );
            assert!(
                class != self.g_nodes[lp.start].identity_class,
                "the closing test of DCM2_closed_2d_pattern::collect_loop (0x7dec73) comes with task B.4"
            );
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
            if self.collect_closed_loop(lp, partner, Some(pair), depth + 1) {
                return true;
            }
        }
        false
    }

    /// `DCM2_h_node::pattern_star()` (0x61de40) of a bond of the type 42 on a geometry: slot 134 of the node at the
    /// other end, which is the pattern star of the d node. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of a pattern star.
    fn bond_pattern_star(&self, h: Id<Bond>) -> Id<GNode> {
        self.pattern_star_of_d(self.bonds[h].d_node)
            .expect("a d node of the type 42 is a star d node of a pattern star")
    }
}

#[cfg(test)]
mod tests {
    use super::super::prune_guards::tests::points;
    use super::super::tree::tests::with_classes;

    #[test]
    fn the_rule_does_nothing_with_two_patterned_constraints() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.g_nodes[g[2]].identity_class = s.g_nodes[g[1]].identity_class;
        let main = s.main;
        s.partitions[main].global_data.patterned = 2;
        assert!(!s.simplify_2d_patterns(main), "no walk with 2 PATTERNED constraints");
    }

    /// The measured path of `x2_comsol_pattern`: the walk from the gact takes the star of P and continues at the
    /// partner, where the star has the flag already.
    #[test]
    fn the_walk_from_a_star_of_the_pattern_gives_no_loop() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        let main = s.main;
        s.partitions[main].global_data.patterned = 3;
        assert!(!s.simplify_2d_patterns(main));
    }

    #[test]
    #[should_panic(expected = "the closing test of DCM2_closed_2d_pattern::collect_loop (0x7dec73)")]
    fn a_partner_in_the_class_of_the_start_stops_at_the_closing_test() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        s.g_nodes[g[2]].identity_class = s.g_nodes[g[1]].identity_class;
        let main = s.main;
        s.partitions[main].global_data.patterned = 3;
        let _ = s.simplify_2d_patterns(main);
    }

    #[test]
    #[should_panic(expected = "a star partner with no identity class in DCM2_closed_2d_pattern::collect_loop")]
    fn a_partner_with_no_identity_class_stops() {
        let (mut s, _, _) = points();
        let main = s.main;
        s.partitions[main].global_data.patterned = 3;
        let _ = s.simplify_2d_patterns(main);
    }
}
