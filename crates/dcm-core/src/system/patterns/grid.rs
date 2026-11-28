//! `DCM2_pattern_grid` (constructor 0x79d060): a number for each connected part of the points and lines of the
//! pattern stars of one pattern node (task B.4).
//!
//! As the pattern tree, the grid is a value on the stack of a rule. Measured with `gdb` in `x2_comsol_pattern`: 31
//! grids, 27 parts, and 4 calls of `perpendicular` for a star of another pattern node (all `true`). The hash table has
//! no resize.

use std::collections::{HashMap, HashSet};

use dcm_frustum::app::Application;

use super::super::System;
use super::super::nodes::GNode;
use super::super::pattern_star::PATTERN_STAR_D;
use crate::model::arena::Id;

/// Bit 0 of d +296: an identity bond.
const D_IDENTITY: u32 = 1;
/// The first size of `DCM2_hash_table<int, int>` (`resize(0)`, 0x41b970): the first value of the table `primes` at
/// 0xb90120.
const FIRST_TABLE_SIZE: usize = 23;

/// A `DCM2_pattern_grid` with the filter `allowable_type_380` (0x7c11b0), as `DCM2_pattern_diamonds` (0x7e2030) makes
/// it: the grid number of each identity class (+144).
#[derive(Clone, Debug, Default)]
pub(crate) struct PatternGrid {
    /// The hash table at +8: the identity class and the grid number of each entry
    numbers: HashMap<i32, i32>,
}

impl PatternGrid {
    /// `DCM2_pattern_grid::grid_number(g)` (0x79cc80) with the identity class `class` of g: the number, or −1. O(1).
    pub(crate) fn grid_number(&self, class: i32) -> i32 {
        self.numbers.get(&class).copied().unwrap_or(-1)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_pattern_grid::DCM2_pattern_grid(pattern, allowable_type_380)` (0x79d060). O(s·b + n + e) for the s stars
    /// of `pattern` and its b bonds, and the n nodes and e bonds of the parts.
    ///
    /// The grid number starts at 0. While a star d node of the type 42 of the active bonds of `pattern` has an end
    /// (gact, then goth) with no flag that is a point or a line (`allowable_type_380`), the walk from that end flags
    /// each node of its part, and gives the number to the identity class of each node that has no number. Then the
    /// number increases by 1. Each walk of a bond list reads only the active bonds: the first bonds of the full bond
    /// list (+168), as many as its active count (+16). The neighbours of a node are:
    ///
    /// - the other node of each identity bond (bit 0 of d +296)
    /// - the partner of each bond of the type 42 whose pattern node is `pattern`, or whose pattern node has a reference
    ///   (slot 369) that is perpendicular to the reference of `pattern`.
    ///
    /// The walk takes the neighbours of a node in the sequence of the bond list.
    pub(crate) fn pattern_grid(&self, pattern: Id<GNode>) -> PatternGrid {
        let mut grid = PatternGrid::default();
        let mut flagged = HashSet::new();
        let mut number = 0;
        while let Some(start) = self.grid_start(pattern, &flagged) {
            flagged.insert(start);
            let mut stack = vec![start];
            while let Some(g) = stack.pop() {
                let class = self.g_nodes[g].identity_class;
                if !grid.numbers.contains_key(&class) {
                    assert!(
                        grid.numbers.len() < FIRST_TABLE_SIZE,
                        "the resize (0x41b970) of the hash table of a DCM2_pattern_grid comes with task B.4"
                    );
                    grid.numbers.insert(class, number);
                }
                let mut next = Vec::new();
                for h in self.active_bonds(g) {
                    let d = self.bonds[h].d_node;
                    let other = if self.d_nodes[d].flags & D_IDENTITY != 0 {
                        self.other_node(h)
                    } else if self.d_nodes[d].kind == PATTERN_STAR_D {
                        let partner = self.pattern_star_partner(h);
                        if flagged.contains(&partner) || !self.grid_star_of_pattern(h, pattern) {
                            continue;
                        }
                        partner
                    } else {
                        continue;
                    };
                    if flagged.insert(other) {
                        next.push(other);
                    }
                }
                // The original pops the neighbours from a second stack and pushes them, thus the first is on top.
                stack.extend(next.into_iter().rev());
            }
            number += 1;
        }
        grid
    }

    /// The first end (gact, then goth) of the star d nodes of the type 42 of the active bonds of `pattern` that has no
    /// flag and is a point or a line, or `None`. O(s) for the s bonds of `pattern`.
    fn grid_start(&self, pattern: Id<GNode>, flagged: &HashSet<Id<GNode>>) -> Option<Id<GNode>> {
        self.active_bonds(pattern)
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
            .flat_map(|d| {
                let star = self
                    .pattern_star_of_d(d)
                    .expect("a d node of the type 42 is a star d node of a pattern star");
                [self.gact_node(star), self.goth_node(star)]
            })
            .find(|&end| !flagged.contains(&end) && self.geometry(end).kind.0 <= 1)
    }

    /// `DCM2_h_node::star_partner()` (0x61dd70) of a bond of the type 42 on an end of a pattern star. O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of a pattern star.
    pub(super) fn pattern_star_partner(&self, h: Id<super::super::nodes::Bond>) -> Id<GNode> {
        let d = self.bonds[h].d_node;
        let star = self
            .pattern_star_of_d(d)
            .expect("a d node of the type 42 is a star d node of a pattern star");
        self.star_partner_of(star, self.bonds[h].g_node)
            .expect("a node of a pattern star has a partner (slot 277)")
    }

    /// `true` if the pattern node of the bond `h` (`DCM2_h_node::pattern_node`) is `pattern`, or if its reference is
    /// perpendicular to the reference of `pattern` (`DCM2_g_node::perpendicular`). O(1).
    fn grid_star_of_pattern(&self, h: Id<super::super::nodes::Bond>, pattern: Id<GNode>) -> bool {
        let other = self
            .bond_pattern_node(h)
            .expect("a bond of the type 42 has a pattern node");
        other == pattern || self.perpendicular(self.pattern_reference(other), self.pattern_reference(pattern))
    }

    /// `DCM2_pattern_node::pattern_reference()` (slot 369, 0x34bf30): the reference g node (+528). O(1).
    ///
    /// # Panics
    ///
    /// If `pattern` is not a pattern node.
    pub(crate) fn pattern_reference(&self, pattern: Id<GNode>) -> Id<GNode> {
        self.g_nodes[pattern]
            .pattern
            .as_ref()
            .map(|data| data.reference)
            .expect("pattern_reference (slot 369) of a pattern node")
    }
}

#[cfg(test)]
mod tests {
    use super::super::prune_guards::tests::points;
    use super::super::tree::tests::with_classes;

    #[test]
    fn the_grid_of_a_pattern_star_gives_one_number_to_its_two_ends() {
        let (mut s, g, _) = points();
        with_classes(&mut s, &g);
        let grid = s.pattern_grid(g[3]);
        assert_eq!(grid.grid_number(2), 0);
        assert_eq!(grid.grid_number(3), 0);
        assert_eq!(grid.grid_number(1), -1, "the line is not an end of a star");
        assert_eq!(s.pattern_reference(g[3]), g[0]);
    }

    #[test]
    fn a_line_as_an_end_of_a_star_is_in_the_grid() {
        let (mut s, g, _) = super::super::prune_guards::tests::lines();
        with_classes(&mut s, &g);
        let grid = s.pattern_grid(g[3]);
        assert_eq!((grid.grid_number(2), grid.grid_number(3)), (0, 0));
    }
}
