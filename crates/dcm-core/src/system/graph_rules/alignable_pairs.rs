//! The alignable pairs of the alignment rules of the symmetry ladders (`DCM2_alignable_pair` and its classes) with
//! `align_non_aligned_pairs` (0x266b10).
//!
//! A rule makes a list of pairs. Each pair has a sign: 1 for an aligned pair, −1 for an anti-aligned pair, 0 for a pair
//! with no alignment, and 2 for a pair that is neither (a perpendicular rotation). The product of the signs of a closed
//! list must be 1. `align_non_aligned_pairs` gives the pairs with no alignment an alignment: each pair but the last
//! gets its physical alignment, and the last pair gets the sign that closes the product.
//!
//! The classes and their vtables (read at 0xd8a970 thru 0xd8aaa8): +0 `sign`, +8 `set_from_physical`, +16
//! `set_from_sign`, +24 `is_symmetric`, +40 the deleting destructor, and +48 `type` for the par-or-perp pairs.
//!
//! - `DCM2_parallel_alignable_pair` (vtable 0xd8a978, two g nodes): `sign` 0x266db0, the two set functions of
//!   `DCM2_par_or_perp_alignable_pair` (0x266bf0, 0x266ce0), and `type` 4 (PARALLEL).
//! - `DCM2_symmetric_alignable_pair` (vtable 0xd8aa48, a SYMMETRIC d node): `sign` 0x267190, `set_from_physical`
//!   0x2670e0, `set_from_sign` 0x266a50, and `is_symmetric` true.
//! - `DCM2_negative_alignable_pair` (vtable 0xd8aa88, no data): `sign` −1, `set_from_physical` 0, and an empty
//!   `set_from_sign`.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
use crate::model::kinds::ConstraintKind;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The bits 0x40 (alignment specified) and 0x80 (alignment locked) of the dimension flags.
const SPECIFIED_AND_LOCKED: u32 = ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED;

/// One `DCM2_alignable_pair` of a rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum AlignablePair {
    /// `DCM2_parallel_alignable_pair(g1, g2)`: the two g nodes (+8, +16)
    Parallel(Id<GNode>, Id<GNode>),
    /// `DCM2_symmetric_alignable_pair(S)`: the SYMMETRIC d node (+8)
    Symmetric(Id<DNode>),
    /// `DCM2_negative_alignable_pair`: a pair with the fixed sign −1
    Negative,
}

/// The result of [`System::align_non_aligned_pairs`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum AlignResult {
    /// The result 0: the last pair with no alignment got the sign that closes the product
    Aligned,
    /// The result 1: a pair has the sign 2, the product is open, or the function changes nothing
    Open,
    /// The result 2: each pair has a sign, and the product of the signs is −1
    Contradiction,
}

impl AlignablePair {
    /// `is_symmetric` (slot +24): `true` for a symmetric pair only (0x2692c0, else 0x269260). O(1).
    pub(super) const fn is_symmetric(self) -> bool {
        matches!(self, Self::Symmetric(_))
    }
}

impl<F: Application> System<F> {
    /// The sign of a pair (slot +0). O(1).
    ///
    /// - A parallel pair (0x266db0): if one of the two g nodes is not fixed (+140 not 0), the pp alignment classes
    ///   (+164) give the sign. With one global part (the class without the two low bits, not 0), the rotation of the
    ///   two classes (`DCM2_pp_al_rotation_from_classes`) 0 gives 1, 2 gives −1, and 1 or 3 give 2. With other
    ///   classes, the sign is 0. If the two are fixed, the directions u1 of g1 and u2 of g2 (slot 172, read for g2
    ///   first) give 1 if `u1 % u2 > −A` (A the angular resolution, manager globals +96), else −1.
    /// - A symmetric pair (0x267190): −1 if the first end of S is a circle (the type 2 or 12). Else, with the dimension
    ///   flag 0x40 (alignment specified), 1 if slot 184 of S (`is_positive_pp_aligned`) is true, else −1. Else 0.
    /// - A negative pair: −1.
    pub(super) fn pair_sign(&self, pair: AlignablePair) -> i32 {
        match pair {
            AlignablePair::Parallel(g1, g2) => {
                if self.g_nodes[g1].fixed.0 != 0 || self.g_nodes[g2].fixed.0 != 0 {
                    let (c1, c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
                    if c1 & !3 == 0 || c1 & !3 != c2 & !3 {
                        return 0;
                    }
                    let mut rotation = (c2 & 3) - (c1 & 3);
                    if rotation < 0 {
                        rotation += 4;
                    }
                    return match rotation {
                        0 => 1,
                        2 => -1,
                        _ => 2,
                    };
                }
                let view = self.bond_globals().view;
                let u2 = self.bond_geometry(g2).direction(&view);
                let u1 = self.bond_geometry(g1).direction(&view);
                if u1.dot(u2) > -self.globals.resolutions.angular {
                    1
                } else {
                    -1
                }
            }
            AlignablePair::Symmetric(s) => {
                let first = self.bonds[self.d_nodes[s].bonds[0]].g_node;
                if matches!(self.geometry(first).kind.0, 2 | 12) {
                    -1
                } else if self.d_nodes[s].data.flags & ALIGNMENT_SPECIFIED == 0 {
                    0
                } else if self.is_positive_pp_aligned(s) {
                    1
                } else {
                    -1
                }
            }
            AlignablePair::Negative => -1,
        }
    }

    /// `set_from_physical` of a pair (slot +8): the pair gets its physical alignment. The result is the new sign. O(c·b)
    /// in the pp classes of the ends.
    ///
    /// - A parallel pair (0x266bf0): `make_constraint(g1, PARALLEL, g2, system_dimension_list, null, null,
    ///   NOT_SPECIFIED, false, true)` ([`Self::make_pp_constraint`]) in the partition of g1. The dimension flags get
    ///   0xC0, and the pp counter (global data +172) increases by 1. `DCM2_d_node_util::par_or_perp_physically_aligned`
    ///   (0x418e20, [`Self::par_or_perp_physically_aligned`]) sets the bit 0x10 and gives 1, or clears it and gives
    ///   −1. Then `DCM2_pp_alignment_handler::add_constraint` of the handler of the prune ([`Self::pp_add_constraint`]).
    /// - A symmetric pair (0x2670e0): the dimension flags of S get 0xC0, and the pp counter (+172) and the symmetry
    ///   counter (+180) of the partition of the first end increase by 1. Bit 0 of `DCM2_dimension_data::root(1)`
    ///   (`DCM2_symmetric_root_gives_positive_alignment`, 0x85b3d0) sets the bit 0x10 and gives 1, or clears it and
    ///   gives −1.
    /// - A negative pair: 0, with no act.
    ///
    /// # Panics
    ///
    /// For a parallel pair outside `prune_overconstrained` (no pp alignment handler), and as
    /// [`Self::make_pp_constraint`].
    pub(super) fn pair_set_from_physical(&mut self, pair: AlignablePair) -> i32 {
        match pair {
            AlignablePair::Parallel(g1, g2) => {
                let (p, d) = self.make_pair_constraint(g1, g2);
                let positive = self.par_or_perp_physically_aligned(d);
                self.set_measured_side(d, positive);
                self.with_pp_handler(p, |s, handler| s.pp_add_constraint(d, handler));
                if positive { 1 } else { -1 }
            }
            AlignablePair::Symmetric(s) => {
                self.count_symmetric_pair(s);
                let positive = self.d_nodes[s].data.roots[1] & 1 != 0;
                self.set_measured_side(s, positive);
                if positive { 1 } else { -1 }
            }
            AlignablePair::Negative => 0,
        }
    }

    /// `set_from_sign(sign)` of a pair (slot +16): the pair gets the alignment of `sign`. The steps of
    /// [`Self::pair_set_from_physical`], with the bit 0x10 set for the sign 1 and clear for each other sign (0x266ce0
    /// and 0x266a50). A negative pair does nothing (0x266b00). O(c·b) in the pp classes of the ends.
    ///
    /// # Panics
    ///
    /// As [`Self::pair_set_from_physical`].
    pub(super) fn pair_set_from_sign(&mut self, pair: AlignablePair, sign: i32) {
        match pair {
            AlignablePair::Parallel(g1, g2) => {
                let (p, d) = self.make_pair_constraint(g1, g2);
                self.set_measured_side(d, sign == 1);
                self.with_pp_handler(p, |s, handler| s.pp_add_constraint(d, handler));
            }
            AlignablePair::Symmetric(s) => {
                self.count_symmetric_pair(s);
                self.set_measured_side(s, sign == 1);
            }
            AlignablePair::Negative => {}
        }
    }

    /// The first steps of the two set functions of `DCM2_par_or_perp_alignable_pair` (0x266bf0, 0x266ce0): the new
    /// PARALLEL d node of `g1` and `g2` in the partition of `g1`, with the dimension flags 0xC0 and the pp counter
    /// (global data +172) one more. The result is (partition, d node). O(c) in the parallel class of `g2`.
    fn make_pair_constraint(&mut self, g1: Id<GNode>, g2: Id<GNode>) -> (Id<Partition>, Id<DNode>) {
        let p = self.partition_of(g1);
        let list = self.partitions[p].system_dimensions;
        let d = self.make_pp_constraint(p, list, g1, g2, true);
        self.d_nodes[d].data.flags |= SPECIFIED_AND_LOCKED;
        self.partitions[p].global_data.alignments.pp += 1;
        (p, d)
    }

    /// The first steps of the two set functions of `DCM2_symmetric_alignable_pair` (0x2670e0, 0x266a50): the
    /// dimension flags of `s` get 0xC0, and the pp counter (+172) and the symmetry counter (+180) of the partition of
    /// the first end of `s` increase by 1. O(1).
    fn count_symmetric_pair(&mut self, s: Id<DNode>) {
        self.d_nodes[s].data.flags |= SPECIFIED_AND_LOCKED;
        let first = self.bonds[self.d_nodes[s].bonds[0]].g_node;
        let p = self.partition_of(first);
        let counts = &mut self.partitions[p].global_data.alignments;
        counts.pp += 1;
        counts.symmetry += 1;
    }

    /// Set the bit 0x10 (the measured side) of the dimension flags of `d` if `positive` is true, else clear it. O(1).
    fn set_measured_side(&mut self, d: Id<DNode>, positive: bool) {
        let data = &mut self.d_nodes[d].data;
        if positive {
            data.flags |= MEASURED_SIDE;
        } else {
            data.flags &= !MEASURED_SIDE;
        }
    }

    /// `DCM2_d_node_util::par_or_perp_physically_aligned(d)` (0x418e20): with the directions u1 of the first end and
    /// u2 of the second end (slot 172, read in this sequence), `u1 % u2` for a PARALLEL and `u1 * u2` for the other
    /// types must be more than −A (A the angular resolution, manager globals +96). O(1).
    pub(super) fn par_or_perp_physically_aligned(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let view = self.bond_globals().view;
        let u1 = self.bond_geometry(self.bonds[h1].g_node).direction(&view);
        let u2 = self.bond_geometry(self.bonds[h2].g_node).direction(&view);
        let value = if self.d_nodes[d].kind == ConstraintKind::PARALLEL {
            u1.dot(u2)
        } else {
            u1.cross(u2)
        };
        value > -self.globals.resolutions.angular
    }

    /// The static `align_non_aligned_pairs(pairs, n, check_only)` (0x266b10). O(n) calls of the pair functions.
    ///
    /// 1. The signs of all pairs, in their sequence: a sign other than 0, 1, and −1 gives [`AlignResult::Open`] at
    ///    once. The nonzero signs give the count k and the product P.
    /// 2. If each pair has a sign and P is −1, the result is [`AlignResult::Contradiction`].
    /// 3. With `check_only`, the result is [`AlignResult::Open`].
    /// 4. Else the pairs in their sequence: a pair whose sign (read again) is 0 is the last if the count of such pairs
    ///    before it is `n − k − 1` or more. The last gets `set_from_sign(Q · P)`, with Q the product of the results of
    ///    `set_from_physical` of the pairs before it, and the result is [`AlignResult::Aligned`]. Each other such pair
    ///    gets `set_from_physical`. If no pair is the last, the result is [`AlignResult::Open`].
    ///
    /// The second walk reads each sign again: a pair that gets a sign from the act on a pair before it is not a pair
    /// with no alignment, and then no pair can be the last.
    pub(super) fn align_non_aligned_pairs(&mut self, pairs: &[AlignablePair], check_only: bool) -> AlignResult {
        let mut count = 0;
        let mut product = 1;
        for &pair in pairs {
            let sign = self.pair_sign(pair);
            if sign != 0 {
                if (sign + 1) & !2 != 0 {
                    return AlignResult::Open;
                }
                product *= sign;
                count += 1;
            }
        }
        if count == pairs.len() && product == -1 {
            return AlignResult::Contradiction;
        }
        if check_only {
            return AlignResult::Open;
        }
        let last = pairs.len() - count;
        let mut seen = 0;
        let mut physical = 1;
        for &pair in pairs {
            if self.pair_sign(pair) != 0 {
                continue;
            }
            if seen + 1 >= last {
                self.pair_set_from_sign(pair, physical * product);
                return AlignResult::Aligned;
            }
            seen += 1;
            physical *= self.pair_set_from_physical(pair);
        }
        AlignResult::Open
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::{AlignResult, AlignablePair};
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::{FixedState, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the shapes 1, 2, ... in this sequence.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, &shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let g = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).unwrap())
            .collect();
        (s, g)
    }

    /// The negative pairs have the sign −1: one gives a contradiction, two close the product, and nothing changes.
    #[test]
    fn negative_pairs_give_the_product_of_their_signs() {
        let (mut s, _) = system(&[]);
        let negative = AlignablePair::Negative;
        assert!(!negative.is_symmetric());
        assert_eq!(s.pair_sign(negative), -1);
        assert_eq!(s.pair_set_from_physical(negative), 0);
        assert_eq!(
            s.align_non_aligned_pairs(&[negative], false),
            AlignResult::Contradiction
        );
        assert_eq!(
            s.align_non_aligned_pairs(&[negative, negative], false),
            AlignResult::Open
        );
        assert_eq!(
            s.align_non_aligned_pairs(&[negative, negative], true),
            AlignResult::Open
        );
    }

    /// The sign of a parallel pair of free lines comes from the pp alignment classes: the rotation 0 gives 1, 2 gives
    /// −1, 1 gives 2 (thus the result 1 of `align_non_aligned_pairs`), and two global parts give 0.
    #[test]
    fn the_parallel_sign_of_free_lines_reads_the_pp_classes() {
        let (mut s, g) = system(&[
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [-1.0, 0.0]),
        ]);
        let pair = AlignablePair::Parallel(g[0], g[1]);
        s.g_nodes[g[0]].fixed = FixedState::FREE;
        s.g_nodes[g[0]].pp_class = 8;
        for (class, sign) in [(8, 1), (10, -1), (9, 2), (11, 2), (12, 0), (0, 0)] {
            s.g_nodes[g[1]].pp_class = class;
            assert_eq!(s.pair_sign(pair), sign, "the class {class}");
        }
        s.g_nodes[g[1]].pp_class = 9;
        let negative = AlignablePair::Negative;
        assert_eq!(s.align_non_aligned_pairs(&[pair, negative], false), AlignResult::Open);
    }

    /// Two fixed lines give the sign of the scalar product of their directions.
    #[test]
    fn the_parallel_sign_of_fixed_lines_reads_the_directions() {
        let (mut s, g) = system(&[
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 1.0], [-1.0, 0.0]),
            Shape::Line([0.0, 2.0], [1.0, 0.0]),
        ]);
        for &x in &g {
            s.g_nodes[x].fixed = FixedState::FIXED;
        }
        assert_eq!(s.pair_sign(AlignablePair::Parallel(g[0], g[1])), -1);
        assert_eq!(s.pair_sign(AlignablePair::Parallel(g[0], g[2])), 1);
    }
}
