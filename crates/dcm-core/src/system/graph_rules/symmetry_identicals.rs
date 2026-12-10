//! The rules of a symmetry star d node (the type 40) in the static `strip_zero_triangles` (0xa288e0) of
//! `DCM2_strip_zero_triangles` (0xa3dc60, decompiled line 969 of `prune_overconstrained`):
//! `DCM2_imply_symmetry_identicals` (0xa63980) and `DCM2_symmetry_triangle` (0xa63fd0).
//!
//! # The measured paths (`gdb` in 172 generated CAD models with SYMMETRIC constraints)
//!
//! No rule acts in the 48 models that agree. In 21 of the 44 models that differ, and in most models of the stops
//! of the prune of a symmetric repeat and of the symmetry stars, a rule acts:
//!
//! - `DCM2_self_symmetry_identical::process` (0xa637e0) for a geometry that is symmetric to itself about the axis
//!   (11 models): the IDENTICAL of the two ends, then the prune of the whole star (`DCM2_rigid_star_node::prune_whole`,
//!   0x931c50) with the status 15. Nearly each call goes to `DCM2_self_symmetry_alignment::alignment` (0xa635d0),
//!   which gives NOT_SPECIFIED without sets.
//! - The PARALLEL of an end and the axis (9 models), then `DCM2_imply_symmetry_identicals_alignments` (0x267810).
//!   In the measured calls the SYMMETRIC d node has no specified alignment, thus that function returns 0.
//! - `DCM2_symmetry_triangle` (one model, the seed 2426): an IDENTICAL of two lines perpendicular to the axis.
//!
//! In the CAD model of the seed 18310, the PARALLEL of the line 50 and the axis 44 puts the line 50 into the parallel
//! class of the linear pattern. Thus the pin prune flags the line as self patterned, the keys of the heap of
//! `DCM2_prune_simple_constraints` (0x7e9c80) change, and the prune of a symmetric repeat prunes the COINCIDENT d
//! nodes of the application 52 and 53, and not 6 and 8.

use dcm_frustum::app::Application;

use crate::model::NodeStatus;
use crate::model::arena::Id;
use crate::model::dimension::flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::NodeList;
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: ConstraintKind = ConstraintKind(40);
/// `DCM_ALIGNMENT_NOT_SPECIFIED`
const NOT_SPECIFIED: i32 = 0;

impl<F: Application> System<F> {
    /// The case 40 of `strip_zero_triangles` (0xa288e0, decompiled lines 62 to 67) for the symmetry star d node `d`
    /// with an active first bond: `DCM2_imply_symmetry_identicals(d, g, partner, system_dimension_list)` with g the
    /// node of the first bond and partner its star partner (slot 277), then `DCM2_symmetry_triangle` if the first bond
    /// is still active. The result is the count that the rules add. O(b) for the bonds of the ends.
    ///
    /// # Panics
    ///
    /// As [`Self::imply_symmetry_identicals`] and [`Self::symmetry_triangle`].
    pub(crate) fn symmetry_star_zero_triangles(&mut self, d: Id<DNode>, system: Id<NodeList<DNode>>) -> i32 {
        debug_assert_eq!(self.d_nodes[d].kind, SYMMETRY_STAR_D);
        let h1 = self.d_nodes[d].bonds[0];
        let g = self.bonds[h1].g_node;
        let partner = self.star_partner(h1);
        let mut count = i32::from(self.imply_symmetry_identicals(d, g, partner, system));
        if !self.bonds[h1].passive {
            count += self.symmetry_triangle(d, system);
        }
        count
    }

    /// `DCM2_imply_symmetry_identicals(d, a2, a3, list)` (0xa63980): `a2` and `a3` are the two ends of the symmetry
    /// star of `d`, and A is its axis (slot 287). O(b) for the bonds of the ends, plus the makes.
    ///
    /// 1. If `a2` or `a3` is symmetric to itself about A (`self_symmetric(A, false, null)`), the result is
    ///    [`Self::self_symmetry_identical`].
    /// 2. The result is `false` if `a2` is not angular (`an_angular_geometry(true)`).
    /// 3. If `a2` and `a3` have one identity class (+144, more than 0), `a2` is a line parallel to A,
    ///    `allowed_implication(a2, A)`, and `causes_tc_contradiction(a2, A, IDENTICAL)` is `false`: the IDENTICAL of
    ///    `a2` and A (`make_constraint`, 0x5f12d0), the constraint loop "DCM2_imply_symmetry_identicals", and the prune
    ///    of the star with the status 15 (slot 58). The result is `true`.
    /// 4. If `a2` is not parallel to `a3`: the PARALLEL of the end that is not parallel to A and A (refer to
    ///    [`Self::imply_symmetric_parallel`]), then [`Self::imply_symmetry_identicals_alignments`], and the result is
    ///    `true`. With no end parallel to A, or if a test of the make is `false`, the result is `false`.
    /// 5. Else the result is `false` if `a2` is not parallel to A, and else the result of
    ///    [`Self::imply_symmetry_identicals_alignments`].
    ///
    /// # Panics
    ///
    /// As [`Self::self_symmetry_identical`], [`Self::imply_symmetric_parallel`], and
    /// [`Self::imply_symmetry_identicals_alignments`], and for the type classes of a partition with types tables that
    /// are not complete.
    pub(crate) fn imply_symmetry_identicals(
        &mut self,
        d: Id<DNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let axis = self.star_axis(d);
        let class = self.g_nodes[a2].identity_class;
        let one_class = class > 0 && self.g_nodes[a3].identity_class == class;
        if self.self_symmetric_with(a2, axis, false) || self.self_symmetric_with(a3, axis, false) {
            return self.self_symmetry_identical(d, a2, a3, system);
        }
        if !self.an_angular_geometry_strict(a2) {
            return false;
        }
        let p = self.partition_of_d(d);
        if one_class
            && self.g_parallel(a2, axis)
            && self.geometry(a2).kind == GeometryKind::LINE
            && self.allowed_implication(a2, axis)
        {
            let tt = self.active_tt(p);
            if !self.causes_identical_contradiction(a2, axis, tt) {
                let new = self.make_identical(p, a2, axis, system);
                if self.collect_constraint_loops(p, 0) {
                    let mut members = vec![d];
                    members.extend(self.equivalence_path(a2, axis, GComp::DIRECTION));
                    members.push(new);
                    self.partitions[p].plan.symmetry_identical_loops.push(members);
                }
                self.prune_symmetry_star_d(d);
                return true;
            }
        }
        if !self.g_parallel(a2, a3) {
            let made = if self.g_parallel(a2, axis) {
                self.imply_symmetric_parallel(d, [a2, a3], axis, system)
            } else if self.g_parallel(a3, axis) {
                self.imply_symmetric_parallel(d, [a3, a2], axis, system)
            } else {
                false
            };
            if !made {
                return false;
            }
            let _ = self.imply_symmetry_identicals_alignments(d);
            return true;
        }
        self.g_parallel(a2, axis) && self.imply_symmetry_identicals_alignments(d)
    }

    /// The PARALLEL of step 4 of [`Self::imply_symmetry_identicals`] (decompiled lines 112 to 175): `parallel` is the
    /// end that is parallel to the axis A, and `other` the other end. The result is `false` with no make if `parallel`
    /// is not fixed (+140 is not 0) and `other` is a regenerated parametric, if `allowed_implication(other, A)` is
    /// `false`, if `causes_tc_contradiction(other, A, PARALLEL)` is `true`, or if `other` is perpendicular to A. O(b).
    ///
    /// Else `make_constraint(other, PARALLEL, A, list, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0): the d node
    /// at the head of the list with its alignment (slot 258) and its type classes (slot 210), then
    /// `update_parallel_class(A, class of other)`. With `collect_constraint_loops(0)`, the constraint loop
    /// "DCM2_imply_symmetry_identicals": `add` of the star, `add_path(parallel, A, 1)`, and the new d node.
    ///
    /// # Panics
    ///
    /// For a new d node that counts as alignment specified (`process_new_constraint`, 0x85d640), and for the type
    /// classes of a partition with types tables that are not complete.
    fn imply_symmetric_parallel(
        &mut self,
        d: Id<DNode>,
        [parallel, other]: [Id<GNode>; 2],
        axis: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let p = self.partition_of_d(d);
        if (self.g_nodes[parallel].fixed.0 != 0 && self.a_regenerated_parametric(other, false))
            || !self.allowed_implication(other, axis)
            || self.causes_parallel_contradiction(p, other, axis)
            || self.perpendicular(other, axis)
        {
            return false;
        }
        let new = self.make_unpruned_constraint(other, axis, ConstraintKind::PARALLEL, system);
        self.set_alignment(new);
        assert!(
            !self.count_as_alignment_specified(new),
            "process_new_constraint (0x85d640) of the PARALLEL of DCM2_imply_symmetry_identicals (0xa63980) comes with \
             task B.4"
        );
        self.update_type_classes_of_new_d(p, new);
        let class = self.g_nodes[other].classes[0];
        self.update_parallel_class(p, axis, class);
        if self.collect_constraint_loops(p, 0) {
            let mut members = vec![d];
            members.extend(self.equivalence_path(parallel, axis, GComp::DIRECTION));
            members.push(new);
            self.partitions[p].plan.symmetry_identical_loops.push(members);
        }
        true
    }

    /// `DCM2_self_symmetry_identical::process(d, a2, a3, list)` (0xa637e0) with the aligner of `create_aligner`
    /// (0xa62d40). The result is `true` unless `a2` and `a3` have one identity class or the IDENTICAL causes a
    /// contradiction. O(b) for the bonds of the ends, plus the make.
    ///
    /// 1. If `a2` and `a3` have one identity class (+144, more than 0): the prune of the star with the status 15
    ///    (slot 58, [`Self::prune_symmetry_star_d`]), and the result is `false`.
    /// 2. If `causes_tc_contradiction(a2, a3, IDENTICAL)` is `true`, the result is `false` with no other step.
    /// 3. If `allowed_implication(a2, a3)`: the IDENTICAL of `a2` and `a3` with the alignment `NOT_SPECIFIED`
    ///    (`make_constraint`, 0x5f12d0), and with `collect_constraint_loops(0)` the constraint loop
    ///    "DCM2_self_symmetry_identical::process" of the star and the new d node.
    /// 4. The prune of the star with the status 15.
    ///
    /// The aligner exists for two lines with one of them parallel or perpendicular to the axis. For a directed `a2`
    /// with an aligner, `relative_alignment_sign(a2, a3)` (0x3b98b0, [`Self::relative_alignment_sign`]) 0 gives the
    /// alignment of `DCM2_self_symmetry_alignment::alignment` (0xa635d0, [`Self::self_symmetry_alignment`]) to the
    /// IDENTICAL. That alignment is NOT_SPECIFIED in each path of the port. `gdb` measured 128 calls in the CAD models
    /// 1237, 1399, 1599, 2701, 2886, 7438, 9431, 11719, 11794, and 19201: each `relative_alignment_sign` and each
    /// alignment gives 0.
    ///
    /// # Panics
    ///
    /// As [`Self::relative_alignment_sign`], [`Self::self_symmetry_alignment`], and [`Self::prune_symmetry_star_d`],
    /// and for the type classes of a partition with types tables that are not complete.
    fn self_symmetry_identical(
        &mut self,
        d: Id<DNode>,
        a2: Id<GNode>,
        a3: Id<GNode>,
        system: Id<NodeList<DNode>>,
    ) -> bool {
        let axis = self.star_axis(d);
        let lines = self.geometry(a2).kind == GeometryKind::LINE && self.geometry(a3).kind == GeometryKind::LINE;
        let aligner = lines
            && (self.g_parallel(a2, axis)
                || self.g_parallel(a3, axis)
                || self.perpendicular(a2, axis)
                || self.perpendicular(a3, axis));
        let class = self.g_nodes[a2].identity_class;
        if class > 0 && self.g_nodes[a3].identity_class == class {
            self.prune_symmetry_star_d(d);
            return false;
        }
        let p = self.partition_of_d(d);
        let tt = self.active_tt(p);
        if self.causes_identical_contradiction(a2, a3, tt) {
            return false;
        }
        if self.allowed_implication(a2, a3) {
            let alignment = if self.directed(a2) && self.relative_alignment_sign(p, a2, a3) == 0 && aligner {
                self.self_symmetry_alignment(d, a2, a3)
            } else {
                NOT_SPECIFIED
            };
            // `make_identical` gives the IDENTICAL the alignment NOT_SPECIFIED (0).
            assert_eq!(
                alignment, NOT_SPECIFIED,
                "the alignment of the IDENTICAL of process (0xa637e0)"
            );
            let new = self.make_identical(p, a2, a3, system);
            if self.collect_constraint_loops(p, 0) {
                self.partitions[p].plan.symmetry_identical_loops.push(vec![d, new]);
            }
        }
        self.prune_symmetry_star_d(d);
        true
    }

    /// `DCM2_g_node::relative_alignment_sign(a1)` (0x3b98b0) of `g` in the active types table of `p` (the partition
    /// +216). O(1).
    ///
    /// The result is 0 if one of the two nodes has no alignment node, or if the two nodes are in different classes.
    /// Else the difference d of the offsets (`a1` minus `g`, the C remainder by 4) gives 1 for 0, −1 for 2 or −2 (the
    /// value 3 of `CSWTCH_146`), and 0 for the other values. Thus the result is the sign of
    /// [`Self::relative_alignment`]: 1 for ALIGN (2), −1 for ANTI_ALIGN (3), else 0.
    ///
    /// # Panics
    ///
    /// For an alignment table with a case that the port does not have (refer to [`Self::relative_alignment`]).
    pub(crate) fn relative_alignment_sign(&self, p: Id<Partition>, g: Id<GNode>, a1: Id<GNode>) -> i32 {
        let tt = self.active_tt(p);
        match self.relative_alignment(p, tt, g, a1) {
            Ok(2) => 1,
            Ok(3) => -1,
            Ok(_) => 0,
            Err(e) => panic!("{e} in relative_alignment_sign (0x3b98b0) comes with task B.4"),
        }
    }

    /// `DCM2_self_symmetry_alignment::alignment(d, a2, a3)` (0xa635d0) of the aligner of
    /// `DCM2_self_symmetry_identical::create_aligner` (0xa62d40): a `DCM_alignment`. O(1) in the port.
    ///
    /// 1. The axis A is slot 287 of `d`. The result is 0 (NOT_SPECIFIED) if `a2` or `a3` is not a line, or if neither
    ///    `a2` nor `a3` is symmetric to itself about A (`self_symmetric(A, false, null)`, slot 261).
    /// 2. `gather_symmetric_pairs_in_sets(A, a2, a3)` (0xa63050) gives 0 if `a2` or `a3` has no set
    ///    (`DCM2_g_node::my_set(false)`, 0x5f3c90). Then the result is 0.
    /// 3. Else the pairs of the symmetry stars of the active bonds of A with one end in each of the two sets go to
    ///    `determine_alignment` (0xa632b0): the near-point vectors between the ends of two pairs and the directions of
    ///    `a2` and `a3` vote for ALIGN (2) or ANTI_ALIGN (3) with slot 0 of the aligner (`calculate_alignment` of the
    ///    parallel aligner 0xa48070 or of the perpendicular aligner 0xa47fd0).
    ///
    /// # Panics
    ///
    /// For two nodes with sets (the step 3): the port has no `DCM2_set_g_node`.
    pub(crate) fn self_symmetry_alignment(&self, d: Id<DNode>, a2: Id<GNode>, a3: Id<GNode>) -> i32 {
        let axis = self.star_axis(d);
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        if !line(a2) || !line(a3) {
            return NOT_SPECIFIED;
        }
        if !self.self_symmetric_with(a2, axis, false) && !self.self_symmetric_with(a3, axis, false) {
            return NOT_SPECIFIED;
        }
        let (Some(_), Some(_)) = (self.my_set(a2), self.my_set(a3)) else {
            return NOT_SPECIFIED;
        };
        panic!(
            "gather_symmetric_pairs_in_sets (0xa63050) and determine_alignment (0xa632b0) of two lines in sets come \
             with task B.4"
        )
    }

    /// `DCM2_imply_symmetry_identicals_alignments(d)` (0x267810) of the symmetry star d node `d`. S is the SYMMETRIC
    /// d node of the star (+560), with the ends g1 and g2 of its first bond and its pair. O(1).
    ///
    /// 1. The result is `false` if g1 is not a line or an ellipse (the type without bit 1 is 1).
    /// 2. If the pp alignment classes (+164) of g1 and g2 have one global part (`DCM2_pp_al_global_part`, the class
    ///    without the two low bits, not 0): with a specified alignment of S (the dimension flag 0x40), if the rotation
    ///    of the two classes (`DCM2_pp_al_rotation_from_classes`) is 0 and slot 184 of S (`is_positive_pp_aligned`,
    ///    [`Self::is_positive_pp_aligned`]) is not `true`, or the reverse, `set_symmetry_not_resolvable(S)`
    ///    ([`Self::set_symmetry_not_resolvable`]). The result is `false`.
    /// 3. Else the result is `false` if S has no specified alignment, if `allowed_implication(g1, g2)` is `false`, or
    ///    if `causes_tc_contradiction(g1, g2, PARALLEL)` ([`Self::causes_parallel_contradiction`]) is `true`.
    /// 4. Else with P = slot 184 of S: `make_constraint(g1, g2, PARALLEL, system_dimension_list, alignment, true)`
    ///    (0x6003f0, [`Self::make_aligned_constraint`]) with the alignment 2 for P and 3 else. The dimension flags
    ///    get 0xC0, and 0x10 for P (else 0x10 is clear). Then `DCM2_pp_alignment_handler::add_constraint` of the
    ///    handler of the prune ([`Self::pp_add_constraint`]). With `collect_constraint_loops(2)`, a
    ///    `DCM2_constraint_loop` ("imply_symmetry_identicals_alignments") gets the star (its third d node) and the
    ///    new d node (`add_implied`). The result is `true`.
    ///
    /// # Panics
    ///
    /// As [`Self::causes_parallel_contradiction`], and outside `prune_overconstrained` (no pp alignment handler).
    fn imply_symmetry_identicals_alignments(&mut self, d: Id<DNode>) -> bool {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        let origin = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its data")
            .origin;
        let [h1, h2] = self.d_nodes[origin].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.geometry(g1).kind.0 & !2 != 1 {
            return false;
        }
        let (c1, c2) = (self.g_nodes[g1].pp_class, self.g_nodes[g2].pp_class);
        let specified = self.d_nodes[origin].data.flags & ALIGNMENT_SPECIFIED != 0;
        if c1 & !3 != 0 && c1 & !3 == c2 & !3 {
            let mut rotation = (c2 & 3) - (c1 & 3);
            if rotation < 0 {
                rotation += 4;
            }
            if specified && (rotation == 0) != self.is_positive_pp_aligned(origin) {
                self.set_symmetry_not_resolvable(origin);
            }
            return false;
        }
        if !specified {
            return false;
        }
        let positive = self.is_positive_pp_aligned(origin);
        let p = self.partition_of(g1);
        if !self.allowed_implication(g1, g2) || self.causes_parallel_contradiction(p, g1, g2) {
            return false;
        }
        let list = self.partitions[p].system_dimensions;
        let alignment = if positive { 2 } else { 3 };
        let new = self.make_aligned_constraint(g1, g2, ConstraintKind::PARALLEL, list, alignment);
        self.update_type_classes_of_new_d(p, new);
        let data = &mut self.d_nodes[new].data;
        data.flags |= ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED;
        if positive {
            data.flags |= MEASURED_SIDE;
        } else {
            data.flags &= !MEASURED_SIDE;
        }
        self.with_pp_handler(p, |s, handler| s.pp_add_constraint(new, handler));
        if self.collect_constraint_loops(p, 2) {
            let third = self.star_d_nodes(star)[2];
            self.partitions[p].plan.symmetry_identical_loops.push(vec![third, new]);
        }
        true
    }

    /// `DCM2_symmetry_triangle(d, list)` (0xa63fd0) of the symmetry star d node `d` with the axis A and the ends g
    /// (the first bond) and its partner G. The result is the count of the new IDENTICAL d nodes. O(b²) in the bonds of
    /// the two ends.
    ///
    /// The function returns 0 if g and G have one identity class. Else for each active bond of g
    /// (`store_all_active`, from the top) of the types 2, 6, or 7 to a line X with no identity class of G, and each
    /// active bond of G (from the top) of the same type to a line Y: if X and Y are not in the identity class of A,
    /// not in one identity class, `allowed_implication(X, Y)` is `true`, `distanced(X, Y)` (0x48d2f0, the distance
    /// class +160) is `false`, X and Y are perpendicular to A, and `DCM2_sym_top_triangle(X, Y, g, G, A)` (0xaea670)
    /// gives `true`, then the IDENTICAL of X and Y (`make_constraint`, 0x5f12d0, with NOT_SPECIFIED) goes into
    /// `system`. With `collect_constraint_loops(0)`, the constraint loop "DCM2_symmetry_triangle" has the d nodes of
    /// the two bonds, the star, and the new d node. The tests read the identity classes after each make.
    ///
    /// `DCM2_sym_top_triangle` gives `true` for a point g, and `false` for a type other than a point or a circle.
    ///
    /// # Panics
    ///
    /// For a circle g (`std_c_l` of `DCM2_sym_top_triangle`): task B.4. Also for the type classes of a partition with
    /// types tables that are not complete.
    fn symmetry_triangle(&mut self, d: Id<DNode>, system: Id<NodeList<DNode>>) -> i32 {
        let axis = self.star_axis(d);
        let h1 = self.d_nodes[d].bonds[0];
        let g = self.bonds[h1].g_node;
        let partner = self.star_partner(h1);
        let class = |s: &Self, x: Id<GNode>| s.g_nodes[x].identity_class;
        if class(self, g) > 0 && class(self, partner) == class(self, g) {
            return 0;
        }
        let line = |s: &Self, x: Id<GNode>| s.geometry(x).kind == GeometryKind::LINE;
        let (mut first, mut second) = (Vec::new(), Vec::new());
        self.store_active_bonds(g, None, &mut first);
        self.store_active_bonds(partner, None, &mut second);
        let p = self.partition_of_d(d);
        let mut count = 0;
        for &h in first.iter().rev() {
            let kind = self.d_nodes[self.bonds[h].d_node].kind.0;
            if !matches!(kind, 2 | 6 | 7) {
                continue;
            }
            let x = self.other_node(h);
            if (class(self, x) > 0 && class(self, partner) == class(self, x)) || !line(self, x) {
                continue;
            }
            for &k in second.iter().rev() {
                if self.d_nodes[self.bonds[k].d_node].kind.0 != kind {
                    continue;
                }
                let y = self.other_node(k);
                let (cx, cy, ca) = (class(self, x), class(self, y), class(self, axis));
                if !line(self, y) || (cx > 0 && cx == ca) || (cy > 0 && (ca == cy || cx == cy)) {
                    continue;
                }
                let distanced = self.equivalent_by_bond_type(x, y, 3);
                if !self.allowed_implication(x, y)
                    || distanced
                    || !self.perpendicular(axis, x)
                    || !self.perpendicular(axis, y)
                    || !self.sym_top_triangle(g)
                {
                    continue;
                }
                let new = self.make_identical(p, x, y, system);
                if self.collect_constraint_loops(p, 0) {
                    let members = vec![self.bonds[h].d_node, self.bonds[k].d_node, d, new];
                    self.partitions[p].plan.symmetry_identical_loops.push(members);
                }
                count += 1;
            }
        }
        count
    }

    /// `DCM2_sym_top_triangle(X, Y, g, G, A)` (0xaea670) with the geometry type of g: `true` for a point (0), and
    /// `false` for each type other than a circle. O(1).
    ///
    /// # Panics
    ///
    /// For a circle (2): `std_c_l` of the bond data (X, g) and (Y, G) about A comes with task B.4.
    fn sym_top_triangle(&self, g: Id<GNode>) -> bool {
        match self.geometry(g).kind.0 {
            0 => true,
            2 => panic!("std_c_l of DCM2_sym_top_triangle (0xaea670) for a circle comes with task B.4"),
            _ => false,
        }
    }

    /// Slot 58 of the symmetry star d node `d` with the status 15: `DCM2_star_d_node::prune` (0x9caf90) calls slot
    /// 367 of its star, `DCM2_rigid_star_node::prune_whole` (0x931c50). O(1).
    ///
    /// `DCM2_star_node::prune_whole` (0x9cd370) gives `DCM2_d_node::prune` (0x4145f0) to the three star d nodes
    /// (+528, +536, +544) in this sequence. If a prune gives `false`, the d nodes of the earlier prunes get
    /// `DCM2_d_node::unprune` (0x413ab0), and the result is `false`. With the result `true`, the rigid star writes 0
    /// into its components (+552). Measured with `gdb` in the CAD model of the seed 301: the components are 3 before
    /// each call. The caller ignores the result.
    ///
    /// # Panics
    ///
    /// For a star d node with a helper object (+288) or a partition with t nodes (task B.4).
    pub(super) fn prune_symmetry_star_d(&mut self, d: Id<DNode>) {
        self.prune_symmetry_star_d_with(d, NodeStatus::Redundant);
    }

    /// Slot 58 of the symmetry star d node `d` with the status `status`: refer to [`Self::prune_symmetry_star_d`].
    /// `sym_sym_ladder` (0xa939f0) and `prune_occ_to_fixed_4` (0xa96a20) give the status 14 (`PRUNED`). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::prune_symmetry_star_d`].
    pub(crate) fn prune_symmetry_star_d_with(&mut self, d: Id<DNode>, status: NodeStatus) {
        assert!(
            self.symmetry_star_of_d(d).is_some(),
            "a d node of the type 40 is a star d node of a symmetry star"
        );
        self.prune_star_d_with(d, status);
    }

    /// `DCM2_star_d_node::prune(status)` (slot 58, 0x9caf90) of a star d node `d` of each star class: slot 367 of
    /// its star (the node of the second bond, slot 279 then slot 130). The rigid stars (`DCM2_symmetry_star`,
    /// `DCM2_pattern_star`, `DCM2_patt2d_star`, and `DCM2_equal_relative_transform_star`) have
    /// `DCM2_rigid_star_node::prune_whole` (0x931c50), and `DCM2_midpt_star` has `DCM2_star_node::prune_whole`
    /// (0x9cd370), read from the vtables of the file: [`Self::prune_star_whole`]. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node, for a partition with t nodes, for a star d node with a helper object (+288)
    /// (task B.4), and as [`Self::prune_star_whole`].
    pub(crate) fn prune_star_d_with(&mut self, d: Id<DNode>, status: NodeStatus) {
        let star = self
            .star_of_d(d)
            .expect("DCM2_star_d_node::prune (0x9caf90) of a star d node");
        let p = self.partition_of_d(d);
        assert!(
            !self.use_t_nodes(p),
            "DCM2_star_node::prune_whole (0x9cd370) with t nodes comes with task B.4"
        );
        assert!(
            self.star_d_nodes(star).iter().all(|&x| self.d_nodes[x].equal.is_none()),
            "DCM2_d_node::prune (0x4145f0) of a star d node with a helper object (+288) comes with task B.4"
        );
        let _ = self.prune_star_whole(star, status);
    }

    /// `DCM2_g_node::an_angular_geometry(true)` (0x5913e0): `false` for a regenerated parametric
    /// (`a_regenerated_parametric(false)`) and for an offset curve (slot 12 of the node data, `offset_node`, is not
    /// null for the types 18 thru 21), else the bit of the type in 0x3D007A. O(1).
    pub(crate) fn an_angular_geometry_strict(&self, g: Id<GNode>) -> bool {
        if self.a_regenerated_parametric(g, false) || matches!(self.geometry(g).kind.0, 18..=21) {
            return false;
        }
        self.an_angular_geometry(g)
    }

    /// `DCM2_g_node::causes_tc_contradiction(a1, PARALLEL)` (0x5e6ac0) of `g`: with the direction classes of the two
    /// nodes (`direction_class`, 0xb37320) in the active types tables of `p`, the result is `!can_be_merged` (slot
    /// 36). With no direction class of one node, the result is `false`. O(m) in the items of the classes.
    ///
    /// # Panics
    ///
    /// For types tables that are not complete, and for the errors of slot 36 (task B.5).
    pub(crate) fn causes_parallel_contradiction(&mut self, p: Id<Partition>, g: Id<GNode>, a1: Id<GNode>) -> bool {
        let tt = self.active_tt(p);
        let this = self.type_classes.type_class(g, GComp::DIRECTION, tt);
        let other = self.type_classes.type_class(a1, GComp::DIRECTION, tt);
        let (Some(this), Some(other)) = (this, other) else {
            return false;
        };
        !self
            .can_be_merged(this, other)
            .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) stops at {e}"))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::SYMMETRY_STAR_D;
    use crate::model::NodeStatus;
    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::edit::status_slot;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// The points 1 and 2 symmetric about the line 3 (the x axis). The SYMMETRIC is active, thus each point has a
    /// star bond. The result also has the star d node of the point 1.
    fn mirror() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, Shape::Point([0.5, 1.0]));
        s.app.shapes.insert(2, Shape::Point([0.5, -1.0]));
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a SYMMETRIC");
        s.activate(d);
        let stack = s.star_stack(g[0]);
        let star_d = s.bonds[stack[0]].d_node;
        assert_eq!(s.d_nodes[star_d].kind, SYMMETRY_STAR_D);
        (s, g, star_d)
    }

    /// The status of `d` in the apply state of the system. O(1).
    fn status(s: &System<TestApp>, d: Id<DNode>) -> i32 {
        s.d_nodes[d].s_status[status_slot(s.globals.apply_state.0)]
    }

    /// Two points are not angular geometries and not on the axis: no rule acts, and no d node is made.
    #[test]
    fn two_points_off_the_axis_give_no_identical() {
        let (mut s, g, star_d) = mirror();
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        let count = s.d_nodes.len();
        assert!(!s.imply_symmetry_identicals(star_d, g[0], g[1], system));
        assert_eq!(s.symmetry_triangle(star_d, system), 0);
        assert!(!s.imply_symmetry_identicals_alignments(star_d));
        assert_eq!(s.d_nodes.len(), count);
        assert!(!s.bonds[s.d_nodes[star_d].bonds[0]].passive);
    }

    /// The prune of the whole star gives the status 15 to its three d nodes and writes 0 into the components.
    #[test]
    fn the_prune_of_a_star_d_node_prunes_the_whole_star() {
        let (mut s, _, star_d) = mirror();
        let star = s.symmetry_star_of_d(star_d).expect("a symmetry star");
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(3));
        s.prune_symmetry_star_d(star_d);
        for d in s.star_d_nodes(star) {
            assert_eq!(status(&s, d), NodeStatus::Redundant as i32);
            assert!(s.bonds[s.d_nodes[d].bonds[0]].passive);
        }
        assert_eq!(s.g_nodes[star].rigid_star.map(|r| r.component), Some(0));
    }

    /// A point on the axis is symmetric to itself. If its partner has the same identity class, the process prunes
    /// the whole star and gives `false`, with no new d node.
    #[test]
    fn a_self_symmetric_end_of_one_class_prunes_the_star() {
        let (mut s, g, star_d) = mirror();
        s.app.shapes.insert(1, Shape::Point([0.5, 0.0]));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        let on_axis = s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a COINCIDENT");
        s.activate(on_axis);
        s.g_nodes[g[0]].identity_class = 4;
        s.g_nodes[g[1]].identity_class = 4;
        s.g_nodes[g[2]].identity_class = 5;
        let main = s.main;
        let system = s.partitions[main].system_dimensions;
        let count = s.d_nodes.len();
        assert!(s.self_symmetric_with(g[0], g[2], false));
        assert!(!s.imply_symmetry_identicals(star_d, g[0], g[1], system));
        assert_eq!(s.d_nodes.len(), count);
        assert_eq!(status(&s, star_d), NodeStatus::Redundant as i32);
    }

    /// Two points give the alignment NOT_SPECIFIED, and two nodes with no alignment node give the sign 0.
    #[test]
    fn the_self_symmetry_alignment_of_two_points_is_not_specified() {
        let (s, g, star_d) = mirror();
        assert_eq!(s.self_symmetry_alignment(star_d, g[0], g[1]), 0);
        assert_eq!(s.relative_alignment_sign(s.main, g[0], g[1]), 0);
    }

    /// Two lines symmetric to themselves about the axis have no set, thus the alignment is NOT_SPECIFIED.
    #[test]
    fn two_self_symmetric_lines_with_no_set_give_no_alignment() {
        let (mut s, g, star_d) = mirror();
        s.app.shapes.insert(1, Shape::Line([1.0, 0.0], [0.0, 1.0]));
        s.app.shapes.insert(2, Shape::Line([2.0, 0.0], [0.0, 1.0]));
        let lines: Vec<_> = (1..=2).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.g_nodes[lines[0]].classes[0] = -2;
        s.g_nodes[lines[1]].classes[0] = -2;
        s.g_nodes[g[2]].classes[0] = 2;
        assert_eq!(s.self_symmetry_alignment(star_d, lines[0], lines[1]), 0);
    }
}
