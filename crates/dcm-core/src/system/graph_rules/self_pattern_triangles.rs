//! `DCM2_self_pattern_triangles(stack, sys_dims)` (0x7f2e50), the first part of the pin rule
//! `DCM2_constraints_implied_by_pin` (0x84ea50, refer to the module `pins`).
//!
//! A pattern gives a copy of each patterned geometry. If one line goes through a geometry and through its copy, the
//! line is parallel to a linear pattern. The rule finds such lines and makes the implied PARALLEL to the reference of
//! the pattern.
//!
//! # The search
//!
//! For each pattern node P of the stack (from the top), the rule walks the component of the patterned geometries of
//! P: the ends of the star d nodes of P (the type 42), their identicals, and the star partners. The logical
//! constraints of the types 6 and 7 (COINCIDENT and TANGENT) from this component to a geometry G out of it are the
//! candidates. Two candidates of the same type from two different identity classes of the component to the same
//! identity class of G make a triangle.
//!
//! # Measured with `gdb`
//!
//! In the generated model of the seed 17701 (the profile `wide`), the rule gives `true` in each prune of the evaluate:
//! the line g13 goes through the patterned point g11 and its copy g26 (two COINCIDENT d nodes). The rule makes the
//! PARALLEL of g13 and the reference line of the linear pattern (`DCM2_g_node::make_constraint`, 0x5f12d0, at
//! 0x7f3d1f). The port did not have the rule, thus the prune did fewer passes of its rules and the reads of the
//! fixed line with no cache in `DCM2_effectively_fixed::process_identities` (0x4cb400) were missing.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::numeric::cache::a_dimension;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;
use crate::system::type_classes::{GComp, TypeClass};
use crate::system::{Partition, System};

/// Bit 0 of the d node flag word (+296): an identity d node
const D_IDENTITY: u32 = 1;
/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default)
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// The geometry type of a star g node, which is never a candidate (decompiled line 310)
const STAR_KIND: GeometryKind = GeometryKind(15);

/// The result of the search for the second candidate of a triangle.
enum Triangle {
    /// The candidate does not make a triangle
    None,
    /// The triangle of two candidates gives a line that must be parallel to the reference of the pattern
    Parallel,
    /// The far geometry has more than 2 freedoms: a third candidate is necessary
    Third,
}

impl<F: Application> System<F> {
    /// `DCM2_self_pattern_triangles(stack, sys_dims)` (0x7f2e50) for the pattern nodes (the types 16 and 17) of the
    /// unknown list of `p`. The result is `true` if the rule makes a constraint. O(k · (n + b + c²)) for k pattern
    /// nodes, n nodes and b bonds in the components, and c candidates.
    ///
    /// The pin rule pushes the pattern nodes of the unknown list from the head, and this rule reads the stack from
    /// its top. Thus the sequence is the reverse of the list.
    ///
    /// # Panics
    ///
    /// For the paths with no port: the three candidates of a circle and the bond data of a circle (task B.4).
    pub(crate) fn self_pattern_triangles(&mut self, p: Id<Partition>) -> bool {
        let patterns: Vec<Id<GNode>> = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .filter(|&g| {
                matches!(
                    self.geometry(g).kind,
                    GeometryKind::LINEAR_PATTERN | GeometryKind::CIRCULAR_PATTERN
                )
            })
            .collect();
        let mut count = 0;
        for &pattern in patterns.iter().rev() {
            count += self.self_pattern_triangles_of(p, pattern);
        }
        count > 0
    }

    /// The body of the loop of [`Self::self_pattern_triangles`] for one pattern node P (decompiled lines 160 to 200
    /// and 202 to 773). The result is the count of the new constraints. O(n + b + c²).
    ///
    /// 1. The flag F1 goes on the two ends of each active star d node (the type 42) of P, and on their active
    ///    identicals (`set_flag_on_identicals`, 0x5efc50).
    /// 2. For each active star d node of P from the head, whose first end A (slot 282) has no flag F2: the walk of
    ///    [`Self::self_pattern_candidates`] from A gives the candidates, and [`Self::self_pattern_make`] tests them.
    fn self_pattern_triangles_of(&mut self, p: Id<Partition>, pattern: Id<GNode>) -> u32 {
        let stars: Vec<Id<GNode>> = self
            .active_bonds(pattern)
            .into_iter()
            .map(|h| self.bonds[h].d_node)
            .filter(|&d| self.d_nodes[d].kind == PATTERN_STAR_D)
            .map(|d| {
                self.pattern_star_of_d(d)
                    .expect("a d node of the type 42 is a star d node of a pattern star")
            })
            .collect();
        let mut f1 = HashSet::new();
        for &star in &stars {
            for end in [self.gact_node(star), self.goth_node(star)] {
                if !f1.contains(&end) {
                    self.flag_active_identicals(end, &mut f1);
                }
            }
        }
        let mut f2 = HashSet::new();
        let mut count = 0;
        for star in stars {
            let start = self.gact_node(star);
            if !f2.insert(start) {
                continue;
            }
            let candidates = self.self_pattern_candidates(pattern, start, &f1, &mut f2);
            count += self.self_pattern_make(p, pattern, &candidates);
        }
        count
    }

    /// The walk of the component of `start` (decompiled lines 212 to 443). The result is the stack of the candidates
    /// in its push sequence. O(n + b) in the nodes and the bonds of the component.
    ///
    /// A work stack starts with `start`. The walk takes the node X at the top, and reads its active bonds from the
    /// head. A bond of a dimension (`DCM2_v_node::a_dimension`, 0xb86360) does nothing. For the other bonds, with Y
    /// the other node:
    ///
    /// - An identity d node with Y with no flag F2: Y gets F2 and goes onto a second stack.
    /// - Else a star d node of P (slot 290 is P): the star partner Q of X (`DCM2_h_node::star_partner`, 0x61dd70)
    ///   with no flag F2 gets F2 and goes onto the second stack.
    /// - Else, if Y has no flag F1, is not a star g node (the type 15), and is not
    ///   [`Self::self_patterned`] for P: the bond is a candidate.
    ///
    /// Then each node of the second stack from its top goes onto the work stack.
    fn self_pattern_candidates(
        &self,
        pattern: Id<GNode>,
        start: Id<GNode>,
        f1: &HashSet<Id<GNode>>,
        f2: &mut HashSet<Id<GNode>>,
    ) -> Vec<Id<Bond>> {
        let mut work = vec![start];
        let mut candidates = Vec::new();
        while let Some(x) = work.pop() {
            let mut next = Vec::new();
            for h in self.active_bonds(x) {
                let d = self.bonds[h].d_node;
                if a_dimension(self.d_nodes[d].kind) {
                    continue;
                }
                let y = self.other_node(h);
                if self.d_nodes[d].flags & D_IDENTITY != 0 && !f2.contains(&y) {
                    f2.insert(y);
                    next.push(y);
                    continue;
                }
                let star_of_pattern = self.d_nodes[d].kind == PATTERN_STAR_D
                    && self
                        .pattern_star_of_d(d)
                        .is_some_and(|star| self.star_third_node(star) == pattern);
                if star_of_pattern {
                    let star = self.pattern_star_of_d(d).expect("the star of the d node exists");
                    let partner = self
                        .star_partner_of(star, x)
                        .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
                    if f2.insert(partner) {
                        next.push(partner);
                    }
                } else if !f1.contains(&y) && self.geometry(y).kind != STAR_KIND && !self.self_patterned(y, pattern) {
                    candidates.push(h);
                }
            }
            work.extend(next.into_iter().rev());
        }
        candidates
    }

    /// The tests of the candidates (decompiled lines 448 to 763). `candidates` is in its push sequence, and the
    /// original reads it from its top: the index i is the item i from the top. The result is the count of the new
    /// constraints. O(c²) for c candidates, plus the makes.
    ///
    /// For each candidate h (the index i) of the type 6 or 7, with G the other node of h: with a linear pattern, G
    /// must be a line, and with a circular pattern a point, a circle, or the type 12. Then each candidate k after h
    /// (the index i + 1 and more) with the type of h, whose node is not in the identity class of the node of h (a
    /// positive class), and whose other node has the type of G and the positive identity class of G, makes a
    /// triangle ([`Self::self_pattern_triangle`]).
    fn self_pattern_make(&mut self, p: Id<Partition>, pattern: Id<GNode>, candidates: &[Id<Bond>]) -> u32 {
        let from_top: Vec<Id<Bond>> = candidates.iter().rev().copied().collect();
        let pattern_kind = self.geometry(pattern).kind;
        let mut count = 0;
        for (i, &h) in from_top.iter().enumerate() {
            let kind = self.d_nodes[self.bonds[h].d_node].kind;
            if !matches!(kind, ConstraintKind::COINCIDENT | ConstraintKind::TANGENT) {
                continue;
            }
            let far = self.other_node(h);
            let far_kind = self.geometry(far).kind;
            let allowed = match pattern_kind {
                GeometryKind::LINEAR_PATTERN => far_kind == GeometryKind::LINE,
                GeometryKind::CIRCULAR_PATTERN => matches!(far_kind.0, 0 | 2 | 12),
                _ => true,
            };
            if !allowed {
                continue;
            }
            let near = self.bonds[h].g_node;
            for j in i + 1..from_top.len() {
                let k = from_top[j];
                if !self.same_triangle_side(h, k, kind, &[near]) {
                    continue;
                }
                match self.self_pattern_triangle(pattern, far) {
                    Triangle::None => {}
                    Triangle::Third => self.self_pattern_third(&from_top[j + 1..], h, k, far),
                    Triangle::Parallel => {
                        if self.self_pattern_parallel(p, pattern, h, k, far) {
                            count += 1;
                        }
                    }
                }
            }
        }
        count
    }

    /// The tests of a candidate `k` for the candidate `h` of the type `kind` (decompiled lines 488 to 499 and 517 to
    /// 523): `k` has the type `kind`, the identity class of its node is not a positive class of a node of `nears`,
    /// and its other node has the type and the positive identity class of the other node of `h`. O(1).
    fn same_triangle_side(&self, h: Id<Bond>, k: Id<Bond>, kind: ConstraintKind, nears: &[Id<GNode>]) -> bool {
        if self.d_nodes[self.bonds[k].d_node].kind != kind {
            return false;
        }
        let class = self.g_nodes[self.bonds[k].g_node].identity_class;
        if class > 0 && nears.iter().any(|&n| self.g_nodes[n].identity_class == class) {
            return false;
        }
        let (far, far2) = (self.other_node(h), self.other_node(k));
        let far_class = self.g_nodes[far2].identity_class;
        self.geometry(far).kind == self.geometry(far2).kind
            && far_class > 0
            && far_class == self.g_nodes[far].identity_class
    }

    /// The decision for a triangle with the far node G (decompiled lines 504 to 506): nothing if G is
    /// [`Self::self_patterned`] for P, a third candidate if G does not have 2 freedoms (+136), else a PARALLEL. O(1).
    fn self_pattern_triangle(&self, pattern: Id<GNode>, far: Id<GNode>) -> Triangle {
        if self.self_patterned(far, pattern) {
            Triangle::None
        } else if self.g_nodes[far].freedoms == 2 {
            Triangle::Parallel
        } else {
            Triangle::Third
        }
    }

    /// The search of a third candidate (decompiled lines 507 to 531) in `rest` (the candidates after `k`). The
    /// third candidate has the type of `h`, its node is not in the classes of the nodes of `h` and of `k`, and its
    /// other node is in the class of G. O(c).
    ///
    /// # Panics
    ///
    /// If G has 3 freedoms and the search finds a third candidate (decompiled lines 532 to 653): the bond data test
    /// `DCM2_pat_top_self_patterned` of three bonds (0x7fd990), `causes_tc_contradiction`, and the make of a
    /// COINCIDENT or a CONCENTRIC come with task B.4.
    fn self_pattern_third(&self, rest: &[Id<Bond>], h: Id<Bond>, k: Id<Bond>, far: Id<GNode>) {
        let kind = self.d_nodes[self.bonds[h].d_node].kind;
        let nears = [self.bonds[h].g_node, self.bonds[k].g_node];
        for &third in rest {
            if !self.same_triangle_side(h, third, kind, &nears) {
                continue;
            }
            assert!(
                self.g_nodes[far].freedoms != 3,
                "the three candidates of a geometry with 3 freedoms in DCM2_self_pattern_triangles (0x7f2e50, \
                 decompiled lines 532 to 653) come with task B.4"
            );
        }
    }

    /// The PARALLEL of a triangle of the candidates `h` and `k` with the far node G (decompiled lines 657 to 697 and
    /// 737 to 754). The result is `true` if the function makes the PARALLEL. O(n) for the make.
    ///
    /// 1. R is the pattern reference of P (slot 369, +528). `DCM2_g_node::allowed_implication(G, R)` must be `true`,
    ///    and G must be a line.
    /// 2. The bond data of the pairs of `h` and of `k` (`DCM2_collect_bond_data`, 0x61e030): the geometry that moves
    ///    is G.
    /// 3. G and R must not be parallel (`DCM2_g_node::parallel`, 0x48d0b0) or perpendicular (0x48d0d0).
    /// 4. `DCM2_pat_top_self_patterned` of the two bond data (0x7fd7b0) must be `true`.
    /// 5. With `collect_constraint_loops(0)`: a `DCM2_constraint_loop` ("implied_self_patterned") with the d nodes of
    ///    `h` and `k`, `add_path(G, G2, 1024)` and `add_path(G, G2, 1)` (0x318e10) with G2 the other node of `k`, and
    ///    `stack_pattern_path` of the nodes of `h` and `k` ([`Self::stack_pattern_path`]). Measured with `gdb` in the
    ///    seed 17701: the d nodes of `h` and `k`, the third star d node of the pattern star, and the new PARALLEL.
    /// 6. `make_constraint(G, PARALLEL, R, sys_dims, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0). The new d
    ///    node is the last member of the loop.
    ///
    /// # Panics
    ///
    /// As [`pat_top_self_patterned`] and [`Self::stack_pattern_path`].
    fn self_pattern_parallel(
        &mut self,
        p: Id<Partition>,
        pattern: Id<GNode>,
        h: Id<Bond>,
        k: Id<Bond>,
        far: Id<GNode>,
    ) -> bool {
        let reference = self.pattern_reference(pattern);
        if !self.allowed_implication(far, reference) || self.geometry(far).kind != GeometryKind::LINE {
            return false;
        }
        let pair = |b: Id<Bond>| self.bonds[b].pair.expect("a bond of a d node has a pair");
        let partner_kind = self.load_into_bond(pair(h), false).0.gm_type_f();
        let _ = self.load_into_bond(pair(k), false);
        if self.same_parallel_class(far, reference) || self.perpendicular(far, reference) {
            return false;
        }
        if !pat_top_self_patterned(partner_kind) {
            return false;
        }
        let looped = self.collect_constraint_loops(p, 0).then(|| {
            let (d1, d2) = (self.bonds[h].d_node, self.bonds[k].d_node);
            let far2 = self.other_node(k);
            let mut members = vec![d1, d2];
            members.extend(self.equivalence_path(far, far2, GComp::LINE_OFFSET));
            members.extend(self.equivalence_path(far, far2, GComp::DIRECTION));
            let (near1, near2) = (self.bonds[h].g_node, self.bonds[k].g_node);
            members.extend(self.stack_pattern_path(p, near1, near2, pattern, false));
            members
        });
        let new = self.make_self_pattern_parallel(p, far, reference);
        if let Some(mut members) = looped {
            members.push(new);
            self.partitions[p].plan.zero_triangle_loops.push(members);
        }
        true
    }

    /// `DCM2_g_node::stack_pattern_path(a1, pattern, stack, around)` (0x27fa00) of `g`: the d nodes of a path from
    /// `g` to `a1` through the identities and the pattern stars of P, from the top of the stack. O(n + b) for the
    /// walks.
    ///
    /// The function acts only with the byte +16 of the manager globals (0 in the port), option 1038100, or option
    /// 10510 more than 0. c is the component of the type of `g` (`DCM2_g_component`), and C1 and C2 the type classes
    /// of `g` and `a1` for c in the active tt (slot 334).
    ///
    /// - With C1 = C2 and `around` false: the d nodes of `stack_equivalence_path(a1, c)` from `g`
    ///   ([`Self::equivalence_path`]). With `around`, the walk of the pattern stars follows also for C1 = C2: it is
    ///   the path around a closed pattern.
    /// - Else `propagate_pattern_path` ([`Self::propagate_pattern_path`]) gives a stack of the star bonds from C1 to
    ///   C2. For each bond h from its top: the third star d node of the star of h (`DCM2_star_d_node::third_bond`,
    ///   0x9cbec0, the star +544) goes on the stack, then the equivalence path from the node X (first `a1`) to the
    ///   star partner of h, and X becomes the node of h. At the end, the equivalence path from X to `g`.
    ///
    /// # Panics
    ///
    /// For two different classes with no class of `g`: the original reads a null class.
    pub(super) fn stack_pattern_path(
        &self,
        p: Id<Partition>,
        g: Id<GNode>,
        a1: Id<GNode>,
        pattern: Id<GNode>,
        around: bool,
    ) -> Vec<Id<DNode>> {
        let options = &self.globals.options;
        if !(options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0) {
            return Vec::new();
        }
        let comp = GComp::of_kind(self.geometry(g).kind);
        let tt = self.active_tt(p);
        let c1 = self.type_classes.type_class(g, comp, tt);
        let c2 = self.type_classes.type_class(a1, comp, tt);
        if c1 == c2 && !around {
            return self.equivalence_path(g, a1, comp);
        }
        let c1 = c1.expect("stack_pattern_path (0x27fa00) reads the type class of the start node");
        let mut bonds = Vec::new();
        let mut flagged = HashSet::from([c1]);
        // The d3_stl stack of the result grows down: the pushes are in their sequence, and the reader takes the top.
        let mut pushes = Vec::new();
        if self.propagate_pattern_path(c1, c2, comp, pattern, &mut bonds, &mut flagged, None) {
            let mut x = a1;
            for &h in bonds.iter().rev() {
                let star = self
                    .pattern_star_of_d(self.bonds[h].d_node)
                    .expect("a bond of propagate_pattern_path is a pattern star bond");
                pushes.push(self.star_data_of(star).d_nodes[2].expect("a star has its third star d node"));
                let partner = self
                    .star_partner_of(star, self.bonds[h].g_node)
                    .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
                pushes.extend(self.equivalence_path(x, partner, comp).into_iter().rev());
                x = self.bonds[h].g_node;
            }
            pushes.extend(self.equivalence_path(x, g, comp).into_iter().rev());
        }
        pushes.reverse();
        pushes
    }

    /// `propagate_pattern_path(C, target, c, pattern, stack, flagged, star)` (0x27aae0, static): `true` if a walk
    /// from the class C through the pattern stars of P gets to the class `target`. The bonds of the walk go onto
    /// `bonds`. O(i) for the bond items of the classes of the walk.
    ///
    /// Each bond item of C from the head, with a d node whose two bonds are not passive (slot 106), of the type 42,
    /// of a star that is not `star`, and whose pattern node (the third star end) is P: with Q the star partner of the
    /// bond h and D the class of Q for c (slot 334), D gets the flag. If D is `target`, h goes onto the stack and the
    /// result is `true`. If D had the flag, the walk takes the next item. Else h goes onto the stack, and the walk
    /// continues from D with the star of h. A `false` result removes h from the stack.
    #[allow(clippy::too_many_arguments)]
    fn propagate_pattern_path(
        &self,
        class: Id<TypeClass>,
        target: Option<Id<TypeClass>>,
        comp: GComp,
        pattern: Id<GNode>,
        bonds: &mut Vec<Id<Bond>>,
        flagged: &mut HashSet<Id<TypeClass>>,
        from_star: Option<Id<GNode>>,
    ) -> bool {
        let tt = self.type_classes.class(class).tt;
        for &item in &self.type_classes.class(class).items {
            let h = self
                .type_classes
                .item(item)
                .expect("a bond item of a class exists")
                .bond;
            let d = self.bonds[h].d_node;
            let [b1, b2] = self.d_nodes[d].bonds;
            if self.bonds[b1].passive && self.bonds[b2].passive {
                continue;
            }
            if self.d_nodes[d].kind != PATTERN_STAR_D {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a d node of the type 42 is a star d node of a pattern star");
            if Some(star) == from_star || self.star_third_node(star) != pattern {
                continue;
            }
            let partner = self
                .star_partner_of(star, self.bonds[h].g_node)
                .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
            let next = self
                .type_classes
                .type_class(partner, comp, tt)
                .expect("propagate_pattern_path (0x27aae0) reads the type class of the star partner");
            let new = flagged.insert(next);
            if Some(next) == target {
                bonds.push(h);
                return true;
            }
            if !new {
                continue;
            }
            bonds.push(h);
            if self.propagate_pattern_path(next, target, comp, pattern, bonds, flagged, Some(star)) {
                return true;
            }
            bonds.pop();
        }
        false
    }

    /// `DCM2_g_node::make_constraint(PARALLEL, R, sys_dims, null, null, NOT_SPECIFIED, false, true)` (0x5f12d0) on
    /// the line G. O(n) in the g nodes of the partition.
    ///
    /// The type 4 calls 0x5f0ff0 ([`Self::make_constraint`]): the d node at the head of the system dimension list,
    /// slot 39 (`just_constructed`), and slot 51 (`initialise`) with slot 258 ([`Self::set_alignment`]) and slot 210
    /// ([`Self::update_type_classes_of_new_d`]). Then `update_parallel_class(R, +148 of G)` (0x5e2850). The alignment
    /// is not specified, thus `DCM2_pp_alignment_handler::add_constraint` does not occur.
    fn make_self_pattern_parallel(&mut self, p: Id<Partition>, line: Id<GNode>, reference: Id<GNode>) -> Id<DNode> {
        let list = self.partitions[p].system_dimensions;
        let d = self.make_constraint(line, reference, ConstraintKind::PARALLEL, list);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
        let class = self.g_nodes[line].classes[0];
        self.update_parallel_class(p, reference, class);
        d
    }
}

/// `DCM2_pat_top_self_patterned(b1, b2, pattern)` (0x7fd7b0) with `first` the type of the partner of b1
/// (`gm_type_f`): `true` for a point (the type 0), `false` for a type that is not 2 or 3. O(1).
///
/// # Panics
///
/// For a circle or an ellipse (the types 2 and 3): the compare of the help points or the near points of the two bonds
/// comes with task B.4.
fn pat_top_self_patterned(first: GeometryKind) -> bool {
    match first.0 {
        0 => true,
        2 | 3 => panic!(
            "DCM2_pat_top_self_patterned (0x7fd7b0) of a bond to a circle or an ellipse comes with task B.4 (the help \
             points and DCM2_gm_near_point)"
        ),
        _ => false,
    }
}
