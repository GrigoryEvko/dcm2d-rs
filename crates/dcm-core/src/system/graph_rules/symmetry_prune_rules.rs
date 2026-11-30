//! The rules of `DCM2_prune_implied_by_symmetry` (0xa810c0) other than the ladders (task B.4, part v): the guards of
//! the rules that act only with a spline, a conic, or a pattern, and the sequence of the rules after
//! `prune_simple_constraints`.
//!
//! Measured with `gdb` (a breakpoint on each call site in 0xa810c0 and on its return address, on each call instruction
//! of the rules, and on the graph functions `make_constraint`, `DCM2_d_node::prune`, `DCM2_star_d_node::prune`,
//! `DCM2_d_node::erase`, the node counter 0x663950, `set_status`, and the two `passify` functions):
//!
//! - `x2_comsol_mirror`: 14 calls. The calls 1 to 6 return at the entry test (the SYMMETRIC count is 0). In the calls 7
//!   to 14, each rule other than `prune_simple_constraints` gives 0, calls no frustum function, and gets no hit on the
//!   graph functions. The gate of the type 41 rules (`use_type_classes`) is true (the byte +16 is 0, option 1038100 is
//!   off, and option 10510 is 1). The calls 8, 13, and 14 have one active type 41 d node.
//! - `b4_comsol`, `b4_symmetric_points`, `b4s_symmetric_lines`, `j1_b4_journal`, and `s5_add_d3_stub`: each rule gives
//!   0 with no hit. `b4e_comsol_shared_end` and `cb_deduce` have no call with a SYMMETRIC count.
//! - 2368 generated models with a SYMMETRIC constraint (1387 COMSOL and 981 CAD): only two rules act.
//!   `prune_coi_on_self_symmetric_circle` gives 1 and prunes a COINCIDENT (status 14) in the COMSOL seed 4905, and
//!   `prune_symmetries` gives 0 but prunes d nodes and star d nodes in 21 calls of the CAD seed 12848. The two models
//!   are stops of the port. The pattern rules and `prune_symmetry_concentric_to_conic` do not pass their
//!   entry tests in any model. `prune_self_sym_spline_tans` reads the classes in the CAD models with a spline, with
//!   no act.
//!
//! The spline, conic, and pattern rules return at once in the measured calls, because their counts are 0. Each guard
//! reads the entry test of the body, and stops by name where the body starts.

use dcm_frustum::app::Application;

use crate::branch;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::spline_interp::G_COI;
use crate::system::type_classes::TypeClass;
use crate::system::{Partition, System};

/// The internal type 41 (`AXIS_SYMMETRY`): the star d node of a symmetry star on the axis
const AXIS_SYMMETRY: i32 = 41;
/// The internal type 42: the star d node of a pattern star that `prune_patterns` (0xa59200) reads
const PATTERN_STAR_D: i32 = 42;
/// The internal type 40 (`SYMMETRY`): the star d node of a symmetry star on an end
const SYMMETRY_D: i32 = 40;
/// The geometry type of a linear pattern node (16)
const LINEAR_PATTERN: i32 = 16;
/// The geometry type of a spline (5)
const SPLINE: i32 = 5;
/// The geometry type of a conic (6)
const CONIC: i32 = 6;
/// The index of the table that `prune_self_sym_spline_tans` reads: the pointer +64 of the types tables (the tables
/// start at +16), the mask 0x4001
const SPLINE_SHAPE_TABLE: usize = 6;
/// `DCM_BS_DEPENDENCE_INTERP`: the dependence (+40) for which `an_interp_dependent_spline` (0x987ed0) gives 1
const INTERP: i32 = 1;

impl<F: Application> System<F> {
    /// The active type 41 d nodes of `list`, in its sequence. A d node is active if its first bond is not passive
    /// (`*(d + 120) + 52 != 1`). O(d).
    pub(in crate::system) fn active_axis_symmetries(&self, list: &[Id<DNode>]) -> Vec<Id<DNode>> {
        list.iter()
            .copied()
            .filter(|&d| self.d_nodes[d].kind.0 == AXIS_SYMMETRY && !self.bonds[self.d_nodes[d].bonds[0]].passive)
            .collect()
    }

    /// The first bonds of the two end star d nodes of the symmetry star of the type 41 d node `d`: slot 288
    /// (`symmetry_star`) gives the star, and its +528 and +536 give the star d nodes of gact and of goth. The rules
    /// read their first bonds (+120). O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a symmetry star.
    pub(in crate::system) fn symmetry_end_bonds(&self, d: Id<DNode>) -> [Id<Bond>; 2] {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a type 41 d node is a star d node of a symmetry star");
        let data = self.g_nodes[star]
            .star
            .as_deref()
            .expect("a star g node has its star data (+528 thru +559)");
        data.d_nodes[..2]
            .iter()
            .map(|x| self.d_nodes[x.expect("a symmetry star has three star d nodes")].bonds[0])
            .collect::<Vec<_>>()
            .try_into()
            .expect("two end bonds")
    }

    /// The guard of `prune_spline_symmetries(local, splines)` (0xa5b980, the call at 0xa8114e) and of
    /// `DCM2_prune_spline_sym_sym(local, gd)` (0x9ada40, the call at 0xa8115b). The two functions return 0 at once if
    /// the spline count (global data +28) is 0. Else their body reads each active type 41 d node of the local list
    /// whose gact (slot 282) is a spline (the geometry type 5). O(d).
    ///
    /// # Panics
    ///
    /// For such a d node: the two rules come with task B.4.
    pub(in crate::system) fn guard_spline_symmetries(&self, p: Id<Partition>, local: &[Id<DNode>]) {
        if self.partitions[p].global_data.splines == 0 {
            return;
        }
        for d in self.active_axis_symmetries(local) {
            let (gact, ..) = self.symmetry_star_nodes(d);
            assert!(
                self.geometry(gact).kind != GeometryKind(SPLINE),
                "prune_spline_symmetries (0xa5b980) and DCM2_prune_spline_sym_sym (0x9ada40) of a symmetry star of \
                 splines come with task B.4"
            );
        }
    }

    /// The guard of `prune_symmetry_concentric_to_conic(local, gd)` (0xa4fe40, the calls at 0xa81177 and 0xa815e7).
    /// 0xa810c0 calls it only if the conic count (global data +32) is not 0. Its body reads each active type 41 d node
    /// whose gact is a conic (the type 6): `concentric_point` of the two ends and `symmetry_bond` can find a d node,
    /// which gets `prune(14)`. O(d).
    ///
    /// # Panics
    ///
    /// For such a d node: the rule comes with task B.4.
    pub(in crate::system) fn guard_symmetry_concentric_to_conic(&self, p: Id<Partition>, local: &[Id<DNode>]) {
        if self.partitions[p].global_data.conics == 0 {
            return;
        }
        for d in self.active_axis_symmetries(local) {
            let (gact, ..) = self.symmetry_star_nodes(d);
            assert!(
                self.geometry(gact).kind != GeometryKind(CONIC),
                "prune_symmetry_concentric_to_conic (0xa4fe40) of a symmetry star of conics comes with task B.4"
            );
        }
    }

    /// `prune_self_sym_spline_tans(system)` (0xa52d40, the calls at 0xa8134b and 0xa815b5) up to the act. The
    /// function returns 0 without `use_type_classes`. Else its body needs a SYMMETRIC count (global data +52) that is
    /// more than one. Then it reads the classes of the table +64 of the types tables of the global data (+272 + 8·tt, with tt the
    /// dword +216): the table of the index 6, from the head. O(k·(i + m)) for k classes with i bond items and m
    /// conditions.
    ///
    /// For each class that is not empty and has no contradiction, with S its simplest node
    /// ([`Self::simplest_node`]):
    ///
    /// 1. Slot 52 of the node data of S (`an_interp_dependent_spline`) must give 1: a spline with the dependence
    ///    `INTERP` (+40 is 1). The base function of the other node data gives 0.
    /// 2. [`Self::can_be_self_symmetric`] of S must give 1.
    /// 3. C1 and C2 are the point classes ([`Self::point_class`]) of the g nodes of the first condition (slot 55 with
    ///    0) and of the last condition (`n_interp_conditions` − 1). C1 and C2 must have no contradiction, and they must
    ///    be different.
    /// 4. `symmetric_about(C1, C2, stack, true, null)` ([`Self::symmetric_about`]) must give `true`. Then the act
    ///    of the rule starts.
    ///
    /// A partition with no spline (+28 is 0) has no class whose simplest node is a spline, thus the port returns
    /// before `tables_of`.
    ///
    /// Measured with `gdb`: in `x2_comsol_mirror` the body stops after the two option reads. In the generated CAD
    /// models of the seeds 475, 1430, and 8749 (a SYMMETRIC count 3 and a spline), the loop reads 15 to 18 classes,
    /// and slot 52 gives 0 for each. In the CAD seeds 10771 (three calls) and 2933 (five calls) one class has a
    /// spline as its simplest node: slot 52 gives 1, `can_be_self_symmetric` gives 1, the two point classes are
    /// different, and `symmetric_about` gives 0. Slot 108 and slot 109 of the spline geometry are
    /// `parametric_lower_extension` and `parametric_upper_extension`, and slot 70 is `has_limits`.
    ///
    /// # Panics
    ///
    /// For the act after `symmetric_about` gives `true` (`self_symmetric_dependees`, 0x99ec60, `prune(4)`, and the
    /// constraint loop): task B.4. Also as `TypeClasses::tables_of` for incomplete classes, for a condition with no g
    /// node or a g node with no point class (the original reads a null pointer), and for a split spline.
    pub(in crate::system) fn guard_self_sym_spline_tans(&self, p: Id<Partition>) {
        let gd = &self.partitions[p].global_data;
        if !self.use_type_classes() || gd.symmetric <= 1 || gd.splines == 0 {
            return;
        }
        let tt = u8::try_from(gd.types_table).expect("the types table index is 0 or 1");
        let tables = self.type_classes.tables_of(p, tt);
        for &c in &tables.classes[SPLINE_SHAPE_TABLE] {
            let class = self.type_classes.class(c);
            if class.members.is_empty() || class.includes_contradiction() {
                continue;
            }
            let g = self
                .simplest_node(c)
                .expect("simplest_node (0xb351b0) of a class with a member of a type with a component");
            let spline = self.geometry(g).kind == GeometryKind(SPLINE);
            if !spline || self.spline(g).dependence != INTERP || !self.can_be_self_symmetric(g) {
                continue;
            }
            let first = self.spline_end_class(g, 0);
            if self.type_classes.class(first).includes_contradiction() {
                continue;
            }
            let n = self.spline(g).conditions.len();
            let last = self.spline_end_class(g, n.wrapping_sub(1));
            if first == last || self.type_classes.class(last).includes_contradiction() {
                continue;
            }
            assert!(
                self.symmetric_about(first, last, true).is_empty(),
                "the act of prune_self_sym_spline_tans (0xa52d40) after symmetric_about gives true \
                 (self_symmetric_dependees, 0x99ec60) comes with task B.4"
            );
        }
    }

    /// `DCM2_spline_g_node_data::can_be_self_symmetric()` (0x998a80) of the spline `g`. O(m) in the m conditions.
    ///
    /// 1. `DCM2_g_node::changing_shape` (0x6ff210) gives 0: the system object +3280 is null in the port.
    /// 2. The extensions of the geometry (slot 109, `parametric_upper_extension`, +480, and slot 108,
    ///    `parametric_lower_extension`, +472) are null for an application spline.
    /// 3. Slot 52 (`an_interp_dependent_spline`, the base function of the spline data): the dependence (+40) must be
    ///    1, else 0.
    /// 4. Slot 70 (`has_limits`) gives the result v. No limits gives 0.
    /// 5. The parameterisation (+48) 0, 2, 3, or 4 (`sub 2`, `cmp 2`, and `jbe`): each condition from the index 0 to
    ///    `n_interp_conditions` (+336) must have the type `G_COI` (1), the duration 1, and |weight − 1| not more than
    ///    the relative resolution (manager globals +104). A condition that fails gives 0. Then the result is v.
    /// 6. Each other parameterisation gives 0.
    ///
    /// # Panics
    ///
    /// For a split spline: `n_interp_conditions` and `ic_node` of a split child (task B.3).
    #[must_use]
    pub fn can_be_self_symmetric(&self, g: Id<GNode>) -> bool {
        assert!(
            !self.split_nodes.parent.contains_key(&g),
            "DCM2_split_child_data::n_interp_conditions of can_be_self_symmetric (0x998a80) of a split spline comes \
             with task B.3"
        );
        let spline = self.spline(g);
        if spline.dependence != INTERP || !spline.limits.limited {
            return false;
        }
        if !matches!(spline.parameterisation, 0 | 2..=4) {
            return false;
        }
        let relative = self.globals.resolutions.relative;
        (0..spline.conditions.len()).all(|i| {
            let ic = self.ic_node(g, i);
            // `comisd` and `ja` (0x998bc8): a NaN difference passes.
            ic.kind == G_COI && ic.duration == 1 && branch::jbe((ic.weight - 1.0).abs(), relative)
        })
    }

    /// The point class ([`Self::point_class`]) of the g node of the condition `i` of the spline `g` (slot 55 with i
    /// and 0, then `DCM2_ic_node::gnode`, +104). O(m) in the m conditions.
    ///
    /// # Panics
    ///
    /// For a condition with no g node, or a g node with no point class: the original reads a null pointer.
    fn spline_end_class(&self, g: Id<GNode>, i: usize) -> Id<TypeClass> {
        let node = self
            .ic_node(g, i)
            .g_node
            .expect("the condition of a self symmetric spline has a g node (DCM2_ic_node::gnode, 0x620cc0)");
        self.point_class(node)
            .expect("the g node of a condition of a self symmetric spline has a point class (0xb37380)")
    }

    /// `prune_patterns(local, gd)` (0xa59200, the calls at 0xa8135e, 0xa8150c, and 0xa815d0): the result is `true` if
    /// the rule pruned a star d node. O(d·s·b) for the d nodes of `local`, the s symmetry star bonds of each gact, and
    /// the b pattern star bonds of each partner.
    ///
    /// The function returns 0 if the PATTERNED count (global data +80) is 0. Else, for each d node of `local` from the
    /// head with the type 42 and an active first bond (+120, +52 not 1), its pattern star S (slot 291) gets the flag of
    /// the function, one time only (a star with the flag goes to the next d node). The flags go at the end. Then, for
    /// a linear pattern node P of S (slot 290, the geometry type 16), with gact G and goth H of the d node (slots 282
    /// and 283), and m the multiplier (slot 293, `pattern_multiplier(G, H)`):
    ///
    /// 1. For each active SYMMETRY star bond h of G (`store_all_active(40)`, from the top of the stack) whose axis X
    ///    (slot 287) is parallel to P (`DCM2_g_node::parallel`, [`Self::same_parallel_class`]): Q is the star partner
    ///    of h.
    /// 2. For each active type 42 bond k of Q (from the top) whose pattern star has P as the node of its third star d
    ///    node (+544): Z is the star partner of k, and m2 the multiplier of the d node of k (slot 293 with the g node
    ///    of k and Z).
    /// 3. If m = m2 and `DCM2_g_node::symmetric_with(H, Z, X)` (0xade860, [`Self::symmetric_with`]): slot 58 of the d
    ///    node of k (`DCM2_star_d_node::prune(14)`, 0x9caf90), and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of the prune (refer to `prune_rigid_star_whole`).
    pub(in crate::system) fn prune_patterns(&mut self, p: Id<Partition>, local: &[Id<DNode>]) -> bool {
        if self.partitions[p].global_data.patterned == 0 {
            return false;
        }
        let mut flagged = std::collections::HashSet::new();
        let mut result = false;
        for &d in local {
            if self.d_nodes[d].kind.0 != PATTERN_STAR_D || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let star = self
                .pattern_star_of_d(d)
                .expect("a type 42 d node is a star d node of a pattern star");
            if !flagged.insert(star) {
                continue;
            }
            let pattern = self.star_third_node(star);
            if self.geometry(pattern).kind != GeometryKind(LINEAR_PATTERN) {
                continue;
            }
            let (gact, goth) = (self.gact_node(star), self.goth_node(star));
            let m = self.star_d_multiplier(d, gact, goth);
            let mut symmetries = Vec::new();
            self.store_active_bonds_of_kind(gact, ConstraintKind(SYMMETRY_D), None, &mut symmetries);
            for h in symmetries.into_iter().rev() {
                let axis = self.star_axis(self.bonds[h].d_node);
                if !self.same_parallel_class(axis, pattern) {
                    continue;
                }
                let partner = self.star_partner(h);
                let mut patterns = Vec::new();
                self.store_active_bonds_of_kind(partner, ConstraintKind(PATTERN_STAR_D), None, &mut patterns);
                for k in patterns.into_iter().rev() {
                    let other = self.bonds[k].d_node;
                    let other_star = self
                        .pattern_star_of_d(other)
                        .expect("a type 42 d node is a star d node of a pattern star");
                    if self.star_third_node(other_star) != pattern {
                        continue;
                    }
                    let end = self.bonds[k].g_node;
                    let z = self
                        .star_partner_of(other_star, end)
                        .expect("an end of a pattern star has a partner (DCM2_h_node::star_partner)");
                    if m == self.star_d_multiplier(other, end, z) && self.symmetric_with(goth, z, axis) {
                        self.prune_rigid_star_whole(other_star, crate::model::status::NodeStatus::Pruned);
                        result = true;
                    }
                }
            }
        }
        result
    }

    /// Slot 293 (`pattern_multiplier(a, b)`) of the star d node `d` of a pattern star:
    /// [`Self::signed_pattern_multiplier`] of the PATTERNED d node of the star (+560). O(1).
    fn star_d_multiplier(&self, d: Id<DNode>, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let origin = self
            .pattern_star_origin(d)
            .expect("a pattern star has its PATTERNED d node (+560)");
        self.signed_pattern_multiplier(origin, a, b)
    }

    /// The guard of `prune_directed_distance_patterns(list)` (0xa51260, the calls at 0xa8136e and 0xa81528) with the
    /// system radius list (+152). Its body reads each active r node for which slot 170 (`from_directed`) is true: a
    /// `DCM2_directed_r_node` of the pattern construction of a directed distance. O(r).
    ///
    /// # Panics
    ///
    /// For such an r node: the rule comes with task B.4.
    pub(in crate::system) fn guard_directed_distance_patterns(&self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].system_radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
            let node = &self.r_nodes[r];
            assert!(
                self.radius_bonds[node.bond].passive || node.directed.is_none(),
                "prune_directed_distance_patterns (0xa51260) of an active directed r node comes with task B.4"
            );
        }
    }

    /// The guard of `prune_circular_patterns(unknown, globals, patterned)` (0xa5fe80, the call at 0xa81385). The
    /// function returns 0 if the PATTERNED count (global data +80) is 0. Else its body reads each unknown node with a
    /// pattern star (slot 134 and the kind +552 of 3) whose pattern node is a circular pattern (the type 17). A
    /// partition with no circular pattern (+192 is 0) has no such star. O(1).
    ///
    /// # Panics
    ///
    /// With a PATTERNED count and a circular pattern: the rule comes with task B.4.
    pub(in crate::system) fn guard_circular_patterns(&self, p: Id<Partition>) {
        let gd = &self.partitions[p].global_data;
        assert!(
            !(gd.patterned != 0 && gd.circular_patterns != 0),
            "prune_circular_patterns (0xa5fe80) with a circular pattern comes with task B.4"
        );
    }

    /// The rules of 0xa810c0 after `prune_simple_constraints` (0xa81230 thru 0xa8143e). `changed` is the result of the
    /// rules before the loop and of the loop (v51), and `simple` the result of `prune_simple_constraints` (v50). The
    /// result is the result of 0xa810c0, which the caller does not read. O(d) and the costs of the rules.
    ///
    /// 1. With `use_type_classes` (the byte +16, option 1038100, or option 10510 more than 0): for each active type 41
    ///    d node of the local list, the seven rules of the type 41 d nodes ([`Self::type_41_rules`]). Then
    ///    `prune_self_sym_spline_tans`. If one of them gives 1, the pattern rules run with the result 1.
    /// 2. Else (or if they all give 0), the pattern rules run, and `prune_directed_distance_patterns` gives the result
    ///    only if `changed`, `simple`, and `prune_patterns` give 0.
    /// 3. `prune_circular_patterns`, then `prune_symmetries` on the local list.
    /// 4. The local list goes back into `system_dimension_list`. `DCM2_prune_centre_part_symmetries(list, true)` and,
    ///    for each active type 41 d node of the list, `prune_extra_sym_case_1` and `prune_misc_case_14`.
    pub(in crate::system) fn symmetry_rules_after_simple(
        &mut self,
        p: Id<Partition>,
        local: &[Id<DNode>],
        changed: bool,
        simple: bool,
    ) -> bool {
        let mut patterns = false;
        if self.use_type_classes() {
            let mut any = false;
            for d in self.active_axis_symmetries(local) {
                any = self.type_41_rules(d, any);
            }
            self.guard_self_sym_spline_tans(p);
            patterns = any;
        }
        // The three paths of 0xa814f0 make the same calls: `prune_patterns`, then the guard of
        // `prune_directed_distance_patterns`, which gives 0 in each path that the port has. Thus v30 is 1 if the type
        // 41 rules, `changed`, `simple`, or `prune_patterns` give 1.
        let pruned = self.prune_patterns(p, local);
        self.guard_directed_distance_patterns(p);
        let v30 = patterns || changed || simple || pruned;
        self.guard_circular_patterns(p);
        let symmetries = self.prune_symmetries(local) || v30;
        let system = self.partitions[p].system_dimensions;
        let list = nodes_of(&self.d_nodes, &self.d_lists, system);
        let mut result = self.prune_centre_part_symmetry_list(&list, true) || symmetries;
        let mut last = false;
        for d in self.active_axis_symmetries(&list) {
            last |= self.prune_extra_sym_case_1(d);
            let [h0, _] = self.symmetry_end_bonds(d);
            last |= self.prune_misc_case_14(h0);
        }
        result |= last;
        result
    }

    /// The seven rules of the type 41 loop of 0xa810c0 (0xa81260 thru 0xa81340) for the active type 41 d node `d`.
    /// `before` is the result of the d nodes before `d` (r14), and the result is r14 after `d`. O(1) and the costs
    /// of the rules.
    ///
    /// With h0 and h1 the first bonds of the star d nodes of gact and goth: `prune_vertices_of_symmetry_fans` of h0
    /// and of h1. If one of them, or `before`, is 1: `prune_coi_on_self_symmetric_circle`,
    /// `prune_symmetric_points_coi_to_self_symm_circle`, and `prune_symmetric_lines_coi_to_self_symm_point`, and r14
    /// is 1. Else the first of these three that gives 1 calls the next ones and gives 1, and if none gives 1, r14 is the
    /// result of the last. Then r14 gets the results of `prune_tan_on_self_symmetric_circle` of h0 and of h1.
    fn type_41_rules(&mut self, d: Id<DNode>, before: bool) -> bool {
        let [h0, h1] = self.symmetry_end_bonds(d);
        let fans0 = self.prune_vertices_of_symmetry_fans(h0);
        let fans1 = self.prune_vertices_of_symmetry_fans(h1);
        let mut r14 = if fans1 || fans0 || before || self.prune_coi_on_self_symmetric_circle(d) {
            if fans1 || fans0 || before {
                let _ = self.prune_coi_on_self_symmetric_circle(d);
            }
            let _ = self.prune_symmetric_points_coi_to_self_symm_circle(d);
            let _ = self.prune_symmetric_lines_coi_to_self_symm_point(d);
            true
        } else if self.prune_symmetric_points_coi_to_self_symm_circle(d) {
            let _ = self.prune_symmetric_lines_coi_to_self_symm_point(d);
            true
        } else {
            self.prune_symmetric_lines_coi_to_self_symm_point(d)
        };
        r14 |= self.prune_tan_on_self_symmetric_circle(h0);
        r14 |= self.prune_tan_on_self_symmetric_circle(h1);
        r14
    }
}
