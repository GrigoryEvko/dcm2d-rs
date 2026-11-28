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

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{Bond, DNode};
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

    /// The guard of `prune_self_sym_spline_tans(system)` (0xa52d40, the calls at 0xa8134b and 0xa815b5). The function
    /// returns 0 without `use_type_classes`. Else its body needs a SYMMETRIC count (global data +52) more than 1. Then
    /// it reads the classes of the table +64 of the types tables of the global data (+272 + 8·tt, with tt the dword
    /// +216): the table of the index 6. For a class that is not empty and has no contradiction, slot 52 of the node
    /// data of `simplest_node` tells if it is a spline. Only a spline goes on to `can_be_self_symmetric` and the rule.
    /// The simplest node is a member of the class, thus the guard reads all members. O(k) for k members.
    ///
    /// Measured with `gdb`: in `x2_comsol_mirror` the body stops after the two option reads. In the generated CAD
    /// models of the seeds 475, 1430, and 8749 (a SYMMETRIC count 3 and a spline), the loop reads 15 to 18 classes,
    /// and slot 52 gives 0 for each. The port does not make all type classes of these models, thus the guard stops
    /// there at the check of `tables_of`.
    ///
    /// # Panics
    ///
    /// For a class of the table 6 with a spline member: the rule comes with task B.4. Also as
    /// `TypeClasses::tables_of` for incomplete classes.
    pub(in crate::system) fn guard_self_sym_spline_tans(&self, p: Id<Partition>) {
        let gd = &self.partitions[p].global_data;
        // With no spline in the partition (+28 is 0), no class has a spline member.
        if !self.use_type_classes() || gd.symmetric <= 1 || gd.splines == 0 {
            return;
        }
        let tt = u8::try_from(gd.types_table).expect("the types table index is 0 or 1");
        let tables = self.type_classes.tables_of(p, tt);
        for &c in &tables.classes[SPLINE_SHAPE_TABLE] {
            let class = self.type_classes.class(c);
            let spline = class
                .members
                .iter()
                .any(|&g| self.geometry(g).kind == GeometryKind(SPLINE));
            assert!(
                class.members.is_empty() || class.includes_contradiction() || !spline,
                "prune_self_sym_spline_tans (0xa52d40) of a class with a spline comes with task B.4"
            );
        }
    }

    /// The guard of `prune_patterns(local, gd)` (0xa59200, the calls at 0xa8135e, 0xa8150c, and 0xa815d0). The
    /// function returns 0 if the PATTERNED count (global data +80) is 0. Else, for each active d node of the type 42
    /// of the local list, it puts a flag on its pattern star (slot 291). Only for a linear pattern node (slot 290, the
    /// geometry type 16) does it read on: slot 293 of gact and goth, and the active SYMMETRY bonds (the type 40) of
    /// gact, which can find a pair to prune. O(d·b).
    ///
    /// # Panics
    ///
    /// For an active type 42 d node of a linear pattern with an active SYMMETRY bond on gact: the rule comes with task
    /// B.4.
    pub(in crate::system) fn guard_prune_patterns(&self, p: Id<Partition>, local: &[Id<DNode>]) {
        if self.partitions[p].global_data.patterned == 0 {
            return;
        }
        for &d in local {
            if self.d_nodes[d].kind.0 != PATTERN_STAR_D || self.bonds[self.d_nodes[d].bonds[0]].passive {
                continue;
            }
            let star = self
                .star_of_d(d)
                .expect("a type 42 d node is a star d node of a pattern star");
            if self.geometry(self.star_third_node(star)).kind != GeometryKind(LINEAR_PATTERN) {
                continue;
            }
            let mut bonds = Vec::new();
            self.store_active_bonds_of_kind(self.gact_node(star), ConstraintKind(SYMMETRY_D), None, &mut bonds);
            assert!(
                bonds.is_empty(),
                "prune_patterns (0xa59200) of a linear pattern with a symmetric end comes with task B.4"
            );
        }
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
        // The pattern guards give 0 in each path that the port has. Thus the three paths of 0xa814f0 make the same
        // calls, and v30 is 1 if the type 41 rules, `changed`, or `simple` give 1.
        self.guard_prune_patterns(p, local);
        self.guard_directed_distance_patterns(p);
        let v30 = patterns || changed || simple;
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
