//! The p node rules of `DCM2_idimension_system::prune_overconstrained` (0x644410). The decompiled lines of the calls:
//!
//! | Line | Function | Port |
//! |---|---|---|
//! | 396 | `DCM2_equal_para_imply` (0x469780): the constructor keeps the unknown list and the system dimension list | no state |
//! | 1003 | `DCM2_equal_para_imply::imply` (0x46a320) | [`System::equal_para_imply`] |
//! | 1477, 2106 | `DCM2_add_offset_equal_parameters` (0x46b680) | [`System::add_offset_equal_parameters`] |
//! | 1915 | `DCM2_prune_part_symmetries` (0xa9b8d0), which calls `prune_fixed_p_node_symmetries` (0xa90120) | [`System::prune_part_symmetries`] |
//! | 2095 | `DCM2_equal_para_imply::prune_redundant_equal_d_nodes` (0x469840) | [`System::prune_redundant_equal_d_nodes`] |
//! | 2110 | `mark_effectively_fixed_p_nodes` (0x855c00) | [`System::mark_effectively_fixed_p_nodes`] |
//! | 2115 | `DCM2_process_equal_parameters` (0x46c5d0) | [`System::process_equal_parameters`] |
//! | 2120 | `DCM2_prune_fixed_pnode_identities` (0xa20fb0) | [`System::prune_fixed_pnode_identities`] |
//! | 2127 | `DCM2_prune_equal_derivative_cases` (0x4613d0) | [`System::prune_equal_derivative_cases`] |
//! | 2168 | `DCM2_process_equal_para_fixed_norm` (0x46c510) | [`System::process_equal_para_fixed_norm`] |
//!
//! `gdb` measured each call of the table in the solve of `e2_p_node_term` (step 23) and of `b3_comsol_spline` (step
//! 19), in the sequence of the table. Each rule after the line 1915 changes nothing in the two scenarios. The port of
//! each rule is the path of the measure, and a named stop where the rule can act.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{Bond, FixedState, GNode};
use super::p_node::not_ported;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;

/// The d node type 41: a symmetry star (the SYMMETRIC constraint between two geometries and an axis).
const SYMMETRY_STAR: i32 = 41;
/// The d node type 40: a symmetry bond (a bond of a geometry to the star of a symmetry).
const SYMMETRY_BOND: i32 = 40;
/// The type bits of a set geometry (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The bit 0x40 of the d node flag word +296: an equal parameter bond (`prune_equal_parameter_bonds`, 0x4078c0).
const EQUAL_PARAMETER_BOND: u32 = 0x40;

impl<F: Application> System<F> {
    /// `DCM2_equal_para_imply::imply(global_data)` (0x46a320) of the partition `p` (decompiled line 1003 of
    /// `prune_overconstrained`): the result is `false` with no other step if the global data count +68 (the
    /// EQUAL_PARAMETER d nodes) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +68 is not 0: the walk of the internal equal parameter values of the system dimension list has no
    /// port.
    pub fn equal_para_imply(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_parameters != 0 {
            not_ported(
                "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes",
                0x46_a320,
            );
        }
        false
    }

    /// `DCM2_add_offset_equal_parameters(unknown_list, system_dimension_list, global_data)` (0x46b680) of the
    /// partition `p` (decompiled lines 1477 and 2106 of `prune_overconstrained`): the result is `false` with no other
    /// step if the global data count +36 (the offset curves) is 0. O(1).
    ///
    /// # Panics
    ///
    /// If the count +36 is not 0: `add_offset_equal_para_case_1` and `add_offset_equal_para_case_2` have no port.
    pub fn add_offset_equal_parameters(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.offsets != 0 {
            not_ported(
                "DCM2_add_offset_equal_parameters of a partition with offset curves",
                0x46_b680,
            );
        }
        false
    }

    /// `DCM2_prune_part_symmetries(dimension_list, system_dimension_list, unknown_list, global_data)` (0xa9b8d0,
    /// decompiled line 1915 of `prune_overconstrained`) of the partition `p`. The caller ignores the result. O(n + d)
    /// in the nodes of the two lists.
    ///
    /// The function has nine walks of `system_dimension_list`. Eight walks act only on a d node of the type 41 (a
    /// symmetry star). The last walk (decompiled line 716) acts only on a d node of the type 40 (a symmetry bond), and
    /// only if the global data count +52 (the SYMMETRIC constraints) is more than 4. Each path through the walks calls
    /// `prune_fixed_p_node_symmetries` one time ([`Self::prune_fixed_p_node_symmetries`]), after the first seven
    /// walks. `gdb` measured `e2_p_node_term` (step 23) and `b3_comsol_spline` (step 19): no d node of the type 41 or
    /// 40, and the result 0 of `prune_fixed_p_node_symmetries`.
    ///
    /// Not ported: the rules of the symmetry stars (`prune_angle_parts`, `prune_angle_part_symmetries`,
    /// `DCM2_prune_centre_part_symmetries`, `DCM2_directions_across_axes`, `prune_bisecting_sym_a_2`, the double
    /// symmetry intersects, the symmetry triangles, the symmetries from a midpoint, and `prune_angle_centre_loop1`,
    /// task B.4). A partition with no p node keeps the silent pass of these rules. The measure of `b4_comsol` with
    /// `gdb` sees no change of the rules in the prune.
    ///
    /// # Panics
    ///
    /// In a partition with p nodes, for a d node of the type 41 in `system_dimension_list`, or for a d node of the type
    /// 40 with a count +52 of more than 4. Also for the panics of [`Self::prune_fixed_p_node_symmetries`].
    pub fn prune_part_symmetries(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let symmetric = q.global_data.symmetric;
        let stars = nodes_of(&self.d_nodes, &self.d_lists, q.system_dimensions)
            .into_iter()
            .any(|d| {
                let kind = self.d_nodes[d].kind.0;
                kind == SYMMETRY_STAR || (kind == SYMMETRY_BOND && symmetric > 4)
            });
        if stars {
            self.stop_at_p_nodes_in(
                p,
                "the rules of a symmetry star in DCM2_prune_part_symmetries (task B.4)",
                0xa9_b8d0,
            );
        }
        self.prune_fixed_p_node_symmetries(p)
    }

    /// `prune_fixed_p_node_symmetries(unknown_list, global_data)` (0xa90120) of the partition `p`. O(n + b) in the
    /// nodes of `unknown_list` and their bonds.
    ///
    /// The steps of the original:
    ///
    /// 1. If the global data counts +16, +20, and +28 (the ellipses, the parametric curves, and the splines) are all
    ///    0, the result is `false` with no other step.
    /// 2. For each g node of `unknown_list` from the head: if `an_alias_parametric` (0x591380) of its offset base
    ///    (slot 13 of the node data) is true and the node has no flag, `set_flag_on_identicals` (0x5efc50) gives the
    ///    flag to the node and its identicals, and the node goes onto a stack.
    /// 3. The active TANGENT bonds of the node (`store_all_active(7)`, 0x5ea880). With no such bond, the walk goes to
    ///    the next node.
    /// 4. The COINCIDENT bonds of the node, also the passive ones (`store_all_bonds(6)`, 0x5ecc80). With no such bond,
    ///    the walk goes to the next node.
    /// 5. Else, for each TANGENT bond to a line (the geometry type 1) with a p node that `use_t_nodes` or
    ///    `has_fixed_parameter` accepts, the walk looks for a symmetry with the same equal parameter. Then
    ///    `DCM2_rigid_star_node::prune_centre_component` on the star of the symmetry bond.
    /// 6. At the end, `reset_flag_on_identicals` on each node of the stack. The result is `true` if step 5 found a
    ///    symmetry.
    ///
    /// `gdb` measured `e2_p_node_term` (step 23): the counts (1, 0, 0), two points and the ellipse in the list, and
    /// no TANGENT bond on the ellipse. `b3_comsol_spline` (step 19): the counts (0, 0, 1), the spline and four points
    /// in the list, and no TANGENT bond on the spline. The result is `false` in the two scenarios. The flags of step 2
    /// change nothing after the function.
    ///
    /// # Panics
    ///
    /// For the offset base of an offset curve (`DCM2_offset_g_node_data::offset_base`, 0x769730), and where step 5
    /// can act: a TANGENT bond to a line with a fixed p node, or a partition that uses t nodes.
    pub fn prune_fixed_p_node_symmetries(&self, p: Id<Partition>) -> bool {
        let q = &self.partitions[p];
        let data = &q.global_data;
        if data.ellipses == 0 && data.parametrics == 0 && data.splines == 0 {
            return false;
        }
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, q.unknown) {
            if !self.an_alias_parametric(self.offset_base(g)) || flagged.contains(&g) {
                continue;
            }
            self.flag_active_identicals(g, &mut flagged);
            let mut tangents = Vec::new();
            self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut tangents);
            if tangents.is_empty() {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            if coincidents.is_empty() {
                continue;
            }
            let acts = tangents.iter().any(|&h| {
                let line = self.geometry(self.other_node(h)).kind == GeometryKind::LINE;
                line && (self.use_t_nodes(p) || self.has_fixed_parameter(h))
            });
            if acts {
                not_ported(
                    "the symmetry of a TANGENT to a line with a fixed parameter in prune_fixed_p_node_symmetries",
                    0xa9_0120,
                );
            }
        }
        false
    }

    /// `DCM2_g_node_data::offset_base()` (slot 13 of the node data, 0x2813f0) of the g node `g`: the g node of the
    /// node data (+8). O(1).
    ///
    /// # Panics
    ///
    /// For an offset curve (the geometry types 18 to 21): `DCM2_offset_g_node_data::offset_base` (0x769730) has no
    /// port.
    pub(crate) fn offset_base(&self, g: Id<GNode>) -> Id<GNode> {
        let kind = self.geometry(g).kind;
        if matches!(
            kind,
            GeometryKind::OFFSET_PARAMETRIC
                | GeometryKind::OFFSET_ELLIPSE
                | GeometryKind::OFFSET_CONIC
                | GeometryKind::OFFSET_SPLINE
        ) {
            not_ported("DCM2_offset_g_node_data::offset_base of an offset curve", 0x76_9730);
        }
        g
    }

    /// `DCM2_h_node::has_fixed_parameter()` (0x859d90) of the bond `h`. The original first reads the t node of the
    /// bond (+80): the port has no t node, thus the result is the test of the p node of the bond (+88). The result
    /// is `true` if the bond has a p node with the fixed state 0. O(1).
    #[must_use]
    pub fn has_fixed_parameter(&self, h: Id<Bond>) -> bool {
        self.p_nodes
            .by_bond
            .get(&h)
            .is_some_and(|&pn| self.p_nodes.nodes[pn].fixed == FixedState::FIXED)
    }

    /// The last 22 of the 29 abort tests of the decompiled lines 2064 to 2191 of `prune_overconstrained` (the tests of
    /// the lines 2097 to 2191), with the p node rules between them. The caller does the first seven tests (the lines
    /// 2064 to 2093). The result is `true` at an abort, and the tests and rules after it do not occur. O(n (n + b)) in
    /// the nodes of `unknown_list` and their bonds.
    ///
    /// The sequence of the original: [`Self::prune_redundant_equal_d_nodes`] (line 2095), 2 tests,
    /// [`Self::add_offset_equal_parameters`] (line 2106), 1 test, [`Self::mark_effectively_fixed_p_nodes`] (line
    /// 2110), 1 test, [`Self::process_equal_parameters`] (line 2115, without t nodes), 1 test,
    /// [`Self::prune_fixed_pnode_identities`] (line 2120), 1 test, [`Self::prune_equal_derivative_cases`] (line 2127,
    /// without t nodes), 10 tests, [`Self::process_equal_para_fixed_norm`] (line 2168), and 6 tests. The other rules of
    /// these lines are not p node rules: the port does only their abort tests.
    ///
    /// # Panics
    ///
    /// For the panics of the rules, and if [`Self::prune_fixed_pnode_identities`] gives `true`: then the original
    /// does `prune_identity` again (line 2121), which comes with task B.2 (part r).
    pub(crate) fn p_node_rules_at_prune_end(&mut self, p: Id<Partition>) -> bool {
        let tests = |s: &mut Self, n: usize| (0..n).any(|_| s.user_abort(false));
        self.prune_redundant_equal_d_nodes(p);
        if tests(self, 2) {
            return true;
        }
        let _ = self.add_offset_equal_parameters(p);
        if tests(self, 1) {
            return true;
        }
        self.mark_effectively_fixed_p_nodes(p);
        if tests(self, 1) {
            return true;
        }
        if !self.use_t_nodes(p) {
            self.process_equal_parameters(p);
        }
        if tests(self, 1) {
            return true;
        }
        assert!(
            !self.prune_fixed_pnode_identities(p),
            "prune_identity after DCM2_prune_fixed_pnode_identities (0xa20fb0) comes with task B.2 (part r)"
        );
        if tests(self, 1) {
            return true;
        }
        if !self.use_t_nodes(p) {
            let _ = self.prune_equal_derivative_cases(p);
        }
        if tests(self, 10) {
            return true;
        }
        let _ = self.process_equal_para_fixed_norm(p);
        tests(self, 6)
    }

    /// Return the active bonds of `g` with the constraint type `kind`: `DCM2_g_node::store_all_active(kind, stack,
    /// null)` (0x5ea880). O(n + b) in the identicals of `g`.
    fn active_of_kind(&self, g: Id<GNode>, kind: ConstraintKind) -> Vec<Id<Bond>> {
        let mut out = Vec::new();
        self.store_active_bonds_of_kind(g, kind, None, &mut out);
        out
    }

    /// Return the nodes of the unknown list of the partition `p`, from the head. O(n).
    fn unknown_nodes(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
    }

    /// `DCM2_equal_para_imply::prune_redundant_equal_d_nodes()` (0x469840, decompiled line 2095 of
    /// `prune_overconstrained`) of the partition `p`. O(1).
    ///
    /// The function takes the d nodes of the stack +1032 of the `DCM2_equal_para_imply` object, and gives slot 58
    /// (the status 14) to the paired d node of each one with the status 14. Only `imply` (0x46a320) fills the stack,
    /// and [`Self::equal_para_imply`] stops for each partition with an EQUAL_PARAMETER d node. `gdb` measured an empty
    /// stack in `e2_p_node_term` and `b3_comsol_spline`.
    ///
    /// # Panics
    ///
    /// If the global data count +68 (the EQUAL_PARAMETER d nodes) is not 0.
    pub fn prune_redundant_equal_d_nodes(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.equal_parameters != 0 {
            not_ported(
                "DCM2_equal_para_imply::prune_redundant_equal_d_nodes of a partition with EQUAL_PARAMETER d nodes",
                0x46_9840,
            );
        }
    }

    /// `DCM2_idimension_system::mark_effectively_fixed_p_nodes(unknown_list)` (0x855c00, decompiled line 2110 of
    /// `prune_overconstrained`) of the partition `p`. O(n + b) in the nodes of `unknown_list` and their bonds.
    ///
    /// Each g node of `unknown_list` with `an_alias_parametric` (0x591380) gets `mark_effectively_fixed_p_nodes_case_1`
    /// (0x8550a0) and `mark_effectively_fixed_p_nodes_case_2` (0x8555d0):
    ///
    /// - Case 1 returns if the fixed state of the offset base (+140) is not 0, if the node has no active TANGENT, or
    ///   if it has no active COINCIDENT.
    /// - Case 2 returns if the node has no active COINCIDENT, or if it has no active TANGENT.
    ///
    /// `gdb` measured the two cases on the ellipse of `e2_p_node_term` and on the spline of `b3_comsol_spline`: no
    /// TANGENT bond.
    ///
    /// # Panics
    ///
    /// For an alias parametric with an active TANGENT and an active COINCIDENT: the walks of the two cases have no
    /// port.
    pub fn mark_effectively_fixed_p_nodes(&self, p: Id<Partition>) {
        for g in self.unknown_nodes(p) {
            if !self.an_alias_parametric(g) {
                continue;
            }
            let _ = self.offset_base(g);
            let tangents = self.active_of_kind(g, ConstraintKind::TANGENT);
            let coincidents = self.active_of_kind(g, ConstraintKind::COINCIDENT);
            if !tangents.is_empty() && !coincidents.is_empty() {
                not_ported(
                    "mark_effectively_fixed_p_nodes of an alias parametric with a TANGENT and a COINCIDENT",
                    0x85_5c00,
                );
            }
        }
    }

    /// `DCM2_process_equal_parameters(system)` (0x46c5d0, decompiled line 2115 of `prune_overconstrained`, only if
    /// `use_t_nodes` is false) of the partition `p`. O(n (n + b)) in the nodes of `unknown_list` and their bonds.
    ///
    /// The function returns at once if the global data counts +16, +20, +28, and +32 (the ellipses, the parametric
    /// curves, the splines, and the conics) are all 0. Else it has four walks of `unknown_list`:
    ///
    /// 1. Each node of the geometry type 4 to 6 (a parametric curve, a spline, or a conic) walks its COINCIDENT bonds
    ///    to points (`store_all_bonds(6)`). A passive bond to a dependee, or an active bond with the bit 0x20 or 0x40
    ///    of d +296, gets `enquire_help_parameter`, and the active COINCIDENT bonds of the point to lines get
    ///    `tangent_to`. With no such line, nothing changes.
    /// 2. Each node whose offset base has the alias 3 gets `add_implied_equal_para` (0x467500). For an ellipse, it
    ///    first needs two active TANGENT bonds. Then each COINCIDENT bond of the bond list (+168, also the passive
    ///    bonds) to a point walks the active TANGENT bonds of the node. A set walks its members.
    /// 3. Each alias parametric walks the COINCIDENT bonds of its bond list (+168) to points with the bit 0x40 of d
    ///    +296 (the equal parameter bonds). A bond with an active side, or to a dependee, gets `parameter_node` and
    ///    `equal_parameter`.
    /// 4. Each node with no flag and with slot 272 (`DCM2_g_node::equal_para`, 0x277550) goes onto a stack. Slot 272
    ///    has no override in the library (measured in the relocations), and the base function gives 0. Thus the stack
    ///    is empty, and the heap of the equal parameters does not occur.
    ///
    /// `gdb` measured `e2_p_node_term` (step 23): no node of walk 1, `add_implied_equal_para` of the ellipse with the
    /// result 0, and no `parameter_node` in walk 3. `b3_comsol_spline` (step 19): two `enquire_help_parameter` in walk
    /// 1 (the COINCIDENT bonds of the spline to its two end points, with the bit 0x20 of the parameter bond), then
    /// `add_implied_equal_para` of the spline with the result 0, and no `parameter_node` in walk 3.
    ///
    /// # Panics
    ///
    /// Where a walk can act: a line on a point of walk 1, an ellipse with two active TANGENT bonds, a node with an
    /// active TANGENT and a COINCIDENT to a point in walk 2, a set in walk 2, and an equal parameter bond in walk 3
    /// (also a passive one, because the port does not test for a dependee).
    pub fn process_equal_parameters(&self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.ellipses == 0 && data.parametrics == 0 && data.splines + data.conics == 0 {
            return;
        }
        let nodes = self.unknown_nodes(p);
        let point = |s: &Self, h: Id<Bond>| s.geometry(s.other_node(h)).kind == GeometryKind::POINT;
        // The COINCIDENT bonds of the bond list (+168) of a node to points, also the passive bonds.
        let on_points = |s: &Self, g: Id<GNode>| {
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g].bonds)
                .into_iter()
                .filter(|&h| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT && point(s, h))
                .collect::<Vec<_>>()
        };
        for &g in &nodes {
            if !matches!(self.geometry(g).kind.0, 4..=6) {
                continue;
            }
            let mut coincidents = Vec::new();
            self.store_all_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for &h in coincidents.iter().filter(|&&h| point(self, h)) {
                let on_line = self
                    .active_of_kind(self.other_node(h), ConstraintKind::COINCIDENT)
                    .into_iter()
                    .any(|k| self.geometry(self.other_node(k)).kind == GeometryKind::LINE);
                if on_line {
                    not_ported(
                        "the tangent_to of a point on a line in walk 1 of DCM2_process_equal_parameters",
                        0x46_c5d0,
                    );
                }
            }
        }
        for &g in &nodes {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                not_ported("the members of a set in DCM2_process_equal_parameters", 0x46_c5d0);
            }
            if self.geometry(self.offset_base(g)).kind.class_alias() != GeometryKind::ELLIPSE {
                continue;
            }
            let tangents = self.active_of_kind(g, ConstraintKind::TANGENT);
            let ellipse = self.geometry(g).kind == GeometryKind::ELLIPSE;
            if (ellipse && tangents.len() > 1) || (!tangents.is_empty() && !on_points(self, g).is_empty()) {
                not_ported(
                    "add_implied_equal_para of a node with a TANGENT in DCM2_process_equal_parameters",
                    0x46_7500,
                );
            }
        }
        for &g in &nodes {
            if !self.an_alias_parametric(g) {
                continue;
            }
            let equal = on_points(self, g)
                .into_iter()
                .any(|h| self.d_nodes[self.bonds[h].d_node].flags & EQUAL_PARAMETER_BOND != 0);
            if equal {
                not_ported(
                    "the equal parameter bonds in walk 3 of DCM2_process_equal_parameters",
                    0x46_c5d0,
                );
            }
        }
    }

    /// `DCM2_prune_fixed_pnode_identities(unknown_list, global_data)` (0xa20fb0, decompiled line 2120 of
    /// `prune_overconstrained`) of the partition `p`. The result `true` makes the caller do `prune_identity` again. O(n
    /// + b) in the nodes of `unknown_list` and their bonds.
    ///
    /// Each node of `unknown_list` with no flag whose offset base has the alias 3 gets `identity_case_1` (0xa11ca0) and
    /// `identity_case_2` (0xa208d0), and then the flag. The result is `true` if the sum of the two cases is more than
    /// 0. The two cases give 0 if the node has one active PARAMETER_VALUE bond or less. `identity_case_1` also needs
    /// `use_t_nodes` to be false. `gdb` measured the count 0 and the results 0 on the ellipse of `e2_p_node_term` and
    /// on the spline of `b3_comsol_spline`.
    ///
    /// With two or more active PARAMETER_VALUE bonds, each case walks the stack of these bonds and acts only on a bond
    /// whose other g node has an offset base with the alias 3 (slot 13 of the node data, then slot 3 of the
    /// geometry): the p node identity of two curves. A bond to a point gives 0 in the two cases (from reading,
    /// 0xa11ca0 and 0xa208d0). The interpolation spline of `x2_comsol_spline` has the two PARAMETER_VALUE bonds of its
    /// end conditions, each to a point.
    ///
    /// In `b3_comsol_spline`, the two PARAMETER_VALUE bonds of the spline are passive at this step. A watchpoint on the
    /// bond measured the writer: `DCM2_imply_spline_control_constraints` (0x9ab940, decompiled line 1801 of
    /// `prune_overconstrained`), with `imply_spline_control_con_int`, `create_coi`, and `DCM2_d_node::prune`
    /// (`prune_fixed_parameter_bonds`). The module `graph_rules` has the port of that rule.
    ///
    /// # Panics
    ///
    /// For a node with two or more active PARAMETER_VALUE bonds and one of them to a curve, or for a partition that
    /// uses t nodes.
    pub fn prune_fixed_pnode_identities(&self, p: Id<Partition>) -> bool {
        for g in self.unknown_nodes(p) {
            if self.geometry(self.offset_base(g)).kind.class_alias() != GeometryKind::ELLIPSE {
                continue;
            }
            let values = self.active_of_kind(g, ConstraintKind::PARAMETER_VALUE);
            let curve = values.len() > 1
                && values.iter().any(|&h| {
                    let other = self.other_node(h);
                    self.geometry(self.offset_base(other)).kind.class_alias() == GeometryKind::ELLIPSE
                });
            if self.use_t_nodes(p) || curve {
                not_ported(
                    "identity_case_1 and identity_case_2 of a node with PARAMETER_VALUE bonds in \
                     DCM2_prune_fixed_pnode_identities",
                    0xa2_0fb0,
                );
            }
        }
        false
    }

    /// `DCM2_prune_equal_derivative_cases(unknown_list, system_dimension_list, global_data)` (0x4613d0, decompiled line
    /// 2127 of `prune_overconstrained`, only if `use_t_nodes` is false) of the partition `p`. The result is `false` if
    /// the global data count +76 (the constraints of equal derivatives) is 0. `gdb` measured the count 0 in
    /// `e2_p_node_term` and `b3_comsol_spline`. O(1).
    ///
    /// # Panics
    ///
    /// If the count +76 is not 0: `remove_occ_equal_derivatives` and `equal_derivative_tangent_case` have no port.
    pub fn prune_equal_derivative_cases(&self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.equal_derivatives != 0 {
            not_ported(
                "DCM2_prune_equal_derivative_cases of a partition with equal derivatives",
                0x46_13d0,
            );
        }
        false
    }

    /// `DCM2_process_equal_para_fixed_norm(unknown_list, system_dimension_list, global_data)` (0x46c510, decompiled
    /// line 2168 of `prune_overconstrained`) of the partition `p`. O(n).
    ///
    /// The result is `false` if the global data counts +20, +28, and +44 (the parametric curves, the splines, and the
    /// TANGENT constraints) are all 0. Else each node of `unknown_list` with a member list (slot 26) gets the function
    /// on its members. Each other node of the geometry type 4 to 6 with the fixed state 0 (+140) gets the static
    /// `process_equal_para_fixed_norm` (0x46bd20). `gdb` measured the counts (0, 0, 0) in `e2_p_node_term`, and (0, 1,
    /// 0) in `b3_comsol_spline` with no call of 0x46bd20: the spline is not fixed.
    ///
    /// # Panics
    ///
    /// For a set (the port has no member list), and for a fixed node of the type 4 to 6: 0x46bd20 has no port.
    pub fn process_equal_para_fixed_norm(&self, p: Id<Partition>) -> bool {
        let data = &self.partitions[p].global_data;
        if data.parametrics == 0 && data.splines == 0 && data.tangents == 0 {
            return false;
        }
        for g in self.unknown_nodes(p) {
            let geometry = self.geometry(g);
            if geometry.type_bit & SET_TYPE_BITS != 0 {
                not_ported("the members of a set in DCM2_process_equal_para_fixed_norm", 0x46_c510);
            }
            if matches!(geometry.kind.0, 4..=6) && self.g_nodes[g].fixed == FixedState::FIXED {
                not_ported(
                    "process_equal_para_fixed_norm of a fixed parametric curve, spline, or conic",
                    0x46_bd20,
                );
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::model::list::move_to_list;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::{Partition, System};

    /// A fixed ellipse 1 with the point 2 on it (the coincident 10) and the p node 20 of the coincident.
    fn system() -> (System<TestApp>, Id<Partition>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let ellipse = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), point, ellipse).expect("a coincident");
        let _ = s.parameter_node(AppPtr::from_addr(20), ellipse, d).expect("a p node");
        let p = s.partition_of(ellipse);
        (s, p)
    }

    #[test]
    fn the_rules_with_a_count_of_0_give_false() {
        let (s, p) = system();
        assert!(!s.equal_para_imply(p));
        assert!(!s.add_offset_equal_parameters(p));
    }

    #[test]
    #[should_panic(expected = "DCM2_equal_para_imply::imply of a partition with EQUAL_PARAMETER d nodes")]
    fn an_equal_parameter_count_stops_the_imply() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_parameters = 1;
        let _ = s.equal_para_imply(p);
    }

    #[test]
    #[should_panic(expected = "DCM2_add_offset_equal_parameters of a partition with offset curves")]
    fn an_offset_count_stops_the_offset_rule() {
        let (mut s, p) = system();
        s.partitions[p].global_data.offsets = 1;
        let _ = s.add_offset_equal_parameters(p);
    }

    /// Put each g node of the partition `p` into its unknown list, and give the global data one ellipse.
    fn unknown(s: &mut System<TestApp>, p: Id<Partition>) {
        let list = s.partitions[p].unknown;
        let nodes: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        for g in nodes {
            move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
        }
        s.partitions[p].global_data.ellipses = 1;
    }

    #[test]
    fn an_ellipse_with_no_tangent_gives_no_p_node_symmetry() {
        let (mut s, p) = system();
        assert!(!s.prune_part_symmetries(p), "the counts are 0");
        unknown(&mut s, p);
        let ellipse = s.g_nodes.iter().map(|(g, _)| g).next().expect("the ellipse");
        assert!(s.an_alias_parametric(s.offset_base(ellipse)));
        assert!(!s.prune_part_symmetries(p), "no TANGENT bond (measured)");
    }

    /// The system of [`system`] with the point 4 on the ellipse (the coincident 12). The port cannot make a TANGENT
    /// between a line and an ellipse (`DCM2_r_l_pa`, task G.7). Thus the test gives the point 2 the geometry type of a
    /// line, and the d node 10 the type TANGENT. The p node 20 of the d node 10 is fixed if `fixed`.
    fn tangent_system(fixed: bool) -> (System<TestApp>, Id<Partition>) {
        let (mut s, p) = system();
        s.app.shapes.insert(4, Shape::Point([-2.9, 0.6]));
        s.app.dimensions.insert(12, (DType::Coincident, 0.0));
        s.app.help_parameters.borrow_mut().insert((12, 1), 0.4);
        let ids: Vec<_> = s.g_nodes.iter().map(|(g, _)| g).collect();
        let (ellipse, point) = (ids[0], ids[1]);
        let other = s.add_g(AppPtr::from_addr(4)).expect("a point");
        let _ = s.add_d(AppPtr::from_addr(12), other, ellipse).expect("a coincident");
        let d10 = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident 10");
        s.d_nodes[d10].kind = ConstraintKind::TANGENT;
        s.geometry_mut(point).kind = GeometryKind::LINE;
        let pn = s.p_nodes.nodes.iter().map(|(pn, _)| pn).next().expect("the p node 20");
        if fixed {
            s.fix_p_node(pn);
        }
        unknown(&mut s, p);
        (s, p)
    }

    #[test]
    fn a_tangent_with_a_free_p_node_gives_no_p_node_symmetry() {
        let (s, p) = tangent_system(false);
        assert!(!s.prune_fixed_p_node_symmetries(p));
    }

    #[test]
    #[should_panic(expected = "the symmetry of a TANGENT to a line with a fixed parameter")]
    fn a_tangent_with_a_fixed_p_node_stops_the_p_node_symmetries() {
        let (s, p) = tangent_system(true);
        let _ = s.prune_fixed_p_node_symmetries(p);
    }

    #[test]
    fn the_p_node_rules_at_the_prune_end_change_nothing_on_an_ellipse_with_no_tangent() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        let flags: Vec<u32> = s.d_nodes.iter().map(|(_, d)| d.flags).collect();
        assert!(!s.p_node_rules_at_prune_end(p), "no abort");
        assert!(!s.prune_fixed_pnode_identities(p));
        assert!(!s.prune_equal_derivative_cases(p));
        assert!(
            !s.process_equal_para_fixed_norm(p),
            "the counts +20, +28, and +44 are 0"
        );
        assert_eq!(flags, s.d_nodes.iter().map(|(_, d)| d.flags).collect::<Vec<_>>());
    }

    #[test]
    #[should_panic(expected = "mark_effectively_fixed_p_nodes of an alias parametric with a TANGENT and a COINCIDENT")]
    fn a_tangent_and_a_coincident_stop_the_effectively_fixed_p_nodes() {
        let (s, p) = tangent_system(false);
        s.mark_effectively_fixed_p_nodes(p);
    }

    #[test]
    #[should_panic(expected = "add_implied_equal_para of a node with a TANGENT in DCM2_process_equal_parameters")]
    fn a_tangent_and_a_coincident_stop_the_implied_equal_parameters() {
        let (s, p) = tangent_system(false);
        s.process_equal_parameters(p);
    }

    #[test]
    #[should_panic(expected = "the equal parameter bonds in walk 3 of DCM2_process_equal_parameters")]
    fn an_equal_parameter_bond_stops_walk_3_of_the_equal_parameters() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        s.process_equal_parameters(p);
        let d = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident");
        s.d_nodes[d].flags |= super::EQUAL_PARAMETER_BOND;
        s.process_equal_parameters(p);
    }

    #[test]
    #[should_panic(expected = "identity_case_1 and identity_case_2 of a node with PARAMETER_VALUE bonds")]
    fn t_nodes_stop_the_fixed_p_node_identities() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        s.partitions[p].global_data.t_nodes = 1;
        let _ = s.prune_fixed_pnode_identities(p);
    }

    #[test]
    #[should_panic(expected = "DCM2_prune_equal_derivative_cases of a partition with equal derivatives")]
    fn an_equal_derivative_count_stops_the_equal_derivative_cases() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_derivatives = 1;
        let _ = s.prune_equal_derivative_cases(p);
    }

    #[test]
    #[should_panic(
        expected = "DCM2_equal_para_imply::prune_redundant_equal_d_nodes of a partition with EQUAL_PARAMETER"
    )]
    fn an_equal_parameter_count_stops_the_redundant_equal_d_nodes() {
        let (mut s, p) = system();
        s.partitions[p].global_data.equal_parameters = 1;
        s.prune_redundant_equal_d_nodes(p);
    }

    #[test]
    #[should_panic(expected = "process_equal_para_fixed_norm of a fixed parametric curve, spline, or conic")]
    fn a_fixed_parametric_curve_stops_the_fixed_norm() {
        let (mut s, p) = system();
        unknown(&mut s, p);
        let ellipse = s.g_nodes.iter().map(|(g, _)| g).next().expect("the ellipse");
        s.partitions[p].global_data.parametrics = 1;
        s.geometry_mut(ellipse).kind = GeometryKind::PARAMETRIC;
        s.g_nodes[ellipse].fixed = FixedState::FREE;
        assert!(!s.process_equal_para_fixed_norm(p), "a free curve");
        s.g_nodes[ellipse].fixed = FixedState::FIXED;
        let _ = s.process_equal_para_fixed_norm(p);
    }

    #[test]
    #[should_panic(expected = "the rules of a symmetry star in DCM2_prune_part_symmetries (task B.4)")]
    fn a_symmetry_star_in_a_partition_with_p_nodes_stops() {
        let (mut s, p) = system();
        let d = s.d_nodes.iter().map(|(d, _)| d).next().expect("the coincident");
        let list = s.partitions[p].system_dimensions;
        move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
        s.d_nodes[d].kind = ConstraintKind(41);
        let _ = s.prune_part_symmetries(p);
    }
}
