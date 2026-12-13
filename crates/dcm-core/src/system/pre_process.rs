//! `DCM2_idimension_system::pre_process_constraints` (0x644050), step 4 of `prepare_for_resolve` (notes section
//! 31.2), with the steps of the between-fixed bonds: `pre_process_bf_bonds` (0x6327b0), `passify_unusable_dimensions`
//! (0x6305b0), and `post_process_bf_bonds` (0x643b50).
//!
//! A d node whose two ends are fixed cannot give a resolve. `passify_unusable_dimensions` makes it passive with the
//! status `BETWEEN_FIXED` before the rule engine. The test `the_coincident_between_two_fixed_geometries_is_unusable`
//! of `dcm-oracle` measures this for the coincident 13 of `o4_angle_lines`: slot 276 gives 1, and the bonds are
//! passive after the step.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{DNode, FixedState, GNode, RNode};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::help_parameter::map_to_period;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::NodeStatus;

/// The type bits of the set geometries (the mask 0x4000380 of `DCM2_d_node::within_set`, 0x400a40).
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The bit of d node +296 for an identity (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The bit of d node +296 for a between-fixed d node.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit of d node +296 for the fixed parameter bonds (`prune_fixed_parameter_bonds`).
const D_FIXED_PARAMETER: u32 = 0x20;
/// Option 1000570: `set_unusable_status` writes the statuses of a temporary view model mode.
const UNUSABLE_STATUS_OPTION: i32 = 1_000_570;
/// The constraint type EQUAL_RADIUS.
const EQUAL_RADIUS: i32 = 12;
/// The constraint type 46, which `passify_unusable_dimensions` does not test.
const TYPE_46: i32 = 46;
/// The types of `DCM2_between_fixed_type` (0x540dc0): the bits of 0x3000000010F4 for the types 0 to 45.
const BETWEEN_FIXED_TYPES: u64 = 0x3000_0000_10F4;
/// The types 6, 16, and 26 of `imply_aligned_parallel` (0x417340): the mask 0x4010040 for the types 0 to 26.
const ALIGNED_PARALLEL_TYPES: u64 = 0x401_0040;
/// 2π: the double at 0xb88090.
const TWO_PI: f64 = f64::from_bits(0x4019_21fb_5444_2d18);
/// π/2: the double at 0xb879b0.
const HALF_PI: f64 = f64::from_bits(0x3ff9_21fb_5444_2d18);
/// π: the double at 0xb879c0.
const PI: f64 = f64::from_bits(0x4009_21fb_5444_2d18);
/// 3π/2: the double at 0xb8fa18.
const THREE_HALVES_PI: f64 = f64::from_bits(0x4012_d97c_7f33_21d2);
/// `DCM_ALIGNMENT_ALIGN`.
const ALIGN: i32 = 2;
/// `DCM_ALIGNMENT_ANTI_ALIGN`.
const ANTI_ALIGN: i32 = 3;
/// `DCM_ALIGNMENT_CLOCKWISE`.
const CLOCKWISE: i32 = 4;
/// `DCM_ALIGNMENT_ANTICLOCKWISE`.
const ANTICLOCKWISE: i32 = 5;

/// Panic for a path of the original that the slice does not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The branches of `preprocess_pp_aligned` (0x85ba04 to 0x85bc0d) for the mapped value `m` of a rigid ANGLE and the
/// angular resolution `tol`. The result is the `DCM_alignment` and the type of the new d node, or `None` if `m` is not
/// near a multiple of π/2. O(1).
///
/// Each test is `comisd tol, |m − c|`, with the absolute value from `andpd` with the mask at 0xb872c0. The tests, in
/// sequence:
///
/// 1. |m| and |m − 2π| with `ja`: `ALIGN` and PARALLEL.
/// 2. |m − π/2| with `jbe` to the next test: `ANTICLOCKWISE` and PERPENDICULAR.
/// 3. |m − π| with `jbe` to the next test: `ANTI_ALIGN` and PARALLEL.
/// 4. |m − 3π/2| with `ja`: `CLOCKWISE` and PERPENDICULAR.
///
/// A NaN takes no `ja` and each `jbe`, thus it gives `None`.
fn rigid_angle_replacement(m: f64, tol: f64) -> Option<(i32, ConstraintKind)> {
    if tol > m.abs() || tol > (m - TWO_PI).abs() {
        return Some((ALIGN, ConstraintKind::PARALLEL));
    }
    if !jbe(tol, (m - HALF_PI).abs()) {
        return Some((ANTICLOCKWISE, ConstraintKind::PERPENDICULAR));
    }
    if !jbe(tol, (m - PI).abs()) {
        return Some((ANTI_ALIGN, ConstraintKind::PARALLEL));
    }
    if tol > (m - THREE_HALVES_PI).abs() {
        return Some((CLOCKWISE, ConstraintKind::PERPENDICULAR));
    }
    None
}

impl<F: Application> System<F> {
    /// `DCM2_idimension_system::pre_process_constraints()` (0x644050) on the partition `p`. O(n + d + b) for n g
    /// nodes, d d nodes, and b bonds.
    ///
    /// The calls, in the order of the original:
    ///
    /// 1. `process_conic_constraints` (0x309e30): it acts on an active d node with
    ///    `confocal_not_concentric` (0x408500), a CONCENTRIC with a conic (type 6). Refer to the module
    ///    `conic_process`.
    /// 2. The count loops over `dimension_list`, the list +2392, and (with manager globals byte +19) the lists +160
    ///    and +184. They add 1 to global data +128 for a rigid d node with no actual d node (slot 69 gives null), and
    ///    else 1 to +132 if slot 144 (`exciting(true)`) is true. The port keeps +128 for `dimension_list`
    ///    ([`super::Partition::rigid_dimensions`]): slot 69 reads the v node +128 (`DCM2_ap_node`), which is
    ///    null in the slice, the list +2392 (the PGM loop d nodes) is empty, and only `DCM2_prune_rigid_dimensions`
    ///    reads the count, without the byte +19. The port does not keep +132.
    /// 3. `pre_process_bf_bonds` (0x6327b0): ported, refer to [`Self::pre_process_bf_bonds`].
    /// 4. `process_directed_distances` (0x3ba540) on `dimension_list` and the list +2912: an active DISTANCE or type
    ///    38 with a directed record calls slot 89 (`prepare_for_resolve`). Refer to the module `directed`
    ///    ([`Self::process_directed_distances`]).
    /// 5. `process_equal_parameter_constraints` (0x46bc60): it returns if the global data count +68 is 0. Refer to
    ///    `process_equal_parameter_constraints` in the module `p_node_solve`.
    /// 6. `process_equal_distance_constraints` (0x4626d0): it acts only on the active type 13 (EQUAL_DISTANCE). Refer
    ///    to [`Self::process_equal_distance_constraints`].
    /// 7. `DCM2_pre_pre_processing::process_unusable_in_set` (0x85eb10): `process_unusable_distances` (0x85e7b0)
    ///    and `process_unusable_radii` (0x85e980) act only on a node with `inside_set`. The slice has no set.
    /// 8. `DCM2_idimension_system::reset_discon_sides` (0x63c350): refer to `reset_discon_sides` (module
    ///    `p_node_solve`).
    /// 9. `DCM2_g_node_list::apply` with the member pointer 2401: slot 300 (`process_discon_sides`, 0x856e10) of
    ///    each node of `unknown_list`. It walks the p list (+184). Refer to `process_discon_sides` (module
    ///    `p_node_solve`).
    /// 10. `process_equal_derivative_constraints` (0x45fcb0): it returns if the global data count +76 is 0. Refer to
    ///     `process_equal_derivative_constraints` in the module `equal_derivative`.
    /// 11. `process_midpoint_constraints` (0x6e5560): it acts only on the active type 14 (MIDPOINT).
    /// 12. `process_pgm_loop_dimensions` (0x82b960): it walks the PGM loop d nodes of the list +2392. The slice has
    ///     none.
    /// 13. `mark_unresolvable_identities` (0x643d60): ported, refer to [`Self::mark_unresolvable_identities`].
    /// 14. `process_degenerate_e_nodes` (0x62d480): refer to `process_degenerate_e_nodes` of this module.
    /// 15. `prune_identity` (0x632cd0): ported (`System::prune_identity` in `partition/identity.rs`). The result goes to +2508
    ///     (`PlanState::identity_count`), which the constructor of a split child reads.
    /// 16. `process_spline_g_nodes` (0x9a3d80): refer to the module `spline_process`. `process_conic_g_nodes`
    ///     (0x312420): refer to the module `conic_process`.
    /// 17. `process_conic_circular` (0x30a0e0): refer to `process_conic_circular` in the module `conic_process`.
    /// 18. `process_non_rigid_sets` (0x63c990): only if the global data counts +104, +108, and +112 (the sets) are
    ///     not all 0. Refer to `System::process_non_rigid_sets` (module `set_solve`).
    /// 19. `process_curve_length_dimensions` (0x2f4bc0): it acts only on the active type 25.
    /// 20. `mark_unresolvable_equal_distances` (0x4653e0): refer to [`Self::mark_unresolvable_equal_distances`].
    /// 21. `mark_unresolvable_arc_length_dimensions` (0x284d10): it acts only on the arc length d nodes (slot 218,
    ///     `arc_length_d_node`). Refer to `System::mark_unresolvable_arc_length_dimensions` (module `arc_length`).
    /// 22. `process_offset_dependees` (0x632840): it acts only on the type 15 (OFFSET).
    /// 23. `process_copy_g_nodes` (0x632ad0): refer to `System::process_copy_g_nodes` (module `copy`).
    /// 24. `preprocess_pp_aligned` (0x85b970): refer to [`Self::preprocess_pp_aligned`].
    /// 25. `process_arc_length_dimensions` (0x2871b0): it acts only on the type 31. Refer to
    ///     `System::process_arc_length_dimensions` (module `arc_length`).
    /// 26. `DCM2_g_node_list::initialise_after_constraints` (0x726c70) on `unknown_list`: only with the manager globals
    ///     byte +16 (the t nodes, [`Self::create_t_nodes`]). Refer to `initialise_after_constraints` of the module
    ///     `patterns::value`.
    /// 27. `DCM2_box::reset` and `box_constraints` (0x72e4f0): only if slot 21 of the manager is not
    ///     `configuring_state` and gives a value that is not 0. The manager of the slice has `configuring_state`.
    ///
    /// # Panics
    ///
    /// For the stops of the ported calls. The last commands 4 and 7 (a move) give the move transforms only to
    /// `mark_unresolvable_identities`.
    pub fn pre_process_constraints(&mut self, p: Id<Partition>) {
        self.process_conic_constraints(p);
        let rigid = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions)
            .into_iter()
            .filter(|&d| self.d_nodes[d].rigid)
            .count();
        self.partitions[p].rigid_dimensions = i32::try_from(rigid).expect("a count of d nodes is an int");
        self.pre_process_bf_bonds(p);
        self.process_directed_distances(p);
        self.process_equal_parameter_constraints(p);
        self.process_equal_distance_constraints(p);
        self.reset_discon_sides(p);
        self.process_discon_sides(p);
        self.process_equal_derivative_constraints(p);
        self.process_midpoint_constraints(p);
        if p == self.main {
            self.process_pgm_loop_dimensions();
        }
        self.mark_unresolvable_identities(p);
        self.process_degenerate_e_nodes(p);
        self.partitions[p].plan.identity_count = self.prune_identity(p);
        self.process_spline_g_nodes(p);
        self.process_conic_g_nodes(p);
        self.process_conic_circular(p);
        self.process_non_rigid_sets(p);
        self.mark_unresolvable_equal_distances(p);
        self.mark_unresolvable_arc_length_dimensions(p);
        self.process_copy_g_nodes(p);
        self.preprocess_pp_aligned(p);
        self.process_arc_length_dimensions(p);
        if self.create_t_nodes() {
            self.initialise_after_constraints(p);
        }
    }

    /// `DCM2_idimension_system::process_degenerate_e_nodes()` (0x62d480) on the e node list (+184) of `p`. O(e + t) in
    /// the e nodes and their terms.
    ///
    /// 1. For each e node from the head with a linear expression (slot 155: a linear equation or a linear inequality,
    ///    not a non-linear equation): `DCM2_e_node::passify_zero_valued_rigid_coefficients` (0x45a610). Each cf node
    ///    of the stack (+240, the newest first) whose coefficient has no application pointer (+32) and the value 0.0
    ///    (`DCM2_cf_node::rigid_zero_coefficient`, 0x2d5720, with `==`, thus also −0.0) becomes passive
    ///    (`DCM2_ap_node::passify`, which moves it to the tail of the cf list of its variable).
    /// 2. For each e node with no active cf node: a linear expression with the rigid bit (+232 bit 0, thus
    ///    `non_rigid_value`, slot 145, is false) gets the status 15 (`REDUNDANT`) or 2 (`NOT_RESOLVABLE`) from slot
    ///    107 (`satisfied(0, 0, 0)`), with slot 29 (`set_status`). The manager of the port has the base
    ///    `evaluation_exit_opportunity`, thus the status 2 has no other effect. The rigid bit comes from
    ///    [`Self::e_i_am_rigid`] (0x45a820).
    ///
    /// Measured with `gdb` in the API model of the seed 2704: `DCM_add_v_to_e_value(-0.0, e, v)` gives a term that
    /// this step makes passive before the resolve. Thus the variable has one active cf node, and it resolves alone.
    /// Measured with `gdb` in the API model of the seed 1597: the e node with the fixed constant −1.5 and no term gets
    /// the status 2 at each `prepare_for_resolve` (0x62d56a).
    fn process_degenerate_e_nodes(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        let nodes = nodes_of(&self.e_nodes, &self.e_lists, list);
        for &e in &nodes {
            if !self.e_linear_expression(e) {
                continue;
            }
            for index in 0..self.e_nodes[e].terms.len() {
                let term = &self.e_nodes[e].terms[index];
                if term.app.is_null() && term.value == 0.0 {
                    self.set_term_cf_passive(e, index, true);
                }
            }
        }
        for e in nodes {
            // Measured with `gdb` in the ineq session 2888: the linear inequality of `DCM_add_e_pointer_value` with no
            // term gets the status 15.
            let no_active_term = self.e_nodes[e].terms.iter().all(|term| term.passive);
            if no_active_term && self.e_linear_expression(e) && self.e_i_am_rigid(e) {
                let status = if self.e_node_satisfied(e) { 15 } else { 2 };
                self.set_e_status(e, status);
            }
        }
    }

    /// `DCM2_idimension_system::process_midpoint_constraints()` (0x6e5560): each MIDPOINT d node of the dimension list
    /// with an active first bond (+52 is not 1) gets slot 89 (`prepare_for_resolve(true, 0, 0)`, 0x6e4560), from the
    /// head of the list. The result (the count is not 0) goes only to `debug_plot`. O(d) in the d nodes.
    ///
    /// The star d nodes go to the system dimension list, thus the walk does not see them.
    fn process_midpoint_constraints(&mut self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if node.kind == ConstraintKind::MIDPOINT && !self.bonds[node.bonds[0]].passive {
                self.prepare_midpoint_for_resolve(d, true);
            }
        }
    }

    /// The result 4 (an end is free) of slot 276 with `a3` in `passify_unusable_dimensions` (0x6305b0, decompiled
    /// lines 266 thru 301) for a plain d node. O(1).
    ///
    /// 1. Slot 254 (`an_interp_d_node`, 0x2878c0) gives 0. Then slot 107 (`satisfied(1, 0, 0)`): a d node that is not
    ///    satisfied does not change. The port takes the option 1 as the option 0 of [`Self::d_node_satisfied`]
    ///    (measured in `x2_comsol_model3`: the PARALLEL of a lock direction gets to `pp_alignment_satisfied`).
    /// 2. Slot 276 with the bond members 2 and the graph 1 (0x6309ac). The bond members 2 add no t nodes, and the
    ///    port has none, thus the state is [`Self::constraint_solvability_state`] with the graph 1.
    /// 3. A state that is not 0 or 1: slot 276 with the graph 2 (0x6309d2). A state that is not 1 gives no change.
    /// 4. The state 1 (decompiled lines 284 thru 297): a d node that is not a dimension (`DCM2_v_node::a_dimension`)
    ///    and that slot 107 (`satisfied(1, 0, 0)`, a second call) gives as satisfied gets the status 11 (`RESOLVED`,
    ///    which the decompiler shows as `NOT_CONSISTENT_PENDING|NOT_RESOLVABLE`): the result is the status, and the
    ///    caller goes to `LABEL_19`. Else, with no star node (slot 279 is null in the port), no third g node (slot
    ///    174, `DCM2_d_node::midpoint`, 0x3fe260: only `DCM2_midpoint_d_node` gives a node), two different ends, and a
    ///    d node that is not a dimension, the walk goes to `LABEL_58` ([`Self::set_lock_end_statuses`]). Each other d
    ///    node does not change.
    ///
    /// Measured in `x2_comsol_model3`: the two states are 4 for the PARALLEL of the lock direction, thus no change.
    ///
    /// # Panics
    ///
    /// For the first state 0 or 1 (`prune_without_t_nodes`, 0x415f00): task L.3.
    fn satisfied_free_end_state(&mut self, d: Id<DNode>) -> Option<NodeStatus> {
        if !self.d_node_satisfied_option(d, 1) {
            return None;
        }
        match self.constraint_solvability_state(d, 1) {
            0 | 1 => not_in_slice(
                "prune_without_t_nodes of a satisfied d node with a free end in passify_unusable_dimensions",
                0x63_05b0,
                "L.3",
            ),
            _ if self.constraint_solvability_state(d, 2) != 1 => None,
            _ => {
                let dimension = crate::numeric::cache::a_dimension(self.d_nodes[d].kind);
                if !dimension && self.d_node_satisfied_option(d, 1) {
                    return Some(NodeStatus::Resolved);
                }
                let [h1, h2] = self.d_nodes[d].bonds;
                let midpoint = self.d_nodes[d].kind == ConstraintKind::MIDPOINT;
                if !midpoint && self.bonds[h1].g_node != self.bonds[h2].g_node && !dimension {
                    self.set_lock_end_statuses(d);
                }
                None
            }
        }
    }

    /// The two calls of slot 276 for a satisfied internal distance in the case 4 of `passify_unusable_dimensions` with
    /// `a3` (0x6309ac with the bond members 2 and the graph 1, then 0x6309d2 with the graph 2). O(1).
    ///
    /// The first state 0 or 1 prunes the d node (`prune_without_t_nodes`), and the second state 1 can give a new
    /// status. Other states give no change. Measured with `gdb` in the step 448 of `x2_comsol_polygon`: the two
    /// internal distances give the states 4 and 4, thus no change.
    ///
    /// # Panics
    ///
    /// For a state that is not 4: the solvability state of a d node with the handler +288 (0x3ffe90) is measured only
    /// for the state 4 (task B.4).
    fn satisfied_internal_distance_states(&self, d: Id<DNode>) {
        for graph in [1, 2] {
            let state = self.constraint_solvability_state(d, graph);
            assert!(
                state == 4,
                "the solvability state {state} of the graph {graph} of a satisfied internal equal distance in \
                 passify_unusable_dimensions (0x6305b0) comes with task B.4"
            );
        }
    }

    /// `DCM2_idimension_system::pre_process_bf_bonds()` (0x6327b0). O(d + r) for d d nodes and r r nodes.
    ///
    /// `apply_move_transforms(null)` (0x701400, [`Self::apply_move_transforms`]), the constructor of
    /// `DCM2_help_point_m_and_e_transforms` (0x7008f0), and `reset_move_transforms(null)` (0x702120,
    /// [`Self::reset_move_transforms`]) act only with the last command 4 or 7 (a move). Between them:
    /// [`Self::passify_unusable_dimensions`] on `dimension_list` (with `system_dimension_list`) and on
    /// `system_dimension_list`, and [`Self::passify_unusable_radii`] on the radius list (+160) and on the list +152.
    /// The port has no list +152: it holds the system r nodes, and the slice has none.
    ///
    /// Thus a d node of a moved geometry gets the satisfied test of the passify step with the move transform. `gdb`
    /// measured a COINCIDENT of a frozen point and a moved line in the `wide` model of the seed 9143: slot 107 gives
    /// `false`, and the d node becomes `BETWEEN_FIXED` and passive.
    ///
    /// # Panics
    ///
    /// For the help point transforms of a moved point or circle (refer to [`Self::help_point_m_and_e_transforms`]),
    /// and where the passify steps and the move transforms panic.
    pub fn pre_process_bf_bonds(&mut self, p: Id<Partition>) {
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        self.apply_move_transforms(p);
        self.help_point_m_and_e_transforms(p);
        self.passify_unusable_dimensions(p, dimensions, Some(system), false);
        self.passify_unusable_dimensions(p, system, None, false);
        self.passify_unusable_radii(p);
        self.reset_move_transforms(p);
    }

    /// The test of the constructor of `DCM2_help_point_m_and_e_transforms` (0x7008f0) for the slice. O(n·b) in the
    /// moved nodes and their bonds.
    ///
    /// With the last command 4 or 7, the constructor walks the moved nodes of the model changes (+2664). A moved node
    /// with +140 equal to 0 of the type 0, 2, or 12 walks its bonds. A COINCIDENT between a point and a circle (the
    /// types 2 and 12) whose two ends have +140 equal to 0 and one end with `fixing_by_lock(true)` goes to slot 107
    /// (`satisfied(1, 0, 0)`). A COINCIDENT that is not satisfied, whose circle end has a help point (the dim end
    /// +24), and whose circle and point are coincident (`DCM2_geometries_coincident`) gets a help point transform
    /// (decompiled lines 120 thru 200). The port stops there. The manager globals byte +34, which the constructor also
    /// reads, is not in the port.
    ///
    /// Measured with `gdb` in the wide model of the seed 9927: one COINCIDENT is not satisfied, and its circle and
    /// point are not coincident.
    ///
    /// # Panics
    ///
    /// For a COINCIDENT that is not satisfied and whose circle and point are coincident (the test of the help point
    /// is not in the port): the help point transforms come with task G.7.
    pub fn help_point_m_and_e_transforms(&self, p: Id<Partition>) {
        if !matches!(self.partitions[p].last_command, 4 | 7) {
            return;
        }
        let Some(changes) = &self.partitions[p].model_changes else {
            return;
        };
        let held = |g: Id<GNode>| self.g_nodes[g].fixed.0 == 0;
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        for &g in &changes.nodes {
            if !held(g) || !matches!(kind(g), 0 | 2 | 12) {
                continue;
            }
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
                    continue;
                }
                let [a, b] = self.d_nodes[d].bonds.map(|x| self.bonds[x].g_node);
                let circle = |x: Id<GNode>| matches!(kind(x), 2 | 12);
                let pair = (circle(a) && kind(b) == 0) || (kind(a) == 0 && circle(b));
                if !(held(a) && held(b) && pair && (self.fixing_by_lock(a) || self.fixing_by_lock(b))) {
                    continue;
                }
                // Slot 107 (`satisfied(1, 0, 0)`): a satisfied COINCIDENT gets no transform. Then the circle C and the
                // point P must be coincident (`DCM2_geometries_coincident(C, P, L, A)`).
                let (c, point) = if circle(a) { (a, b) } else { (b, a) };
                assert!(
                    self.d_node_satisfied_option(d, 1) || !self.geometries_coincident(c, point),
                    "the help point transforms of DCM2_help_point_m_and_e_transforms (0x7008f0) for a moved point or \
                     circle come with task G.7"
                );
            }
        }
    }

    /// `passify_unusable_dimensions(list, system, a3)` (0x6305b0): the d nodes of `list` that cannot give a resolve
    /// become passive. The result is `true` if the function made a d node passive or added a constraint, and `false`
    /// after a user abort in the first test. O(d) for d d nodes.
    ///
    /// The walk goes from the head. A d node with two passive bonds, with the unusable bit (+228 0x40), or of the
    /// type 46 does not change. Then a user abort test (option 10040) and slot 276 with the graph of slot 129
    /// (`system(false)`: 1 for `system_dimension_list`). For each result:
    ///
    /// - 0 (the ends are in one set): refer to `between_set_members_status`.
    /// - 1 (all ends fixed): refer to `between_fixed_status`. In the modes 4 and 5, more tests (task K.5).
    /// - 2 (a frozen end): refer to `frozen_end_status`.
    /// - 3 (a lock fixes an end and no end is free or frozen): `REDUNDANT` for a satisfied d node (slot 107) that is
    ///   not exciting (slot 144 with `true`), else `set_lock_end_statuses` and no other change.
    /// - 4 (an end is free): no change with `a3` false.
    /// - Any other result: `BETWEEN_FIXED` (the default of the switch).
    ///
    /// With a status s: an EQUAL_RADIUS d node of `system_dimension_list` does not change. If a bond is active,
    /// `prune_with_t_nodes(1, PRUNED)` and the result `true`. Then slot 29 `set_status(s)`, `set_unusable_status(s)`,
    /// a CURVE_LENGTH with a solve object (slot 305) gets `set_root_number(−1)` and `resolve_common` of the solve object,
    /// and a second user abort test returns the result. The status of the ext of a star (slot 369 of the star node,
    /// for the third star d node: `DCM2_midpt_star::ext`, 0x599200, and `DCM2_pattern_star::ext`, 0x7a5a60) is not in
    /// the port.
    ///
    /// # Panics
    ///
    /// For the modes 4 and 5 (task K.5). For the result 4 with `a3`, refer to
    /// `satisfied_free_end_state`, and for a satisfied star d node to [`Self::satisfied_star_states`].
    pub fn passify_unusable_dimensions(
        &mut self,
        p: Id<Partition>,
        list: Id<NodeList<DNode>>,
        system: Option<Id<NodeList<DNode>>>,
        a3: bool,
    ) -> bool {
        let graph = i32::from(list != self.partitions[p].dimensions);
        let mut result = false;
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let node = &self.d_nodes[d];
            if self.d_passive(d) || node.unusable || node.kind.0 == TYPE_46 {
                continue;
            }
            if self.user_abort(false) {
                return false;
            }
            let state = self.constraint_solvability_state(d, graph);
            // `gdb` measured the wide model of the seed 4105: the original gives the state 4 to each internal equal
            // distance in this function (six calls). The port asks two more internal distances, which get the state 2.
            assert!(
                state == 4 || !self.an_internal_equal_distance(d),
                "the solvability state {state} of an internal equal distance (0x3ffe90 with the handler +288) comes \
                 with task B.4"
            );
            let status = match state {
                0 => {
                    // Measured in the matrix session 538 after the merge of main f7e2e2b6 (the periodic paths of
                    // task C.1ot): with this case, the bonds of the periodic spline 16 come to another sequence than
                    // in the original (the DISTANCE 55 and the TANGENT 45 are in the other order), and the reads of
                    // `dimension_parameter` in `update_parametric_help_data` (from `DCM2_dependence_row` of
                    // `seek_numerical`) differ. Between the two, the original passifies bonds in `process_eq_der_list`
                    // and in `DCM2_prune_constrained_to_fixed`. Thus a partition with a periodic spline stops here.
                    let periodic = self
                        .g_list_tree(self.partitions[p].unknown)
                        .into_iter()
                        .any(|g| self.geometry(g).kind == GeometryKind::SPLINE && !self.spline(g).limits.limited);
                    assert!(
                        !periodic,
                        "the result 0 (a set) of passify_unusable_dimensions (0x6305b0) with a periodic spline in the \
                         partition gives a difference in the bond sequence of the spline (task B.4)"
                    );
                    match self.between_set_members_status(p, d, graph, a3) {
                        Some(status) => status,
                        None => continue,
                    }
                }
                1 => match self.between_fixed_status(d) {
                    Some(status) => status,
                    None => {
                        self.set_lock_end_statuses(d);
                        continue;
                    }
                },
                2 => match self.frozen_end_status(p, d, system, &mut result) {
                    Some(status) => status,
                    None => continue,
                },
                // Decompiled line 199: a d node that is not satisfied (slot 107, `satisfied(1, 0, 0)`: no correction of
                // the dimension points) or that is exciting (slot 144 with `true`) goes to LABEL_58.
                3 if !self.d_node_satisfied_option(d, 1) || self.exciting_for_merge(d) => {
                    self.set_lock_end_statuses(d);
                    continue;
                }
                3 => NodeStatus::Redundant,
                4 if !a3 => continue,
                // Slot 254 (`an_interp_d_node`, 0x2878c0) gives 0, thus slot 107 (`satisfied(1, 0, 0)`, 0x40f150)
                // comes next (decompiled line 266). A star d node that is not satisfied does not change.
                4 if self.star_of_d(d).is_some() && !self.star_satisfied(d) => continue,
                4 if self.an_internal_equal_distance(d) => {
                    if self.internal_distance_satisfied(d) {
                        self.satisfied_internal_distance_states(d);
                    }
                    continue;
                }
                4 if self.star_of_d(d).is_some() => match self.satisfied_star_states(d) {
                    (0 | 1, _) => not_in_slice(
                        "prune_without_t_nodes of a satisfied star d node in passify_unusable_dimensions",
                        0x63_05b0,
                        "B.4",
                    ),
                    (_, 1) => not_in_slice(
                        "the state 1 of the graph 2 of a satisfied star d node in passify_unusable_dimensions",
                        0x63_05b0,
                        "B.4",
                    ),
                    _ => continue,
                },
                4 if self.pattern_internal_constraint(d) => {
                    self.passify_pattern_internal(d);
                    continue;
                }
                4 if self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::PATT2D_EQ_LINK => {
                    self.passify_pattern_2d_link(d);
                    continue;
                }
                4 => match self.satisfied_free_end_state(d) {
                    Some(status) => status,
                    None => continue,
                },
                _ => NodeStatus::BetweenFixed,
            };
            if self.d_nodes[d].kind.0 == EQUAL_RADIUS && graph != 0 {
                continue;
            }
            if !self.d_passive(d) {
                self.prune_with_t_nodes(d, NodeStatus::Pruned);
                result = true;
            }
            self.set_d_status(d, status as i32);
            self.set_unusable_status(d, status);
            // A CURVE_LENGTH with a solve object (slot 305): `set_root_number(−1)` and `resolve_common` of the solve
            // object, with the resolved list (+72) of its partition (slot 28).
            if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH
                && let Some(&solve) = self.curve_length_solve.of_d.get(&d)
            {
                self.set_root_number_all(solve, -1);
                let owner = self.idim_sys(solve);
                self.chain_resolve_common(owner, solve);
            }
            if self.user_abort(false) {
                return result;
            }
        }
        result
    }

    /// The case 0 (the ends are in one set) of the switch of `passify_unusable_dimensions` (0x6305b0, decompiled lines
    /// 65 thru 96, `LABEL_31` thru `LABEL_36`). The status is `BETWEEN_FIXD|UNRESOLVED` (the value 5,
    /// `BETWEEN_SET_MEMBERS`), or `None` if the d node does not change. O(1).
    ///
    /// 1. With `a3` and a d node that is not a system d node (slot 129, `system(false)`: the graph 0): the set of the
    ///    d node (`DCM2_d_node::inside_set`, 0x40b1b0, [`Self::d_inside_set`]). A system set (slot 55,
    ///    `system(false)`) of the type 10 (rigid) gives `None` if the d node has no fixed value (slot 75) or is not
    ///    satisfied (slot 107, `satisfied(1, 0, 0)`).
    /// 2. With `use_t_nodes`, a star d node (slot 279) of the type 25 gives `None` if the third star d node (the star
    ///    +544) has no fixed value (slot 75).
    fn between_set_members_status(&self, p: Id<Partition>, d: Id<DNode>, graph: i32, a3: bool) -> Option<NodeStatus> {
        if a3
            && graph == 0
            && let Some(set) = self.d_inside_set(d)
            && self.system_node(set)
            && self.geometry(set).kind.0 == 10
            && !(self.d_fixed_value(d) && self.d_node_satisfied_option(d, 1))
        {
            return None;
        }
        if self.use_t_nodes(p)
            && self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH
            && let Some(star) = self.star_of_d(d)
        {
            let third = self.star_data_of(star).d_nodes[2].expect("a star has its third d node (+544)");
            if !self.d_fixed_value(third) {
                return None;
            }
        }
        Some(NodeStatus::BetweenSetMembers)
    }

    /// `DCM2_d_node::inside_set()` (0x40b1b0): if slot 263 (`within_set`) gives `true`, slot 228 (`set_gnode`) of the
    /// graph node of the first bond (+120), which is the node itself only for a set. O(1).
    ///
    /// The port keeps the bonds on the members: the graph node (`DCM2_h_node::graph_node`) of a member is its set
    /// (`my_set`). A star d node has its own slot 263: all its star nodes are in one set.
    pub(crate) fn d_inside_set(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        if !self.lc_within_set(d) {
            return None;
        }
        let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let graph = self.my_set(g).unwrap_or(g);
        (self.geometry(graph).type_bit & SET_TYPE_BITS != 0).then_some(graph)
    }

    /// The two calls of slot 276 (`constraint_solvability_state`, 0x9cb1e0) for a satisfied star d node in the case 4
    /// of `passify_unusable_dimensions` with `a3` (decompiled lines 271 and 284): the result of `(2, 1, 0)` and of
    /// `(0, 2, 0)`. O(1).
    ///
    /// The original then does one of these:
    ///
    /// - The first state 0 gives `prune_without_t_nodes(BETWEEN_FIXD|UNRESOLVED)`, and 1 gives
    ///   `prune_without_t_nodes(BETWEEN_FIXD)`.
    /// - Else, a second state that is not 1 gives no change. The second state 1 gives more tests.
    ///
    /// A star with a free node (no bit 27 of +488 and no bit 3 of +492) gives 4 for the two calls, as for an internal
    /// equal distance. The measure of the second solve with `gdb` sees 4 and 4 for each satisfied star d node: the
    /// three of the midpoint in `b4e_comsol_shared_end`, and the three of the midpoint and the three of the SYMMETRIC
    /// in `b4_comsol`.
    ///
    /// # Panics
    ///
    /// For a star with no free node: the state of the graph 2 needs `effective_fixed_state` (0x5e63a0), task L.3.
    pub fn satisfied_star_states(&self, d: Id<DNode>) -> (i32, i32) {
        let star = self.star_of_d(d).expect("a star d node has its star");
        let nodes = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        let free = nodes.iter().any(|&g| {
            let node = &self.g_nodes[g];
            node.flags & 0x800_0000 == 0 && node.flags_492 & 8 == 0 && node.fixed == FixedState::FREE
        });
        assert!(
            free,
            "constraint_solvability_state (0x9cb1e0) of the graph 2 of a satisfied star d node with no free node comes \
             with task L.3"
        );
        (4, 4)
    }

    /// The case 1 of the switch of `passify_unusable_dimensions` (decompiled lines 110 to 137). O(b) in the radius
    /// bonds of the two ends, for `fixing_by_lock`.
    ///
    /// With no lock on an end (`fixing_by_lock(true)` of the two ends), the status is `BETWEEN_FIXED`. With a lock on
    /// an end, a d node with a fixed value (slot 75, [`Self::d_fixed_value`]) that is satisfied (slot 107,
    /// `satisfied(1, 0, 0)`) gets `REDUNDANT`, and each other d node gives `None`: the walk goes to LABEL_58
    /// ([`Self::set_lock_end_statuses`]).
    ///
    /// The tests of the modes 4 and 5 that follow (decompiled lines 128 to 134) also go to LABEL_58 only if
    /// `collection_of_partial_resolving_allowed` (0x798520) is `true`, which it is not in the port. Thus the status
    /// stays in each mode.
    ///
    /// # Panics
    ///
    /// As [`Self::d_fixed_value`] and [`Self::d_node_satisfied`].
    fn between_fixed_status(&self, d: Id<DNode>) -> Option<NodeStatus> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let status = if self.fixing_by_lock(self.bonds[h1].g_node) || self.fixing_by_lock(self.bonds[h2].g_node) {
            if !self.d_fixed_value(d) || !self.d_node_satisfied_option(d, 1) {
                return None;
            }
            NodeStatus::Redundant
        } else {
            NodeStatus::BetweenFixed
        };
        Some(status)
    }

    /// LABEL_58 of `passify_unusable_dimensions` (0x6305b0, decompiled lines 138 to 145): slot 29
    /// (`set_status(NOT_RESOLVABLE, false)`) of the d node, then of the graph node (`DCM2_h_node::graph_node`, the
    /// geometry node for a node of a partition list) of the bond +120 and of its pair bond. The d node is not pruned
    /// and gets no unusable status. O(1).
    fn set_lock_end_statuses(&mut self, d: Id<DNode>) {
        let not_resolvable = NodeStatus::NotResolvable as i32;
        self.set_d_status(d, not_resolvable);
        let [h1, h2] = self.d_nodes[d].bonds;
        for h in [h1, h2] {
            self.set_g_status(self.bonds[h].g_node, not_resolvable);
        }
    }

    /// `DCM2_d_node::fixed_value()` (slot 75, 0x400a10): `true` for a d node with the rigidity bit (+232 bit 0), or
    /// for a d node that is not a dimension (`DCM2_v_node::a_dimension`, 0xb86360). O(log n) in the renormalised d
    /// nodes.
    ///
    /// A renormalised d node has its own slot (`DCM2_renormalise_d_node::fixed_value`, 0x402a60): a d node that is
    /// not a dimension gives `true`. Else the result is slot 147 (`between_rigid(false)`, [`Self::d_between_rigid`])
    /// of the d node or of its partner (slot 163, `renormalise_partner`, +312). Each renormalised d node has the base
    /// slots 147 and 163.
    pub(crate) fn d_fixed_value(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let dimension = crate::numeric::cache::a_dimension(node.kind);
        let Some(r) = self.split_nodes.renormalised.get(&d) else {
            return node.rigid || !dimension;
        };
        !dimension || self.d_between_rigid(d, false) || self.d_between_rigid(r.partner, false)
    }

    /// The case 2 of the switch of `passify_unusable_dimensions` (decompiled lines 148 to 188): an end is frozen. O(1),
    /// plus the measure of slot 107.
    ///
    /// A d node of a between-fixed type (`DCM2_between_fixed_type`, 0x540dc0) that slot 107 (`satisfied(1, 0, 0)`,
    /// the call at 0x630b97) gives as satisfied gets bit 1 of +296 (between fixed geometries) and slot 29
    /// (`set_status(4, 0)`). Then the result is `None`: the walk goes to the next d node, and the d node stays active.
    /// Each other d node gets `BETWEEN_FIXED` (`LABEL_18`).
    ///
    /// First, with `system`, a line-line distance ([`Self::line_line_distance`]) between two parallel lines
    /// (`DCM2_geometries_parallel(g1, g2, L, A)`, 0x5c00e0, with g1 the node of the bond +120 and g2 the node of its
    /// pair) gets a new PARALLEL in `system`: `make_constraint(g1, g2, PARALLEL, system, null, 1, null, 1,
    /// NOT_SPECIFIED, 3, 0)` (0x5f0ff0), as in [`Self::replace_rigid_angle`]. Then the result of
    /// `passify_unusable_dimensions` becomes `true` (`changed`).
    ///
    /// # Panics
    ///
    /// For the panics of slot 107 ([`Self::d_node_satisfied`]) and of the new d node. The between-fixed types (2, 4
    /// thru 7, 12, 44, and 45) have no star d node.
    fn frozen_end_status(
        &mut self,
        p: Id<Partition>,
        d: Id<DNode>,
        system: Option<Id<NodeList<DNode>>>,
        changed: &mut bool,
    ) -> Option<NodeStatus> {
        if let Some(list) = system
            && self.line_line_distance(d)
        {
            let [h1, _] = self.d_nodes[d].bonds;
            let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let globals = self.bond_globals();
            let parallel = crate::system::failure::rig::geometries_parallel(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                globals.angular,
                &globals.view,
            );
            if parallel {
                let constraint = self.make_constraint(g1, g2, ConstraintKind::PARALLEL, list);
                self.set_alignment(constraint);
                self.update_type_classes_of_new_d(p, constraint);
                *changed = true;
            }
        }
        let node = &self.d_nodes[d];
        let between_fixed_type =
            u32::try_from(node.kind.0).is_ok_and(|t| t <= 45 && (BETWEEN_FIXED_TYPES >> t) & 1 != 0);
        if !between_fixed_type || !self.d_node_satisfied_option(d, 1) {
            return Some(NodeStatus::BetweenFixed);
        }
        self.d_nodes[d].flags |= D_BETWEEN_FIXED;
        self.set_d_status(d, NodeStatus::BetweenFixed as i32);
        None
    }

    /// `DCM2_d_node::passive()` (slot 106, 0x281430): `true` if the two bonds are passive. O(1).
    pub(crate) fn d_passive(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        self.bonds[h1].passive && self.bonds[h2].passive
    }

    /// `DCM2_d_node::prune_with_t_nodes(reason, status)` (0x407d90): a between-fixed d node does not change, and the
    /// result is `false`. Else the t node (+80) of the first bond (+120), then the t node of its pair bond (+64),
    /// gets `DCM2_t_node::prune_t_star(reason)` (0xaff130, [`Self::prune_t_star`]). Then slot 58
    /// (`DCM2_d_node::prune`, 0x4145f0, [`Self::prune_d_node`]) gives the result: the handler of an internal equal
    /// dimension (+288), else `prune_without_t_nodes` (0x4144f0). `in_parallel_with_dependence` (0x408ab0) is false
    /// for the types of the slice and has no side effect. O(b) for the moves of the two bonds.
    ///
    /// The reason goes to the dword +580 of the t node, which no function of the port reads (refer to
    /// [`Self::prune_t_star`]), thus the port has no argument for it.
    ///
    /// # Panics
    ///
    /// As [`Self::prune_d_node`].
    pub(crate) fn prune_with_t_nodes(&mut self, d: Id<DNode>, status: NodeStatus) -> bool {
        if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
            return false;
        }
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        for h in [first, pair] {
            if let Some(t) = self.bonds[h].t_node {
                self.prune_t_star(t);
            }
        }
        self.prune_d_node(d, status)
    }

    /// `DCM2_d_node::prune_without_t_nodes(status)` (0x4144f0). The result is `true` unless the first bond is
    /// passive already (with a status that is not 11), or the d node is between fixed geometries. O(1).
    ///
    /// With the bit 0x20 of +296 (a fixed parameter), the function first calls
    /// [`Self::prune_fixed_parameter_bonds`]. Then [`Self::prune_equal_parameter_bonds`] (0x4078c0), which acts only
    /// with the bit 0x40 of +296. Then it writes the status, and passifies the bond +120 and its pair bond (+64).
    /// `on_d_node_pruned` (0x8be1a0) acts only with the object +2688, which is null in the slice.
    /// `DCM2_graph_observers::pruned` (0x610b10) calls the observers, and only the rules of `prune_overconstrained`
    /// register them. `gdb` measured no observer at the prunes of `DCM2_imply_spline_control_constraints` in
    /// `b3_comsol_spline`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::prune_equal_parameter_bonds`].
    pub(crate) fn prune_without_t_nodes(&mut self, d: Id<DNode>, status: NodeStatus) -> bool {
        let [h1, _] = self.d_nodes[d].bonds;
        let flags = self.d_nodes[d].flags;
        let result = if status != NodeStatus::Resolved && self.bonds[h1].passive {
            false
        } else if flags & D_BETWEEN_FIXED != 0 {
            return false;
        } else {
            true
        };
        if flags & D_FIXED_PARAMETER != 0 {
            self.prune_fixed_parameter_bonds(d);
        }
        self.prune_equal_parameter_bonds(d);
        self.set_d_status(d, status as i32);
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        self.passify_bond(h1);
        self.passify_bond(h2);
        result
    }

    /// `DCM2_d_node::set_unusable_status(status)` (0x4133d0) with option 1000570 off: slot 29 `set_status(status)`
    /// and the unusable bit (+228 0x40). O(1).
    ///
    /// # Panics
    ///
    /// With option 1000570 on: the statuses of the view model mode 5 come with task L.3.
    fn set_unusable_status(&mut self, d: Id<DNode>, status: NodeStatus) {
        assert!(
            !self.globals.options.flag(UNUSABLE_STATUS_OPTION),
            "set_unusable_status (0x4133d0) with option 1000570 comes with task L.3"
        );
        self.set_d_status(d, status as i32);
        self.d_nodes[d].unusable = true;
    }

    /// `passify_unusable_radii(list)` (0x62ec60) on the radius list of the partition. O(r) for r r nodes.
    ///
    /// The walk goes from the head. An r node with a passive radius bond (+52 = 1) or with the cf node of a variable
    /// (+128, `DCM_add_vr`) does not change. A port r node has no equal size (slot 77), and its geometry has no set
    /// (`my_set`). Then:
    ///
    /// - A free geometry (`global_fixed_state` 2) does not change.
    /// - A geometry that a lock fixes (`fixing_by_lock(true)`) with `exciting(false)` (slot 144,
    ///   [`Self::r_exciting`]) of the r node gets the status 2 on the r node and on the geometry (slot 29).
    /// - Else an r node that is not a lock r node (slot 153, `lock_r_node`, gives null) gets `DCM2_hr_node::passify`
    ///   of its radius bond and [`Self::set_r_unusable_status`].
    ///
    /// # Panics
    ///
    /// As [`Self::set_r_unusable_status`] and [`Self::r_exciting`].
    pub fn passify_unusable_radii(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].radii else {
            return;
        };
        for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
            let h = self.r_nodes[r].bond;
            // Measured with `gdb` in the ineq session 3855: the radius bond of the variable of a RADIUS on a frozen
            // circle stays active, thus `n_constraints(true)` of the circle is 1, and the circle is not resolvable.
            if self.radius_bonds[h].passive || self.r_nodes[r].variable.is_some() {
                continue;
            }
            let g = self.radius_bonds[h].g_node;
            if self.global_fixed_state(g) == 2 {
                continue;
            }
            if self.fixing_by_lock(g) && self.r_exciting(r) {
                let k = super::edit::status_slot(self.globals.apply_state.0);
                self.r_nodes[r].s_status[k] = NodeStatus::NotResolvable as i32;
                self.set_g_status(g, NodeStatus::NotResolvable as i32);
                continue;
            }
            if self.r_nodes[r].lock.is_none() {
                self.passify_radius_bond(h);
                self.set_r_unusable_status(r);
            }
        }
    }

    /// `DCM2_r_node::set_unusable_status()` (0x943040) with option 1000570 off, for a geometry with no set: slot 29
    /// `set_status(s)` of the r node with s = 15 for a geometry that a lock fixes (`fixing_by_lock(true)`) or a free
    /// geometry (`global_fixed_state` 2), and s = 4 (`BETWEEN_FIXED`) for each other geometry. O(b) in the radius
    /// bonds of the geometry, for `fixing_by_lock`.
    ///
    /// The original also sets the bit 0x40 of +228. The port has no reader of that bit of an r node, thus it keeps no
    /// field for it.
    ///
    /// # Panics
    ///
    /// With option 1000570 on (the statuses of the view model mode 5): task L.3.
    pub fn set_r_unusable_status(&mut self, r: Id<RNode>) {
        assert!(
            !self.globals.options.flag(UNUSABLE_STATUS_OPTION),
            "DCM2_r_node::set_unusable_status (0x943040) with option 1000570 comes with task L.3"
        );
        // The original reads the geometry through the radius bond (+120).
        let g = self.radius_bonds[self.r_nodes[r].bond].g_node;
        let status = if self.fixing_by_lock(g) || self.global_fixed_state(g) == 2 {
            NodeStatus::Redundant
        } else {
            NodeStatus::BetweenFixed
        };
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = status as i32;
    }

    /// `DCM2_r_node::exciting(false)` (slot 144, 0x93e8c0; no r node class has its own slot 144). O(1), plus the
    /// measure of slot 107.
    ///
    /// A port r node has no variable (+128), thus the first test (the result 0) does not apply. A dimension
    /// (`DCM2_v_node::a_dimension`, 0xb86360) with the rigidity bit (+232 bit 0) clear gives `true`. Each other r node
    /// gives the opposite of slot 107 (`satisfied(1, 0, 0)`, [`Self::r_node_satisfied`]).
    ///
    /// # Panics
    ///
    /// As [`Self::r_node_satisfied`].
    #[must_use]
    pub fn r_exciting(&self, r: Id<RNode>) -> bool {
        let node = &self.r_nodes[r];
        if crate::numeric::cache::a_dimension(node.kind) && !node.rigid {
            return true;
        }
        !self.r_node_satisfied(r)
    }

    /// `DCM2_idimension_system::mark_unresolvable_identities(unknown_list)` (0x643d60) with no drag. O(n + b).
    ///
    /// Each fixed (+140 = 0) point, circle, or fixed-radius circle of `unknown_list` starts a walk of
    /// `DCM2_g_node_util::mark_unresolvable_identities` (0x608560) with a new flag. The walk flags the node and goes
    /// through the active identities (bit 0 of +296, without bit 2) to the partners with no flag. A fixed partner
    /// that is not identical to the start node gives the status `NOT_RESOLVABLE` to the node and to the d node. Each
    /// other partner continues the walk, and gives the same statuses if its walk found such a partner.
    ///
    /// # Panics
    ///
    /// For the panics of `DCM2_geometry::identical` ([`crate::construct::identical::identical`]).
    pub fn mark_unresolvable_identities(&mut self, p: Id<Partition>) {
        // The last commands 4 and 7: each fixed point or circle of the model changes gets its move transform
        // (`set_move_transform`) before the walks, and slot 241 (`reset_move_transform`, 0x6ff0c0, with `false`) after
        // them, from the top of the stack.
        let mut moved = Vec::new();
        if matches!(self.partitions[p].last_command, 4 | 7)
            && let Some(changes) = self.partitions[p].model_changes.clone()
        {
            for (i, &g) in changes.nodes.iter().enumerate() {
                let node = &self.g_nodes[g];
                if node.fixed == FixedState::FIXED && matches!(self.geometries[node.geometry].kind.0, 0 | 2 | 12) {
                    self.set_move_transform(g, &changes.transforms[i]);
                    moved.push(g);
                }
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let node = &self.g_nodes[g];
            if node.fixed == FixedState::FIXED && matches!(self.geometries[node.geometry].kind.0, 0 | 2 | 12) {
                self.walk_identities(g, g, &mut HashSet::new());
            }
        }
        while let Some(g) = moved.pop() {
            if !self.geometry(g).is_not_geometry() {
                self.reset_transform(g, false);
            }
        }
    }

    /// The walk of `DCM2_g_node_util::mark_unresolvable_identities(g, start, flag)` (0x608560). The result is `true`
    /// if the walk from g found a fixed partner that is not identical to `start`. O(n + b) for the nodes and bonds of
    /// the walk.
    ///
    /// The walk flags g and visits the first bonds of the active count. A bond whose d node is not an active identity
    /// (bit 0 of +296 clear, or bit 1 set), or whose partner has the flag, does not change. Then:
    ///
    /// - A fixed partner (+140 = 0) that is not identical to `start` (`DCM2_geometry::identical(start, partner, L, A,
    ///   false)`, 0x5c35e0, with L and A of the manager globals of g): slot 29 (`set_status(NOT_RESOLVABLE, false)`)
    ///   of g and of the d node, and the result is `true`. The walk stops.
    /// - Each other partner (also a fixed partner that is identical): the walk continues from the partner. If that
    ///   walk gives `true`, g and the d node get the same statuses, and the result becomes `true`.
    fn walk_identities(&mut self, g: Id<GNode>, start: Id<GNode>, flagged: &mut HashSet<Id<GNode>>) -> bool {
        flagged.insert(g);
        let not_resolvable = NodeStatus::NotResolvable as i32;
        let mut found = false;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            let flags = self.d_nodes[d].flags;
            if flags & D_IDENTITY == 0 || flags & D_BETWEEN_FIXED != 0 {
                continue;
            }
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            if self.g_nodes[other].fixed == FixedState::FIXED {
                let globals = self.bond_globals();
                let same = crate::construct::identical::identical(
                    &self.bond_geometry(start),
                    &self.bond_geometry(other),
                    globals.linear,
                    globals.angular,
                    false,
                    &globals.view,
                );
                if !same {
                    self.set_node_status(g, not_resolvable);
                    self.set_d_status(d, not_resolvable);
                    return true;
                }
            }
            if self.walk_identities(other, start, flagged) {
                self.set_node_status(g, not_resolvable);
                self.set_d_status(d, not_resolvable);
                found = true;
            }
        }
        found
    }

    /// `DCM2_idimension_system::preprocess_pp_aligned()` (0x85b970). O(d) for d d nodes.
    ///
    /// For each d node of `dimension_list`, from the head:
    ///
    /// 1. `imply_from_half_space` (0x85b5d0): refer to `check_imply_from_half_space`.
    /// 2. `imply_pp_from_other_aligned_types` (0x85b7a0): refer to `imply_pp_from_other_aligned_types`.
    /// 3. A rigid ANGLE (bit 0 of +232 and the type 1) becomes a PARALLEL or a PERPENDICULAR: refer to
    ///    `replace_rigid_angle`. The test has no passive test.
    ///
    /// Then `imply_from_half_space` for each d node of `system_dimension_list`. The original reads the head of that
    /// list after the first loop, thus the walk includes the new d nodes of step 3.
    ///
    /// The four COMSOL scenarios `x2_comsol_mirror`, `x2_comsol_circles`, `x2_comsol_points`, and `x2_comsol_pattern`
    /// each have two rigid ANGLEs (measured with `gdb`): a PARALLEL with `ALIGN` for the value 0, and a PERPENDICULAR
    /// with `ANTICLOCKWISE` for the value π/2.
    ///
    /// # Panics
    ///
    /// For a line-line distance with two half spaces, and for the constraint loops of the kind 2 (task L.3).
    pub fn preprocess_pp_aligned(&mut self, p: Id<Partition>) {
        let dimensions = self.partitions[p].dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            self.check_imply_from_half_space(d);
            self.imply_pp_from_other_aligned_types(p, d);
            let node = &self.d_nodes[d];
            if node.rigid && node.kind == ConstraintKind::ANGLE {
                self.replace_rigid_angle(p, d);
            }
        }
        let system = self.partitions[p].system_dimensions;
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            self.check_imply_from_half_space(d);
        }
    }

    /// The test of `imply_from_half_space(d)` (0x85b5d0). O(1).
    ///
    /// A DISTANCE between two lines with the two half spaces (dimension data +92 and +96) not 0 gets the alignment of
    /// `pp_alignment_from_half_space` (0x417570). If `parallel_as_well` (0x4083e0) gives no PARALLEL with that
    /// alignment, the original makes one in `system_dimension_list`. Each other d node does not change.
    ///
    /// # Panics
    ///
    /// For a DISTANCE between two lines with two half spaces: `parallel_as_well`, `make_constraint`,
    /// `initialise_pp_alignment`, and the constraint loop come with task L.3.
    fn check_imply_from_half_space(&self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        let lines = node
            .bonds
            .map(|h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::LINE);
        let [a, b] = node.data.half_spaces;
        if node.kind == ConstraintKind::DISTANCE && lines == [true, true] && a != 0 && b != 0 {
            not_in_slice("imply_from_half_space", 0x85_b5d0, "L.3");
        }
    }

    /// `imply_pp_from_other_aligned_types(d)` (0x85b7a0) in the partition `p`. O(1), plus the update of the type
    /// classes.
    ///
    /// 1. A COINCIDENT between two ellipses always gets a new PARALLEL between its two geometries (the node of the
    ///    bond +120 and the node of its pair) in `system_dimension_list`, with the cached pp alignment of `d`
    ///    (dimension data +72) through `initialise_pp_alignment` ([`Self::initialise_pp_alignment`]).
    /// 2. Else, if [`Self::imply_aligned_parallel`] is true and the cached pp alignment is not 0, the same PARALLEL,
    ///    then `collect_constraint_loops(2)`.
    ///
    /// The PARALLEL comes from `make_constraint(g1, g2, PARALLEL, system_dimension_list, null, 1, null, 1,
    /// NOT_SPECIFIED, 3, 0)` (0x5f0ff0), whose initialise calls slot 258 (`set_alignment`) and slot 210, as in
    /// `replace_rigid_angle`. Each other d node does not change.
    ///
    /// # Panics
    ///
    /// For a constraint loop of the kind 2 in step 2 (task L.3).
    fn imply_pp_from_other_aligned_types(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        let ellipses = node
            .bonds
            .map(|h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::ELLIPSE);
        let alignment = node.data.pp_alignment();
        let coincident = node.kind == ConstraintKind::COINCIDENT && ellipses == [true, true];
        if !coincident && (!self.imply_aligned_parallel(d) || alignment == 0) {
            return;
        }
        let [h1, _] = self.d_nodes[d].bonds;
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let list = self.partitions[p].system_dimensions;
        let parallel = self.make_constraint(g1, g2, ConstraintKind::PARALLEL, list);
        self.set_alignment(parallel);
        self.update_type_classes_of_new_d(p, parallel);
        self.initialise_pp_alignment(parallel, alignment);
        if !coincident && self.collect_constraint_loops(self.partition_of_d(parallel), 2) {
            not_in_slice(
                "the constraint loop imply_pp_from_other_aligned_types",
                0x85_b7a0,
                "L.3",
            );
        }
    }

    /// `DCM2_d_node::initialise_pp_alignment(a)` (0x85b520): the dimension data +72 gets `a`, the logicals of
    /// `set_logicals_from_pp_alignment` change, and each alignment other than `NOT_SPECIFIED` (0) adds 1 to the pp
    /// counter (global data +172) of the partition of `d`. O(1).
    pub(crate) fn initialise_pp_alignment(&mut self, d: Id<DNode>, a: i32) {
        let data = &mut self.d_nodes[d].data;
        data.alignments[0] = a;
        data.set_pp_alignment_logicals(a);
        if a != 0 {
            let q = self.partition_of_d(d);
            self.partitions[q].global_data.alignments.pp += 1;
        }
    }

    /// `DCM2_d_node_util::imply_aligned_parallel(d)` (0x417340). O(1).
    ///
    /// - A DISTANCE or the type 38: `true` if the two geometries are lines.
    /// - Else, slot 5 of the dimension data (`is_circular_pattern`) gives `false`.
    /// - Else the types 6, 16, and 26 (the mask 0x4010040): `true` for two lines or two ellipses.
    /// - Each other type gives `false`.
    #[must_use]
    pub fn imply_aligned_parallel(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        let [k1, k2] = node.bonds.map(|h| self.geometry(self.bonds[h].g_node).kind);
        let t = node.kind.0;
        if t == 0 || t == 38 {
            return k1 == GeometryKind::LINE && k2 == GeometryKind::LINE;
        }
        if self.patterned_d(d).is_some_and(|data| data.circular) {
            return false;
        }
        let aligned_type = u32::try_from(t).is_ok_and(|t| t <= 26 && (ALIGNED_PARALLEL_TYPES >> t) & 1 != 0);
        aligned_type && k1 == k2 && matches!(k1, GeometryKind::LINE | GeometryKind::ELLIPSE)
    }

    /// The rigid ANGLE `d` in `preprocess_pp_aligned` (0x85b970, from 0x85b9c2 to 0x85bba2). O(1), plus the update
    /// of the type classes.
    ///
    /// 1. The value m is `map_to_period(v, relative, 2π, 0)` with v = slot 95 ([`Self::solved_value`]) and `relative`
    ///    the manager globals +104. Then [`rigid_angle_replacement`] with the angular resolution (+96). A value that
    ///    is not near a multiple of π/2 changes nothing.
    /// 2. `make_constraint(g1, g2, kind, system_dimension_list, null, 1, null, 1, NOT_SPECIFIED, 3, 0)` (0x5f0ff0),
    ///    with g1 the node of the bond +120 and g2 the node of its pair (+64). The initialise of the new d node calls
    ///    slot 258 (`set_alignment`) and then slot 210 (`update_type_classes(true, true)`). The partition +2544 holds no
    ///    pp alignment handler (measured), thus `process_new_constraint` does not occur.
    /// 3. Dimension data +72 gets the alignment, and `set_logicals_from_pp_alignment` (0x85b730) writes the logicals.
    /// 4. The pp counter (global data +172) increases by 1, with no condition.
    /// 5. Slot 58 (`DCM2_d_node::prune(PRUNED)`, 0x4145f0) of the ANGLE. The pointer +288 is null and the port has no t
    ///    node, thus the prune is `prune_without_t_nodes`.
    /// 6. `collect_constraint_loops(2)` (0x316130) is false in the four scenarios (measured).
    ///
    /// Measured in `x2_comsol_mirror` with `gdb`: the ANGLE with the creation number 19 (value 0) gives a PARALLEL
    /// between the g nodes 15 and 9 with the creation number 21. Then the ANGLE 8 (value π/2) gives a PERPENDICULAR
    /// between the g nodes 9 and 10 with the creation number 22. Each new d node goes to the head of the list. The
    /// pp counter becomes 1, then 2. The port gives the same numbers in the four scenarios.
    ///
    /// The dimension data flags of the original change from 0x22000000 to 0x220000d0, as in the port. The bit
    /// 0x20000000 (`NOT_NEGATIVE`) comes from `DimensionData::new` (the constructor 0x383d00).
    ///
    /// # Panics
    ///
    /// For a constraint loop of the kind 2: the four scenarios do not get to this branch (task L.3).
    fn replace_rigid_angle(&mut self, p: Id<Partition>, d: Id<DNode>) {
        let resolutions = self.globals.resolutions;
        let m = map_to_period(self.solved_value(d), resolutions.relative, TWO_PI, 0.0);
        let Some((alignment, kind)) = rigid_angle_replacement(m, resolutions.angular) else {
            // The branch to the next d node (`goto LABEL_11`, 0x85bc0d): the ANGLE stays.
            return;
        };
        let [h1, _] = self.d_nodes[d].bonds;
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let list = self.partitions[p].system_dimensions;
        let constraint = self.make_constraint(g1, g2, kind, list);
        self.set_alignment(constraint);
        self.update_type_classes_of_new_d(p, constraint);
        let data = &mut self.d_nodes[constraint].data;
        data.alignments[0] = alignment;
        data.set_pp_alignment_logicals(alignment);
        let q = self.partition_of_d(constraint);
        self.partitions[q].global_data.alignments.pp += 1;
        self.prune_without_t_nodes(d, NodeStatus::Pruned);
        if self.collect_constraint_loops(p, 2) {
            not_in_slice(
                "the constraint loop pp_align::replace_rigid_angle of preprocess_pp_aligned",
                0x85_b970,
                "L.3",
            );
        }
    }

    /// `DCM2_idimension_system::post_process_bf_bonds()` (0x643b50), which `prune_overconstrained` calls before it
    /// moves "d_fixed_eq" and "d_fixed_ne" into `system_dimension_list`. The result is `true` if a step changed a d
    /// node. O(d).
    ///
    /// 1. With the last command 4 or 7: `apply_move_transforms(null)` ([`Self::apply_move_transforms`]).
    /// 2. For `dimension_list`, then `system_dimension_list`: each d node with an active bond +120 and bit 2 of +296
    ///    becomes passive (`make_passive`, 0x4077b0) if it is a TANGENT, a COINCIDENT with no identity bit, an
    ///    EQUAL_RADIUS, or of the type 46.
    /// 3. With `use_t_nodes`: [`Self::passify_unusable_dimensions`] on `dimension_list` with `a3` true. Then in each
    ///    case [`Self::passify_unusable_dimensions`] on `system_dimension_list` with `a3` true. The original selects
    ///    the result with the flags of step 2 between the calls, but each path calls the two functions.
    /// 4. `passify_equal_dist_in_sets` (0x6431f0): it acts only on the equal distances of a set.
    ///
    /// # Panics
    ///
    /// Where [`Self::apply_move_transforms`] panics.
    pub fn post_process_bf_bonds(&mut self, p: Id<Partition>) -> bool {
        if matches!(self.partitions[p].last_command, 4 | 7) {
            self.apply_move_transforms(p);
        }
        let (dimensions, system) = (self.partitions[p].dimensions, self.partitions[p].system_dimensions);
        let mut changed = false;
        for list in [dimensions, system] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let node = &self.d_nodes[d];
                let [h1, h2] = node.bonds;
                if self.bonds[h1].passive || node.flags & D_BETWEEN_FIXED == 0 {
                    continue;
                }
                let acts = match node.kind.0 {
                    6 => node.flags & D_IDENTITY == 0,
                    7 | EQUAL_RADIUS | TYPE_46 => true,
                    _ => false,
                };
                if acts {
                    self.passify_bond(h1);
                    self.passify_bond(h2);
                    changed = true;
                }
            }
        }
        let in_dimensions = self.use_t_nodes(p) && self.passify_unusable_dimensions(p, dimensions, None, true);
        changed | in_dimensions | self.passify_unusable_dimensions(p, system, None, true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A system with the free points 1, 2, and 3 and a MIDPOINT of 1 and 2 at 3, after slot 89 of the midpoint.
    /// Return the system and the star d nodes of `system_dimension_list`.
    fn midpoint_stars() -> (System<TestApp>, Vec<Id<DNode>>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, p) in [(1, [0.0, 0.0]), (2, [4.0, 2.0]), (3, [2.0, 1.0])] {
            s.app.shapes.insert(a, Shape::Point(p));
        }
        s.app.dimensions.insert(10, (DType::Midpoint, 0.0));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.add_d3(AppPtr::from_addr(10), g[0], g[1], g[2]).expect("a midpoint");
        let main = s.main;
        s.process_midpoint_constraints(main);
        let stars = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        (s, stars)
    }

    /// The two internal distances of the EQUAL_DISTANCE `d` after slot 89.
    fn internal_of(s: &System<TestApp>, d: Id<DNode>) -> [Id<DNode>; 2] {
        let Some(crate::system::equal_distance::EqualLink::Owner { internal, .. }) = s.d_nodes[d].equal else {
            panic!("slot 89 gave the d node its equal size");
        };
        internal
    }

    /// Measured with `gdb` in the step 448 of `x2_comsol_polygon`: each internal distance of four free segment ends
    /// gives the states 4 and 4, thus no change and no stop.
    #[test]
    fn a_satisfied_internal_distance_of_free_ends_does_not_change() {
        let (mut s, _, d) = crate::system::equal_distance::tests::polygon_model();
        let main = s.main;
        s.process_equal_distance_constraints(main);
        for x in internal_of(&s, d) {
            assert_eq!(
                (
                    s.constraint_solvability_state(x, 1),
                    s.constraint_solvability_state(x, 2)
                ),
                (4, 4)
            );
            s.satisfied_internal_distance_states(x);
        }
    }

    /// A pair of two fixed points gives the state 4 while the equal size (slot 77, in the computer of 0x540420 for the
    /// bond members 2) is free. With a fixed equal size, the state is not 4, and the test stops.
    #[test]
    #[should_panic(expected = "of a satisfied internal equal distance in passify_unusable_dimensions (0x6305b0)")]
    fn a_satisfied_internal_distance_of_two_fixed_points_and_a_fixed_size_stops() {
        use crate::system::equal_distance::tests::{B4, model};
        let (mut s, _, _, d) = model(B4, &[0, 1]);
        let main = s.main;
        s.process_equal_distance_constraints(main);
        let x = internal_of(&s, d)[0];
        let states = [1, 2].map(|graph| s.constraint_solvability_state(x, graph));
        assert_eq!(states, [4, 4], "the free equal size gives 4");
        let size = s.equal_size_of_d(x).expect("an internal distance has its equal size");
        s.g_nodes[size].fixed = FixedState::FIXED;
        s.satisfied_internal_distance_states(x);
    }

    #[test]
    fn a_satisfied_star_d_node_with_a_free_node_gives_the_states_4_and_4() {
        let (s, stars) = midpoint_stars();
        assert_eq!(stars.len(), 3);
        for d in stars {
            assert_eq!(s.satisfied_star_states(d), (4, 4));
        }
    }

    #[test]
    #[should_panic(expected = "with no free node comes with task L.3")]
    fn a_satisfied_star_d_node_with_no_free_node_stops() {
        let (mut s, stars) = midpoint_stars();
        let star = s.star_of_d(stars[0]).unwrap();
        for g in [s.gact_node(star), s.goth_node(star), s.star_third_node(star)] {
            s.g_nodes[g].fixed = FixedState::FIXED;
        }
        let _ = s.satisfied_star_states(stars[0]);
    }

    /// A system with a fixed line 1, a fixed point 2 on it, a free point 3, a coincident 10 between 1 and 2, and a
    /// distance 11 between 2 and 3. Return the system and the two d nodes.
    fn fixed_coincident() -> (System<TestApp>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 1.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.dimensions.insert(11, (DType::Distance, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.fix(g[0]);
        s.fix(g[1]);
        let coincident = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a coincident");
        let distance = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a distance");
        (s, [coincident, distance])
    }

    /// The case 0 of the switch of `passify_unusable_dimensions` gives `BETWEEN_FIXD|UNRESOLVED`, the value 5. A d node
    /// with no set and no t nodes takes no other test.
    #[test]
    fn the_case_0_of_passify_gives_the_status_5() {
        let (s, [_, distance]) = fixed_coincident();
        let main = s.main;
        assert_eq!(NodeStatus::BetweenSetMembers as i32, 5);
        assert_eq!(s.d_inside_set(distance), None);
        for a3 in [false, true] {
            assert_eq!(
                s.between_set_members_status(main, distance, 0, a3),
                Some(NodeStatus::BetweenSetMembers)
            );
        }
    }

    #[test]
    fn a_constraint_between_two_fixed_geometries_becomes_passive_and_between_fixed() {
        let (mut s, [coincident, distance]) = fixed_coincident();
        assert_eq!(s.constraint_solvability_state(coincident, 0), 1);
        assert_eq!(s.constraint_solvability_state(distance, 0), 4);
        let main = s.main;
        s.pre_process_bf_bonds(main);
        assert!(s.d_passive(coincident));
        assert!(s.d_nodes[coincident].unusable);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[coincident].s_status[k], NodeStatus::BetweenFixed as i32);
        // The distance has a free end, thus it does not change.
        assert!(!s.d_passive(distance) && !s.d_nodes[distance].unusable);
        // The unusable bit stops a second test, and `activate` clears it.
        let main_dimensions = s.partitions[main].dimensions;
        assert!(!s.passify_unusable_dimensions(main, main_dimensions, None, false));
        s.activate(coincident);
        assert!(!s.d_nodes[coincident].unusable && !s.d_passive(coincident));
    }

    #[test]
    fn the_system_graph_gives_no_lock_test_and_bit_27_gives_a_free_end() {
        let (mut s, [coincident, _]) = fixed_coincident();
        assert_eq!(s.constraint_solvability_state(coincident, 1), 1);
        let [h1, _] = s.d_nodes[coincident].bonds;
        let g = s.bonds[h1].g_node;
        s.g_nodes[g].flags |= 0x800_0000;
        assert_eq!(s.constraint_solvability_state(coincident, 0), 4);
    }

    #[test]
    fn post_process_bf_bonds_makes_a_marked_coincident_passive() {
        let (mut s, [coincident, _]) = fixed_coincident();
        s.d_nodes[coincident].flags |= D_BETWEEN_FIXED;
        let main = s.main;
        assert!(s.post_process_bf_bonds(main));
        assert!(s.d_passive(coincident));
        // `prune_with_t_nodes` does not change a between-fixed d node.
        assert!(!s.prune_without_t_nodes(coincident, NodeStatus::Pruned));
    }

    #[test]
    fn the_checks_of_the_free_slice_do_not_stop() {
        let (mut s, _) = fixed_coincident();
        let main = s.main;
        s.mark_unresolvable_identities(main);
        s.process_directed_distances(main);
        s.preprocess_pp_aligned(main);
        s.passify_unusable_radii(main);
        assert!(s.prune_identity(main) > 0);
    }

    #[test]
    fn a_distance_to_a_frozen_end_becomes_passive_and_between_fixed() {
        let (mut s, [_, distance]) = fixed_coincident();
        let [_, h2] = s.d_nodes[distance].bonds;
        let g3 = s.bonds[h2].g_node;
        s.g_nodes[g3].fixed = FixedState::FROZEN;
        assert_eq!(s.constraint_solvability_state(distance, 0), 2);
        let main = s.main;
        s.pre_process_constraints(main);
        assert!(s.d_passive(distance) && s.d_nodes[distance].unusable);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.d_nodes[distance].s_status[k], NodeStatus::BetweenFixed as i32);
    }

    #[test]
    fn the_identity_walk_goes_through_a_free_partner() {
        let (mut s, [_, distance]) = fixed_coincident();
        s.d_nodes[distance].flags |= D_IDENTITY;
        let [h1, h2] = s.d_nodes[distance].bonds;
        let (g2, g3) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        let mut flagged = HashSet::new();
        assert!(!s.walk_identities(g2, g2, &mut flagged));
        assert_eq!(flagged, HashSet::from([g2, g3]));
    }

    #[test]
    fn an_identity_between_two_fixed_points_at_different_positions_is_not_resolvable() {
        let (mut s, [_, distance]) = fixed_coincident();
        s.d_nodes[distance].flags |= D_IDENTITY;
        let [h1, h2] = s.d_nodes[distance].bonds;
        let (g2, g3) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        s.fix(g3);
        let mut flagged = HashSet::new();
        assert!(s.walk_identities(g2, g2, &mut flagged));
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let not_resolvable = NodeStatus::NotResolvable as i32;
        assert_eq!(s.d_nodes[distance].s_status[k], not_resolvable);
        assert_eq!(s.g_nodes[g2].s_status[k], not_resolvable);
        // The fixed partner is not flagged: the walk stops at it.
        assert_eq!(flagged, HashSet::from([g2]));
    }

    /// A system with the free lines 1, 2, and 3, a rigid ANGLE 10 of the value `a` between 1 and 2, and a rigid ANGLE
    /// 11 of the value π/2 between 2 and 3. Return the system, the g nodes, and the two d nodes.
    fn rigid_angles(a: f64) -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(2, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 2.0], [0.0, 1.0]));
        app.dimensions.insert(10, (DType::Angle, a));
        app.dimensions.insert(11, (DType::Angle, HALF_PI));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a line"))
            .collect();
        let first = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("an angle");
        let second = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("an angle");
        for d in [first, second] {
            s.d_nodes[d].rigid = true;
        }
        (s, g, [first, second])
    }

    #[test]
    fn rigid_angle_replacement_follows_the_branches_of_the_original() {
        let tol = f64::from_bits(0x3da5_fd7f_e179_6496);
        assert_eq!(
            rigid_angle_replacement(0.0, tol),
            Some((ALIGN, ConstraintKind::PARALLEL))
        );
        let below_two_pi = TWO_PI - tol / 2.0;
        assert_eq!(
            rigid_angle_replacement(below_two_pi, tol),
            Some((ALIGN, ConstraintKind::PARALLEL))
        );
        let perpendicular = Some((ANTICLOCKWISE, ConstraintKind::PERPENDICULAR));
        assert_eq!(rigid_angle_replacement(HALF_PI, tol), perpendicular);
        assert_eq!(
            rigid_angle_replacement(PI, tol),
            Some((ANTI_ALIGN, ConstraintKind::PARALLEL))
        );
        let clockwise = Some((CLOCKWISE, ConstraintKind::PERPENDICULAR));
        assert_eq!(rigid_angle_replacement(THREE_HALVES_PI, tol), clockwise);
        assert_eq!(rigid_angle_replacement(1.0, tol), None);
        // A distance equal to the tolerance is not near (the strict `ja`).
        assert_eq!(rigid_angle_replacement(tol, tol), None);
        assert_eq!(rigid_angle_replacement(f64::NAN, tol), None);
    }

    #[test]
    fn a_rigid_angle_becomes_a_parallel_or_a_perpendicular_and_is_pruned() {
        let (mut s, g, angles) = rigid_angles(0.0);
        let main = s.main;
        s.preprocess_pp_aligned(main);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        for d in angles {
            assert!(s.d_passive(d));
            assert_eq!(s.d_nodes[d].s_status[k], NodeStatus::Pruned as i32);
        }
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        assert_eq!(system.len(), 2);
        let ends = |d: Id<DNode>| s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        for d in system {
            let node = &s.d_nodes[d];
            assert!(!s.d_passive(d));
            // Measured: 0x220000d0.
            assert_eq!(node.data.flags, 0x2200_00d0);
            let (kind, alignment, between) = if node.kind == ConstraintKind::PARALLEL {
                (ConstraintKind::PARALLEL, ALIGN, [g[0], g[1]])
            } else {
                (ConstraintKind::PERPENDICULAR, ANTICLOCKWISE, [g[1], g[2]])
            };
            assert_eq!(
                (node.kind, node.data.pp_alignment(), ends(d)),
                (kind, alignment, between)
            );
        }
        assert_eq!(s.partitions[main].global_data.alignments.pp, 2);
    }

    #[test]
    fn imply_aligned_parallel_takes_the_lines_and_the_aligned_types() {
        let (mut s, _, [angle, _]) = rigid_angles(0.0);
        assert!(!s.imply_aligned_parallel(angle));
        for (t, expected) in [
            (0, true),
            (38, true),
            (6, true),
            (16, true),
            (26, true),
            (7, false),
            (40, false),
        ] {
            s.d_nodes[angle].kind = ConstraintKind(t);
            assert_eq!(s.imply_aligned_parallel(angle), expected, "the type {t}");
        }
    }

    #[test]
    fn an_aligned_coincident_of_two_lines_implies_a_parallel() {
        let (mut s, g, [angle, _]) = rigid_angles(0.0);
        s.d_nodes[angle].kind = ConstraintKind::COINCIDENT;
        s.d_nodes[angle].data.alignments[0] = ALIGN;
        let main = s.main;
        s.preprocess_pp_aligned(main);
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        let parallel = system
            .into_iter()
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::PARALLEL)
            .expect("a parallel");
        assert_eq!(s.d_nodes[parallel].data.pp_alignment(), ALIGN);
        assert_eq!(s.d_nodes[parallel].bonds.map(|h| s.bonds[h].g_node), [g[0], g[1]]);
        // The PARALLEL and the PERPENDICULAR of the second rigid ANGLE.
        assert_eq!(s.partitions[main].global_data.alignments.pp, 2);
    }

    #[test]
    fn a_rigid_angle_of_the_value_pi_becomes_an_anti_aligned_parallel() {
        let (mut s, g, [angle, _]) = rigid_angles(PI);
        let main = s.main;
        s.preprocess_pp_aligned(main);
        assert!(s.d_passive(angle));
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        let parallel = system
            .into_iter()
            .find(|&d| s.d_nodes[d].kind == ConstraintKind::PARALLEL)
            .expect("a parallel");
        assert_eq!(s.d_nodes[parallel].data.pp_alignment(), ANTI_ALIGN);
        assert_eq!(s.d_nodes[parallel].bonds.map(|h| s.bonds[h].g_node), [g[0], g[1]]);
    }

    #[test]
    fn a_rigid_angle_of_a_different_value_stays() {
        let (mut s, _, [angle, _]) = rigid_angles(1.0);
        let main = s.main;
        s.preprocess_pp_aligned(main);
        assert!(!s.d_passive(angle));
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        assert_eq!(system.len(), 1);
        assert_eq!(s.partitions[main].global_data.alignments.pp, 1);
    }

    #[test]
    #[should_panic(expected = "the constraint loop pp_align::replace_rigid_angle")]
    fn the_constraint_loop_of_a_rigid_angle_stops() {
        let (mut s, _, _) = rigid_angles(0.0);
        s.globals.options.set_key(1_038_700, 1, || false);
        let main = s.main;
        s.preprocess_pp_aligned(main);
    }

    #[test]
    #[should_panic(expected = "imply_from_half_space (0x85b5d0) comes with task L.3")]
    fn a_distance_of_two_lines_with_two_half_spaces_stops() {
        let (mut s, _, [angle, _]) = rigid_angles(0.0);
        let node = &mut s.d_nodes[angle];
        node.rigid = false;
        node.kind = ConstraintKind::DISTANCE;
        node.data.half_spaces = [1, 2];
        let main = s.main;
        s.preprocess_pp_aligned(main);
    }

    #[test]
    fn the_last_command_4_gives_the_move_transform_to_a_fixed_moved_point_only_during_the_identity_walk() {
        let (mut s, [coincident, _]) = fixed_coincident();
        let main = s.main;
        // The fixed point 2: the node of the second bond of the COINCIDENT.
        let point = s.bonds[s.d_nodes[coincident].bonds[1]].g_node;
        let g = [point];
        s.partitions[main].last_command = 4;
        let mut t = crate::model::transform::Transform2d::IDENTITY;
        t.tx = 0.5;
        s.partitions[main].model_changes = Some(crate::system::move_evaluate::ModelChanges {
            nodes: vec![g[0]],
            transforms: vec![t],
            flags: vec![512],
        });
        s.globals.apply_state = crate::model::view::ApplyState(1);
        s.pre_process_constraints(main);
        // `set_move_transform` sets the bit 26, and slot 241 writes the identity into the slot again.
        assert!(s.g_nodes[g[0]].flags & crate::system::move_evaluate::G_MOVE_TRANSFORM != 0);
        assert_eq!(
            s.geometry(g[0]).slots.slots[0],
            crate::model::transform::Transform2d::IDENTITY
        );
    }

    #[test]
    fn the_radius_of_a_fixed_circle_becomes_passive_and_between_fixed() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 1.0));
        app.dimensions.insert(10, (DType::Radius, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), c).expect("a radius");
        let main = s.main;
        let h = s.r_nodes[r].bond;
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        let before = s.r_nodes[r].s_status[k];
        // A free circle does not change.
        s.passify_unusable_radii(main);
        assert!(!s.radius_bonds[h].passive);
        assert_eq!(s.r_nodes[r].s_status[k], before);
        s.fix(c);
        s.passify_unusable_radii(main);
        assert!(s.radius_bonds[h].passive);
        assert_eq!(s.g_nodes[c].radius_bond_counts.0[0], 0);
        assert_eq!(s.r_nodes[r].s_status[k], NodeStatus::BetweenFixed as i32);
    }
}
