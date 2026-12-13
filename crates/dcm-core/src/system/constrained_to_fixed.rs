//! The analysis of `DCM2_prune_constrained_to_fixed(unknown_list, D, system_dimension_list, a4)` (0x4fc030, decompiled
//! line 2026 of `prune_overconstrained`): the object `DCM2_constrained_to_fixed` (constructor 0x4ef610, destructor
//! 0x4d3c00). The caller does not read the result of the rule.
//!
//! With a fixed g node (the global data +0 is not 0), the rule makes the object on the unknown list, calls
//! `prune_redundant_constraints(null)` (0x4fa190), and deletes the object. The object finds the free geometries that
//! the fixed geometries define through their constraints, and it moves each such geometry to its defined position:
//!
//! 1. The constructor writes 0 into the integer +48 of each d node of the dimension list (+104) and of the system
//!    dimension list (+144). Then `solve_equivalences(unknown_list, false)` (0x4ef4e0) propagates the components
//!    of the fixed nodes through the equivalence bonds (the submodule `equivalences`).
//! 2. `prune_redundant_constraints` analyses the free nodes, from the fixed nodes outward.
//! 3. The destructor calls `reset_geometries` (0x4d3950): the integer +48 of each g node of the unknown list becomes
//!    0, each free geometry goes back to its position (`DCM2_g_node::reset_transform`, 0x5917c0), and each d node of
//!    the dimension list with an integer +48 that is not 0 calls slot 17 of its dimension data
//!    (`reset_help_points(false, false)`, 0x37fe20). For a d node with a help object, that call reads the help
//!    point (`update_hp_cache`, 0x386960), thus the callback `dimension_point` of the application.
//!
//! The analysis uses the integer +48 of the nodes ([`super::nodes::GNode::number`] and
//! [`super::nodes::DNode::number`]), as the original does: on a g node it holds the fixed components (`comp`), and on
//! a d node the used marks (bit 0: `mark_single_bond_used`, 0x4d4180).
//!
//! Measured with `gdb` on the original in the 14 COMSOL models of the generator (size 30) that differed at a
//! `dimension_point` callback (the seeds 348, 454, 771, 1737, 2111, 3969, 4881, 4922, 8290, 9140, 16236, 17037,
//! 17703, and 18807): the reads come from the destructor, called at 0x4fc15e. In seed 1737 the reads are the d
//! nodes 14, 16, and 10, in the sequence of the dimension list.
//!
//! ## What the port has
//!
//! The port has the steps 1 and 3. The marks of step 1 were compared with the original (`gdb` at the return of the
//! constructor) in 2344 models: the 55 generated models that differ, the 229 recorded scenarios, the 560 CAD models and
//! 1500 COMSOL models of the generator that agree. They agree in 2335 models. The other 9 are CAD models that differ
//! before the rule. The compare used a build before three changes: `make_concentric` reads the centres in the present
//! view, and the stops of `solve_parameter_values` and `solve_pattern_centres` became narrower. In the 31 CAD models
//! and the 2 recorded scenarios that stopped in the constructor of that build, only the calls before the stop were
//! compared. Without "use best code" (the manager globals byte +19) and t nodes, the flagged node lists +80 and +1176
//! stay empty, thus the destructor regenerates no node. No measured model sets the byte (the branch at 0x4d3965).
//!
//! ## The view of the reads and the writes
//!
//! A make function writes its transform into slot S(state) (geometry slot 38), and a read in the present view
//! (`value(true)`, slot 169) applies the transform of the state. Measured with `gdb` at the entry of the rule in 114
//! generated models (the 14 seeds, 60 COMSOL and 40 CAD models that agree): each of the 428 calls of the original runs
//! in the state 1, thus each read sees slot 0, which each write changes. The port gives the same state in each of its
//! calls. It has the same calls in the 100 agreeing models, and fewer calls in 7 of the seeds, which differ before the
//! later calls. In seed 1737, `make_identical` moves the point 25 onto the fixed point 33 (slot 0 gets the
//! translation (0.00654, −0.01563)), and `DCM2_t_make_concentric` of the next walk gives the translation 0: its read
//! sees the new position. After the constructor, slot 0 of the three moved points has the same bits in the port. In
//! the state 0, `DCM2_point::value(true)` (0x5b7a20) reads the cached value with no transform, and so does the port
//! (only read, not measured: no analysis runs in the state 0).
//!
//! ## Step 2 (task K.3)
//!
//! The module `analysis` has the outer loop of step 2 (`prune_redundant_constraints`, `stack_nodes_to_analyse`, the
//! identical walks, and the concentric set pruner), behind the switch `STEP_2`, which is `true`. The modules `node`
//! (`analyse_node` and its bond order), `bond` (`analyse_bond`, `analyse_coincident` with `p_defines_ellipse_radius`
//! and `diametric_opposite_coi`, `analyse_tangent`, `analyse_equal_distance`, `analyse_parameter_value`, `prune`, and
//! `analyse_symmetry_ladders`), `symmetry` (`analyse_symmetry`, `analyse_axis_symmetry`, and the component prunes),
//! `pattern` (`analyse_pattern`, `analyse_linear_pattern`, `analyse_circular_pattern_pat`, and
//! `analyse_circular_pattern`), `simultaneous` (`solve_simultaneous_case`), `fixed_pattern`
//! (`solve_linear_pattern_simultaneous` with `DCM2_fixed_pattern_data`), `equal_dist` (`analyse_equal_dist`), and
//! `set` (`analyse_set`, `analyse_fixed_in_set`, and `analyse_set_bond`) have the analyses, and `node` also has
//! `analyse_dependence_bonds`.
//!
//! The switch is on since the generator run of 2026-11-28 (a release build, the seeds 0 thru 19999, size 30, the two
//! profiles, with the guard `constrained_to_fixed_reads`): no model that agrees with the switch off leaves "agree",
//! and each test passes. The 16 COMSOL models that
//! differed at a `dimension_point` callback (among them the 14 seeds) pass step 2 and stop later in other tasks. The
//! recorded scenarios `p4_linear_pattern`, `p4_linear_pattern_numeric`, `t4_patterns`, `x2_comsol_pattern`,
//! `p4_circular_pattern`, and `b3_ellipse_point_radii` pass step 2.
//!
//! The geometry reads of the analysis record the reads of the part children (refer to the module `no_cache`). The
//! earlier guard of these reads (`constrained_to_fixed_reads`, which stopped 1965 CAD models at 24fca614) is removed:
//! without it, no model differs at a read of the analysis. The walk after the destructor (the module `fixed_occ`)
//! makes the reads of the part children in its ported cases.
//!
//! ### The present stops of step 2
//!
//! - `DCM2_equal_scalar::set_size` in `solve_equiv_match` (0x4da4c5)
//! - The numeric subdiagram of a circle whose three bonds give the root −1 in `solve_simultaneous_case`
//! - `DCM2_t_make_centre_cpatterned` and `DCM2_t_make_angle_cpatterned` in `analyse_circular_pattern`, and the tests
//!   of two lines of a circular pattern (slots 179 and 180 of `DCM2_circular_pattern`)
//! - `DCM2_t_make_centre_lpatterned` of a line in `analyse_linear_pattern` (`t_lpos_l_lpattern`)
//! - A PATTERNED d node of the pattern in `stack_pattern_recurse`, and the end of its recursion budget
//! - `make_major_radii_equal` and `make_minor_radii_equal` in the walks of the equal ellipse radii
//! - `in_parallel_with_dependence`, the point at a fixed parameter of a symmetric parametric curve (0x4de7b1), and
//!   `DCM2_geometries_symmetric` of two ellipses
//! - In `analyse_set`: a scalable set, and in `analyse_set_bond` the moves of a free set, `find_concentric_path`,
//!   `analyse_set_identity`, and `analyse_set_symmetry`
//! - In `analyse_t_value`: the fix of a t node that is not fixed (`solve_from_defining_bond`)
//! - In `solve_set_simultaneous_case` (the module `set_simultaneous`): `sort_set_bonds_in_importance` of two or more
//!   bonds, `remove_redundant_bonds`, and the construction of a set with sufficient rows
//!
//! ### The measured paths of step 2
//!
//! Measured with `callgrind` on the original (the example `play` of `dcm-oracle`, with `env -u DEBUGINFOD_URLS`):
//!
//! ```text
//! valgrind --tool=callgrind --dump-instr=yes --collect-atstart=no '--toggle-collect=DCM2_prune_constrained_to_fixed*' \
//!     '--dump-before=DCM2_concentric_set_pruner::run*' '--dump-after=DCM2_constrained_to_fixed::prune_redundant*' \
//!     play SCENARIO.json [--queries]
//! ```
//!
//! Each dump that starts at the entry of `DCM2_concentric_set_pruner::run` and ends at the exit of
//! `prune_redundant_constraints` is one step 2. The instructions of `prune_redundant_constraints` before its call of
//! `run` are in the dump before it. Only the call at the decompiled line 351 of 0x4fc030 calls `run`: the set object
//! of the line 871 has the byte +24 at 0 (constructor 0x4ef750), and `DCM2_prune_rigid_dimensions` (0x4fad80), the
//! third caller, runs outside the toggle. The addresses are the link addresses, and the Ir of the first instruction of
//! a basic block is the number of runs of the block. A name with the suffix `'2` is a recursion level of the same
//! function: the counts add it to the function.
//!
//! The runs (all with no failure, the classes of the generator at 4b8bc09f, size 30, the seeds 0 thru 19999): the 14
//! seeds (67 calls of step 2), the 587 CAD models that agree (338 with a call, 1709 calls), the 602 CAD models that
//! stop at `constrained_to_fixed_reads` (602, 16419 calls), the 19 CAD models that differ (14, 271), the 8491 COMSOL
//! models that agree (5175, 26606), and the 229 recorded scenarios (458 runs with the query runs: 424 with a call,
//! 1130 calls). Eight recorded runs also have the set object of the line 871. The table gives the class
//! functions of step 2 (`DCM2_constrained_to_fixed`, `DCM2_concentric_set_pruner`, and `search_concentric_nodes`): the
//! basic blocks of each function, the blocks that the seeds and that the union of all runs execute, and the number of
//! runs with a cost in each group (agree is the two profiles).
//!
//! | Function | Address | Blocks | Seeds | Union | Runs: seeds, agree, guard, recorded |
//! |---|---|---|---|---|---|
//! | `is_centre_component_used` | 0x4cbcb0 | 3 | 0 | 3 | 0, 0, 51, 8 |
//! | `is_angle_component_used` | 0x4cbce0 | 3 | 0 | 3 | 0, 0, 51, 8 |
//! | `centre_fixed` | 0x4cbd10 | 1 | 0 | 1 | 0, 0, 386, 8 |
//! | `appropriate_g_type` | 0x4ccd20 | 21 | 8 | 8 | 14, 5456, 602, 418 |
//! | `fixed_occ_sort_fn` | 0x4cce30 | 7 | 5 | 5 | 14, 5154, 602, 134 |
//! | `make_concentric` | 0x4cead0 | 24 | 4 | 4 | 7, 0, 22, 0 |
//! | `make_radii_equal` | 0x4cec00 | 24 | 4 | 4 | 1, 0, 0, 0 |
//! | `make_identical` | 0x4cee60 | 24 | 4 | 4 | 14, 3707, 355, 32 |
//! | `prune_occ_point_case` | 0x4cf400 | 19 | 7 | 7 | 13, 0, 37, 0 |
//! | `all_components_fixed` | 0x4d0a40 | 12 | 3 | 3 | 14, 5513, 602, 422 |
//! | `all_rigid_components_fixed` | 0x4d0f50 | 11 | 0 | 3 | 0, 0, 1, 0 |
//! | `filter_out_unsolvable` | 0x4d1030 | 42 | 13 | 13 | 14, 5513, 602, 422 |
//! | `rate_constraint` | 0x4d1310 | 45 | 22 | 24 | 14, 5154, 602, 134 |
//! | `sort_bonds_l_pp` | 0x4d1610 | 83 | 41 | 41 | 14, 5154, 602, 134 |
//! | `satisfied_with_parameter_constraints` | 0x4d1cf0 | 23 | 7 | 7 | 12, 0, 1, 2 |
//! | `sort_bonds_in_importance` | 0x4d2080 | 33 | 20 | 20 | 14, 5513, 602, 422 |
//! | `push_other` | 0x4d2380 | 34 | 4 | 8 | 14, 5183, 602, 184 |
//! | `transform_stack` | 0x4d2640 | 27 | 7 | 7 | 14, 1789, 75, 30 |
//! | `mark_single_bond_used` | 0x4d4180 | 25 | 4 | 4 | 14, 3711, 382, 50 |
//! | `mark_centre_component_used` | 0x4d4320 | 38 | 0 | 4 | 0, 0, 2, 2 |
//! | `mark_angle_component_used` | 0x4d46b0 | 38 | 0 | 4 | 0, 0, 4, 2 |
//! | `is_all_used` | 0x4d4b60 | 7 | 2 | 7 | 14, 5228, 602, 234 |
//! | `transforming` | 0x4d4c20 | 24 | 0 | 4 | 0, 0, 3, 0 |
//! | `make_angled` | 0x4d4d50 | 22 | 0 | 5 | 0, 0, 3, 0 |
//! | `analyse_symmetry_ladders` | 0x4d57e0 | 37 | 12 | 15 | 14, 4828, 253, 56 |
//! | `analyse_parameter_value` | 0x4d7e50 | 20 | 0 | 7 | 0, 5, 47, 12 |
//! | `analyse_linear_pattern_pat_centre` | 0x4d7fa0 | 69 | 0 | 13 | 0, 0, 2, 0 |
//! | `analyse_circular_pattern_pat` | 0x4d8510 | 28 | 0 | 3 | 0, 0, 0, 2 |
//! | `simple_not_resolvable` | 0x4d8820 | 17 | 12 | 13 | 13, 5, 38, 2 |
//! | `prune` | 0x4d8be0 | 11 | 5 | 5 | 12, 0, 1, 2 |
//! | `analyse_equal_dist` | 0x4d8c90 | 87 | 8 | 32 | 1, 1193, 175, 20 |
//! | `alignment_specified` | 0x4d9830 | 14 | 9 | 10 | 14, 5118, 602, 142 |
//! | `solve_equiv_match` (the clone `.constprop.0`) | 0x4da120 | 89 | 36 | 41 | 14, 5456, 602, 418 |
//! | `solve_equivalences_matching` | 0x4da750 | 21 | 9 | 10 | 14, 5456, 602, 418 |
//! | `fix_and_solve_identity` | 0x4dab80 | 12 | 7 | 9 | 13, 5, 38, 2 |
//! | `analyse_axis_symmetry` | 0x4dad80 | 192 | 0 | 36 | 0, 8, 59, 4 |
//! | `analyse_linear_pattern` | 0x4dbde0 | 60 | 0 | 13 | 0, 0, 386, 8 |
//! | `analyse_circular_pattern` | 0x4dc370 | 88 | 0 | 3 | 0, 0, 0, 2 |
//! | `analyse_pattern` | 0x4dcb70 | 16 | 0 | 9 | 0, 0, 386, 10 |
//! | `analyse_equal_distance` | 0x4dcd20 | 47 | 5 | 9 | 1, 1193, 173, 20 |
//! | `analyse_symmetry` | 0x4ddc00 | 233 | 0 | 51 | 0, 8, 59, 12 |
//! | `analyse_linear_pattern_pat_angle` | 0x4df950 | 57 | 0 | 12 | 0, 0, 2, 0 |
//! | `pruner::identical_to_fixed` | 0x4e0c20 | 19 | 9 | 10 | 2, 340, 38, 12 |
//! | `solve_linear_pattern_simultaneous` | 0x4e1690 | 184 | 0 | 27 | 0, 0, 386, 8 |
//! | `search_concentric_nodes` (the clone 0x4e4830) | 0x4e4830 | 36 | 15 | 15 | 14, 1797, 301, 112 |
//! | `analyse_coincident` | 0x4e6da0 | 161 | 29 | 35 | 14, 5143, 602, 160 |
//! | `analyse_tangent` | 0x4eaef0 | 159 | 22 | 26 | 2, 350, 129, 52 |
//! | `analyse_bond` | 0x4efb40 | 51 | 11 | 14 | 14, 5188, 602, 228 |
//! | `solve_simultaneous_case` | 0x4f2480 | 320 | 68 | 79 | 14, 5513, 602, 422 |
//! | `analyse_dependence_bonds` | 0x4f4040 | 59 | 0 | 14 | 0, 16, 122, 12 |
//! | `pruner::prune_stack` | 0x4f48c0 | 49 | 21 | 28 | 14, 1797, 301, 112 |
//! | `pruner::run` | 0x4f4cb0 | 30 | 18 | 18 | 14, 5513, 602, 424 |
//! | `stack_nodes_to_analyse` | 0x4f54b0 | 183 | 13 | 18 | 14, 5513, 602, 424 |
//! | `analyse_node` | 0x4f60c0 | 350 | 93 | 98 | 14, 5513, 602, 422 |
//! | `analyse_set` | 0x4f8540 | 378 | 0 | 3 | 0, 0, 0, 8 |
//! | `prune_redundant_constraints` | 0x4fa190 | 166 | 56 | 61 | 14, 5513, 602, 424 |
//!
//! Step 2 also runs 520 library functions outside the class. 143 of them have no address in the port. Most of these
//! are infrastructure (the flags, the heap, the stacks and deques, the copies of geometries, the bond data). The
//! others, with the callers that the measure gives:
//!
//! - In one seed, `solve_simultaneous_case` calls `DCM2_variable_circle_set_g_g_g_compute` and `_root`, thus
//!   `DCM2_geometry_solver::compute` and `root`, and the circle through three points: `DCM2_t_c_ppp` (0x2ee990),
//!   `DCM2_r_c_ppp` (0x2eeec0), `DCM2_circle_from_three_points` (0x2ed880), and `c_ppp_estimate_errors`
//!   (0x2ecc50). On the same path, `DCM2_geometry_solver::circle_inverted` (0x590030) asks the frustum
//!   (`circle_allow_inversion`, 0x542560).
//! - `analyse_node` calls `store_all_active<DCM2_filter_for_analyse_node>` (0x4ff290) and `store_all_active_radii`
//!   (0x5ed4d0). `DCM2_t_c_cp_1d` reads the help points (`DCM2_bond_data::get_help_points`, then
//!   `DCM2_dm_get_help_points`, 0x38ed30). `analyse_equal_dist` calls `DCM2_equal_size_util::get_next_hes`
//!   (0x488c80). `DCM2_dm_distance` calls `DCM2_m_1d` (0xb23d60), from `DCM2_d_node::satisfied` and from
//!   `analyse_equal_dist` (`measured_value`).
//! - `analyse_symmetry_ladders` calls `DCM2_prune_repeated_constraint`, then `prune_all_pinned` (0x84e980) with
//!   `collect_pins` (0x847010) and `DCM2_shared_h_node_stack` (0x96acb0), in each group. Its `prune_pinned`
//!   (0x84e870) with `prune_pinned_bonds` (0x84db00) runs in 30 guard models, 1 CAD model that differs, and 2
//!   recorded runs, and `prune_all` (0x8e6f30) in 20 guard models, 1 CAD model that differs, and 2 recorded runs.
//! - In the guard models: the pattern data (`DCM2_fixed_pattern_data::stack_pattern_recurse` and `find_components`),
//!   `DCM2_t_t_pp` (0x7b5ed0, from the linear pattern functions), `t_make_axis_angle_sym_ll` (0xadb1a0, from
//!   `analyse_axis_symmetry`), and `DCM2_gm_make_perpendicular` (0x5c6a00, from `make_angled`).
//! - The reads of part children through the frustum (`DCM2_geometry::line_base_point` and `line_direction`):
//!   `line_point` (0x541610) in 32 guard models and `line_direction` (0x541780) in 40, and the two in 1 CAD model
//!   that differs. Such a read is a callback that the port does not send.
//!
//! The 14 seeds need the 36 functions of the table with a seed run (the smallest group of the class): the outer loop
//! (`prune_redundant_constraints`, `stack_nodes_to_analyse`, `filter_out_unsolvable`, and the pruner `run`,
//! `prune_stack`, `search_concentric_nodes`, and `identical_to_fixed`, ported in the module `analysis`), the
//! equivalence walks (`solve_equivalences_matching` of one node, `solve_equiv_match`, `appropriate_g_type`,
//! `alignment_specified`, `make_identical`, `make_concentric`, and `make_radii_equal`, ported in part in the module
//! `equivalences`), and with no port `analyse_node`, `sort_bonds_in_importance`, `rate_constraint`,
//! `fixed_occ_sort_fn`, `sort_bonds_l_pp`, `analyse_bond`, `analyse_coincident`, `analyse_tangent`,
//! `analyse_equal_distance`, `analyse_equal_dist`, `solve_simultaneous_case`, `push_other`, `transform_stack`,
//! `mark_single_bond_used`, `is_all_used`, `all_components_fixed`, `analyse_symmetry_ladders`,
//! `simple_not_resolvable`, `fix_and_solve_identity`, `prune_occ_point_case`, `satisfied_with_parameter_constraints`,
//! and `prune`. The agreeing models also need `analyse_symmetry`, `analyse_axis_symmetry` (8 COMSOL runs each),
//! `analyse_parameter_value`, and `analyse_dependence_bonds`, and they reach `analyse_equal_dist` in 1193 runs (the
//! nodes with slot 270 `equal_dist`: the port with the switch stops at its equal size nodes in the same 1193
//! models). `analyse_equal_dist` is thus the first function for a wired step 2. The guard models also need the 13
//! functions with
//! a guard run only: the patterns, the centre and angle components, `transforming`, `make_angled`, and
//! `all_rigid_components_fixed`. Only the recorded set scenarios reach `analyse_set` and the circular patterns.
//!
//! The stack of the analysis (after `stack_nodes_to_analyse`, the order of the points on parametric curves, and the
//! pruner) agrees with the original in each compared call: measured with `gdb` at 0x4fa4e1 (the top of the stack `src`
//! at `rsp + 0x498`, its count at `rsp + 0x4a0`) against the port with the switch and a temporary `analyse_node` that
//! does nothing. In the 587 CAD and 8491 COMSOL models that agree, each call agrees. The port with the switch stops
//! at `analyse_equal_dist` in 2 CAD and 1191 COMSOL models of them, and the calls before the stop agree. The calls
//! before the port stops also agree in the 14 seeds, the 602 guard models, and the 458 recorded runs.
//!
//! The dump of the marks for the compare of a port of step 2 (a `gdb` Python script on `play`, with `set debuginfod
//! enabled off`): a breakpoint at the entry of `~DCM2_constrained_to_fixed` arms the dump if the return address at
//! `rsp` minus `pc` is 0x4fc15e − 0x4d3c00 (the call of the rule, not the set object or
//! `DCM2_prune_rigid_dimensions`). Then at the entry of `reset_geometries` (`this` in `rdi`): the unknown list at
//! `this + 40`, the system at `this + 32` and its dimension list at +104. A list has its head at +8, and each node its
//! next at +16 (circular). For each g node: the integer +48, the fixed state +140, the geometry +208 with its
//! application pointer +40 (the id is (p − 0xDC00000) / 16 in the oracle), its g2 globals +8 (the apply state at +0),
//! and the transform slot S(state) at +56 + 56 · S (offsets +0, +8, +24, +32, +40, +48: offset 1, offset 2, c, s, tx,
//! ty). S is [`crate::model::view::ApplyState::slot`]. For each d node: the integer +48 and the dimension data +112
//! with its application pointer +24. The port gives the same lines from [`super::nodes::GNode::number`], the fixed
//! state, the slot of `globals.apply_state`, and [`super::nodes::DNode::number`].
//!
//! In the agreeing models step 2 has no effect on the callback log. Measured with `gdb` at the entry of
//! `reset_geometries` in 979 agreeing models (the 579 of the profile `cad` and 400 of the profile `comsol`): no d node
//! with a help object has a mark, and no d node is pruned. Step 2 moves geometries in 403 of these models and marks d
//! nodes with no help object in 410, but the destructor puts all of them back. With `callgrind`, no agreeing model calls
//! `DCM2_constrained_to_fixed::prune` (0x4d8be0), `prune_without_t_nodes`, or `DCM2_h_node::passify` in the rule. The
//! seeds mark a d node with a help object (all 14) and prune a COINCIDENT of two fixed geometries (12 of them, not 9140
//! and 17703): `satisfied_with_parameter_constraints` (0x4d1cf0), then `prune` and `prune_without_t_nodes` (20 prunes,
//! all in step 2). The recorded scenario `cb_autodim` prunes in its calls 6, 8, 18, and 22 of the rule. The port makes 4
//! calls, then stops at `DCM_add_autodimension_mask`.
//!
//! ## The part after the destructor
//!
//! After the destructor (0x4fc15e), the rule has a second part (the module `fixed_occ`, ported in part, with a stop at
//! the set nodes): an analysis of each set node (the lists
//! "g_pre_resolved", "g_done", and "g_ignore", if the global data has a set or a scalable set at +104 thru +116), then
//! `fixed_occ_case_2` thru `fixed_occ_case_21` (0x4cbf40 thru 0x4f4320) on each node. With the body of 0x4fc030, it
//! executes 3082 instructions of 16 functions in the measured runs. Measured with `callgrind` (the agreeing models) and
//! `gdb` (the 14 seeds): it calls no function that changes the graph (the prunes, the d node constructors,
//! `make_constraint`, `passify`, `activate`, and `move_to_list`). The recorded set and spline scenarios call `passify`,
//! `activate`, and `move_to_list` in it in the first call of the rule (`b3_spline_point` and `cb_splines`: 2, 2, and 8;
//! the `cb_*scalable_set*` and `cb_equal_derivative_alignment*` scenarios: `move_to_list` only). The port stops before
//! its first call of the rule in these 8 scenarios (at a spline, a set, or an equal derivative). The fixed occ cases
//! also read the geometries (`DCM2_gm_distance_to_point`) and the parameter values (`DCM2_p_node::parameter_value`).
//! For a part child such a read is a callback that the port does not send (not measured).

mod analysis;
mod bond;
mod equal_dist;
mod equivalences;
mod fixed_occ;
mod fixed_occ_circles;
mod fixed_occ_lines;
mod fixed_pattern;
mod node;
mod occ_stacks;
mod pattern;
mod set;
mod set_simultaneous;
mod simultaneous;
mod symmetry;

use std::collections::HashSet;

use super::jiggle::PerturbationGenerator;
use super::nodes::{DNode, FixedState, GNode, VNode};
use super::set_node::SetKind;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use dcm_frustum::app::Application;

pub(crate) use occ_stacks::OccStacks;

/// The fixed components of a g node in the analysis (`DCM2_fixed_component`): the bits of the integer +48.
pub(crate) mod comp {
    /// All the components (the bond type `IDENTICAL`)
    pub const ALL: i32 = 1;
    /// The position of a point, or the centre of a circle or an ellipse (the bond type `CONCENTRIC`)
    pub const CENTRE: i32 = 2;
    /// The direction (the bond type `ANGLED`)
    pub const DIRECTION: i32 = 4;
    /// The radius of a circle (the bond type `RADII`)
    pub const RADIUS: i32 = 8;
    /// The major radius of an ellipse
    pub const MAJOR: i32 = 16;
    /// The minor radius of an ellipse
    pub const MINOR: i32 = 32;
}

/// The bond types of the analysis (`bond_type`): the bit of the property word +284 of a d node that carries each
/// equivalence.
pub(crate) mod bond_type {
    /// A CONCENTRIC: the centres are the same
    pub const CONCENTRIC: u32 = 1;
    /// An identity: the two geometries are the same
    pub const IDENTICAL: u32 = 2;
    /// A PARALLEL, a PERPENDICULAR, or a rigid ANGLE: the directions are related
    pub const ANGLED: u32 = 3;
    /// An EQUAL_RADIUS
    pub const RADII: u32 = 4;
    /// An EQUAL_MAJOR_RADIUS
    pub const MAJOR_RADII: u32 = 5;
    /// An EQUAL_MINOR_RADIUS
    pub const MINOR_RADII: u32 = 6;
    /// The bond type 7, the only one that a t node or a t value g node takes (`appropriate_g_type`, 0x4d1f40). The
    /// six calls of `solve_equivalences` (0x4ef4e0) do not give it.
    pub const T_VALUE: u32 = 7;
}

/// The state of one analysis: the fields of `DCM2_constrained_to_fixed` that the port reads.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Ctf {
    /// The partition (+32)
    pub p: Id<Partition>,
    /// The unknown list (+40)
    pub unknown: Id<NodeList<GNode>>,
    /// The d lists whose integers +48 the constructor and the destructor write 0 into: the dimension list (+104),
    /// the system dimension list (+144), and the lists "d_fixed_eq" and "d_fixed_ne" of `prune_overconstrained`.
    /// The original also resets the lists of the partition array +2368 (the count +2376): measured in seed 1737,
    /// three lists on the stack of `prune_overconstrained`, all empty. Interpretation, not measured: two of them are
    /// "d_fixed_eq" and "d_fixed_ne". The third list is not identified, and the port does not reset it.
    pub d_lists: [Id<NodeList<DNode>>; 4],
    /// The set of the analysis of one set (+56, the constructor 0x4ef750), or `None` for the analysis of the unknown
    /// list (the constructor 0x4ef610)
    pub set: Option<Id<GNode>>,
    /// The node of the analysis of one node of `DCM2_prune_rigid_dimensions` (+64, the constructor 0x4daa20 with the
    /// occ stacks, the module `occ_stacks`), or `None`. With a node, the destructor does not reset the integers of the
    /// d lists: the occ stacks reset them.
    pub node: Option<Id<GNode>>,
}

/// The kept transform of one node of the flagged nodes +1176 of an analysis: `DCM2_g_node_data::save_transform`
/// (0x5de730, slot 344 of the g node) keeps `DCM2_geometry::transform` of the present state and the inversion. In the
/// apply state 1, a move of the analysis changes only slot 0, thus a copy of the five slots gives the same restore.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CtfSaved {
    /// The node
    g: Id<GNode>,
    /// The slots of its geometry
    slots: crate::model::view::TransformSlots,
    /// The inversion flag word +376 of its geometry
    inversion: u32,
    /// The five transforms of the scalar freedom of a t node or of a value g node. Slot 344 of these nodes
    /// (`DCM2_t_node::save_transform`, 0xb04a00, and `DCM2_scalar_value_g_node::save_transform`, 0x955080) keeps the
    /// transform of the slot of the present state in the freedom (`DCM2_scalar_freedom::save_transform`, 0x5997d0),
    /// and the port keeps the freedom in the data of the node. `None` for each other node.
    scalar: Option<[f64; 5]>,
}

/// The switch of step 2 (`prune_redundant_constraints`, the module `analysis`). With `false`, the solve skips step 2,
/// as it did before the port of its first part. It is `true` because the port of step 2 stops by name in no model
/// that agrees (refer to the module doc).
const STEP_2: bool = true;

/// Stop the port at a path of the analysis that no measured scenario reaches.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of DCM2_constrained_to_fixed comes with task K.3")
}

impl<F: Application> System<F> {
    /// `DCM2_prune_constrained_to_fixed` (0x4fc030) for the unknown list of `p`, with `between` the lists
    /// "d_fixed_eq" and "d_fixed_ne" of the prune: the analysis if the partition has a fixed g node (the global data
    /// +0), then the walk after the destructor (the module `fixed_occ`), also with no fixed g node. O(n · b) for n
    /// nodes and b bonds.
    ///
    /// # Panics
    ///
    /// For each path of the analysis or of the walk that no measured scenario reaches (task K.3).
    pub(crate) fn prune_constrained_to_fixed(&mut self, p: Id<Partition>, between: [Id<NodeList<DNode>>; 2]) {
        let fixed_sets = if self.partitions[p].global_data.fixed != 0 {
            self.ctf_analysis(p, between)
        } else {
            HashSet::new()
        };
        self.ctf_fixed_occ_walk(p, between, &fixed_sets);
    }

    /// The analysis of [`Self::prune_constrained_to_fixed`] with a fixed g node: the constructor, step 2, and the
    /// destructor. O(n · b).
    ///
    /// Before the destructor, each set of the unknown list (the type bits 0x4000380) whose components are all fixed
    /// (`all_components_fixed`) gets the flag v323 (decompiled lines 352 thru 370). The result is these sets.
    fn ctf_analysis(&mut self, p: Id<Partition>, between: [Id<NodeList<DNode>>; 2]) -> HashSet<Id<GNode>> {
        let ctf = self.ctf_fields(p, between, None);
        self.ctf_construct(&ctf);
        if STEP_2 {
            self.ctf_prune_redundant_constraints(&ctf, &HashSet::new());
        }
        let fixed_sets = nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown)
            .into_iter()
            .filter(|&g| self.geometry(g).type_bit & 0x400_0380 != 0 && self.ctf_all_components_fixed(g))
            .collect();
        self.ctf_destruct(&ctf);
        fixed_sets
    }

    /// The fields of an analysis of the unknown list of `p` ([`Ctf`]), with the set `set` of the analysis of one set.
    /// O(1).
    fn ctf_fields(&self, p: Id<Partition>, between: [Id<NodeList<DNode>>; 2], set: Option<Id<GNode>>) -> Ctf {
        let partition = &self.partitions[p];
        Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [
                partition.dimensions,
                partition.system_dimensions,
                between[0],
                between[1],
            ],
            set,
            node: None,
        }
    }

    /// The analysis of one set in `DCM2_prune_constrained_to_fixed` (0x4fc030, decompiled lines 866 thru 872): the
    /// constructor `DCM2_constrained_to_fixed(set, unknown_list)` (0x4ef750), `prune_redundant_constraints(F)` with
    /// the flag F of the pre-resolved nodes (`pre_resolved`), and the destructor. O(n² · b).
    ///
    /// The analysis looks at the members of the set as fixed: thus it finds the constraints of the other nodes that
    /// the set already gives. The fields +0, +8, and +32 of the set object (slot 224 of the set and the fields +56 and
    /// +64 of the set node) are the global data, the manager globals, and the system of the partition `p`, as in the
    /// analysis of the unknown list.
    pub(super) fn ctf_set_analysis(
        &mut self,
        p: Id<Partition>,
        between: [Id<NodeList<DNode>>; 2],
        set: Id<GNode>,
        pre_resolved: &HashSet<Id<GNode>>,
    ) {
        let ctf = self.ctf_fields(p, between, Some(set));
        self.ctf_construct_set(&ctf, set);
        if STEP_2 {
            self.ctf_prune_redundant_constraints(&ctf, pre_resolved);
        }
        self.ctf_destruct(&ctf);
    }

    /// The constructor `DCM2_constrained_to_fixed(set, unknown_list)` (0x4ef750) after its fields. O(n · b).
    ///
    /// The byte +24 is 0: step 2 does not run the concentric set pruner. The constructor writes 0 into the integers of
    /// the d lists as the constructor of the unknown list does ([`Self::ctf_reset_d_lists`]). Then:
    ///
    /// 1. An anisotropically scalable set (slot 117, the types 8 and 9) gets `jiggle_scalable_set(set, 0.5, true,
    ///    true)`, and a scalable set (the type 7) `jiggle_scalable_set(set, 0.5, false, true)`
    ///    ([`Self::ctf_jiggle_scalable_set`]). A rigid set does not move.
    /// 2. Each member, from the head of the member list, gets the integer +48 1 (all the components).
    /// 3. `solve_equivalences(member_list, true)`.
    fn ctf_construct_set(&mut self, ctf: &Ctf, set: Id<GNode>) {
        self.ctf_saved.push(Vec::new());
        self.ctf_reset_d_lists(ctf);
        match self.app_set_data(set).kind {
            SetKind::UniScalable | SetKind::BiScalable => self.ctf_jiggle_scalable_set(set, 0.5, true, true),
            SetKind::Scalable => self.ctf_jiggle_scalable_set(set, 0.5, false, true),
            SetKind::Rigid => {}
        }
        for m in self.set_members(set) {
            self.g_nodes[m].number = comp::ALL;
        }
        let list = self.set_members_list(set);
        self.ctf_solve_equivalences(list, true);
    }

    /// `DCM2_constrained_to_fixed::jiggle_scalable_set(set, a, no_rotate, no_translate)` (0x4d7830): a small
    /// transform of the set and its members. O(m) for m members.
    ///
    /// 1. The centre is `DCM2_set_g_node::average_value(false)` (0x960bd0) of the set, then
    ///    [`Self::ctf_transforming_set`].
    /// 2. A perturbation generator (0xb2a090) with the translation byte `!no_translate`, the rotation byte
    ///    `!no_rotate`, and the scale mode 2, or 1 for the type 7 (0 for the other types).
    /// 3. The type 8: `make_uni_aniso_transform(centre, a, direction)` with the direction of slot 77 (`(true, true)`).
    ///    The type 9: `make_bi_aniso_transform` with the direction of slot 78. The other types: `make_transform1(centre,
    ///    a)`.
    /// 4. Slot 236 of the set (`DCM2_set_g_node::transform_geometry(T, false)`, 0x963590): each member, then the set.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::ctf_transforming_set`].
    fn ctf_jiggle_scalable_set(&mut self, set: Id<GNode>, a: f64, no_rotate: bool, no_translate: bool) {
        let centre = self.set_average_value(set, true);
        self.ctf_transforming_set(set);
        let kind = self.geometry(set).kind;
        let t = match kind {
            GeometryKind::UNI_SCALABLE_SET | GeometryKind::BI_SCALABLE_SET => {
                let direction = self.aniso_set_direction_turned(set);
                let generator = PerturbationGenerator::with_flags(&self.globals, !no_translate, !no_rotate, 2);
                if kind == GeometryKind::UNI_SCALABLE_SET {
                    generator.make_uni_aniso_transform(centre, a, direction)
                } else {
                    generator.make_bi_aniso_transform(centre, a, direction)
                }
            }
            _ => {
                let scale_mode = i32::from(kind == GeometryKind::SCALABLE_SET);
                PerturbationGenerator::with_flags(&self.globals, !no_translate, !no_rotate, scale_mode)
                    .make_transform1(centre, a)
            }
        };
        self.transform_geometry(set, &t);
    }

    /// The constructor `DCM2_constrained_to_fixed(unknown_list, system, a4)` (0x4ef610) after its fields. O(n · b).
    ///
    /// `reset_int` (0x72dc50) writes 0 into the integer +48 of each d node of the dimension list (+104), of the system
    /// dimension list (+144), and of the lists of the partition array +2368. Then `solve_equivalences(list, false)`
    /// (0x4ef4e0), `solve_pattern_centres` (0x4deff0), and `mark_effectively_fixed_parametrics` (0x4e0750).
    fn ctf_construct(&mut self, ctf: &Ctf) {
        self.ctf_saved.push(Vec::new());
        self.ctf_reset_d_lists(ctf);
        self.ctf_solve_equivalences(ctf.unknown, false);
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown);
        // `solve_pattern_centres`: only a circular pattern node (the type 17) with a closed pattern (+540 of its pattern
        // node, slot 138, is not 0) has a body. Measured in `p4_circular_pattern`: +540 is 0 (the `jz` at 0x4df09e).
        if nodes.iter().any(|&g| {
            self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN
                && self.g_nodes[g].pattern.as_ref().map_or(0, |node| node.int_540) != 0
        }) {
            not_ported("solve_pattern_centres of a circular pattern", 0x4d_f085);
        }
        self.ctf_mark_effectively_fixed_parametrics(ctf, &nodes);
    }

    /// `DCM2_constrained_to_fixed::mark_effectively_fixed_parametrics(unknown_list)` (0x4e0750) on the nodes `nodes`
    /// of the unknown list. O(n · b).
    ///
    /// The function returns at once with no parametric curve (the global data +20). Else each free parametric curve
    /// (the type 4, +140 is not 0) with active dependees (`active_dependees`, 0x795e50): the d nodes of its active
    /// bonds (the count +16 from the head) that are a DEPENDENCE or a SIMPLE_DEPENDENCE with the curve as their
    /// dependent go onto a stack. A dependee that does not have all its components fixed (`all_components_fixed`) or
    /// that is dragged directly stops the work on the curve. The first dependee also gives the transform of its
    /// geometry, and a transform that is not the identity to E and Lg sets a flag. After the bonds: a curve with no
    /// fixed components gets `fix_and_solve_identity`, and the d nodes of the stack, from the top, get
    /// `mark_single_bond_used`.
    ///
    /// # Panics
    ///
    /// For the flag of a moved dependee (`regenerate_during_compute` of the curve and the flagged nodes +80, task
    /// CB.P).
    fn ctf_mark_effectively_fixed_parametrics(&mut self, ctf: &Ctf, nodes: &[Id<GNode>]) {
        if self.partitions[ctf.p].global_data.parametrics == 0 {
            return;
        }
        for &g in nodes {
            if self.geometry(g).kind != GeometryKind::PARAMETRIC
                || self.g_nodes[g].fixed == super::nodes::FixedState::FIXED
                || !self.active_dependees(g)
            {
                continue;
            }
            let mut stack = Vec::new();
            let mut moved = false;
            let mut stopped = false;
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if !matches!(node.kind.0, 15 | 24) || self.bonds[node.bonds[0]].g_node != g {
                    continue;
                }
                stack.push(d);
                let pair = self.bonds[node.bonds[0]].pair.expect("a bond of a d node has a pair");
                let dependee = self.bonds[pair].g_node;
                if !self.ctf_all_components_fixed(dependee) || self.being_dragged_directly(dependee, false) {
                    stopped = true;
                    break;
                }
                if !moved {
                    let view = self.bond_globals().view;
                    let tr = self.bond_geometry(dependee).transform(&view);
                    moved = !tr.am_i_identity(view.epsilon, self.globals.linear_accuracy);
                }
            }
            if stopped {
                continue;
            }
            assert!(
                !moved,
                "regenerate_during_compute of a parametric curve with a moved dependee in \
                 mark_effectively_fixed_parametrics (0x4e0750) comes with task CB.P"
            );
            if !self.ctf_all_components_fixed(g) {
                self.ctf_fix_and_solve_identity(g, &mut Vec::new());
            }
            for &d in stack.iter().rev() {
                self.ctf_mark_used(d);
            }
        }
    }

    /// The destructor `~DCM2_constrained_to_fixed` (0x4d3c00): `reset_geometries` (0x4d3950), then `reset_int(0)` on
    /// the d lists. The flagged nodes (+80) are empty ([`Self::ctf_transforming`]). O(n + d).
    ///
    /// With "use best code" (the manager globals byte +19) or t nodes, `reset_geometries` first pops the flagged
    /// nodes +1176 (from the last push) and calls slot 345 of each (`restore_transform(true)`, 0x5df530): the node
    /// gets the transform that [`Self::ctf_transforming`] kept. Then the walk of the unknown list from the head. The
    /// integer +48 of each g node and of each r node of its radius bonds becomes 0. Without the byte and t nodes, a
    /// free node (+140 is not 0) goes back to its position: `DCM2_g_node::reset_transform` (0x5917c0). After a set
    /// node (the type bits 0x4000380), its members get the same steps: a free member of a free set goes back to its
    /// position. In the analysis of one set ([`Ctf::set`]), each node goes back, also a fixed one, and so does each
    /// member of a set that is not the set of the analysis (the tests at 0x4d39c0 and 0x4d3a7c). Then the d nodes of
    /// the dimension list, from the head: each node with an integer +48 that is not 0 calls slot 17 of its dimension
    /// data (`reset_help_points(false, false)`, 0x37fe20) on its two ends, and its integer becomes 0. At last, with no
    /// node of the analysis (+64 is null), `reset_int(0)` of the d lists ([`Self::ctf_reset_d_lists`]).
    fn ctf_destruct(&mut self, ctf: &Ctf) {
        let keep = self.ctf_keeps_transforms(ctf.p);
        if keep {
            for saved in self.ctf_saved.last().cloned().unwrap_or_default().into_iter().rev() {
                let geometry = self.geometry_mut(saved.g);
                geometry.slots = saved.slots;
                geometry.inversion_376 = saved.inversion;
                if let Some(transforms) = saved.scalar {
                    self.restore_scalar_transforms(saved.g, transforms);
                }
            }
        }
        self.ctf_saved.pop();
        for g in nodes_of(&self.g_nodes, &self.g_lists, ctf.unknown) {
            self.g_nodes[g].number = 0;
            if let Some(list) = self.g_nodes[g].radius_bonds {
                for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                    let r = self.radius_bonds[h].r_node;
                    self.r_nodes[r].number = 0;
                }
            }
            if !keep && (self.g_nodes[g].fixed != FixedState::FIXED || ctf.set.is_some()) {
                self.reset_transform(g, false);
            }
            if self.geometry(g).type_bit & 0x400_0380 != 0 {
                // The members of a set (0x4d3a32): the same integers, and slot 27 of the geometry
                // (`reset_transform(false)`) of a free member of a free set. In the analysis of one set, each member
                // of a set other than the set of the analysis also goes back.
                let set_free = self.g_nodes[g].fixed != FixedState::FIXED;
                let other_set = ctf.set.is_some_and(|s| s != g);
                for m in self.set_members(g) {
                    self.g_nodes[m].number = 0;
                    if let Some(list) = self.g_nodes[m].radius_bonds {
                        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
                            let r = self.radius_bonds[h].r_node;
                            self.r_nodes[r].number = 0;
                        }
                    }
                    if !keep && ((set_free && self.g_nodes[m].fixed != FixedState::FIXED) || other_set) {
                        self.reset_transform(m, false);
                    }
                }
            }
        }
        let [dimensions, system, ..] = ctf.d_lists;
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            self.d_nodes[d].number = 0;
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, dimensions) {
            if self.d_nodes[d].number != 0 {
                self.reset_help_points(VNode::D(d), false, false);
                self.d_nodes[d].number = 0;
            }
        }
        if ctf.node.is_none() {
            self.ctf_reset_d_lists(ctf);
        }
    }

    /// `DCM2_constrained_to_fixed::cache_transformed_nodes` (0x4d4c00): "use best code" (the manager globals byte
    /// +19) or t nodes (`use_t_nodes` of the system of `p`). Then the analysis keeps the transforms of the moved nodes
    /// and restores them in the destructor, and it does not reset the transforms of the free nodes. O(1).
    pub(super) fn ctf_keeps_transforms(&self, p: Id<Partition>) -> bool {
        self.globals.use_best_code || self.use_t_nodes(p)
    }

    /// `DCM2_constrained_to_fixed::transforming(g)` (0x4d4c20, and its inline copies in `transform_stack`,
    /// `make_identical`, `make_concentric`, and the other make functions) before a move of `g`. O(f) in the flagged
    /// nodes of the analysis.
    ///
    /// The function acts only if the analysis keeps the transforms ([`Self::ctf_keeps_transforms`]). Then `g` goes
    /// onto the flagged nodes +1176 of the analysis (the last frame of [`System::ctf_saved`]). Only the first push of a
    /// node acts: slot 344 of the node (`save_transform(true)`, 0x5de730) keeps its transform ([`CtfSaved`]).
    ///
    /// # Panics
    ///
    /// For an offset curve (the types 18 thru 21: slot 12 of the g node data, `offset_node`, and the push of the
    /// base node), for a regenerated parametric (`a_regenerated_parametric(false)`: the flagged nodes +80 and
    /// `regenerate_during_compute` in the destructor), and for an apply state that is not 1.
    pub(super) fn ctf_transforming(&mut self, g: Id<GNode>) {
        if !self.ctf_keeps_transforms(self.partition_of(g)) {
            return;
        }
        if matches!(self.geometry(g).kind.0, 18..=21) {
            not_ported("transforming of an offset node with its base node", 0x4d_4c20);
        }
        let frame = self
            .ctf_saved
            .last()
            .expect("transforming (0x4d4c20) occurs in a live analysis");
        if frame.iter().any(|s| s.g == g) {
            return;
        }
        if self.a_regenerated_parametric(g, false) {
            not_ported(
                "transforming of a regenerated parametric (the flagged nodes +80)",
                0x4d_4c20,
            );
        }
        if self.globals.apply_state.0 != 1 {
            not_ported(
                "save_transform (0x5de730) of transforming in an apply state that is not 1",
                0x4d_4c20,
            );
        }
        let geometry = self.geometry(g);
        let scalar = self.g_nodes[g]
            .t_node
            .as_deref()
            .map(|t| t.transforms)
            .or_else(|| self.value_node(g).map(|v| v.transforms));
        let saved = CtfSaved {
            g,
            slots: geometry.slots,
            inversion: geometry.inversion_376,
            scalar,
        };
        self.ctf_saved
            .last_mut()
            .expect("transforming (0x4d4c20) occurs in a live analysis")
            .push(saved);
    }

    /// Slot 345 (`restore_transform(true)`) of a t node or of a value g node `g`: `DCM2_scalar_freedom::
    /// restore_transform` (0x5996f0) writes the kept transform back into the slot of the present state. In the apply
    /// state 1 of an analysis, a copy of the five slots gives the same restore. O(1).
    fn restore_scalar_transforms(&mut self, g: Id<GNode>, transforms: [f64; 5]) {
        if let Some(t) = self.g_nodes[g].t_node.as_deref_mut() {
            t.transforms = transforms;
        } else {
            self.value_data_mut(g).transforms = transforms;
        }
    }

    /// `DCM2_constrained_to_fixed::transforming_set(set)` (0x4d50b0): [`Self::ctf_transforming`] of each member of
    /// `set` from the head of the member list, then of `set`. O(m · f).
    pub(super) fn ctf_transforming_set(&mut self, set: Id<GNode>) {
        if !self.ctf_keeps_transforms(self.partition_of(set)) {
            return;
        }
        for m in self.set_members(set) {
            self.ctf_transforming(m);
        }
        self.ctf_transforming(set);
    }

    /// `reset_int` (0x72dc50) of the d lists of the analysis ([`Ctf::d_lists`]): the integer +48 of each node becomes
    /// 0. O(d).
    fn ctf_reset_d_lists(&mut self, ctf: &Ctf) {
        for list in ctf.d_lists {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.d_nodes[d].number = 0;
            }
        }
    }

    /// `DCM2_constrained_to_fixed::mark_single_bond_used(v, null)` (0x4d4180) for a d node: bit 0 of its integer
    /// +48, and the push onto the v stack of the occ stacks (if any, [`Self::ctf_push_v`]). O(1).
    pub(super) fn ctf_mark_used(&mut self, d: Id<DNode>) {
        self.d_nodes[d].number |= 1;
        self.ctf_push_v(VNode::D(d));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// The fixed point 1 at (1, 2), the free point 2 at (5, −3), and their COINCIDENT 10, after `partition()`: the
    /// partition with the two points, the two g nodes, and the d node. The COINCIDENT gets the identity flag (bit 0 of
    /// +296) and the property bits of the bond types 1 and 2, as for the COINCIDENT of two points in a prune (the d
    /// nodes 28, 32, and 34 of the generated model of seed 1737). The apply state is 1, as in each analysis that `gdb`
    /// measured (428 calls in 114 generated models of the two profiles, the original and the port).
    pub(super) fn coincident_points() -> (System<TestApp>, Ctf, [Id<GNode>; 2], Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([1.0, 2.0]));
        app.shapes.insert(2, Shape::Point([5.0, -3.0]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let a = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let b = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), a, b).expect("a coincident");
        s.fix(a);
        s.partition();
        let p = s
            .partition_list
            .iter()
            .copied()
            .find(|&p| nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown).contains(&b))
            .expect("a partition with the free point");
        s.d_nodes[d].flags |= 1;
        s.d_nodes[d].properties |= (1 << bond_type::CONCENTRIC) | (1 << bond_type::IDENTICAL);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let partition = &s.partitions[p];
        let ctf = Ctf {
            p,
            unknown: partition.unknown,
            d_lists: [
                partition.dimensions,
                partition.system_dimensions,
                partition.dimensions,
                partition.dimensions,
            ],
            set: None,
            node: None,
        };
        (s, ctf, [a, b], d)
    }

    /// The transform slot of the apply-transforms state of the system of the geometry of `g`.
    fn slot(s: &System<TestApp>, g: Id<GNode>) -> crate::model::transform::Transform2d {
        s.geometry(g).slots.slots[s.globals.apply_state.slot()]
    }

    /// The position of the geometry of `g` in the present view (slot 169, `value(true)`).
    fn position(s: &System<TestApp>, g: Id<GNode>) -> d3u::geom::Vec2 {
        s.bond_geometry(g).value(&s.bond_globals().view)
    }

    #[test]
    fn the_constructor_moves_the_identical_free_point_and_marks_the_coincident() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        s.ctf_construct(&ctf);
        assert_eq!(s.g_nodes[a].number, comp::ALL | comp::CENTRE);
        assert_eq!(s.g_nodes[b].number, comp::ALL | comp::CENTRE);
        assert_eq!(s.d_nodes[d].number, 1, "mark_single_bond_used");
        // Measured in seed 1737 (the point 25 on the fixed point 33): `make_identical` writes the move into slot 0,
        // and the read of `make_concentric` after it sees the new position, thus its translation is 0.
        assert_eq!(slot(&s, b).translation(), d3u::geom::Vec2::new(-4.0, 5.0));
        assert_eq!(position(&s, b), d3u::geom::Vec2::new(1.0, 2.0));
        assert_eq!(
            slot(&s, a),
            crate::model::transform::Transform2d::IDENTITY,
            "the fixed point does not move"
        );
    }

    #[test]
    fn the_state_0_reads_the_cached_value_with_no_transform() {
        // `DCM2_point::value(true)` (0x5b7a20) applies the transform only if the state (g2 globals +0) is not 0.
        // Thus in the state 0 the second walk reads the position before the move, and moves the point a second
        // time. No measured analysis runs in the state 0.
        let (mut s, ctf, [_, b], _) = coincident_points();
        s.globals.apply_state = crate::model::view::ApplyState(0);
        s.ctf_construct(&ctf);
        assert_eq!(slot(&s, b).translation(), d3u::geom::Vec2::new(-8.0, 10.0));
        assert_eq!(position(&s, b), d3u::geom::Vec2::new(5.0, -3.0));
    }

    #[test]
    fn the_destructor_writes_0_and_moves_the_free_point_back() {
        let (mut s, ctf, [a, b], d) = coincident_points();
        let before = slot(&s, b);
        s.ctf_construct(&ctf);
        s.ctf_destruct(&ctf);
        assert_eq!(
            (s.g_nodes[a].number, s.g_nodes[b].number, s.d_nodes[d].number),
            (0, 0, 0)
        );
        assert_eq!(slot(&s, b), before);
        assert!(
            !s.app.take_log().iter().any(|e| e.starts_with("dimension_point")),
            "a COINCIDENT of two points has no help point"
        );
    }

    #[test]
    fn with_use_best_code_the_destructor_restores_the_kept_transform_of_the_moved_point() {
        let (mut s, ctf, [a, b], _) = coincident_points();
        s.globals.use_best_code = true;
        let state = s.globals.apply_state.slot();
        let mut moved = crate::model::transform::Transform2d::IDENTITY;
        moved.tx = 0.5;
        moved.ty = -0.25;
        s.geometry_mut(b).slots.slots[state] = moved;
        s.ctf_construct(&ctf);
        assert_eq!(
            position(&s, b),
            d3u::geom::Vec2::new(1.0, 2.0),
            "make_identical moves the point"
        );
        assert_eq!(
            s.ctf_saved.last().map(Vec::len),
            Some(1),
            "transforming keeps the point once"
        );
        s.ctf_destruct(&ctf);
        assert_eq!(slot(&s, b), moved, "restore_transform, not reset_transform");
        assert_eq!(slot(&s, a), crate::model::transform::Transform2d::IDENTITY);
        assert!(s.ctf_saved.is_empty(), "the destructor drops the flagged nodes");
    }

    /// The free points 1 and 2 in an internal rigid set of the main partition, the free point 3 and the fixed point 4
    /// outside it, with option 10510 at 0 (no type classes). The result is the system, the analysis of the set, the
    /// set, and the four points.
    fn rigid_set_and_two_points() -> (System<TestApp>, Ctf, Id<GNode>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        for (a, x) in [(1, 0.0), (2, 1.0), (3, 2.0), (4, 3.0)] {
            app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let _ = s.globals.options.set_key(10_510, 0, || false);
        let points = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        s.add_to_set(points[0], set);
        s.add_to_set(points[1], set);
        s.fix(points[3]);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let partition = &s.partitions[s.main];
        let lists = [partition.dimensions, partition.dimensions];
        let ctf = s.ctf_fields(s.main, lists, Some(set));
        (s, ctf, set, points)
    }

    #[test]
    fn the_analysis_of_a_set_stacks_the_other_nodes_also_a_fixed_one() {
        let (s, ctf, set, [.., c, d]) = rigid_set_and_two_points();
        let stack = s.ctf_stack_nodes_to_analyse(&ctf);
        assert!(!stack.contains(&set), "the set of the analysis is not on the stack");
        assert!(stack.contains(&c) && stack.contains(&d));
        // The analysis of the unknown list stacks only the free nodes, and the set with them.
        let plain = s.ctf_stack_nodes_to_analyse(&Ctf { set: None, ..ctf });
        assert!(plain.contains(&c) && plain.contains(&set) && !plain.contains(&d));
    }

    #[test]
    fn the_constructor_of_a_set_fixes_its_members_and_the_destructor_resets_them() {
        let (mut s, ctf, set, [a, b, ..]) = rigid_set_and_two_points();
        s.ctf_construct_set(&ctf, set);
        assert_eq!((s.g_nodes[a].number, s.g_nodes[b].number), (comp::ALL, comp::ALL));
        assert!(s.ctf_all_components_fixed(a));
        s.ctf_destruct(&ctf);
        assert_eq!((s.g_nodes[a].number, s.g_nodes[b].number), (0, 0));
    }
}
