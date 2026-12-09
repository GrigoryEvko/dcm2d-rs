//! The guards of the rules of `prune_rules` in `DCM2_idimension_system::prune_overconstrained` (0x644410) that the
//! port does not call (task X.4).
//!
//! The port uses the result `false` for each rule that it does not have. Each guard reads the tests of the rule up to
//! the first test that the port cannot do. If the tests agree, the rule can act, and the guard stops with a named
//! panic. A guard can stop also where the original does not act, because it does not do the last tests of the rule.
//!
//! These rules have no guard of their own, because a different part of the port stops before they can act. The line
//! is the decompiled line of 0x644410.
//!
//! | Line | Rule | Entry test | Stop of the port |
//! |---|---|---|---|
//! | 599 | `DCM2_between_fixed::mark_defined_t_nodes` (0x25cab0) | t nodes | the port has no t node |
//! | 601, 1079 | `DCM2_make_t_node_implications` (0xb0fb60) | `use_t_nodes` | the port has no t node and no backdoor for the manager globals byte +16 |
//! | 403, 666, 2013 | `DCM2_move_passive_in_set` and `DCM2_process_scalable_sets` | +104 thru +116 more than 0 | the guards of the module `scalable_prune` |
//! | 909 | `DCM2_imply_in_parallel_with_dependence` | the parametric count | port (`imply_in_parallel_with_dependence`, module `parametric`) |
//! | 660, 1314, 1331, 1691, 2099, 2226 | the rules of the offset count (+36) | refer to the module `offset_rules` | the tests of the rules where they can act |
//! | 789 | `DCM2_identities_implied_by_equal_distances` (0x8c9180) | +60 is not 0 | port of the cases 19 and 26 (module `identities_implied`, task C.1nh), and a guard of the case 21. Measured with `callgrind` (task C.1lz): the makes run in the seeds 260, 427, 515, and 748 of the 793 `matrix` scenarios |
//! | 931 | `create_lines_between_equal_dist_ends` (0x4785a0) | +60 is more than 0, and `use_type_classes` (option 10510 is 1 by default) | none. Task C.1nh removed the shape guard of the equal sizes: a `gdb` probe of 31 gated `matrix` models (task C.1ne) found no act of the rule, and the measure of the eight profiles gave no difference |
//! | 1102 | `DCM2_rewrite_singular_cases_2` (0x92a5a0) | an equal size (slot 270, `equal_dist`) | port (`rewrite_singular_cases_2`, the module `graph_rules::singular_rewrite`, task C.1nj). Its `process_equal_distance` (0x929450) makes an EQUAL_DISTANCE only for hes nodes between a point and a line (`get_ed_stacks`, 0x9279e0, the components 512 and 1025). Measured with `callgrind` (task C.1lw): the make (0x9296af) runs in 11 of 793 `matrix` scenarios, and the result is `true` in the same 11 |
//!
//! `DCM2_tan_tan_par_alignments` (0x267a60, line 608) runs only in a pass after a start again from a rule of the
//! lines 684 to 1513. Measured, it gives `false` and changes no node (refer to its row in the weight table).
//!
//! The port reads the entry test of these rules, but it has no guard for them, because the recorded scenarios pass the
//! entry test. A deeper guard needs the body of the rule (task X.4, open):
//!
//! | Line | Rule | Entry test |
//! |---|---|---|
//! | 849 | `DCM2_prune_implied_concentric_circles` (0xa36eb0) | the circle count (+12) is not 0 |
//! | 1169 | `DCM2_imply_patterns_from_patterns` (0x7d38c0) | the PATTERNED count (+80) is not 0 |
//! | 843 | `DCM2_imply_identical_concentric_points` (0xa3ed10), with a port up to its IDENTICAL in the module `graph_rules::concentric_points` | none |
//! | 879, 1011 | `DCM2_fixed_constraints_implied_by_midstars` (0x6ed320), `DCM2_constraints_implied_by_midstars` (0x6f02f0) | +92 is not 0 |
//! | 978 | `DCM2_align_imply::imply_parallels_from_tangents` (0x2677a0) | the alignment count +176 is more than 1 |
//! | 983, 1683 | `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (0x9e3690) | the TANGENT count (+44) or +12 is not 0 |
//! | 994, 1235 | `DCM2_imply_prune_circle_tan_from_rigid_dist` (0xa35df0), `DCM2_process_circle_ellipse_concentrics` (0xa0fb40) | `use_type_classes` |
//! | 1023 | `DCM2_imply_alignments_from_circular_pattern_q_classes` (0x8f48b0) | the alignment counts +172 and +184 |
//! | 1055 | `DCM2_add_implied_parallels` (0xa04620) | none |
//! | 1134 | `DCM2_rewrite_singular_cases_p2` (0x929370) | none |
//!
//! The measure of the `matrix` profile (tasks C.1lw and C.1lz): `cargo xtask coverage --keep-runs` runs the original
//! under `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 and keeps a file of the instruction counts
//! of each scenario. A call site of a function counts as a run of the function in a scenario with a hit on the
//! instruction after the call. The rules of the lines 1023, 1055, and 1134 make no constraint (the call sites of
//! `make_constraint` and of the q class functions get no hit), and give `false` at their return sites in
//! `prune_overconstrained`. These rules have a guard, a port, or an open state:
//!
//! | Line | Rule | State |
//! |---|---|---|
//! | 691 | `DCM2_align_imply::imply_parallels_from_symmetries` (0x2674b0) | port (the module `graph_rules::align_imply`): the result is `true` in 33 scenarios. The port gets to the rule in none of them, because it stops before |
//! | 789 | `DCM2_identities_implied_by_equal_distances` (0x8c9180) | port (the module `identities_implied`), with `imply_ed_constraints_case_21` (0x8c8940) |
//! | 834 | `DCM2_equivalent_and_patterned` (0x7f1ea0) | port (the module `graph_rules::equivalent_patterned`, task C.1md) with `coi_to_centre_from_closed_value_1` (0x7f1b10). The result is `true` in 12 scenarios (the makes at 0x7f2832, 0x7f294e, 0x7f2b4e, 0x7f2b9a, and 0x7f2d9c). The rule also gives the status 2 and prunes pattern star d nodes (slot 58) with no result `true`. Its body runs in 16,131 CAD models that agree. The constraint loops "equivalent_and_lpatterned" and "equivalent_and_cpatterned" are named stops |
//! | 837 | `DCM2_imply_collapsed_linear_pattern` (0x7e1c30) | port (the module `graph_rules::collapsed_linear`, task C.1mf) with the static `imply_collapsed_linear_pattern` (0x7c6f70), `DCM2_pattern_node::collapse` (0x7a4680), and `zero_r_node` (0x7a0610). The result is `true` in the seed 748: checked with `gdb` (in the prunes 1, 6, 9, and later, the collapse makes the zero r node and three IDENTICAL d nodes, and prunes four star d nodes) |
//! | 867 | `DCM2_pin_implies_identical` (0x84ffe0) | port (the module `graph_rules::pin_identical`) of `id_from_equal_mult` (its make runs in 13 scenarios) and of the pin loop. The result is `true` in 118 scenarios. Port of `DCM2_determine_closed_circular_patterns` (0x7d68a0, the module `graph_rules::closed_patterns`, task C.1md): its processor runs in 263 of the 800 scenarios, `set_closed_circular` in 34, `collapse_pattern_bonds_from` (0x7d63fd) in 89, and `set_not_resolvable` in 41 and 10. Checked with `gdb` in the seeds 8, 32, and 124. `DCM2_pattern_node::collapse`, `collapse_points_coi_to_lines`, and two calls of `collapse_pattern_bonds_from` get no hit. They have a port (tasks C.1mf and C.1mi), with the two constraint loops of the processor. With the count +540, `determine_sense` has the port of `pattern_sense_general`, `pattern_sense_from_two`, and `pattern_sense_closed_circular`, and the loader of a pattern d node has the `DCM2_r_oc_*` roots |
//! | 873 | `DCM2_pattern_implies_angle` (0x7e5ba0) | port (the module `graph_rules::pattern_angle`) of `pattern_implies_parallel` (the seed 705), of `imply_angles_from_closed_circular` (0x7d6e40, task C.1mf) with its pattern tree of the angular geometries and `parallel_alignment_sign` (0x3b9a30), and of `pattern_imply_prune_angle_case_one` (0x7e4f00) with `DCM2_g_node::patterned` (0x7c0660). The closed circular makes run in the seeds 87, 124, 255, 408, and 792: checked with `gdb` in the seed 87 (a PERPENDICULAR in 9 prunes, m = −1 of the count 4, the sign 1, and the root 4). The makes of `pattern_imply_prune_angle_case_one` (0x7e578d, 0x7e580f) do not run in the measure |
//! | 1434 | `DCM2_imply_and_prune_conic_control_constraints` (0x3146b0) | port (the module `graph_rules::conic_controls`, task C.1mf) of the calls of the lines 1434 and 1802 with its four static functions. The result is `true` in 14 scenarios, with the makes of `process_tangent_lines` (0x313220, at 0x313825 and 0x313abd) and its calls of `DCM2_prune_repeated_constraint` (0x313977 and 0x313a5d). The body runs in the `api` models with a Bezier conic (for example `api_1038_30`). The walk of the TED star d nodes (the type 73) of the call with no list is a named stop |
//! | 1035 | `DCM2_imply_alignments_from_symmetry_q_classes` (0x8f3470) | guard (`guard_imply_alignments_from_symmetry_q_classes`): `q_class_collect_cluster` runs in 106 scenarios, the result is `true` in 88 |
//! | 1049 | `DCM2_imply_pattern_misc` (0x7f8160) | guard (`guard_imply_pattern_misc`) of the circular pattern branch: the result is `true` in 33 scenarios, and the COINCIDENT of 0x7fa85e runs in 32. Open: `imply_prune_pattern_misc_case_5` (0x7f43d0) makes a constraint or prunes a d node (slot 58) in 7 scenarios, with no guard |
//! | 1073 | `DCM2_imply_conic_coi` (0xa06300) | guard (`guard_imply_conic_coi`): the result is `true` in the seed 471 |
//! | 1085 | `DCM2_rewrite_singular_cases_p1` (0x92a3d0) | port (the module `graph_rules::singular_rewrite`, task C.1mi) of the dispatch, of `process_point_case_2` (0x9260d0) with `replace_point_distances` (0x925650, the make, the prunes, the constraint loops, and `force_contradicted`), and of the walks of `process_point_case_1`, `process_point_case_3`, and the two circle cases up to their acts, which are named stops. Measured with `callgrind` on the 800 `matrix` scenarios of the seeds 0 thru 799: only the seed 74 gets to an act (the make 0x926018 and the prune 0x92584f of `replace_point_distances`). Checked with `gdb` in the seed 74: each call makes one DISTANCE of the two lines, prunes one DISTANCE (status 14), and makes the loop "(implied)". The body gets to `replace_point_distances` in no model of the eight profiles (a temporary probe). The rule reads the classes of the circular patterns (`sub_class` of the type 17) |
//! | 1232 | `DCM2_prune_implied_circle_on_curve` (0x9f1920) | port (the module `graph_rules::circle_on_curve`) |
//! | 1249 | `DCM2_imply_from_midpoint_polygon` (0x6ef400) | port (the module `graph_rules::midpoint_polygon`): the make runs in the seed 373, and the walk gets to `is_midpoint_on_line_and_circle` in 1129 CAD models |
//!
//! The same measure compares the hits of the `jnz` after each call site in `prune_overconstrained` with the hits of
//! the next instruction: more hits on the `jnz` in a scenario is a result `true` (a start of the rules again). Each
//! call site of the lines 535 to 1513 with such results in the `matrix` scenarios has a port or a guard, except the
//! open rows of the table above. `DCM2_replace_midpoint_with_identities` (line 623, 122 scenarios) has a port (the
//! module `graph_rules::midpoint_identities`), and `DCM2_merge_equal_distance` (line 1368, 76 scenarios) has a port
//! (the module `equal_merge`). The rules of the lines 849, 879, 1011, 978, and 1169 give no `true` result there. A
//! rule that changes the graph and gives `false` (for example the prunes of line 834) does not show in this measure.
//!
//! The rules from the line 1283 are in the table of the section "The rules of the lines 1283 to 2308".
//!
//! Three rules of the lines 798 to 858 act in the measure of task C.1gk (task C.1gs): `DCM2_equivalent_and_symmetric`
//! (0xa62220, line 813) has a port (the module `graph_rules::equivalent_symmetric`), `DCM2_symmetry_implies_identical`
//! (0xa6bbd0, line 858) has a port of its case 1, its circle part, and its point part, with guards of
//! `process_symmetric_circles_case_1` and `imply_identical_axes` (the module `graph_rules::symmetry_implies_identical`),
//! and `DCM2_tangency_implies_identical` (0x9ee180, line 798) has a guard (the module `graph_rules::tangency_identical`).
//!
//! The five rules of the normals (lines 542 to 571) have a port with guards: refer to the module `normal_rules`.
//!
//! `DCM2_prune_identical_equal_distances` (0x8c59b0, line 684) has a port up to `DCM2_equal_dist::make_equal`
//! (0x487b40), which stops: refer to the module `graph_rules::identical_equal_distances`.
//!
//! `DCM2_imply_identical_ellipses` (0xa36ab0, line 828) has a port: refer to the module
//! `graph_rules::identical_ellipses`. Its make of an IDENTICAL of two ellipses stops in `make_identical` (task B.4).
//! `DCM2_prune_implied_identical_circles` (0xa3bd00, line 819) has a port of its measured paths 1 and 3, and named
//! panics at the acts of its paths 2, 4, and 5: refer to the module `graph_rules::identical_circles`.
//! `DCM2_prune_identical_parameter_equations` (0xb0bb50, line 614) has a port up to its prune of an e node, which
//! needs a rigid linear equation: refer to `prune_identical_parameter_equations`. `DCM2_prune_identical` (0xa405e0,
//! lines 616 and 1577) has a port of its measured paths: refer to the module `graph_rules::prune_identical`.
//! `DCM2_constraints_implied_by_pin` (0x84ea50, line 1038) has a port of its measured paths: refer to the module
//! `graph_rules::pins`. Its part `DCM2_self_pattern_triangles` (0x7f2e50) has a port of its PARALLEL path: refer to the
//! module `graph_rules::self_pattern_triangles`. Measured with `gdb`, it runs in 14 prunes of `x2_comsol_pattern`, gives
//! `false`, and makes no node.
//!
//! ## The measured weight of the rules (task B.5, part w)
//!
//! Measured with `gdb` on the original, with a breakpoint on the first instruction of each rule body (after the entry
//! test), on the return address of each call site, and on the functions that change the graph (the three
//! `make_constraint` functions, `DCM2_d_node::prune`, and `DCM2_star_d_node::prune`). The columns are the scenarios
//! `lk_vertical`, `vt_rectangle_sides`, and `x2_comsol_` `model1`, `model2`, `model3`, `polygon`, `circles`, `points`,
//! `mirror`, `fillet`, and `params`. A cell gives the number of runs of the body. The sum of the two call sites is
//! in the row of a rule with two sites. A rule with no row has no body run in the eleven scenarios. For 0xb0bb50, the
//! breakpoint 0xb0bbce is also the head of a loop, thus its row gives the hits of that loop head.
//!
//! A rule body that changes no node and gives `false` can still use a creation number. Thus a rule with no port is
//! correct only if its body also makes no node that it erases. 0x9f2340 is such a rule (task X.6, part b): measured with
//! `gdb`, its body makes a d node and erases it with slot 21 (`DCM2_d_node::erase`, 0x414e70) in the same call. The d
//! node takes a number from the counter of the v nodes (manager +40). Thus the rule has a port (task X.6, part c, the
//! module `graph_rules::implied_coincidences`), which removed the 21 rows of the cause `IMPLIED_COINCIDENCES` of
//! `known_state` in `dcm-oracle`.
//!
//! | Rule | lk | vt | m1 | m2 | m3 | pg | ci | pt | mi | fi | pa |
//! |---|---|---|---|---|---|---|---|---|---|---|---|
//! | 0xb0bb50 (loop head hits) | 0 | 0 | 0 | 0 | 0 | 28 | 0 | 0 | 20 | 6 | 2 |
//! | 0xa405e0 | 4 | 4 | 28 | 21 | 2 | 31 | 54 | 42 | 47 | 42 | 3 |
//! | 0x85cca0 | 4 | 4 | 16 | 12 | 2 | 16 | 24 | 25 | 25 | 23 | 2 |
//! | 0x2674b0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 26 | 0 | 0 |
//! | 0xa3dd00 | 0 | 0 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 3 | 2 |
//! | 0x9ee180, 0x9f2340, 0x7e1c30, 0xa3ed10 | 4 | 4 | 24 | 17 | 2 | 25 | 44 | 33 | 36 | 33 | 3 |
//! | 0xa62220, 0xa6bbd0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 18 | 0 | 0 |
//! | 0xa3bd00 | 0 | 0 | 9 | 0 | 0 | 0 | 33 | 11 | 20 | 8 | 2 |
//! | 0xa36eb0 | 0 | 0 | 13 | 0 | 0 | 0 | 39 | 18 | 29 | 12 | 3 |
//! | 0x9e3690 | 0 | 0 | 10 | 0 | 0 | 0 | 26 | 14 | 20 | 8 | 2 |
//! | 0xa35df0 | 4 | 4 | 18 | 12 | 2 | 16 | 34 | 25 | 27 | 27 | 3 |
//! | 0xa0fb40, 0xa04620, 0x92a3d0, 0x92a5a0, 0x929370, 0x6ef400, 0x8d03c0, 0xa0d600 | 4 | 4 | 16 | 12 | 2 | 16 | 24 | 25 | 25 | 23 | 2 |
//! | 0x8f48b0 | 4 | 4 | 16 | 12 | 2 | 16 | 24 | 25 | 27 | 23 | 2 |
//! | 0x8f3470 | 0 | 0 | 0 | 0 | 0 | 0 | 13 | 4 | 9 | 0 | 1 |
//! | 0x9f1920 | 4 | 4 | 20 | 12 | 2 | 16 | 37 | 32 | 34 | 27 | 3 |
//! | 0x8db5f0 | 0 | 0 | 0 | 0 | 0 | 0 | 4 | 0 | 8 | 0 | 0 |
//! | 0xa12ef0 | 6 | 6 | 26 | 20 | 3 | 27 | 41 | 42 | 39 | 39 | 3 |
//! | 0x4fc030 (line 2026) | 2 | 2 | 10 | 8 | 1 | 11 | 17 | 17 | 14 | 16 | 1 |
//! | 0x267a60 (calls, part y) | 0 | 0 | 8 | 5 | 0 | 9 | 20 | 8 | 19 | 10 | 1 |
//!
//! The row of 0x4fc030 gives the calls of `DCM2_prune_constrained_to_fixed`. The constructor and the destructor of
//! its analysis have a port (the module `constrained_to_fixed`). Its `prune_redundant_constraints` (0x4fa190) also has
//! a port, behind the switch `STEP_2`, which is true. It changes the graph:
//! measured with `callgrind`, `DCM2_constrained_to_fixed::prune` (0x4d8be0) prunes a d node in 12 COMSOL models and
//! 1 CAD model of the generator (size 30) that differ, in 1 CAD model that stops at `constrained_to_fixed_reads`, in
//! 2 recorded runs, and in no agreeing generated model (task K.3). The repeating constraint prunes of
//! `analyse_symmetry_ladders` (`prune_pinned`, 0x84e870) run in 30 of the CAD models that stop there. The part of the rule after the
//! destructor (the set analyses and the `fixed_occ_case_*` functions) also has no port. In the measured agreeing models
//! and the 14 seeds it calls no graph function. Refer to the module doc of `constrained_to_fixed`.
//!
//! The row of 0x267a60 (`DCM2_tan_tan_par_alignments`) gives its calls (one in each pass after a start again). Its
//! result at 0x6468d1 is `false` in each call, and the graph functions get no hit in it. `x2_comsol_pattern` gives 26
//! calls with the same result, and `x2_comsol_erase` and `x2_comsol_spline` give no call.
//!
//! The ellipse cases of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80) run in the scenarios with an
//! ellipse: `prune_ellipse_case_1`, `_2`, `_3`, `_4`, `_6`, and `_9`, `DCM2_process_circle_ellipse_concentrics`
//! (0xa0fb40), and `prune_ellipse_rigid_distances` (0xa2aa60) give `false` in each call (measured with `gdb`: 1, 5,
//! and 1 calls of each case in `b3_cad_concentric_ellipse`, `b3_cad_centre_defined_ellipse`, and
//! `b3_ellipse_point_radii`, and 8 in the generated CAD model of seed 12854). The module `graph_rules::ellipse_cases`
//! has the port, with the reads of a part child in the `satisfied` calls of `prune_ellipse_rigid_distances`.
//!
//! The bodies of 0x6ee770, 0x7f1ea0, 0x7e5ba0, 0x7f8160, 0x84ffe0, 0x6ed320, 0x6f02f0, and 0x2677a0 do not run,
//! because the scenarios do not pass their entry tests. 0x7d38c0 gets no call.
//!
//! `DCM2_process_ellipse_cardinal_points` (0x454620, lines 997 and 1660) has a port: refer to the module
//! `graph_rules::ellipse_cardinal`. Measured with `gdb` (task C.1he): in the 173 `wide` models with an ellipse and a fixed help parameter,
//! `process` (0x454070) runs only in the seeds 8464, 15345, and 16792, and only 15345 changes the graph (a PARALLEL
//! of `imply_case_5` at line 997 and a prune of a COINCIDENT of `imply_case_5` at line 1660). The 45 `api` models of
//! the same kind and 25 CAD models with an ellipse give no call of `process`. The CAD profile fixes no help
//! parameter, and the COMSOL profile has no ellipse, thus they have no cardinal point.
//!
//! These rules give `true` (a start of the rules again) or hit the breakpoints of the graph functions in the eleven
//! scenarios. The other rules of the table of the bodies give no `true` result and no hit on these functions. The
//! breakpoints do not see a direct call of the `DCM2_d_node` constructor, and 0x9f2340 has two (decompiled lines 671 and
//! 747, at 0x9f50c8 and 0x9f527b).
//!
//! The paths of 0x9f2340 (task X.6, part c, measured with `gdb` in the three `l6` scenarios and in nine `x2_comsol`
//! scenarios) are in the module doc of `graph_rules::implied_coincidences`. The notes of part b were not correct in
//! two points: the constructor at 0x9f527b is the one of the decompiled line 747 (not 671), and `solve_geometry` gives
//! `true` in each measured hit. The erase at 0x9f42c7 also follows the `true` branch (0x9f48bd).
//!
//! | Rule | Scenario | `true` results | Breakpoint hits | First hit |
//! |---|---|---|---|---|
//! | `zero_triangle` (0xa261c0) of `DCM2_strip_zero_triangles` (line 969) | m1, m2, pg, ci, pt, mi, fi, pa | 6, 5, 9, 13, 8, 9, 10, 1 | 18, 15, 27, 159, 27, 51, 30, 3 | before `split_angular`, in the `re_evaluate` where the port stops |
//! | 0x9e3690 (line 983) | m1 | 2 (one in the tenth and one in the eleventh `re_evaluate`) | 4 | the tenth `re_evaluate`. The rule has a port (the module `graph_rules`) |
//! | 0xa3ed10 (line 843) | ci | 7 | 14, and 7 in `prune_equivalent` after the start again | the seventh `re_evaluate` (the abort 4550). The rule has a port (the module `graph_rules`) |
//! | 0x9f1920 through `DCM2_prune_overconstrained_circle_and_ellipse_cases` | m1 | 0 | 2 (one prune in each of the tenth and the eleventh `re_evaluate`) | the tenth `re_evaluate`. The rule has a port (the module `graph_rules`) |
//! | the loop of slot 253, `DCM2_constraints_implied_by_symmetry`, `DCM2_prune_implied_by_symmetry` | mi | 1 in each of the first seven prunes from step 516, 2, 2 | 8, 4, 2 | after the stop. The loop of slot 253 has a port (the module `graph_rules`), `DCM2_constraints_implied_by_symmetry` has a guard, `DCM2_prune_implied_by_symmetry` (site 0x646dde) has a port of its ladders and guards of its other rules (the modules `graph_rules::symmetry_prune` and `graph_rules::symmetry_prune_rules`) |
//!
//! The `true` results of `DCM2_strip_zero_triangles` come from 6, 5, 9, 53, 9, 17, 10, and 1 calls of `zero_triangle`
//! that act. Each such call makes an IDENTICAL (`esi` 8 at 0x5f12d0, measured) and prunes a COINCIDENT with the status
//! 14 (`esi` 14 at 0x4145f0, measured). From reading, the IDENTICAL joins the line of the COINCIDENT and a parallel line
//! with a COINCIDENT to the same point. 0x5f12d0 calls 0x5f0ff0, thus each call gives three hits. The other functions of
//! `strip_zero_triangles` give no hit. The module `zero_triangles` has the rule. The start of the rules again is the
//! function `RuleFlags::start_again` of the module `prune`, after the stop `PassStop::Again` of a pass.
//!
//! The measured act paths of the other rules of the table above (task B.5, part y, with `gdb`). Except 0x9e3690 and
//! 0x9f1920, which have a port in the module `graph_rules` (task K.5, part m), these rules have no port and no guard.
//! A guard of each rule needs most of its tests, because the body runs also in scenarios that the port does fully
//! (for example `lk_vertical`). In `x2_comsol_circles` and `x2_comsol_mirror`, the port stops before the act (refer
//! to the table of the `true` results).
//!
//! - 0xa3ed10 in `x2_comsol_circles`: each `true` result comes from one `make_constraint` of an IDENTICAL (0x5f12d0,
//!   `esi` 8) between two free points with different identity classes (for example 20 and 21), with the system
//!   dimension list as D. `collect_constraint_loops(0)` is `true` at 0xa3f205, thus the rule also makes a
//!   `DCM2_constraint_loop` ("imply_identical_concentric_points"). In the next pass, the redundant CONCENTRIC of
//!   `partition_concentrics` (0x48de50) gets `prune(14)`. The module `graph_rules::concentric_points` has the
//!   measured acts (one in each of the seven `re_evaluate` calls from the seventh), and the module `prune` has the
//!   prune of the redundant CONCENTRIC.
//! - 0x9e3690 at the line 983 in `x2_comsol_model1`: the first loop (the TANGENT d nodes of `dimension_list`) calls
//!   `add_implied_perpendicular` (0x9d9440), which makes a PERPENDICULAR (0x5f12d0, `esi` 5) between two lines with
//!   the identity classes 9 and 7. The functions `add_implied_perpendicular4` to `8` give 0. The call at the line 1683
//!   has a null third argument, thus only these functions run there. The port of the module `graph_rules` measures
//!   one `true` result in the second pass of the tenth `re_evaluate` (after the start again of `strip_zero_triangles`).
//! - 0x9f1920 through `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, line 1676) in
//!   `x2_comsol_model1`: the second argument is null. The static `prune_implied_circle_on_curve` (0x9f1720) puts a
//!   COINCIDENT on a stack in `implied_circle_on_line_1`. Then the loop at 0x9f1e47 gives it `prune(14)` (slot 58) and
//!   calls `DCM2_prune_repeated_constraint` and `DCM2_prune_repeated_equal_distance`. The result stays `false`. The
//!   pruned d node is the COINCIDENT of the tangent point and the perpendicular line. The call of the line 1232 (with
//!   the system dimension list) pushes the same d node, but it does not prune it.
//! - 0xa810c0 at the line 1863 (after the loop, and the caller does not read the result) in `x2_comsol_mirror`: 14
//!   calls, and two of them prune a COINCIDENT (status 14) through `prune_simple_constraints`,
//!   `DCM2_prune_symmetry_ladder`, and `DCM2_symmetry_ladder::propagate_ladder`. `b4_comsol` gives 4 calls with the
//!   result `false` and no hit. Thus a guard on the SYMMETRIC count (+52) stops a scenario where the rule does not act.
//!   The port has the ladders, and each other rule of the function has its measured path and a guard where its body
//!   can act (task B.4, part v, refer to the module `graph_rules::symmetry_prune_rules`). The measure of task B.4,
//!   part y (with `gdb`, by the abort count n at the entry): the calls 1 to 6 (n = 111 to
//!   1601) return at the entry test, because the SYMMETRIC count is 0. In the calls 7 to 12 (n = 2160 to 6074) the
//!   count is 11, and each call gives 0. `DCM2_prune_symmetry_ladder` runs 14, 15, 17, and 17 times in the calls 7 to
//!   10 (one time in the loop of the first list, the others in `prune_simple_constraints`), each time with
//!   `propagate_ladder` (the calls 11 and 12 are not counted). `DCM2_d_node::prune` (0x4145f0) gets no hit in the calls
//!   1 to 12. The calls 13 (n = 7031) and 14 (n = 8002) each prune one COINCIDENT (status 14) in
//!   `prune_simple_constraints` and give 1.
//!
//!   The measure of task B.4, part u (with `gdb`, a breakpoint on the return address of each call site in the rule):
//!   the first argument is "d_fixed_ne". In the calls 7 to 14, the budget of the system (+2672) is 400000 at the entry
//!   and at the return, and the sticky byte +2676 is 0. The local list has the opposite sequence of
//!   `system_dimension_list`, and at the return the list has its sequence of the entry again. Each call site of the
//!   calls 7 to 10 gives 0, and `prune_simple_constraints` gives 0 in the calls 7 to 12 and 1 in the calls 13 and 14.
//!   The branch of `use_type_classes` (the rules of the type 41) runs in the calls with a symmetry star in
//!   `system_dimension_list` (for example the call 8). Each `propagate_ladder` of the calls 7 to 12 stays at the depth
//!   1 and gives 0: `store_all_active(40)` gives no bond on its first end, and for the three ladders of the call 8
//!   with a bond on the second end, `other_ladder_side_ss` (0xa97cc0) gives 0. The imply of the step 735 (n = 2833)
//!   also has three such ladders. The node counter (0x663950) gets no hit in the calls 7 to 14. In the calls 13 and 14
//!   the acting
//!   ladder has one active bond of the type 40 on its first end, and `DCM2_axis_supported_for_laddering`,
//!   `DCM2_ladder_base::other_ladder_side`, and `find_rung_bonds` give 1. It gives the new COINCIDENT 409 (and 465)
//!   the flag 0x40000 (+296) and `prune(14)` (0xa9f63d thru 0xa9f64c), and recurses to the depth 2. That COINCIDENT
//!   comes from the imply of `DCM2_constraints_implied_by_symmetry` (line 1026, n = 6814 and 7784), where the ladder
//!   of the same COINCIDENT (the creation number 3) in the imply mode makes it (`make_constraint` with `esi` 6) and
//!   gives 1. Thus the prune needs the imply first.
//!
//!   A guard on "an active bond of the type 40 on the first end of a candidate d node" is not sufficient: it stops
//!   `b4_comsol`, `b4_symmetric_points`, `b4s_symmetric_lines`, `j1_b4_journal`, and `s5_add_d3_stub`, where the rule
//!   does not act. A guard needs the tests of `DCM2_axis_supported_for_laddering` (0xa99870) and
//!   `DCM2_ladder_base::other_ladder_side` (0xa97ec0).
//! - 0x9ab940 (`DCM2_imply_spline_control_constraints`, lines 1061 and 1801), measured by the agent of the p node
//!   symmetries with a watchpoint: `create_coi` and `DCM2_d_node::prune` make the PARAMETER_VALUE and COINCIDENT bonds
//!   of a spline passive. The rule has a port (task B.5, part z, the module `graph_rules`). In `b3_comsol_spline` and
//!   `x2_comsol_spline`, the call of the line 1061 gives `false` with no change, and the call of the line 1801 prunes
//!   the two implied COINCIDENT d nodes of the clamped ends and their PARAMETER_VALUE d nodes (status 14). The caller
//!   of the line 1801 does not read the result `true`.
//!
//! ## The measured weight of the regions of the lines 682, 1588 to 1635, and 2278 to 2307 (task B.5, part v)
//!
//! Measured with `gdb` on the original, with a breakpoint on each call site and on its return address. The graph
//! functions of the first table, the d node and g node constructors, the node counter 0x663950, `set_status`
//! (0x9d6660), `set_root` (0x3842b0), and the three `set_circle_root` functions count a change only between a call
//! site and its return address. `DCM2_hr_node::passify` (0x61e0d0) got no hit in the rules of the lines 1612 to 1633
//! and 2278 to 2307 of the six scenarios with a body run of the handler. The columns are `lk_vertical`,
//! `vt_rectangle_sides`, `p4_linear_pattern` (p4l, the same counts in `p4_linear_pattern_numeric`), and the
//! `x2_comsol_` scenarios `circles`, `mirror`, `params`, `pattern` (pat), and `points`. The other scenarios (`p4_copy`,
//! `p4_circular_pattern`, `p4_pattern_2d`, `p4_relative_transform`, and `x2_comsol_` `model1`, `model2`,
//! `model2_sys1`, `model3`, `polygon`, `fillet`, `fillet_sys1`, `fillet_sys5`, `measure`, `erase`, and `spline`)
//! give the calls and no body run of the handler (the pp counter, global data +172, is 0).
//!
//! | Row | lk | vt | p4l | ci | mi | pa | pat | pt |
//! |---|---|---|---|---|---|---|---|---|
//! | `alignment_specified_stage` (0x85cca0, line 682): calls | 4 | 4 | 7 | 24 | 25 | 2 | 29 | 25 |
//! | the same: body runs (pp counter not 0) and `propagate` calls | 0, 0 | 0, 0 | 2, 4 | 13, 136 | 9, 62 | 1, 6 | 10, 75 | 4, 18 |
//! | the type 41 loop (lines 1590 to 1609): d nodes of the type 41, prunes | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 3, 0 | 0, 0 | 0, 0 | 0, 0 |
//! | `free_stage` (0x85de10, line 1610): calls, body runs | 2, 0 | 2, 0 | 4, 2 | 17, 13 | 14, 9 | 1, 1 | 20, 10 | 17, 4 |
//! | the same: `set_end_classes`, `order_fn` | 0, 0 | 0, 0 | 0, 0 | 10, 0 | 21, 5 | 2, 1 | 52, 36 | 1, 0 |
//! | the same: root writes with the root lock (0x85c9ab), roots that change | 0, 0 | 0, 0 | 2, 0 | 107, 0 | 61, 1 | 6, 1 | 99, 0 | 14, 0 |
//! | each of the ten rules of the lines 1612 to 1633: calls, changes | 2, 0 | 2, 0 | 4, 0 | 17, 0 | 14, 0 | 1, 0 | 20, 0 | 17, 0 |
//! | each rule of the lines 2278 to 2307, except the two below: calls, changes | 2, 0 | 2, 0 | 4, 0 | 17, 0 | 14, 0 | 1, 0 | 20, 0 | 17, 0 |
//! | `DCM2_restore_passive_in_set` (line 2285) and `reset_move_transforms` (line 2307): calls | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
//! | the loop of the line 2298 (+296 bit 1 of a d node of `dimension_list`): d nodes, slot 29 calls | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 0, 0 | 0, 0 |
//!
//! The ten rules of the lines 1612 to 1633 are `DCM2_process_equal_distance_half_spaces` (0x465020),
//! `DCM2_prune_patterned_rigid_sets(.., 0, 1)` (0x7ef420), `DCM2_equal_distances_from_rigid_dimensions(.., 1, null,
//! null)` (0x8b9040), `DCM2_constraints_implied_by_circle_normals` (0xa13c70) and `_tangents` (0xa14450) with a null
//! list, `DCM2_prune_complex_equal_distance_consistencies` (0x8c96c0), `DCM2_prune_complex_symmetry_cases` (0xa727e0),
//! `DCM2_prune_complex_pattern_cases` (0x7ece20), `DCM2_prune_identical_patterns` (0x7ec710), and
//! `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90). The rules of the lines 2278 to 2307 are
//! `mark_not_resolvable_dimensions` (0x85ee70), `mark_not_resolvable_parallelograms` (0x85f230),
//! `mark_unresolvable_conic_constraints` (0x30dc70), `DCM2_prune_rigid_r_nodes` (0xa109f0),
//! `DCM2_restore_rigid_dimensions_from_equal_distances` (0x8a21e0), `tidy_sets_drag_construct` (0x437ce0),
//! `DCM2_constraint_loop_list::tidy_equal_distances` (0x31a1b0), and `modify_type_classes` (0xb32240), which only
//! reads the type classes and whose result the caller does not read. These rules have no port: each call gives no
//! change, and their bodies are not measured one by one. Only the case 2 of `DCM2_mark_miscellaneous_unresolvable`
//! has a port ([`System::mark_miscellaneous_unresolvable`]). The state test (`tests/state.rs` of `dcm-oracle`) also shows
//! no difference of the flags, the statuses, or the creation numbers after these steps.
//!
//! The handler has a port (the module `pp_alignment`). The type 41 loop has none: it prunes a symmetry star only if
//! its two star geometries are offset nodes, which the port does not have.
//!
//! `DCM2_prune_identical_pins` (0x847510, line 696) has a guard for the pins of the PATTERNED and of the
//! EQUAL_RELATIVE_TRANSFORM constraints, and a port of the start values of the circular patterns.
//!
//! ## The rules of the lines 1283 to 2308 (task C.1gk)
//!
//! Measured with `gdb` on the original, on the generated profiles of `dcm-cases-40k`: a breakpoint on each function
//! that changes the graph, enabled from the entry to the `retn` of `prune_overconstrained` (0x6468a4). At each hit,
//! the walk of the frames gives the return address of the call site of the rule in `prune_overconstrained` and the
//! function that the rule called. The functions are the node counter (`DCM2_io_handled`, 0x663950), `prune` of
//! `DCM2_d_node`, `DCM2_star_d_node`, `DCM2_v_node`, `DCM2_r_node`, `DCM2_e_node`, and `DCM2_curve_length_d_node`,
//! `prune_without_t_nodes`, `passify` of `DCM2_h_node`, `DCM2_ap_node`, and `DCM2_hr_node`, `make_passive` of
//! `DCM2_d_node`, `DCM2_r_node`, and `DCM2_d_node_list`, `set_status` of `DCM2_s_node`, `DCM2_d_node`,
//! `DCM2_g_node`, `DCM2_r_node`, and `DCM2_s_node_list`, `erase` of `DCM2_node`, `DCM2_d_node`, `DCM2_g_node`,
//! `DCM2_r_node`, `DCM2_e_node`, `DCM2_v_node`, and `DCM2_h_node`, `DCM2_bond_data::set_root`, the three
//! `DCM2_d_node::set_circle_root` functions, and the merges of the type classes, the internal freedom classes, and
//! the direction alignment classes. The CAD profile has 39,996 models and the COMSOL profile 40,000 models (all
//! measured). The `wide` profile has 19,998 models, and the measure stopped after 10,222 of them. A cell gives the
//! count of the models with a change in the rule, and the measured seeds. In the COMSOL models from the seed 7181
//! and in the `wide` models, the breakpoints are off in the ported calls of the lines 1570, 1571, 1610, and 2248 to
//! 2251 ("off" in the table). The effect files are `/tmp/dcmgen-prr/eff-*.tsv` of task C.1gk.
//!
//! The states: "port" (the module or the function of the port), "none" (no change in the measure, thus the port
//! has no port of the rule), "guard" (a named panic where the rule acts, in the module `prune_late_guards`), and
//! "open" (the rule acts in the measure, and the port has no port and no guard of its own: refer to the end of this
//! section). The abort tests between the rules have a port (the module `prune`).
//!
//! | Line | Rule | CAD | COMSOL | `wide` (10,222) | State |
//! |---|---|---|---|---|---|
//! | 1283 | `DCM2_constraints_implied_by_equal_distances` (0x8d03c0) | 167 | 261 | 33 | port of `imply_ed_constraints_case_1`, `_23`, and `imply_midpoints_from_equal_distances`, open for the other cases (refer to the table of the module `equal_distance_implied`) |
//! | 1292 | `DCM2_imply_redundant_tangents_to_profile` (0x8baba0) | 0 | 0 | 0 | none |
//! | 1295 | `DCM2_constraints_implied_by_equal_radii` (0x8db5f0) | 5: 1054, 9280, 13921, 20783, 39458 | 2: 21163, 37337 | 3: 2690, 3070, 9207 | port of the case 3 (task C.1ih), guard of the case 2 |
//! | 1305 | `DCM2_add_implied_symmetries` (0xa08c10) | 0 | 0 | 0 | none |
//! | 1314 | `DCM2_constraints_implied_by_offsets` (0xa1eb30) | 0 | 0 | 0 | port |
//! | 1325 | `DCM2_imply_fixed_al_tan(.., 0)` (0xa12ef0) | 0 | 0 | 0 | none |
//! | 1331 | `DCM2_prune_offset_equal_distances` (0x8e2110) | 0 | 0 | 0 | port |
//! | 1340 | `DCM2_imply_spline_interp_point_constraints` (0x9a8550) | 0 | 0 | 0 | none |
//! | 1348 | `DCM2_constraints_implied_by_zero_radius_circles` (0xa0d600) | 1: 13921 | 0 | 0 | port (the module `zero_radius_circles`, task C.1iz) |
//! | 1361 | `DCM2_equal_distances_from_rigid_dimensions(.., 0, ..)` (0x8b9040), without the byte +19 | 0 | 0 | 0 | none |
//! | 1368, 1501 | `DCM2_merge_equal_distance` (0x8b6a80) | 0 | 0 | 0 | port (`System::merge_equal_distance` of the module `equal_merge`, task C.1lz) |
//! | 1378 | `DCM2_constraints_implied_by_circle_normals` (0xa13c70) | 0 | 0 | 0 | none |
//! | 1390 | `DCM2_constraints_implied_by_circle_tangents` (0xa14450) | 0 | 0 | 0 | none |
//! | 1402 | `DCM2_constraints_implied_by_parametric_tangents` (0xa1ca00) | 0 | 0 | 0 | none |
//! | 1414 | `DCM2_imply_rt` (0x94ece0) | 0 | 0 | 0 | none |
//! | 1425 | `DCM2_imply_equal_radius_pattern_diamonds` (0x7d85a0) | 0 | 0 | 0 | port |
//! | 1434, 1802 | `DCM2_imply_and_prune_conic_control_constraints` (0x3146b0) | 0 | 0 | 0 | port (the module `graph_rules::conic_controls`, task C.1mf; it acts in the `matrix` profile: refer to its row in the first tables) |
//! | 1445, 2017 | `DCM2_imply_from_rigid_sets` (0xa16630) | 0 | 0 | 0 | none |
//! | 1456 | `DCM2_imply_ert_angles` (0x94ed10) | 0 | 0 | 0 | none |
//! | 1467 | `DCM2_imply_more_from_t_nodes` (0xb0f300) | 0 | 0 | 0 | none |
//! | 1477, 2106 | `DCM2_add_offset_equal_parameters` (0x46b680) | 0 | 0 | 0 | port |
//! | 1488 | `DCM2_imply_zero_radii` (0xa1ef80) | 1: 13921 (`add_zero_radius_constraint`) | 0 | 0 | guard (`guard_imply_zero_radii`) |
//! | 1498 | `DCM2_imply_half_hotdogs` (0xa0e6c0) | 1: 31895 (the EQUAL_RADIUS of 0xa0f763) | 1: 14899 | 0 | port (the module `half_hotdogs`, with a stop at the TANGENT make, task C.1iz), guard (`guard_imply_half_hotdogs`) where the types tables are not complete |
//! | 1513, 1985 | `DCM2_separate_rigid_splines` (0x93c250) | 0 | 0 | 0 | none |
//! | 1568, 2304 | `modify_type_classes` (0xb32240) | 0 | 0 | 0 | none (reads only) |
//! | 1570, 1571 | `erase_empty_classes` of the types tables and of the direction alignment table | 35,225 and 27,302 | 6,165 and 2,121 | off | port |
//! | 1577 | `DCM2_prune_identical(.., true)` (0xa405e0) | 0 | 0 | 0 | port (`graph_rules::prune_identical`) |
//! | 1578 | `DCM2_prune_rigid_radii` (0xa19930) | 0 | 0 | 0 | none |
//! | 1579 | `DCM2_occ_circle_radius_distances(.., 0)` (0xa10d50) | 0 | 0 | 0 | guard (`guard_occ_circle_radius_distances`) |
//! | 1610 | `DCM2_pp_alignment_handler::free_stage` (0x85de10) | 16,632 | 1,423 | off | port (`pp_alignment`) |
//! | 1612 to 1632 | the nine rules of the table of the lines 1612 to 1633 above | 1: 13921 (line 1619) | 0 | 0 | none, and a port of the first part of the line 1619 (`circle_tangents_null_list`, task C.1iz) |
//! | 1633 | `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90) | 198: 191 in the case 2, 6 in the case 12 (5324, 6584, 6825, 10051, 12134, 33468), 1 in the case 6 (38800) | 0 | 41: 13 in the case 3, 28 in the case 2 | port of the cases 2, 3, 6, and 12 and of the parallel lines case; the other cases do not act in the measure |
//! | 1637, 1644, 1648, 1652 | the directed distances, the relative transforms, the bonds between offsets, the splits | 0 | 0 | 5 (line 1637) | port |
//! | 1656 | `DCM2_prune_symmetric_circles` (0xa6e820) | 0 | 0 | 0 | none |
//! | 1660 | `DCM2_process_ellipse_cardinal_points` (0x454620) | 0 | 0 | 0 (the measure stopped before the seed 15345, which prunes a COINCIDENT here) | port (`graph_rules::ellipse_cardinal`) |
//! | 1664 | `DCM2_imply_fixed_al_tan(.., 1)` (0xa12ef0) | 0 | 0 | 0 | none |
//! | 1668 to 1675 | `prune_circular_conic_constraints` (0x314630), `prune_interpolation_conditions1` (0x625de0), `prune_fixed_pnode_misc` (0xa20840), `prune_tangent_circle_and_ellipse_cases` (0xa44f30), `prune_priority_offset_cases` (0x8c92a0) | 0 | 0 | 0 | none |
//! | 1676, 1682, 1683, 1691 | the circle cases, the equal distance consistencies, the perpendiculars, the offset equal distances | 11, 144, 0, 0 | 6, 232, 0, 0 | 2,188, 26, 0, 0 | port |
//! | 1695 to 1721 | `prune_equal_radii_consistencies` (0x8db410), `prune_excess_tangents` (0x9e93a0), `prune_excess_coincidents` (0x9e9ca0), `prune_singular_tangents` (0x9e3890), `prune_patterned_erts` (0x7e1b60), `prune_overconstrained_lines` (0x9e8a80) | 0 | 0 | 0 | none |
//! | 1760 | `DCM2_prune_parallel_profiles` (0xa30f00), with the class buckets | 0 | 0 | 0 | none, the buckets have a port |
//! | 1793, 1794 | `DCM2_prune_rigid_spline_teds` (0xb0b280), `DCM2_prune_t_values` (0xb0d120) | 0 | 0 | 0 | none |
//! | 1801 | `DCM2_imply_spline_control_constraints(.., 1)` (0x9ab940) | 8,276 | 0 | 3,618 | port |
//! | 1811 to 1830 | `pre_process_symmetry_loops` (0xa9a430), `prune_symmetric_cpatterns` (0x7dd210), `prune_symmetries_between_patterned` (0xa75760) | 0 | 0 | 0 | none |
//! | 1839 | `DCM2_prune_symmetry_cases` (0xa78760) | 20 (19 in `equal_distance_coincident_points_`, 1: 29103 in `prune_midpoint_case_5` of `midpoint_occs`) | 30 (`equal_distance_coincident_points_`) | 5 (the same) | port of `equal_distance_coincident_points_` (`graph_rules::symmetry_cases`), guard of `prune_midpoint_case_5` |
//! | 1850 | `DCM2_prune_miscellaneous_over_rigid` (0x76c780) | 0 | 0 | 0 | none |
//! | 1851, 1852, 1863 | `rt_spider`, `prune_implied_by_pin`, `prune_implied_by_symmetry` | 0, 8,868, 1,302 | 0, 0, 1,714 | 0, 1,663, 256 | port |
//! | 1876 | `DCM2_prune_symmetry_implied_by_pattern` (0x7fb140) | 3: 18586, 23365, 39487 (`DCM2_bond_restorer::process`) | 0 | 0 | port of the bond restorer (`symmetry_implied_by_pattern_restorer`); the cases of the pattern trees do not act |
//! | 1885 to 1911 | `prune_symmetry_loops` (0xa9d470), `prune_symmetry_fans` (0xa9ab80), `prune_set_symmetry_cases` (0xa67ec0), `prune_implied_concentric_circles` (0xa36eb0), `prune_tangents_extra` (0xa19ae0) | 0 | 0 | 0 | port of `prune_symmetry_fans` (`graph_rules::symmetry_fans`, slot 267 in CAD 12848 and 23573), none for the others |
//! | 1915, 1923, 1931, 1937 | the part symmetries, the fixed rt nodes, `pattern_implies_coincident`, the part pins | 1: 39645 (line 1915) | 0 | 0 | port |
//! | 1927 | `DCM2_prune_rt` (0x94e6d0) | 0 | 0 | 0 | none |
//! | 1945 to 1965 | `prune_pins_between_sets` (0x84bb80), `prune_constraints_to_pseudo_fixed_lines` (0x9eb830), `prune_rigid` (0x938170), `prune_hotdogs` (0xa0e5c0), `prune_fixed_spline_parallels` (0xa12480) | 0 | 0 | 0 | port of the walk of `prune_hotdogs` (module `rigid_hotdogs`: its measures read the geometries with no cache), with a named stop where it acts; none for the others |
//! | 1971, 1995, 2036 | `prune_equivalent` after a `true` of the line 1965, 1989, or 2030 | 0 | 0 | 0 | none |
//! | 1981 | `DCM2_prune_spline_and_conic_coi` (0xa07620) | 0 | 0 | 0 | none |
//! | 1989, 2005, 2009, 2013, 2030 | `process_non_rigid_sets` (0x738130), `prune_non_rigid_sets` (0x73ba80), `prune_conic_constraint_cases` (0x30f300), `process_scalable_sets(.., 0)` (0x93d270), `process_rigid_sets` (0x9383d0) | 0 | 0 | 0 | none |
//! | 2026 | `DCM2_prune_constrained_to_fixed` (0x4fc030) | 168 | 195 | 423 | port (`constrained_to_fixed`) |
//! | 2046 | `DCM2_prune_set_parallels` (0x4eae00) | 0 | 0 | 0 | port (`set_parallels`): it acts only with a set in the unknown list |
//! | 2054 | `DCM2_prune_sym_fixed_occ` (0xa96b70) | 1: 7725 (`prune_occ_to_fixed_3`) | 0 | 0 | guard |
//! | 2058 | `DCM2_prune_rigid_dimensions` (0x4fad80), without the byte +19 | 0 | 0 | 0 | guard of the point branch of the third loop (`guard_prune_rigid_dimensions`, the `matrix` seed 1763) |
//! | 2060, 2062 | `prune_scal_spline_tan` (0xa07990), `prune_spline_cp_dep_symmetries` (0xa66390) | 0 | 0 | 0 | none |
//! | 2071, 2075 | `prune_between_parametric_bonds` (0x6332a0) | 0, 6,430 | 0, 0 | 405, 1,708 | port |
//! | 2079 to 2091 | `prune_over_rigid_ts` (0xb0b020), `prune_parametric_tangents` (0xa188c0), `prune_tangent_cases` (0x8e93e0), `prune_equal_directions` (0xa0df00) | 0 | 0 | 0 | none |
//! | 2095 to 2127 | the p node rules (`p_node_rules_at_prune_end`) | 0 | 0 | 1,901 (`DCM2_process_equal_parameters`, line 2115) | port |
//! | 2132 | `DCM2_simplify_patterned_configuration` (0x7d3970) | 0 | 0 | 0 | none |
//! | 2136 | `DCM2_transfer_patt_dist_to_val` (0x7fc970) | 49 | 0 | 5 | port (`patterns::transfer`) |
//! | 2140 to 2164 | `prune_simple_concentric_patterns` (0x7d7960), `concentric_pins` (0x847d10), `patterned_eq_dist` (0x7e6080), `prune_between_set_members_bonds` (0x73a9a0), `mark_singular_geometries` (0x750fa0), `prune_interpolation_conditions2` (0x6261b0), `imply_spline_interp_point_constraints(.., null)` (0x9a8550) | 0 | 0 | 0 | none |
//! | 2168 | `DCM2_process_equal_para_fixed_norm` (0x46c510) | 0 | 0 | 0 | port |
//! | 2172 to 2189 | `prune_implied_by_midstars` (0x6ec550), `prune_patterned_symmetries` (0x80abf0), `prune_patterned_rigid_sets(.., 1, 0)` (0x7ef420), `prune_patterned_rigid_sets_general` (0x8082f0), `prune_offset_t_nodes` (0xb13260), `prune_from_zero_radii` (0xa0d0e0) | 0 | 0 | 0 | none |
//! | 2193 to 2240 | the loops of the regenerated parametrics, the `dependee` d nodes, and `mark_not_resolvable_degenerate_conic` (0x30dc80) | 0 | 0 | 0 | none |
//! | 2226 | `DCM2_mark_not_resolvable_offsets` (0x76ac50) | 0 | 0 | 0 | port |
//! | 2246 to 2255 | `post_process_bf_bonds`, the moves of "d_fixed_eq" and "d_fixed_ne", `DCM2_internal_freedom_list::prune` | 5,081 and 39,964 | 0 and 7,181 | 8,787 and off | port |
//! | 2249 | `process_bf_ted_constraints` (0xb148c0) | 0 | 0 | 0 | none (t nodes only) |
//! | 2258 to 2274 | `process_defined_classes(3, ..)` (0x4bb430) and `DCM2_prune_excess_angle_constraints` (0xaed060) | 0 | 0 | 0 | none |
//! | 2276 to 2308 | the rules of the table of the lines 2278 to 2307 above, and [`System::equal_sizes_at_prune_end`] | 56 and 19 | 175 and 45 | 4 and 1 | port of `mark_unresolvable_equal_distances` and `mark_not_resolvable_parallelograms`, none for the others |
//!
//! The measure of task C.1gs:
//!
//! - `DCM2_constraints_implied_by_circle_tangents` with a null list (line 1619) acts only in the CAD seed 13921 (the
//!   prune at 0xa14b4e, 26 times), and `prune_midpoint_case_5` (0xa58a60) of `midpoint_occs` (line 1839) only in the
//!   CAD seed 29103. The first has a port (`circle_tangents_null_list` of the module `prune_late_guards`, task C.1iz),
//!   and the second has the guard of the module `graph_rules::symmetry_cases`.
//! - `DCM2_mark_miscellaneous_unresolvable` (line 1633): a breakpoint on each slot 29 call of the function and of its
//!   cases, in the 198 CAD and the 41 `wide` models of the effect files, sees only the cases 2, 3, 6, and 12, which
//!   have a port. The circle cases (`mark_misc_unresolvable_case_4`, `_9`, and the decompiled lines 570 to 1135), the
//!   point cases (lines 1136 to 1725), and `mark_misc_unresolvable_case_8` (the second loop) have no port and do not
//!   act in the measure.
//! - The `wide` profile: the gdb effect script ran on 663 of the 9,776 models after the first 10,222 (the 163 models
//!   that differ on main and 500 other models). No rule with the state "none" acts there. The other call sites with a
//!   change are rules with a port or a guard.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::e_node::EType;
use super::nodes::{DNode, GNode};
use super::type_classes::internal_freedom::RADIUS;
use super::type_classes::{FcState, GComp};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::dimension::flags;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::model::status::NodeStatus;

/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`).
#[cfg(test)]
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// The internal type 42: a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;
/// The internal type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: i32 = 40;
/// The index of the types table of the scalars (the mask 0x40000): the list +152 of `DCM2_types_tables`.
const SCALAR_TABLE: usize = 17;
/// The index of the types table of the circles (the mask 514): the list +40 of `DCM2_types_tables`.
const CIRCLE_TABLE: usize = 3;
/// The bit 1 of d node +296: a d node between two fixed geometries, with its own slot 58.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 0 of d node +296: an identity d node.
const D_IDENTITY: u32 = 1;
/// The node status `NOT_RESOLVABLE` (2) of slot 29.
const NOT_RESOLVABLE: i32 = 2;

impl<F: Application> System<F> {
    /// The d nodes of `dimension_list` and then of `system_dimension_list` of `p`, each list from its head. O(d).
    pub(crate) fn prune_d_nodes(&self, p: Id<Partition>) -> Vec<Id<DNode>> {
        let q = &self.partitions[p];
        [q.dimensions, q.system_dimensions]
            .into_iter()
            .flat_map(|list| nodes_of(&self.d_nodes, &self.d_lists, list))
            .collect()
    }

    /// `DCM2_prune_identical_parameter_equations(system)` (0xb0bb50, decompiled line 614 of `prune_overconstrained`).
    /// O(e·t + c·m) for e e nodes with t terms each and c scalar classes with m members each.
    ///
    /// The original walks the classes of the scalar types table (the list +152 of the active types tables). For each
    /// class with members and with no contradiction, it walks the cf list (+344) of each member. A cf node with a
    /// coefficient (+72) goes to `DCM2_cf_node::rigid` (0x2d5620, the coefficient +32 is null) and to
    /// `DCM2_cf_node::unity_coefficient_value` (0x2d54d0). These two read no callback for a rigid coefficient. Then the
    /// e node of the cf node (slot 69) must be a `DCM_RIGID_LINEAR_EQUATION` (equation +16 is 3) with two terms (+240,
    /// +1040). Only such an e node can get the prune with the status 14 (slot 58 of the e node, 0x458580): the second
    /// of two rigid equations between the same two classes with the same value.
    ///
    /// The cf node of the d node of a dimension variable has no coefficient (the constructor 0x2d52e0 writes 0 at +72).
    /// Thus only the terms of e nodes go to the tests. `add_e` of the port stops for a rigid linear equation (task
    /// B.2), thus the rule cannot act in the port, and it reads the classes only if such an e node exists. Measured
    /// with `gdb`: `x2_comsol_polygon` and `x2_comsol_fillet` get to `DCM2_cf_node::rigid` 4 and 9 times, and no e node
    /// gets the prune. `x2_comsol_mirror` and `x2_comsol_params` have scalar classes with members and no cf node with
    /// a coefficient.
    ///
    /// # Panics
    ///
    /// For a member of a scalar class with a term of a rigid linear equation: task B.2.
    pub(crate) fn prune_identical_parameter_equations(&self, p: Id<Partition>) {
        let rigid: HashSet<Id<GNode>> = (self.e_nodes.iter())
            .filter(|(_, e)| e.equation.kind == EType::RIGID_LINEAR)
            .flat_map(|(_, e)| e.terms.iter().map(|t| t.variable))
            .collect();
        if rigid.is_empty() {
            return;
        }
        let tt = self.active_tt(p);
        for c in self.type_classes.classes_of(p, tt, SCALAR_TABLE) {
            let class = self.type_classes.class(c);
            if class.members.is_empty() || class.includes_contradiction() {
                continue;
            }
            assert!(
                class.members.iter().all(|g| !rigid.contains(g)),
                "DCM2_prune_identical_parameter_equations (0xb0bb50) for a rigid linear equation of a scalar class \
                 comes with task B.2"
            );
        }
    }

    /// The guard of the two calls `DCM2_process_zero_distance_rigid(globals, list, system_dimension_list)` (0xa0dd50,
    /// decompiled lines 578 and 584 of `prune_overconstrained`): first on `dimension_list`, then on
    /// `system_dimension_list`. O(d).
    ///
    /// The rule reads each d node of the list that is not passive (slot 106: not the two bonds passive), with the
    /// rigidity bit (+232 bit 0), the type DISTANCE, and |slot 95| less than the linear resolution (manager globals
    /// +88). For such a d node, it makes the d node passive (slot 58) or makes an implied constraint
    /// (`imply_from_zero_distance_rigid`).
    ///
    /// # Panics
    ///
    /// For such a d node: task B.4.
    pub(crate) fn guard_process_zero_distance_rigid(&self, p: Id<Partition>) {
        let linear = self.globals.resolutions.linear;
        for d in self.prune_d_nodes(p) {
            let node = &self.d_nodes[d];
            let passive = node.bonds.iter().all(|&h| self.bonds[h].passive);
            assert!(
                passive || !node.rigid || node.kind != ConstraintKind::DISTANCE || self.solved_value(d).abs() >= linear,
                "DCM2_process_zero_distance_rigid (0xa0dd50) for a rigid DISTANCE with the value 0 comes with task B.4"
            );
        }
    }

    /// `DCM2_prune_reflexive(dimension_list, system_dimension_list)` (0xa2e4c0, decompiled line 589 of
    /// `prune_overconstrained`). O(d).
    ///
    /// The rule calls the static `prune_reflexive` (0xa297c0) on each d node with an active first bond (+120, +52),
    /// in `dimension_list` and then in `system_dimension_list`. The ends of the first bond and of its pair bond (or
    /// the star partner of slot 277 for a star d node) have the identity classes (+144) c1 and c2. With c1 more than
    /// 0 and c1 equal to c2, the rule acts:
    ///
    /// - A TANGENT (7) or an EQUAL_RADIUS (12): `prune(15)` (slot 58, 0xa29908), refer to
    ///   [`Self::prune_reflexive_d`].
    /// - A star d node of a symmetry star (40): the rules of a geometry that is symmetric to itself
    ///   ([`Self::prune_reflexive_symmetry`]).
    /// - A star d node of a pattern star (42): `DCM2_pattern_node::collapse` for a linear pattern.
    ///
    /// The act of the type 40 adds a COINCIDENT at the head of `system_dimension_list`. The walk of the original reads
    /// it only if the act occurs in the walk of `dimension_list`, and the static function does nothing for a
    /// COINCIDENT. Thus the walk of one copy of the two lists is correct. The port stops at the acts of the type 42.
    ///
    /// Measured with `gdb` in the 42 generated models (size 30) of `DCM2_prune_implied_identical_circles`: 208 acts in
    /// 26 models (20 CAD and 6 COMSOL, for example 5 in `cad_1227_30`), each on an EQUAL_RADIUS between two circles
    /// (the type 2) of one identity class. These are the 26 models of path 1 of that rule, and its IDENTICAL puts the
    /// two circles of an EQUAL_RADIUS into one class. The class of each d node is `DCM2_d_node`, slot 58 is 0x4145f0,
    /// +288 is null, +296 is 0, the two bonds are active, and they have no t node (+80). TANGENT d nodes get to the
    /// rule in 7 models and star d nodes of the types 40 and 42 in 6 models, but none of them gets to its act.
    ///
    /// # Panics
    ///
    /// For an act on a star d node of a pattern (task B.4), and as [`Self::prune_reflexive_d`] and
    /// [`Self::prune_reflexive_symmetry`].
    pub(crate) fn prune_reflexive(&mut self, p: Id<Partition>) {
        for d in self.prune_d_nodes(p) {
            let node = &self.d_nodes[d];
            let first_bond = node.bonds[0];
            if self.bonds[first_bond].passive {
                continue;
            }
            let first = self.bonds[first_bond].g_node;
            let kind = node.kind;
            let second = match kind.0 {
                7 | 12 => {
                    let pair = self.bonds[first_bond]
                        .pair
                        .expect("a bond of a d node has a pair (+64)");
                    Some(self.bonds[pair].g_node)
                }
                SYMMETRY_STAR_D | PATTERN_STAR_D => self
                    .symmetry_star_of_d(d)
                    .or_else(|| self.pattern_star_of_d(d))
                    .and_then(|star| self.star_partner_of(star, first)),
                _ => None,
            };
            let class = self.g_nodes[first].identity_class;
            let reflexive = second.is_some_and(|g| class > 0 && self.g_nodes[g].identity_class == class);
            if !reflexive {
                continue;
            }
            match kind.0 {
                7 | 12 => self.prune_reflexive_d(d),
                SYMMETRY_STAR_D => self.prune_reflexive_symmetry(p, d, first),
                _ => panic!(
                    "DCM2_prune_reflexive (0xa2e4c0) for a d node of the type {} between two geometries of one \
                     identity class comes with task B.4",
                    kind.0
                ),
            }
        }
    }

    /// The type 40 path of the static `prune_reflexive(d, system_dimension_list)` (0xa297c0) for the symmetry star d
    /// node `d` whose first end G is symmetric to a geometry of its own identity class: G is symmetric to itself about
    /// the axis X (slot 287). O(b) in the bonds of the nodes.
    ///
    /// - A point G: `prune(15)` of `d` (slot 58, [`Self::prune_symmetry_star_d_with`]). Then, if G is not symmetric
    ///   to itself about X (slot 261 with `false`, [`Self::self_symmetric_with`]) and
    ///   `allowed_implication(X, G)` is `true`, the COINCIDENT of X and G.
    /// - A circle (the type 2 or 12): Q is `a_concentric_point(G, list, false, null)` (0x5ffdc0,
    ///   [`Self::a_concentric_point`]). `prune(15)` of `d`, then the COINCIDENT of X and Q if Q is not symmetric to
    ///   itself about X.
    /// - An ellipse (the type 3): the COINCIDENT of X and the concentric point Q, if Q is not symmetric to itself about
    ///   X. The original does not prune `d`.
    /// - Each other type: no act.
    ///
    /// The COINCIDENT is `make_constraint(X, Q, COINCIDENT, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0): slot 210 of the initialise updates the type classes, then `prune_identity_class`.
    ///
    /// # Panics
    ///
    /// For the loop "prune_reflexive" of a circle with `collect_constraint_loops(2)`: task B.4.
    fn prune_reflexive_symmetry(&mut self, p: Id<Partition>, d: Id<DNode>, first: Id<GNode>) {
        let star = self
            .symmetry_star_of_d(d)
            .expect("a d node of the type 40 is a star d node of a symmetry star");
        let axis = self.star_third_node(star);
        let list = self.partitions[p].system_dimensions;
        let concentric = |s: &mut Self| s.a_concentric_point(first, list);
        let target = match self.geometry(first).kind.0 {
            0 => {
                self.prune_symmetry_star_d_with(d, NodeStatus::Redundant);
                (!self.self_symmetric_with(first, axis, false) && self.allowed_implication(axis, first))
                    .then_some(first)
            }
            2 | 12 => {
                assert!(
                    !self.collect_constraint_loops(p, 2),
                    "the loop \"prune_reflexive\" of prune_reflexive (0xa297c0) comes with task B.4"
                );
                let q = concentric(self);
                self.prune_symmetry_star_d_with(d, NodeStatus::Redundant);
                (!self.self_symmetric_with(q, axis, false)).then_some(q)
            }
            3 => {
                let q = concentric(self);
                (!self.self_symmetric_with(q, axis, false)).then_some(q)
            }
            _ => None,
        };
        if let Some(q) = target {
            let made = self.make_unpruned_constraint(axis, q, ConstraintKind::COINCIDENT, list);
            self.update_type_classes_of_new_d(p, made);
            self.prune_new_identity(axis, q, made);
        }
    }

    /// Slot 58 of a reflexive EQUAL_RADIUS `d` in `prune_reflexive` (0xa29908): `DCM2_d_node::prune(15)` (0x4145f0).
    /// With no helper object (+288) and no t node at the bonds (+80), that function is `prune_without_t_nodes(15)`
    /// (0x4144f0): the status 15 and two passive bonds. O(1), plus the moves of the bonds.
    ///
    /// # Panics
    ///
    /// For a d node with a helper object, or of a between-fixed list (bit 1 of +296, a d node with its own slot 58):
    /// task B.4.
    fn prune_reflexive_d(&mut self, d: Id<DNode>) {
        let node = &self.d_nodes[d];
        assert!(
            node.equal.is_none() && node.flags & D_BETWEEN_FIXED == 0,
            "DCM2_d_node::prune (0x4145f0) of a reflexive EQUAL_RADIUS with a helper object (+288) or between two \
             fixed geometries in DCM2_prune_reflexive (0xa2e4c0) comes with task B.4"
        );
        let _ = self.prune_without_t_nodes(d, NodeStatus::Redundant);
    }

    /// The guard of `DCM2_occ_circle_radius_distances(system, imply)` (0xa10d50, decompiled line 695 with `imply`
    /// true and line 1579 with `imply` false): the walk of the rule up to its act. O(c·i) for c circle classes with i
    /// items in their centre classes.
    ///
    /// The rule acts only if [`Self::use_type_classes`] is `true`. Then it walks the classes of the circle table (the
    /// index 3) of the active tt from the head. A class that is empty or contradicted is skipped. Then the internal
    /// freedom of the type RADIUS of its first member (`DCM2_type_class::internal_freedom`, 0xb35230) must be fixed
    /// (the state 3) with a radius r, and the linear resolution L (manager globals +88) must not be more than |r|
    /// (`comisd` with `ja`, 0xa10e37). With `imply` false, the freedom must also be `directly_fixed` (0x65fa00). The
    /// centre class (`type_class(512)`, 0xb33f30) must not be contradicted. Then the walk of the bond items of the
    /// centre class from the head: a passive item (+52) stops the walk of this circle. An item whose partner class is
    /// a different class of the mask 512, not contradicted, with a DISTANCE d node (+236 is 0) with no class number,
    /// no variable (+128), and the rigidity bit (+232 bit 0) gives the test |v − r| ≤ L (`comisd` with `ja`,
    /// 0xa11067). After that test, slot 256 of the partner class looks for a constraint, and the rule can make a
    /// COINCIDENT (with `imply`) or prune the d node (without `imply`).
    ///
    /// Measured with `gdb` in the `matrix` sessions of the seeds 457 and 2004: the rule is called, and no circle class
    /// gets to the test of the radius (0xa10e23).
    ///
    /// # Panics
    ///
    /// For a d node that passes the test |v − r| ≤ L: the act comes with task B.4.
    pub(crate) fn guard_occ_circle_radius_distances(&self, p: Id<Partition>, imply: bool) {
        if !self.use_type_classes() {
            return;
        }
        let tt = self.active_tt(p);
        let tc = &self.type_classes;
        let linear = self.globals.resolutions.linear;
        for c in tc.classes_of(p, tt, CIRCLE_TABLE) {
            let class = tc.class(c);
            let Some(&first) = class.members.first() else {
                continue;
            };
            if class.includes_contradiction() {
                continue;
            }
            let Some(f) = self.internal_freedom_of(first, RADIUS, tt) else {
                continue;
            };
            let value = &tc.freedoms[f].value;
            if value.state != FcState::Fixed {
                continue;
            }
            let r = value.values[0];
            if !jbe(linear, r.abs()) || !(imply || self.freedom_directly_fixed(f)) {
                continue;
            }
            let Some(centre) = tc.type_class(first, GComp::POSITION, tt) else {
                continue;
            };
            let centre_class = tc.class(centre);
            if centre_class.includes_contradiction() {
                continue;
            }
            for &t in &centre_class.items {
                let Some(item) = tc.item(t) else {
                    continue;
                };
                if item.passive {
                    break;
                }
                let Some(other) = item.partner.and_then(|q| tc.item(q)).map(|q| q.class) else {
                    continue;
                };
                let other_class = tc.class(other);
                if other_class.kind() != GComp::POSITION || other == centre || other_class.includes_contradiction() {
                    continue;
                }
                let d = self.bonds[item.bond].d_node;
                let node = &self.d_nodes[d];
                if node.kind != ConstraintKind::DISTANCE
                    || self.class_number(d) != 0
                    || self.dimension_variables.contains_key(&d)
                    || !node.rigid
                {
                    continue;
                }
                assert!(
                    !jbe((self.solved_value(d) - r).abs(), linear),
                    "DCM2_occ_circle_radius_distances (0xa10d50) for a rigid DISTANCE at the radius of a fixed circle \
                     comes with task B.4"
                );
            }
        }
    }

    /// The guard of `DCM2_imply_conic_coi(dimension_list, system_dimension_list)` (0xa06300, decompiled line 1073 of
    /// `prune_overconstrained`). O(d).
    ///
    /// The rule walks the dimension list (+104). Each COINCIDENT (the type 6) without the status 14 between two conics
    /// (the geometry type 6) acts: with no valid conic identity (`valid_conic_identity`, 0x40bf70), or with conics
    /// that cross a fixed node or that have a fixed node in common, the two conics, their sets, and the d node get the
    /// status 2. Else the rule makes IDENTICAL d nodes of the control points (`make_constraint` with the type 8 at
    /// 0xa065de and 0xa067ac), or `make_equal_rho` (0x30ddf0) of the two conics. Measured with `callgrind` on the 793
    /// `matrix` scenarios of the seeds 0 thru 799 (task C.1lz): the result is `true` in the seed 471.
    ///
    /// # Panics
    ///
    /// For such a COINCIDENT: the rule comes with task C.1lz.
    pub(crate) fn guard_imply_conic_coi(&self, p: Id<Partition>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions) {
            let node = &self.d_nodes[d];
            if node.kind != ConstraintKind::COINCIDENT || self.d_status(d) == NodeStatus::Pruned as i32 {
                continue;
            }
            assert!(
                node.bonds
                    .iter()
                    .any(|&h| self.geometry(self.bonds[h].g_node).kind != GeometryKind::CONIC),
                "DCM2_imply_conic_coi (0xa06300) for a COINCIDENT of two conics comes with task C.1lz"
            );
        }
    }

    /// `DCM2_prune_identical_pins(unknown_list)` (0x847510, decompiled line 696 of `prune_overconstrained`). O(n·k²)
    /// for n nodes with k pins each, plus the start values of the circular patterns.
    ///
    /// The rule returns at once if the PATTERNED count (+80) and the EQUAL_RELATIVE_TRANSFORM count (+168) are both 1
    /// or less. Else the static `prune_identical_pins(list, flag)` (0x846310) reads each node of the list with the
    /// type bits 0x40F (a point, a line, a circle, an ellipse, or a fixed-radius circle) that has no flag. It flags the
    /// node and its identicals, and puts the active bonds of the types 42 (a pin of a pattern star) and 64
    /// (`EQUAL_RELATIVE_TRANSFORM_END`) on a stack. The partner of a bond is slot 277 of its d node (the other end
    /// of the star). For a bond i whose partner has no class (+144) or a class different from the node, each bond j
    /// after i with a partner of the same class (more than 0) goes to the tests of slot 279, slot 289, slot 294, and
    /// slot 367 (task B.4). These tests can make the d node of j passive (slot 58 with 14), or merge two patterns
    /// (slot 374). Then each circular pattern (17) of the list gets slot 138 and slot 373.
    ///
    /// The guard does not have the flag of the identicals, thus it reads also the nodes that the original does not
    /// read. Measured with `gdb` in `p4_relative_transform` (+168 is 3): the rule puts 4 bonds on the stack, and no
    /// pair goes to slot 279.
    ///
    /// After the static function, the walk of the list from the head gives each circular pattern node (the type 17)
    /// slot 138 (the circular pattern node, which is the node itself) and slot 373 (`initialise_value`, 0x7a3fe0,
    /// [`Self::circular_pattern_initialise_value`]). Measured with `gdb` in the `matrix` session of the seed 18: 75
    /// calls of 0x7a3fe0 from `DCM2_prune_identical_pins` on the one circular pattern node. With these calls, 251 of
    /// the 253 `matrix` sessions that stop here went to other stops, but the solves of the sessions 1799 and 2550 gave
    /// different statuses (tasks C.1nj and C.1nm; in 2550 the original gives the six points of the pattern the
    /// status 9 and the port solves them). Thus the walk stays a named stop. Task C.1np measured the status 9 of
    /// 2550 with a `gdb` watchpoint on the public status (+496) of the point 1: `keep_worse_g_node_status` in
    /// `set_list_output_statuses` of `process_g_node_statuses`, from the second call site of `process_statuses` in
    /// `tidy_up` (0x648826), in the second `re_evaluate` of the session. In 1799 the first difference is the
    /// d status of the NORMAL 26 (8 in the original, 9 in the port).
    ///
    /// # Panics
    ///
    /// For a pair of bonds that goes to slot 279, and for a circular pattern in the list: task B.4.
    pub(crate) fn prune_identical_pins(&self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.patterned <= 1 && data.type_30 <= 1 {
            return;
        }
        self.guard_identical_pin_pairs(p);
        assert!(
            nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
                .iter()
                .all(|&g| self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN),
            "slot 138 and slot 373 of a circular pattern in DCM2_prune_identical_pins (0x847510) come with task B.4"
        );
    }

    /// The guard of the static `prune_identical_pins(list, flag)` (0x846310) in [`Self::prune_identical_pins`].
    /// O(n·k²) for n nodes with k pins each.
    ///
    /// # Panics
    ///
    /// For a pair of bonds that goes to slot 279: task B.4.
    fn guard_identical_pin_pairs(&self, p: Id<Partition>) {
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        for &g in &nodes {
            if self.geometry(g).kind.type_bit() & 0x40F == 0 {
                continue;
            }
            let class = self.g_nodes[g].identity_class;
            let partners: Vec<i32> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .filter(|&h| !self.bonds[h].passive && matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 42 | 64))
                .map(|h| self.identity_class_of_pin_partner(self.bonds[h].d_node, g))
                .collect();
            for (i, &ci) in partners.iter().enumerate() {
                if ci > 0 && ci == class {
                    continue;
                }
                assert!(
                    partners[i + 1..].iter().all(|&cj| cj <= 0 || cj != ci),
                    "DCM2_prune_identical_pins (0x847510) for two pins to one identity class comes with task B.4"
                );
            }
        }
    }

    /// The guard of `DCM2_imply_alignments_from_symmetry_q_classes(unknown_list)` (0x8f3470, decompiled line 1035 of
    /// `prune_overconstrained`). O(n·b) in the lines and their bonds.
    ///
    /// The entry test: the pp counter (global data +172) plus the symmetry counter (+180) is not 0. Then the rule
    /// collects the lines of `unknown_list` and the lines of the member lists of the sets (the type bits 0x4000380).
    /// For each line, the bonds whose d node has the type 41 (`DCM2_hn_is_ax_sym`, 0x8f4f70: the axis bond of a
    /// symmetry star) give their SYMMETRIC d node (the origin of the star). If the first end of that d node is a line
    /// or the type 3, and its dimension data has a specified alignment (+120 bit 0x40), the rule calls
    /// `q_class_collect_cluster` (0x8f28a0), and the q class functions after it can change the graph:
    /// `set_breakable_alignments_from_q_classes` (0x8efca0) gives d nodes to `DCM2_pp_alignment_handler::add_constraint`,
    /// `unresolvable_loops` (0x8ee440) marks d nodes not resolvable, and the rule can make a PERPENDICULAR.
    ///
    /// Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lw): the call of
    /// `q_class_collect_cluster` at 0x8f3a98 runs in 106 scenarios, `add_constraint` (0x8efd51) in 86, and
    /// `set_not_resolvable` (0x8ee4b5) in 17. The guard does not have the flag of the identicals of a line, thus it
    /// can also stop where a line is an identical of a line before it.
    ///
    /// # Panics
    ///
    /// For a line with the axis bond of a SYMMETRIC with a specified alignment: the q classes of the rule come with
    /// task B.4.
    pub(crate) fn guard_imply_alignments_from_symmetry_q_classes(&self, p: Id<Partition>) {
        let counts = self.partitions[p].global_data.alignments;
        if counts.pp.wrapping_add(counts.symmetry) == 0 {
            return;
        }
        let mut lines = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if self.geometry(g).kind == GeometryKind::LINE {
                lines.push(g);
            }
            if self.geometry(g).type_bit & 0x0400_0380 != 0
                && let Some(set) = self.g_nodes[g].app_set.as_ref()
            {
                let members = nodes_of(&self.g_nodes, &self.g_lists, set.members);
                lines.extend(
                    members
                        .into_iter()
                        .filter(|&m| self.geometry(m).kind == GeometryKind::LINE),
                );
            }
        }
        for g in lines {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind.0 != 41 {
                    continue;
                }
                let Some(star) = self.star_of_d(d).and_then(|s| self.g_nodes[s].star.as_ref()) else {
                    continue;
                };
                let symmetric = star.origin;
                let first = self.bonds[self.d_nodes[symmetric].bonds[0]].g_node;
                assert!(
                    self.geometry(first).kind.0 & !2 != 1
                        || self.d_nodes[symmetric].data.flags & flags::ALIGNMENT_SPECIFIED == 0,
                    "the q classes of DCM2_imply_alignments_from_symmetry_q_classes (0x8f3470) for the axis of a \
                     SYMMETRIC of lines with a specified alignment come with task B.4"
                );
            }
        }
    }

    /// The guard of `DCM2_imply_pattern_misc(unknown_list, system_dimension_list)` (0x7f8160, decompiled line 1049 of
    /// `prune_overconstrained`). O(n + d).
    ///
    /// The entry test: the PATTERNED count (global data +80) is not 0. Then the rule walks `unknown_list`, and makes a
    /// pattern tree for each circular pattern (the type 17) and each linear pattern (the type 16). Measured with
    /// `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799 (task C.1lw): the result is `true` in 33
    /// scenarios, and the only `make_constraint` of the rule that runs is the one at 0x7fa85e (32 scenarios, with
    /// `make_concentric_point` in 3). It is in the circular pattern branch (decompiled lines 1105 thru 1250,
    /// "imply_sym_axes_pat_centre"): a member of the pattern with the bond of a symmetry star (the type 40) whose axis
    /// line goes through the centre of the pattern gets a COINCIDENT of the axis and the centre. The case functions
    /// `imply_pattern_misc_case_4` (0x7c72b0) and `imply_prune_pattern_misc_case_5` (0x7f43d0) run in 260 scenarios.
    ///
    /// The guard reads only the first part of that branch: a circular pattern in `unknown_list`, and a SYMMETRIC d
    /// node with a star and a line axis in the partition.
    ///
    /// # Panics
    ///
    /// For a circular pattern and a SYMMETRIC with a line axis in one partition: the rule comes with task B.4.
    pub(crate) fn guard_imply_pattern_misc(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.patterned == 0 {
            return;
        }
        let pattern = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
            .into_iter()
            .any(|g| self.geometry(g).kind == GeometryKind::CIRCULAR_PATTERN);
        if !pattern {
            return;
        }
        let axis = self.prune_d_nodes(p).into_iter().any(|d| {
            let node = &self.d_nodes[d];
            node.kind == ConstraintKind::SYMMETRIC
                && node.star.is_some()
                && node.extra[0].is_some_and(|a| self.geometry(a).kind == GeometryKind::LINE)
        });
        assert!(
            !axis,
            "DCM2_imply_pattern_misc (0x7f8160) for a circular pattern and the line axis of a SYMMETRIC comes with task \
             B.4"
        );
    }

    /// The identity class (+144) of `DCM2_h_node::star_partner` (0x61dd70, slot 277 of the d node) for the bond of
    /// `d` on `g`: the other end of the pattern star or of the equal relative transform star of `d`. O(1).
    ///
    /// # Panics
    ///
    /// If `d` has no such star, or if `g` is not an end of the star (the original reads a null partner).
    fn identity_class_of_pin_partner(&self, d: Id<DNode>, g: Id<GNode>) -> i32 {
        let partner = self
            .pattern_star_of_d(d)
            .or_else(|| self.ert_star_of_d(d))
            .and_then(|star| self.star_partner_of(star, g))
            .expect("slot 277 of a pin gives the other end of its star");
        self.g_nodes[partner].identity_class
    }

    /// `DCM2_some_preprocessing::mark_not_resolvable_parallelograms()` (0x85f230), after
    /// `mark_unresolvable_equal_distances` at the end of `prune_overconstrained` (decompiled line 2279). O(d²) in
    /// the DISTANCE d nodes of the dimension list, and the cost of the pair test.
    ///
    /// With more than one d node in the dimension list (+104), each pair (a, b) of DISTANCE d nodes (the type 0)
    /// between two points, with a before b in the list from the head, gets the pair test of
    /// `mark_not_resolvable_parallelograms(a, b)` (0x85ee80).
    ///
    /// Measured with `gdb` in the CAD model of the seed 4978: the walk gives the status 2 to two DISTANCE d nodes and
    /// their points app#20, app#24, app#28, and app#18. Thus `not_resolvable` (0xab9bb0) of a subdiagram with these
    /// points is true, and `seek_numerical` makes no partly over-defined node.
    pub fn mark_not_resolvable_parallelograms(&mut self, p: Id<Partition>) {
        let list = nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].dimensions);
        if list.len() <= 1 {
            return;
        }
        let point_distance = |s: &Self, d: Id<DNode>| {
            let node = &s.d_nodes[d];
            node.kind == ConstraintKind::DISTANCE
                && node
                    .bonds
                    .iter()
                    .all(|&h| s.geometry(s.bonds[h].g_node).kind == GeometryKind::POINT)
        };
        for (i, &a) in list.iter().enumerate() {
            if !point_distance(self, a) {
                continue;
            }
            for &b in &list[i + 1..] {
                if point_distance(self, b) {
                    self.mark_not_resolvable_parallelogram(a, b);
                }
            }
        }
    }

    /// The case 2 of `DCM2_mark_miscellaneous_unresolvable(unknown_list, global data)` (0x6b3b90, decompiled lines
    /// 280 to 372, line 1633 of `prune_overconstrained`). O(n · (n + b)) in the nodes and bonds of the walks.
    ///
    /// For each g node of the unknown list (+56) from the head without the flag of the function: the node and its
    /// identicals get the flag (`set_flag_on_identicals(F, null, null, false)`, 0x5efc50). A line (the type 1) with
    /// the fixed state 1 (+140) asks `angle_to_fixed_case_2` (0x6b0560). If the walk gets to a node G that is not
    /// parallel and not perpendicular to the line (`DCM2_g_node::parallel` and `perpendicular` of G, the classes
    /// +148), each ANGLE (the type 1) of the walk, from the top of its stack, with an end of the fixed state more than
    /// 1 gets the status 2 (slot 29), and its two ends get the status 2. `my_set` of an end is null in the port, thus
    /// the test of the same set gives no change.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 2646, 5185, 17677, 4617, 16082, 9165, 11127,
    /// 13055, 18365, and 7496 of the baseline ef4b909b: each status 2 of the function comes from this case (the
    /// return addresses 0x6b4d3a, 0x6b4d4e, and 0x6b4d63). Then `not_resolvable` (0xab9bb0) of a subdiagram with
    /// these nodes is true. The other cases of the function (the lines 373 to 1748: `mark_misc_unresolvable_case_3`,
    /// `find_unres_case_12`, `mark_misc_unresolvable_case_8`, and others) are not read.
    pub fn mark_miscellaneous_unresolvable(&mut self, p: Id<Partition>) {
        let list = nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown);
        let mut flag = HashSet::new();
        for g in list {
            if flag.contains(&g) {
                continue;
            }
            self.ctf_set_flag_on_identicals(g, None, false, &mut flag);
            if self.geometry(g).kind == GeometryKind::POINT {
                self.mark_misc_unresolvable_point(p, g);
                continue;
            }
            if self.geometry(g).kind != GeometryKind::LINE {
                continue;
            }
            if self.g_nodes[g].fixed.0 == 1 {
                self.mark_misc_unresolvable_case_2(g);
            }
            self.mark_misc_unresolvable_case_3(g);
            if self.g_nodes[g].fixed.0 == 0 {
                self.mark_misc_unresolvable_parallel_fixed(g);
            }
            self.mark_misc_unresolvable_case_6(g);
            self.mark_misc_unresolvable_case_12(g);
        }
    }

    /// The decompiled lines 1593 to 1736 of `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90) for the point `g`: a
    /// point on a fixed line and on a fixed circle that do not touch. O(b) in the COINCIDENT bonds of `g` and of its
    /// identicals.
    ///
    /// 1. The type classes must be in use: the manager globals byte +16 (the t nodes) is 0 in the port, thus the
    ///    options 1038100 or 10510 decide ([`Self::use_type_classes`]).
    /// 2. The walk of `store_all_active(g, COINCIDENT)` from the first push. For a partner of the type 1 (a line) whose
    ///    class of its full component (slot 334) has a fixed member M (`DCM2_type_class::fixed_member(false, null,
    ///    NOT_GEOMETRY)`, 0xb33e10: the first member from the head with `global_fixed_state` 0), the line and M are
    ///    kept (a later line replaces them). For a partner of the type 2 (a circle) with a fixed member C of its class:
    ///    with a kept line, the walk stops for the act. Else the circle and C are kept. The walk ends after the last
    ///    bond, or at the first bond after a kept line if a circle is kept.
    /// 3. The act: `DCM2_cir_2d(C, true)` and `DCM2_ray_2d(M, true)` (0x567000: slot 169, then slot 172, thus a part
    ///    child sends `DCM_line_point`, then `DCM_line_direction`). If `|(c − b) × d| − r` (`distance_to_vec`,
    ///    0x567390) is more than L (manager globals +88), `g`, the line, and the circle get the status 2 (slot 29), in
    ///    this sequence.
    ///
    /// Measured with `gdb` in the CAD model of the seed 37633 (size 30): the ray of the fixed part child sends the two
    /// reads at the call 0x6b4f6d.
    ///
    /// # Panics
    ///
    /// If the types tables of the active tt are not complete ([`super::type_classes::TypeClasses::type_class`]), and
    /// for a view that [`GeoView::make_from`] does not have.
    fn mark_misc_unresolvable_point(&mut self, p: Id<Partition>, g: Id<GNode>) {
        use super::type_classes::GComp;
        use super::type_classes::equivalent::{Geo2d, GeoView};
        if !self.use_type_classes() {
            return;
        }
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::COINCIDENT, None, &mut stack);
        let tt = self.active_tt(p);
        let fixed_member = |s: &Self, x: Id<GNode>| {
            let comp = GComp::of_kind(s.geometry(x).kind);
            let class = s.type_classes.type_class(x, comp, tt)?;
            let members = &s.type_classes.class(class).members;
            members.iter().copied().find(|&m| s.global_fixed_state(m) == 0)
        };
        let (mut line, mut circle) = (None, None);
        let mut act = None;
        for h in stack {
            let x = self.other_node(h);
            match self.geometry(x).kind {
                GeometryKind::LINE => {
                    if let Some(m) = fixed_member(self, x) {
                        line = Some((x, m));
                    }
                }
                GeometryKind::CIRCLE => {
                    if let Some(c) = fixed_member(self, x) {
                        if let Some(l) = line {
                            act = Some((l, (x, c)));
                            break;
                        }
                        circle = Some((x, c));
                    }
                }
                _ => {}
            }
            if let (Some(l), Some(c)) = (line, circle) {
                act = Some((l, c));
                break;
            }
        }
        let Some(((line, m), (circle, c))) = act else {
            return;
        };
        let view = self.bond_globals().view;
        let make = |s: &Self, comp: GComp, x: Id<GNode>| {
            GeoView::make_from(comp, &s.bond_geometry(x), &view, s.geometry(x).inverted())
                .unwrap_or_else(|e| panic!("DCM2_mark_miscellaneous_unresolvable (0x6b3b90): {e}"))
        };
        let Geo2d::Cir { centre, radius, .. } = make(self, GComp::CIRCLE, c).geo else {
            unreachable!("the view 514 of a circle is a DCM2_cir_2d");
        };
        let Geo2d::Ray { point, direction } = make(self, GComp::LINE, m).geo else {
            unreachable!("the view 1025 of a line is a DCM2_ray_2d");
        };
        let distance = (centre - point).cross(direction).abs() - radius;
        if distance > self.globals.resolutions.linear {
            for n in [g, line, circle] {
                self.set_node_status(n, NOT_RESOLVABLE);
            }
        }
    }

    /// The decompiled lines 375 to 470 of `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90), for a line `g` with the
    /// fixed state 0 (+140), after the case 3. O(b²) in the COINCIDENT bonds of `g`, of its points, and of their
    /// identicals.
    ///
    /// For each active COINCIDENT of `g` (`store_all_active(6)`, from the top) to a point P, and each active
    /// COINCIDENT of P (from the top) to a line L that is not `g`: if L is parallel to `g` (`DCM2_g_node::parallel`,
    /// the class +148), and the fixed set F of L (`DCM2_g_node::fixed_set`) is not null and not `g`, and the
    /// geometries of `g` and F are parallel (`DCM2_geometries_parallel`, 0x5c00e0) and not coincident
    /// (`DCM2_geometries_coincident`, 0x5c4ab0), then P, F, and `g` get the status 2 (slot 29), in this sequence.
    fn mark_misc_unresolvable_parallel_fixed(&mut self, g: Id<GNode>) {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        for h in self.active_stack(g, ConstraintKind::COINCIDENT) {
            let point = self.other_node(h);
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            for hl in self.active_stack(point, ConstraintKind::COINCIDENT) {
                let line = self.other_node(hl);
                if line == g || self.geometry(line).kind != GeometryKind::LINE || !self.g_parallel(line, g) {
                    continue;
                }
                let Some(fixed) = self.fixed_set_node(line, None).filter(|&f| f != g) else {
                    continue;
                };
                let (a, b) = (self.bond_geometry(g), self.bond_geometry(fixed));
                if !super::failure::rig::geometries_parallel(&a, &b, angular, &view)
                    || self.geometries_coincident(g, fixed)
                {
                    continue;
                }
                for n in [point, fixed, g] {
                    self.set_node_status(n, NOT_RESOLVABLE);
                }
            }
        }
    }

    /// `mark_misc_unresolvable_case_6(g)` (0x6af9e0) of the line `g`. O(b²) in the DISTANCE bonds of `g` and its
    /// identicals.
    ///
    /// Only a line with the fixed state 0 (+140). The DISTANCE bonds of `g` (`store_all_active(0)`) go from the top
    /// of the first stack onto a second stack if the d node is not an internal equal distance, not renormalised (slot
    /// 82), has no variable (`DCM2_v_node::variable_g`), and is not rigid (+232 bit 0). Thus the second stack, from
    /// its top, has the sequence of the pushes of `store_all_active`. Both stacks need more than 1 bond. For each two
    /// bonds of the second stack (i before j) whose other ends P and Q are points without one identity class (+144,
    /// more than 0), the line through P and Q (`line_through_points(Q, null, null, true)`, 0x5f18d0), if it is
    /// parallel to `g` (the class +148), gets the status 2 (slot 29).
    ///
    /// Measured with `gdb` (the effect files of task C.1gk): the case acts in the CAD seed 38800 (size 30).
    fn mark_misc_unresolvable_case_6(&mut self, g: Id<GNode>) {
        if self.g_nodes[g].fixed.0 != 0 {
            return;
        }
        let stack = self.active_stack(g, ConstraintKind::DISTANCE);
        if stack.len() <= 1 {
            return;
        }
        let free: Vec<_> = stack
            .iter()
            .rev()
            .copied()
            .filter(|&h| {
                let d = self.bonds[h].d_node;
                !self.an_internal_equal_distance(d)
                    && !self.d_renormalised(d)
                    && !self.dimension_has_variable(d)
                    && !self.d_nodes[d].rigid
            })
            .collect();
        if free.len() <= 1 {
            return;
        }
        for (i, &hp) in free.iter().enumerate() {
            let p = self.other_node(hp);
            if self.geometry(p).kind != GeometryKind::POINT {
                continue;
            }
            for &hq in &free[i + 1..] {
                let q = self.other_node(hq);
                if self.geometry(q).kind != GeometryKind::POINT || self.same_identity(p, q) {
                    continue;
                }
                if let Some(line) = self.line_through_points(p, q).filter(|&l| self.g_parallel(l, g)) {
                    self.set_node_status(line, NOT_RESOLVABLE);
                }
            }
        }
    }

    /// The case 12 of `DCM2_mark_miscellaneous_unresolvable` (0x6b3b90, decompiled lines 478 to 563) for the line
    /// `g`, after the case 6. O(n + b) in the nodes and bonds of the walk.
    ///
    /// If `g` has a fixed set F (`DCM2_g_node::fixed_set`), [`Self::find_unres_case_12`] walks from F with a new flag
    /// and an empty stack. If the walk gives `true`, F goes onto the stack. If the stack then has more than 2 nodes,
    /// each node of the stack from the top with a fixed state (+140) that is not 0 gets the status 2 (slot 29).
    ///
    /// Measured with `gdb` in the CAD seeds 10051 and 6825 (size 30): the status writes at 0x6b4f17.
    fn mark_misc_unresolvable_case_12(&mut self, g: Id<GNode>) {
        let Some(fixed) = self.fixed_set_node(g, None) else {
            return;
        };
        let (mut flagged, mut stack) = (HashSet::new(), Vec::new());
        if !self.find_unres_case_12(fixed, &mut flagged, &mut stack, false) {
            return;
        }
        stack.push(fixed);
        if stack.len() <= 2 {
            return;
        }
        for &n in stack.iter().rev() {
            if self.g_nodes[n].fixed.0 != 0 {
                self.set_node_status(n, NOT_RESOLVABLE);
            }
        }
    }

    /// `find_unres_case_12(a1, flag, stack, a4)` (0x6b35f0, static): a walk from `a1` through the DISTANCE and
    /// identity bonds to lines, and through a COINCIDENT point to a parallel line. O(n + b) in the nodes and bonds of
    /// the walk.
    ///
    /// `a1` gets the flag. Then for each of the first (active count) bonds of the list +168 of `a1`, from the head,
    /// whose d node is not an internal equal distance and has no variable (+128), with N the node at the other end:
    ///
    /// 1. A DISTANCE (the type 0) that is not rigid (+232 bit 0) to N without the flag sets `a4`. If N is a line, the
    ///    step 3 follows.
    /// 2. Another d node to N without the flag: an identity (+296 bit 0) to a line goes to the step 3. A COINCIDENT
    ///    (the type 6) to a point goes to the step 4.
    /// 3. If N has a fixed state (+140) that is not 0, the walk recurses on N with `a4`, and a result `true` pushes N
    ///    and gives `true`. Else N goes onto the stack, and the result is `true` if `a4` is set.
    /// 4. For each active DISTANCE bond of the point (`store_all_active(0)`, from the top) whose d node is not an
    ///    internal equal distance, has no variable, and is not rigid, to a node M without the flag that is parallel to
    ///    `a1` (`DCM2_g_node::parallel(M, a1)`): if M has a fixed state that is not 0 and the walk from M (with
    ///    `true`) gives `false`, `a4` becomes `true` and the next bond follows. Else M goes onto the stack, and the
    ///    result is `true`. With no such bond, the walk goes to the next bond of `a1`.
    ///
    /// The result is `false` at the end of the list. The recursion budget of the system (+2672, 568 for each level)
    /// is not ported: the slice stays far below its 704 levels.
    fn find_unres_case_12(
        &self,
        a1: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
        mut a4: bool,
    ) -> bool {
        flagged.insert(a1);
        for h in self.active_bonds(a1) {
            let d = self.bonds[h].d_node;
            if self.an_internal_equal_distance(d) || self.dimension_has_variable(d) {
                continue;
            }
            let other = self.other_node(h);
            if flagged.contains(&other) {
                continue;
            }
            let kind = self.geometry(other).kind;
            let node = &self.d_nodes[d];
            let to_line = if node.kind == ConstraintKind::DISTANCE {
                if node.rigid {
                    continue;
                }
                a4 = true;
                kind == GeometryKind::LINE
            } else if node.flags & D_IDENTITY != 0 && kind == GeometryKind::LINE {
                true
            } else if node.kind == ConstraintKind::COINCIDENT && kind == GeometryKind::POINT {
                if let Some(result) = self.find_unres_case_12_point(a1, other, flagged, stack, &mut a4) {
                    return result;
                }
                continue;
            } else {
                continue;
            };
            if !to_line {
                continue;
            }
            if self.g_nodes[other].fixed.0 != 0 {
                if self.find_unres_case_12(other, flagged, stack, a4) {
                    stack.push(other);
                    return true;
                }
            } else {
                stack.push(other);
                if a4 {
                    return true;
                }
            }
        }
        false
    }

    /// The step 4 of [`Self::find_unres_case_12`] for the point `point` at a COINCIDENT of `a1`. The result is `None`
    /// if the walk goes to the next bond of `a1`. O(n + b) in the nodes and bonds of the walk.
    fn find_unres_case_12_point(
        &self,
        a1: Id<GNode>,
        point: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        stack: &mut Vec<Id<GNode>>,
        a4: &mut bool,
    ) -> Option<bool> {
        for h in self.active_stack(point, ConstraintKind::DISTANCE) {
            let d = self.bonds[h].d_node;
            if self.an_internal_equal_distance(d) || self.dimension_has_variable(d) || self.d_nodes[d].rigid {
                continue;
            }
            let m = self.other_node(h);
            if !self.g_parallel(m, a1) || flagged.contains(&m) {
                continue;
            }
            if self.g_nodes[m].fixed.0 != 0 && !self.find_unres_case_12(m, flagged, stack, true) {
                *a4 = true;
                continue;
            }
            stack.push(m);
            return Some(true);
        }
        None
    }

    /// The case 2 of [`Self::mark_miscellaneous_unresolvable`] for the line `g` with the fixed state 1. O(n + b) in
    /// the nodes and bonds of the walk.
    fn mark_misc_unresolvable_case_2(&mut self, g: Id<GNode>) {
        let (mut walked, mut path) = (HashSet::new(), Vec::new());
        let Some(fixed) = self.angle_to_fixed_case_2(g, &mut walked, &mut path) else {
            return;
        };
        if self.g_parallel(fixed, g) || self.g_perpendicular(fixed, g) {
            return;
        }
        for &d in path.iter().rev() {
            if self.d_nodes[d].kind != ConstraintKind::ANGLE {
                continue;
            }
            let ends = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
            if ends.iter().any(|&e| self.g_nodes[e].fixed.0 > 1) {
                self.set_d_status(d, NOT_RESOLVABLE);
                for e in ends {
                    self.set_node_status(e, NOT_RESOLVABLE);
                }
            }
        }
    }

    /// `mark_misc_unresolvable_case_3(g)` (0x6b08b0), which [`Self::mark_miscellaneous_unresolvable`] calls for each
    /// line `g` after the case 2. O(b²) in the DISTANCE bonds of `g` and its identicals.
    ///
    /// The manager globals byte +29 is 0 in the slice, thus the case runs. The stack is `store_all_active(DISTANCE)`
    /// of `g`, read from the top. A d node of the stack can act if it is not an internal equal distance, not
    /// renormalised (slot 82), has no variable (+128), and is not rigid (+232 bit 0). For each such d node D1 at the
    /// index i without the status 2 whose other end is a line L: each such d node D2 at an index more than i whose
    /// other end has the identity class of L (more than 0) gives the status 2 (slot 29) to D1, to D2, and to the two
    /// ends of D1 and of D2, in this sequence. Thus two driving DISTANCE dimensions between the same two lines are
    /// not resolvable. If `collect_constraint_loops(2)` is true, the original also makes a `DCM2_constraint_loop`,
    /// which changes no node.
    ///
    /// Measured with `gdb` (task C.1gp, the effect files of task C.1gk): the case acts in 13 of the first 10,222
    /// models of the generated `wide` profile, for example the seeds 685, 788, and 860.
    fn mark_misc_unresolvable_case_3(&mut self, g: Id<GNode>) {
        let stack = self.active_stack(g, ConstraintKind::DISTANCE);
        let free = |s: &Self, d: Id<DNode>| {
            !s.an_internal_equal_distance(d)
                && !s.d_renormalised(d)
                && !s.dimension_has_variable(d)
                && !s.d_nodes[d].rigid
        };
        for (i, &h1) in stack.iter().enumerate() {
            let d1 = self.bonds[h1].d_node;
            if !free(self, d1) || self.d_status(d1) == NOT_RESOLVABLE {
                continue;
            }
            let line = self.other_node(h1);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            for &h2 in &stack[i + 1..] {
                let d2 = self.bonds[h2].d_node;
                if !free(self, d2) {
                    continue;
                }
                let class = self.g_nodes[self.other_node(h2)].identity_class;
                if class <= 0 || self.g_nodes[line].identity_class != class {
                    continue;
                }
                self.set_d_status(d1, NOT_RESOLVABLE);
                self.set_d_status(d2, NOT_RESOLVABLE);
                for d in [d1, d2] {
                    for e in self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node) {
                        self.set_node_status(e, NOT_RESOLVABLE);
                    }
                }
            }
        }
    }

    /// `angle_to_fixed_case_2(g, F, &nodes, &path)` (0x6b0560): the first node with the fixed state 0 (+140) of a
    /// depth-first walk from `g`, or `None`. `path` holds the d nodes from `g` to that node. O(n + b) in the nodes and
    /// bonds of the walk.
    ///
    /// A node with the fixed state 0 is the result. Else the node gets the flag F (`walked`, the stack `nodes`). For
    /// each active bond of the node from the head: a d node without the status 2 that is an angle (slot 204,
    /// `angle(false)`: the types 1, 4, 5, and 63) or an identity (+296 bit 0) goes to the other end if that end has
    /// no flag and is not a line with the fixed state 1. The d node goes onto `path` for the walk below the end, and
    /// it goes off `path` if the walk gives no result.
    fn angle_to_fixed_case_2(
        &self,
        g: Id<GNode>,
        walked: &mut HashSet<Id<GNode>>,
        path: &mut Vec<Id<DNode>>,
    ) -> Option<Id<GNode>> {
        if self.g_nodes[g].fixed.0 == 0 {
            return Some(g);
        }
        walked.insert(g);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_status(d) == 2 || !(self.d_angle(d) || self.d_nodes[d].flags & 1 != 0) {
                continue;
            }
            let other = self.other_node(h);
            if walked.contains(&other)
                || (self.geometry(other).kind == GeometryKind::LINE && self.g_nodes[other].fixed.0 == 1)
            {
                continue;
            }
            path.push(d);
            if let Some(found) = self.angle_to_fixed_case_2(other, walked, path) {
                return Some(found);
            }
            path.pop();
        }
        None
    }

    /// `DCM2_some_preprocessing::mark_not_resolvable_parallelograms(a, b)` (0x85ee80) for two DISTANCE d nodes
    /// between points: a1 and a2 are the ends of `a` (the first bond +120 and its pair), b1 and b2 the ends of `b`.
    /// O(b²) in the COINCIDENT bonds of the points.
    ///
    /// 1. No change if the two d nodes have the status 2, if one d node is passive (slot 106, the two bonds +52 are
    ///    1), or if one has a variable (+128). Two rigid d nodes (+232 bit 0) with values that differ by less than
    ///    the linear resolution (manager globals +88, `comisd` with `ja`) change nothing.
    /// 2. No change if two of the four points have the same identity class (+144, more than 0): the decompiled lines
    ///    77 thru 105.
    /// 3. The lines `line_through_points(a1, a2)` and `line_through_points(b1, b2)` (0x5f18d0 with the last argument
    ///    false: all the COINCIDENT bonds) must be different (an identity class of the first that is 0 or less, or
    ///    that is not the class of the second) and parallel (`DCM2_g_node::parallel`, 0x48d0b0). Then the lines
    ///    (a1, b1) and (a2, b2), or else the lines (a1, b2) and (a2, b1), must also be different and parallel.
    /// 4. Then `set_unresolvable` (0x85ebf0) of `a` and of `b`: a d node without the status 2 gets slot 29 with 2,
    ///    and each of its two ends gets slot 29 with 2.
    fn mark_not_resolvable_parallelogram(&mut self, a: Id<DNode>, b: Id<DNode>) {
        if self.d_status(a) == NOT_RESOLVABLE && self.d_status(b) == NOT_RESOLVABLE {
            return;
        }
        let passive = |s: &Self, d: Id<DNode>| s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive);
        if passive(self, a) || passive(self, b) {
            return;
        }
        if self.dimension_variables.contains_key(&a) || self.dimension_variables.contains_key(&b) {
            return;
        }
        if self.d_nodes[a].rigid
            && self.d_nodes[b].rigid
            && self.globals.resolutions.linear > (self.d_nodes[a].data.value() - self.d_nodes[b].data.value()).abs()
        {
            return;
        }
        let ends = |s: &Self, d: Id<DNode>| s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        let ([a1, a2], [b1, b2]) = (ends(self, a), ends(self, b));
        let class = |s: &Self, g: Id<GNode>| s.g_nodes[g].identity_class;
        let (c13, c14, c16, c17) = (class(self, a1), class(self, a2), class(self, b1), class(self, b2));
        let shared_b = c16 > 0 && (c16 == c17 || (c13 > 0 && c13 == c16));
        let shared_a = c13 > 0 && (c13 == c14 || c13 == c17);
        if shared_a || shared_b || (c14 > 0 && (c14 == c16 || c14 == c17)) {
            return;
        }
        let distinct_parallel = |s: &Self, p: [Id<GNode>; 2], q: [Id<GNode>; 2]| {
            let (Some(l1), Some(l2)) = (
                s.line_through_points_all(p[0], p[1]),
                s.line_through_points_all(q[0], q[1]),
            ) else {
                return false;
            };
            let c = class(s, l1);
            (c <= 0 || c != class(s, l2)) && s.g_parallel(l1, l2)
        };
        if !distinct_parallel(self, [a1, a2], [b1, b2]) {
            return;
        }
        if distinct_parallel(self, [a1, b1], [a2, b2]) || distinct_parallel(self, [a1, b2], [a2, b1]) {
            for d in [a, b] {
                if self.d_status(d) != NOT_RESOLVABLE {
                    self.set_d_status(d, NOT_RESOLVABLE);
                    for g in ends(self, d) {
                        self.set_node_status(g, NOT_RESOLVABLE);
                    }
                }
            }
        }
    }

    /// `DCM2_g_node::line_through_points(q, null, null, false)` (0x5f18d0) of the point `p`: the first line at the
    /// other end of a COINCIDENT bond of `p` (`store_all_bonds(6)`, passive bonds too) whose identity class (+144) is
    /// more than 0 and is the class of the partner of a COINCIDENT bond of `q`. O(m·n) in the bonds of the two points.
    pub(crate) fn line_through_points_all(&self, p: Id<GNode>, q: Id<GNode>) -> Option<Id<GNode>> {
        let first = self.all_bonds_stack(p, ConstraintKind::COINCIDENT);
        let second = self.all_bonds_stack(q, ConstraintKind::COINCIDENT);
        first.iter().map(|&h| self.other_node(h)).find(|&line| {
            let c = self.g_nodes[line].identity_class;
            self.geometry(line).kind == GeometryKind::LINE
                && !second.is_empty()
                && c > 0
                && second
                    .iter()
                    .any(|&k| self.g_nodes[self.other_node(k)].identity_class == c)
        })
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the free geometries `shapes` (application pointers 1, 2, …) and the dimension `kind` with the
    /// value `value` (application pointer 10) between the first two. Return the system, the g nodes, and the d node.
    fn two_with_dimension(shapes: &[Shape], kind: DType, value: f64) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        app.dimensions.insert(10, (kind, value));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a dimension");
        (s, g, d)
    }

    /// A system with the free variables 2 and 3 in their scalar classes, and the linear equation 4 with a term of each
    /// variable. Return the system, the two variables, and the e node.
    fn two_variables_in_one_equation() -> (System<TestApp>, [Id<GNode>; 2], Id<crate::system::e_node::ENode>) {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 1.0), (7, 2.0)]);
        app.equations.extend([(4, (0, 0.0)), (8, (0, 1.0))]);
        app.coefficients.extend([(5, 1.0), (6, -1.0), (9, 1.0)]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v = [2, 3].map(|a| s.add_v(AppPtr::from_addr(a)));
        let e = s.add_e(AppPtr::from_addr(4)).expect("a linear equation");
        let main = s.main;
        for (ac, x) in [(5, v[0]), (6, v[1])] {
            s.add_v_to_e(AppPtr::from_addr(ac), e, x);
            let comp = crate::system::type_classes::GComp::of_kind(s.geometry(x).kind);
            assert_eq!(comp.index(), Some(SCALAR_TABLE), "a variable has a scalar class");
            s.make_new_type_class(main, x, comp, 0);
        }
        (s, v, e)
    }

    #[test]
    fn a_linear_equation_of_two_scalar_classes_passes_the_parameter_equation_rule() {
        let (s, v, _) = two_variables_in_one_equation();
        let main = s.main;
        let classes = s.type_classes.classes_of(main, 0, SCALAR_TABLE);
        assert_eq!(classes.len(), 2);
        assert!(classes.iter().all(|&c| !s.type_classes.class(c).members.is_empty()));
        assert!(
            v.iter()
                .all(|&x| s.e_nodes.iter().any(|(_, e)| e.terms.iter().any(|t| t.variable == x)))
        );
        s.prune_identical_parameter_equations(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_prune_identical_parameter_equations (0xb0bb50) for a rigid linear equation")]
    fn a_rigid_linear_equation_of_a_scalar_class_stops_at_the_parameter_equation_rule() {
        let (mut s, _, e) = two_variables_in_one_equation();
        s.e_nodes[e].equation.kind = EType::RIGID_LINEAR;
        s.prune_identical_parameter_equations(s.main);
    }

    #[test]
    fn a_rigid_linear_equation_of_a_variable_with_no_class_passes_the_parameter_equation_rule() {
        let (mut s, _, _) = two_variables_in_one_equation();
        let w = s.add_v(AppPtr::from_addr(7));
        let e = s.add_e(AppPtr::from_addr(8)).expect("a linear equation");
        s.add_v_to_e(AppPtr::from_addr(9), e, w);
        s.e_nodes[e].equation.kind = EType::RIGID_LINEAR;
        s.prune_identical_parameter_equations(s.main);
    }

    /// The square of the points 1 to 4 with the lines 5 (1, 2), 6 (3, 4), 7 (1, 3), and 8 (2, 4), each line with
    /// two COINCIDENT, and the DISTANCE d nodes (1, 2) and (3, 4). The identity classes are 1 to 8, and the parallel
    /// classes of the opposite lines are 1 and 2. Return the system, the g nodes, and the two DISTANCE d nodes.
    fn parallelogram() -> (System<TestApp>, Vec<Id<GNode>>, [Id<DNode>; 2]) {
        let mut app = TestApp::default();
        let points = [[0.0, 0.0], [1.0, 0.0], [0.0, 1.0], [1.0, 1.0]];
        for (a, p) in (1..).zip(points) {
            app.shapes.insert(a, Shape::Point(p));
        }
        let lines = [
            ([0.0, 0.0], [1.0, 0.0]),
            ([0.0, 1.0], [1.0, 0.0]),
            ([0.0, 0.0], [0.0, 1.0]),
        ];
        for (a, (p, u)) in (5..).zip(lines.into_iter().chain([([1.0, 0.0], [0.0, 1.0])])) {
            app.shapes.insert(a, Shape::Line(p, u));
        }
        for a in 10..18 {
            app.dimensions.insert(a, (DType::Coincident, 0.0));
        }
        app.dimensions.insert(20, (DType::Distance, 1.0));
        app.dimensions.insert(21, (DType::Distance, 1.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=8)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let incidences = [(4, 0), (4, 1), (5, 2), (5, 3), (6, 0), (6, 2), (7, 1), (7, 3)];
        for (a, (line, point)) in (10..).zip(incidences) {
            s.add_d(AppPtr::from_addr(a), g[line], g[point]).expect("a COINCIDENT");
        }
        let d =
            [(20, 0, 1), (21, 2, 3)].map(|(a, i, j)| s.add_d(AppPtr::from_addr(a), g[i], g[j]).expect("a DISTANCE"));
        for (class, &x) in (1..).zip(&g) {
            s.g_nodes[x].identity_class = class;
        }
        for (k, class) in [(4, 1), (5, 1), (6, 2), (7, 2)] {
            s.g_nodes[g[k]].classes[0] = class;
        }
        (s, g, d)
    }

    #[test]
    fn the_distances_of_a_parallelogram_become_not_resolvable() {
        let (mut s, g, d) = parallelogram();
        s.mark_not_resolvable_parallelograms(s.main);
        assert!(d.iter().all(|&x| s.d_status(x) == 2));
        assert!(g[..4].iter().all(|&x| s.g_status(x) == 2));
        assert!(g[4..].iter().all(|&x| s.g_status(x) != 2));
    }

    #[test]
    fn the_distances_of_a_trapezium_do_not_change() {
        let (mut s, g, d) = parallelogram();
        s.g_nodes[g[7]].classes[0] = 3;
        let before: Vec<i32> = g.iter().map(|&x| s.g_status(x)).collect();
        s.mark_not_resolvable_parallelograms(s.main);
        assert!(d.iter().all(|&x| s.d_status(x) != 2));
        assert_eq!(g.iter().map(|&x| s.g_status(x)).collect::<Vec<_>>(), before);
    }

    #[test]
    fn two_equal_rigid_distances_of_a_parallelogram_do_not_change() {
        let (mut s, _, d) = parallelogram();
        for x in d {
            s.d_nodes[x].rigid = true;
        }
        s.mark_not_resolvable_parallelograms(s.main);
        assert!(d.iter().all(|&x| s.d_status(x) != 2));
    }

    #[test]
    fn a_zero_distance_that_is_not_rigid_passes_the_guard() {
        let (s, _, _) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([0.0, 0.0])],
            DType::Distance,
            0.0,
        );
        s.guard_process_zero_distance_rigid(s.main);
        s.guard_occ_circle_radius_distances(s.main, true);
    }

    #[test]
    #[should_panic(expected = "DCM2_process_zero_distance_rigid (0xa0dd50)")]
    fn a_rigid_zero_distance_stops_at_the_zero_distance_rule() {
        let (mut s, _, d) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([0.0, 0.0])],
            DType::Distance,
            0.0,
        );
        s.d_nodes[d].rigid = true;
        s.guard_process_zero_distance_rigid(s.main);
    }

    #[test]
    fn a_rigid_distance_with_a_value_passes_the_zero_distance_guard() {
        let (mut s, _, d) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0])],
            DType::Distance,
            1.0,
        );
        s.d_nodes[d].rigid = true;
        s.guard_process_zero_distance_rigid(s.main);
    }

    /// The fixed circle 1 (radius 2), its centre point 2 (a CONCENTRIC), and the point 3 at the distance `value` from
    /// the centre point (a rigid DISTANCE), with option 10510 and the type classes of the tt 0. The result is the model,
    /// the three g nodes, and the DISTANCE.
    fn circle_with_a_centre_distance(value: f64) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 2.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([value, 0.0]));
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (DType::Distance, value));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.fix(g[0]);
        s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("the CONCENTRIC");
        let d = s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("the DISTANCE");
        s.d_nodes[d].rigid = true;
        s.globals.options.set_key(EQUIVALENCE_PROCESSING, 1, || false);
        let main = s.main;
        s.initialise_nodes(main, false);
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        (s, g, d)
    }

    #[test]
    #[should_panic(expected = "DCM2_occ_circle_radius_distances (0xa10d50) for a rigid DISTANCE at the radius")]
    fn a_rigid_distance_at_the_radius_from_the_centre_stops_at_the_circle_radius_rule() {
        let (s, g, _) = circle_with_a_centre_distance(2.0);
        let main = s.main;
        let f = s.internal_freedom_of(g[0], RADIUS, 0).expect("the radius freedom");
        assert_eq!(s.type_classes.freedoms[f].value.state, FcState::Fixed);
        s.guard_occ_circle_radius_distances(main, true);
    }

    #[test]
    fn a_rigid_distance_that_is_not_the_radius_passes_the_circle_radius_guard() {
        let (mut s, _, d) = circle_with_a_centre_distance(3.0);
        let main = s.main;
        s.guard_occ_circle_radius_distances(main, true);
        // A DISTANCE that is not rigid does not get to the test of the value.
        s.d_nodes[d].rigid = false;
        s.guard_occ_circle_radius_distances(main, true);
    }

    #[test]
    fn a_rigid_distance_passes_the_circle_radius_guard_without_the_type_classes() {
        let (mut s, _, d) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0])],
            DType::Distance,
            1.0,
        );
        s.d_nodes[d].rigid = true;
        s.globals.options.set_key(EQUIVALENCE_PROCESSING, 0, || false);
        assert!(!s.use_type_classes());
        s.guard_occ_circle_radius_distances(s.main, true);
    }

    #[test]
    fn a_tangent_in_one_identity_class_is_redundant() {
        let (mut s, g, d) = two_with_dimension(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([2.0, 0.0], 1.0)],
            DType::Tangent,
            0.0,
        );
        s.g_nodes[g[0]].identity_class = 3;
        s.g_nodes[g[1]].identity_class = 3;
        s.prune_reflexive(s.main);
        assert_eq!(s.d_status(d), NodeStatus::Redundant as i32);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    #[test]
    fn a_tangent_between_two_identity_classes_passes_the_reflexive_rule() {
        let (mut s, g, d) = two_with_dimension(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([2.0, 0.0], 1.0)],
            DType::Tangent,
            0.0,
        );
        s.g_nodes[g[0]].identity_class = 3;
        s.g_nodes[g[1]].identity_class = 4;
        s.prune_reflexive(s.main);
        // A passive first bond gives no test, also in one class.
        s.g_nodes[g[1]].identity_class = 3;
        let first = s.d_nodes[d].bonds[0];
        s.bonds[first].passive = true;
        s.prune_reflexive(s.main);
    }

    /// The circles 1 and 2 with an EQUAL_RADIUS (application pointer 10), and the identity classes `classes`. Return
    /// the system and the d node.
    fn equal_radius_in_classes(classes: [i32; 2]) -> (System<TestApp>, Id<DNode>) {
        let (mut s, g, d) = two_with_dimension(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([0.0, 0.0], 1.0)],
            DType::EqualRadius,
            0.0,
        );
        for (&x, class) in g.iter().zip(classes) {
            s.g_nodes[x].identity_class = class;
        }
        (s, d)
    }

    #[test]
    fn a_reflexive_equal_radius_gets_the_status_15_and_two_passive_bonds() {
        let (mut s, d) = equal_radius_in_classes([5, 5]);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive));
        s.prune_reflexive(s.main);
        assert_eq!(s.d_status(d), NodeStatus::Redundant as i32);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    #[test]
    fn an_equal_radius_of_two_classes_or_of_no_class_stays_active() {
        for classes in [[5, 6], [0, 0], [-1, -1]] {
            let (mut s, d) = equal_radius_in_classes(classes);
            s.prune_reflexive(s.main);
            assert!(s.d_nodes[d].bonds.iter().all(|&h| !s.bonds[h].passive), "{classes:?}");
        }
    }

    #[test]
    #[should_panic(expected = "DCM2_d_node::prune (0x4145f0) of a reflexive EQUAL_RADIUS")]
    fn a_reflexive_equal_radius_between_fixed_geometries_stops_at_its_slot_58() {
        let (mut s, d) = equal_radius_in_classes([5, 5]);
        s.d_nodes[d].flags |= D_BETWEEN_FIXED;
        s.prune_reflexive(s.main);
    }

    #[test]
    fn the_prune_writes_the_identity_classes_again_at_the_start_of_the_rules() {
        let (mut s, g, _) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0])],
            DType::Distance,
            1.0,
        );
        s.partition();
        let p = s.partition_list[0];
        // A class that the call of `prune_identity` at the decompiled line 535 writes again.
        s.g_nodes[g[0]].identity_class = 7;
        s.g_nodes[g[1]].identity_class = 7;
        assert!(s.prune_overconstrained(p));
        let classes = [s.g_nodes[g[0]].identity_class, s.g_nodes[g[1]].identity_class];
        assert!(
            classes[0] > 0 && classes[1] > 0 && classes[0] != classes[1],
            "{classes:?}"
        );
    }

    #[test]
    fn a_parametric_count_with_no_parametric_curve_gives_false_at_the_line_909() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.partitions[main]
            .global_data
            .count_geometry(crate::model::kinds::GeometryKind::PARAMETRIC);
        // With no parametric curve in the unknown list, the rule of the line 909 gives `false`.
        assert!(!s.imply_in_parallel_with_dependence(main));
    }

    /// The points A (1), B (2), and C (3), and the two EQUAL_RELATIVE_TRANSFORM d nodes 20 (A, B, transform 10) and
    /// 21 (A, C, transform 11), with their stars. Return the system and the three points.
    fn two_relative_transforms_from_one_point() -> (System<TestApp>, [Id<GNode>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, x) in [(1, 0.0), (2, 1.0), (3, 2.0)] {
            s.app.shapes.insert(a, Shape::Point([x, 0.0]));
        }
        for t in [10, 11] {
            s.app
                .relative_transforms
                .insert(t, [[1.0, 0.0, 0.5], [0.0, 1.0, 1.5], [0.0, 0.0, 1.0]]);
        }
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        for (ad, t, other) in [(20, 10, g[1]), (21, 11, g[2])] {
            s.app.dimensions.insert(ad, (DType::EqualRelativeTransform, 0.0));
            let node = s.add_relative_transform(AppPtr::from_addr(t)).expect("a transform");
            let d = s.add_d3(AppPtr::from_addr(ad), g[0], other, node).expect("a d node");
            s.activate(d);
        }
        (s, g)
    }

    #[test]
    #[should_panic(expected = "DCM2_prune_identical_pins (0x847510) for two pins to one identity class")]
    fn two_relative_transforms_to_one_identity_class_stop_at_the_identical_pins_rule() {
        let (mut s, g) = two_relative_transforms_from_one_point();
        let main = s.main;
        assert!(s.partitions[main].global_data.type_30 >= 2);
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 6;
        s.prune_identical_pins(main);
        // The partners in the class of the node itself give no test.
        s.g_nodes[g[0]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        s.prune_identical_pins(main);
        s.g_nodes[g[0]].identity_class = 1;
        s.prune_identical_pins(main);
    }

    #[test]
    fn one_relative_transform_returns_at_once_from_the_identical_pins_rule() {
        let (mut s, g) = two_relative_transforms_from_one_point();
        let main = s.main;
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        s.partitions[main].global_data.type_30 = 1;
        s.prune_identical_pins(main);
    }
}
