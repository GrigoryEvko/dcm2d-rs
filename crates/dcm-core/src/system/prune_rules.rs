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
//! | 542 | `DCM2_prune_identical_normals` (0x73f080) | the NORMAL count (+96) is not 0 | `add_d` stops for the type 18 |
//! | 549 | `DCM2_prune_circle_normals` (0x7423e0) | the circle count (+12) and +96 are not 0 | the same |
//! | 556 | `DCM2_prune_circle_normals_2` (0x73f190) | +96 is more than 1 | the same |
//! | 563 | `DCM2_prune_circle_normals_3` (0x73f7a0) | +96 is more than 1 | the same |
//! | 571 | `process_normal_constraints` (0x73e7f0) | +96 is not 0 | the same |
//! | 599 | `DCM2_between_fixed::mark_defined_t_nodes` (0x25cab0) | t nodes | the port has no t node |
//! | 601, 1079 | `DCM2_make_t_node_implications` (0xb0fb60) | `use_t_nodes` | the port has no t node and no backdoor for the manager globals byte +16 |
//! | 403, 660, 666, 909, 1314, 2099 | the rules of the geometry counts | refer to `guard_geometry_count_rules` | `assert_counted_geometry` (module `prepare`) and the guard |
//! | 684 | `DCM2_prune_identical_equal_distances` (0x8c59b0) | the EQUAL_DISTANCE count (+60) is not 0 | the shape guard `assert_measured_equal_size` (module `equal_distance`) |
//! | 789 | `DCM2_identities_implied_by_equal_distances` (0x8c9180) | +60 is not 0 | the same |
//! | 931 | `create_lines_between_equal_dist_ends` (0x4785a0) | +60 is more than 0 | the shape guard `assert_measured_equal_size` |
//! | 1368, 1501 | `DCM2_merge_equal_distance` (0x8b6a80) | +60 is more than 1 | the shape guard `assert_measured_equal_size`. Measured with `gdb` in the step 538 of `x2_comsol_polygon` (one call at each line): `should_merge` (0x488440) gives 0 for the one pair of equal sizes, and the rule makes no change. The later steps are not measured |
//!
//! `DCM2_tan_tan_par_alignments` (0x267a60, line 608) runs only in a pass after a start again from a rule of the
//! lines 684 to 1513. Measured, it gives `false` and changes no node (refer to its row in the weight table).
//!
//! The port reads the entry test of these rules, but it has no guard for them, because the recorded scenarios pass the
//! entry test. A deeper guard needs the body of the rule (task X.4, open):
//!
//! | Line | Rule | Entry test |
//! |---|---|---|
//! | 623 | `DCM2_replace_midpoint_with_identities` (0x6ee770) | the MIDSTAR_CEN count (+92) is more than 0 |
//! | 691 | `DCM2_align_imply::imply_parallels_from_symmetries` (0x2674b0) | the SYMMETRIC count (+52) is more than 0 |
//! | 694 | `DCM2_process_rigid_inequalities` (0xa3dd00) | the global data +8 is not 0 (the writer of +8 is not found) |
//! | 798 | `DCM2_tangency_implies_identical` (0x9ee180) | none |
//! | 813, 858 | `DCM2_equivalent_and_symmetric` (0xa62220), `DCM2_symmetry_implies_identical` (0xa6bbd0) | +52 is not 0 |
//! | 849 | `DCM2_prune_implied_concentric_circles` (0xa36eb0) | the circle count (+12) is not 0 |
//! | 834, 873, 1049, 1169 | `DCM2_equivalent_and_patterned` (0x7f1ea0), `DCM2_pattern_implies_angle` (0x7e5ba0), `DCM2_imply_pattern_misc` (0x7f8160), `DCM2_imply_patterns_from_patterns` (0x7d38c0) | the PATTERNED count (+80) is not 0 |
//! | 837 | `DCM2_imply_collapsed_linear_pattern` (0x7e1c30) | `use_type_classes`, which COMSOL sets with option 10510 |
//! | 843 | `DCM2_imply_identical_concentric_points` (0xa3ed10), with a port up to its IDENTICAL in the module `graph_rules::concentric_points` | none |
//! | 867 | `DCM2_pin_implies_identical` (0x84ffe0) | +80 plus +168 is not 0 |
//! | 879, 1011 | `DCM2_fixed_constraints_implied_by_midstars` (0x6ed320), `DCM2_constraints_implied_by_midstars` (0x6f02f0) | +92 is not 0 |
//! | 978 | `DCM2_align_imply::imply_parallels_from_tangents` (0x2677a0) | the alignment count +176 is more than 1 |
//! | 983, 1683 | `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (0x9e3690) | the TANGENT count (+44) or +12 is not 0 |
//! | 994, 1235 | `DCM2_imply_prune_circle_tan_from_rigid_dist` (0xa35df0), `DCM2_process_circle_ellipse_concentrics` (0xa0fb40) | `use_type_classes` |
//! | 997, 1660 | `DCM2_process_ellipse_cardinal_points` (0x454620) | +16 is not 0 |
//! | 1023 | `DCM2_imply_alignments_from_circular_pattern_q_classes` (0x8f48b0) | none |
//! | 1035 | `DCM2_imply_alignments_from_symmetry_q_classes` (0x8f3470) | the alignment counts +172 and +180 |
//! | 1055 | `DCM2_add_implied_parallels` (0xa04620) | none |
//! | 1085, 1102, 1134 | `DCM2_rewrite_singular_cases_p1` (0x92a3d0), `_2` (0x92a5a0), and `_p2` (0x929370) | none |
//! | 1232, 1249, 1348 | `DCM2_prune_implied_circle_on_curve` (0x9f1920), `DCM2_imply_from_midpoint_polygon` (0x6ef400), `DCM2_constraints_implied_by_zero_radius_circles` (0xa0d600) | none |
//! | 1283 | `DCM2_constraints_implied_by_equal_distances` (0x8d03c0) | none |
//! | 1295 | `DCM2_constraints_implied_by_equal_radii` (0x8db5f0) | its third argument |
//! | 1325, 1664 | `DCM2_imply_fixed_al_tan` (0xa12ef0) | none |
//!
//! `DCM2_imply_identical_ellipses` (0xa36ab0, line 828) has a guard: refer to `guard_imply_identical_ellipses`.
//! `DCM2_prune_implied_identical_circles` (0xa3bd00, line 819) has a guard of its first and third act paths, which
//! act in `cad_12401_30` and `cad_19616_30` (measured): refer to `guard_prune_implied_identical_circles`.
//! `DCM2_prune_identical_parameter_equations` (0xb0bb50, line 614) has a port up to its prune of an e node, which
//! needs a rigid linear equation: refer to `prune_identical_parameter_equations`. `DCM2_prune_identical` (0xa405e0,
//! lines 616 and 1577) has a port of its measured paths: refer to the module `graph_rules::prune_identical`.
//! `DCM2_constraints_implied_by_pin` (0x84ea50, line 1038) has a port of its measured paths: refer to the module
//! `graph_rules::pins`. Its part `DCM2_self_pattern_triangles` (0x7f2e50) has no port: measured with `gdb`, it runs in
//! 14 prunes of `x2_comsol_pattern`, gives `false`, and makes no node.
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
//! its analysis have a port (the module `constrained_to_fixed`). Its `prune_redundant_constraints` (0x4fa190) stays
//! skipped, although it changes the graph: measured with `callgrind`, `DCM2_constrained_to_fixed::prune` (0x4d8be0)
//! prunes a d node in 12 COMSOL models and 1 CAD model of the generator (size 30) that differ, in 2 CAD models that
//! stop at `constrained_to_fixed_reads`, and in no agreeing generated model (task K.3). The part of the rule after the
//! destructor (the set analyses and the `fixed_occ_case_*` functions) also has no port. In the measured agreeing models
//! and the 14 seeds it calls no graph function. Refer to the module doc of `constrained_to_fixed`.
//!
//! The row of 0x267a60 (`DCM2_tan_tan_par_alignments`) gives its calls (one in each pass after a start again). Its
//! result at 0x6468d1 is `false` in each call, and the graph functions get no hit in it. `x2_comsol_pattern` gives 26
//! calls with the same result, and `x2_comsol_erase` and `x2_comsol_spline` give no call.
//!
//! The ellipse cases of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80) run in the scenarios with an
//! ellipse and stay skipped: `prune_ellipse_case_1`, `_2`, `_3`, `_4`, `_6`, and `_9`,
//! `DCM2_process_circle_ellipse_concentrics` (0xa0fb40), and `prune_ellipse_rigid_distances` (0xa2aa60) give `false` in
//! each call (measured with `gdb`: 1, 5, and 1 calls of each case in `b3_cad_concentric_ellipse`,
//! `b3_cad_centre_defined_ellipse`, and `b3_ellipse_point_radii`, and 8 in the generated CAD model of seed 12854). The
//! reads of a part child in `prune_ellipse_rigid_distances` stop by name (`prune_overconstrained_circle_cases`).
//!
//! The bodies of 0x6ee770, 0x7f1ea0, 0x7e5ba0, 0x7f8160, 0x84ffe0, 0x6ed320, 0x6f02f0, 0x2677a0, and 0x454620 do not
//! run, because the scenarios do not pass their entry tests. 0x7d38c0 gets no call.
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
//! change, and their bodies are not measured one by one. The state test (`tests/state.rs` of `dcm-oracle`) also shows
//! no difference of the flags, the statuses, or the creation numbers after these steps.
//!
//! The handler has a port (the module `pp_alignment`). The type 41 loop has none: it prunes a symmetry star only if
//! its two star geometries are offset nodes, which the port does not have.
//!
//! The port does not read the other rules of the lines 1283 to 2271. The guard of `DCM2_prune_identical_pins`
//! (0x847510, line 696) reads the pins of the PATTERNED and of the EQUAL_RELATIVE_TRANSFORM constraints.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::e_node::EType;
use super::nodes::{Bond, DNode, GNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::options::keys::X2D_BEHAVIOUR;

/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`).
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// The internal type 42: a star d node of a pattern star.
const PATTERN_STAR_D: i32 = 42;
/// The internal type 40: a star d node of a symmetry star.
const SYMMETRY_STAR_D: i32 = 40;
/// The index of the types table of the scalars (the mask 0x40000): the list +152 of `DCM2_types_tables`.
const SCALAR_TABLE: usize = 17;

impl<F: Application> System<F> {
    /// The d nodes of `dimension_list` and then of `system_dimension_list` of `p`, each list from its head. O(d).
    pub(crate) fn prune_d_nodes(&self, p: Id<Partition>) -> Vec<Id<DNode>> {
        let q = &self.partitions[p];
        [q.dimensions, q.system_dimensions]
            .into_iter()
            .flat_map(|list| nodes_of(&self.d_nodes, &self.d_lists, list))
            .collect()
    }

    /// `DCM2_manager_globals::use_type_classes()` (0x62fa30 and its caller): the manager globals byte +16, option
    /// 1038100, or option 10510 more than 0. The port has no backdoor for the byte +16, thus the byte is 0. O(1).
    pub(crate) fn use_type_classes(&self) -> bool {
        let options = &self.globals.options;
        options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0
    }

    /// The guard of the rules of `prune_overconstrained` (0x644410) that act only with a count of the geometry types 4,
    /// 7 to 10, or 18 to 21. The port calls it at the start of the prune, because no rule of the port changes these
    /// counters. O(1).
    ///
    /// | Line | Rule | Entry test |
    /// |---|---|---|
    /// | 403 | `prune_identity` (+2508) and `DCM2_move_passive_in_set` (before the loop) | +116, +104, +108, or +112 more than 0 |
    /// | 660 | `DCM2_process_offset_angle_constraints` (0xa36b40) | the offset count (+36) is not 0 |
    /// | 666 | `DCM2_process_scalable_sets` (0x93d270) | the sum of +104, +108, and +112 is not 0 |
    /// | 909 | `DCM2_imply_in_parallel_with_dependence` (0xa1e2c0) | the parametric count (+20) is not 0 |
    /// | 1314, 2099 | `DCM2_constraints_implied_by_offsets` (0xa1eb30) | +36 is not 0 |
    ///
    /// The stop [`super::prepare::assert_counted_geometry`] stops before such a count, thus this guard stops only
    /// without that stop.
    ///
    /// # Panics
    ///
    /// For a count that is not 0: tasks B.3 and B.5.
    pub(crate) fn guard_geometry_count_rules(&self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        let rows = [
            (
                data.sets + data.scalable_sets + data.uni_scalable_sets + data.bi_scalable_sets,
                "DCM2_move_passive_in_set before the rules of prune_overconstrained (0x644410, decompiled line 403)",
            ),
            (
                data.offsets,
                "DCM2_process_offset_angle_constraints (0xa36b40) and DCM2_constraints_implied_by_offsets (0xa1eb30)",
            ),
            (data.parametrics, "DCM2_imply_in_parallel_with_dependence (0xa1e2c0)"),
        ];
        for (count, rule) in rows {
            assert!(
                count == 0,
                "{rule}: the rule can act with the count {count} (tasks B.3 and B.5)"
            );
        }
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

    /// The guard of `DCM2_prune_reflexive(dimension_list, system_dimension_list)` (0xa2e4c0, decompiled line 589 of
    /// `prune_overconstrained`). O(d).
    ///
    /// The static `prune_reflexive` (0xa297c0) reads each d node with an active first bond, in `dimension_list` and
    /// then in `system_dimension_list`. The ends of the first bond and of the second bond (or the star partner of
    /// slot 277 for a star d node) have the identity classes (+144) c1 and c2. With c1 more than 0 and c1 equal to
    /// c2, the rule acts:
    ///
    /// - A TANGENT or an EQUAL_RADIUS: `prune(15)` (slot 58).
    /// - A star d node of a symmetry star (40): the rules of a geometry that is symmetric to itself.
    /// - A star d node of a pattern star (42): `DCM2_pattern_node::collapse` for a linear pattern.
    ///
    /// # Panics
    ///
    /// Where the rule can act: task B.4.
    pub(crate) fn guard_prune_reflexive(&self, p: Id<Partition>) {
        for d in self.prune_d_nodes(p) {
            let node = &self.d_nodes[d];
            if self.bonds[node.bonds[0]].passive {
                continue;
            }
            let first = self.bonds[node.bonds[0]].g_node;
            let second = match node.kind.0 {
                7 | 12 => Some(self.bonds[node.bonds[1]].g_node),
                SYMMETRY_STAR_D | PATTERN_STAR_D => self
                    .symmetry_star_of_d(d)
                    .or_else(|| self.pattern_star_of_d(d))
                    .and_then(|star| self.star_partner_of(star, first)),
                _ => None,
            };
            let class = self.g_nodes[first].identity_class;
            assert!(
                second.is_none_or(|g| class <= 0 || self.g_nodes[g].identity_class != class),
                "DCM2_prune_reflexive (0xa2e4c0) for a d node of the type {} between two geometries of one identity \
                 class comes with task B.4",
                node.kind.0
            );
        }
    }

    /// The guard of `DCM2_imply_equal_radii_from_rigid_radii(system)` (0x8dd550, decompiled line 635 of
    /// `prune_overconstrained`). O(r).
    ///
    /// The rule collects the free circles of `unknown_list` whose RADIUS r node (`flag_unfixed_equal_radius`,
    /// 0x8dd330) has the rigidity bit (+232 bit 0) and no variable. Two such circles with radii that agree to the
    /// linear resolution get an implied EQUAL_RADIUS. Thus the rule cannot act without a rigid RADIUS r node.
    ///
    /// # Panics
    ///
    /// For a rigid RADIUS r node in the partition: task B.4.
    pub(crate) fn guard_imply_equal_radii_from_rigid_radii(&self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.radii, q.system_radii].into_iter().flatten() {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                let node = &self.r_nodes[r];
                assert!(
                    node.kind != ConstraintKind::RADIUS || !node.rigid,
                    "DCM2_imply_equal_radii_from_rigid_radii (0x8dd550) for a rigid RADIUS comes with task B.4"
                );
            }
        }
    }

    /// The guard of `DCM2_occ_circle_radius_distances(system, imply)` (0xa10d50, decompiled line 695 with `imply`
    /// true and line 1579 with `imply` false). O(d).
    ///
    /// The rule acts only if [`Self::use_type_classes`] is `true`. Then it walks the type classes with a fixed radius
    /// (`DCM2_internal_freedom::fixed` of the type RADIUS) and looks for a DISTANCE d node from the centre class with
    /// no class number, no variable (+128), the rigidity bit (+232 bit 0), and a value equal to the radius. Such a d
    /// node gives a COINCIDENT on the circle. Thus the rule cannot act without a rigid DISTANCE d node.
    ///
    /// # Panics
    ///
    /// For a rigid DISTANCE d node when the type classes are on: task B.4.
    pub(crate) fn guard_occ_circle_radius_distances(&self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        for d in self.prune_d_nodes(p) {
            let node = &self.d_nodes[d];
            assert!(
                node.kind != ConstraintKind::DISTANCE || !node.rigid,
                "DCM2_occ_circle_radius_distances (0xa10d50) for a rigid DISTANCE comes with task B.4"
            );
        }
    }

    /// The guard of `DCM2_prune_implied_identical_circles(unknown_list, system_dimension_list, global data)`
    /// (0xa3bd00, decompiled line 819 of `prune_overconstrained`) for its first and third act paths. O(n·b²) in the
    /// nodes of the list and their bonds.
    ///
    /// The rule returns at once if the circle count (+12) is 0. Then for each circle v (the type 2 or 12) of the list,
    /// it walks the active bonds of v (the count +16 of the bond list). The partner w of a bond is
    /// `DCM2_h_node::star_partner` for a d node of the type 42, else the node of the pair bond. The first act path
    /// (decompiled lines 176 to 231) needs these tests:
    ///
    /// 1. `a_concentric_geometry(w)` (0x5913b0): the type of w is in the mask 0x2100D.
    /// 2. The d node has the type 42, or the identity class (+144) of v is 0 or less, or w has a different class.
    /// 3. If w is a circle: `allowed_implication(v, w)`, no `causes_tc_contradiction(v, w, IDENTICAL)`, and a d node
    ///    that is not of the type 42.
    /// 4. `concentric(v, w)` (0x48d0f0) and `equal_radius(v, w, false)` (0x48d110): the concentric class (+152) and
    ///    the equal radius class (+156) are not 0 and the same.
    ///
    /// Then the rule makes an IDENTICAL (8) between v and w in the system dimension list. Measured with `gdb` in
    /// `cad_12401_30`, step 48: the rule makes the IDENTICAL of the circles app#13 and app#2 (a CONCENTRIC chain and an
    /// EQUAL_RADIUS). Then `DCM2_imply_identical_concentric_points` joins app#1 and app#12, where the port joins
    /// app#1 and app#4, and the solve moves the other circle.
    ///
    /// The guard also reads the third act path, the COINCIDENT points between two concentric circles (lines 291 to
    /// 392): refer to [`Self::second_concentric_circle`].
    ///
    /// The guard does not read the circle class of v (`circle_class`, `includes_contradiction`) and
    /// `causes_tc_contradiction`, which the port does not have. Thus it can stop also where the original does not act.
    /// It does not read the three other act paths (open, task X.4): the TANGENT (7) to a concentric circle (lines 235
    /// to 287), the TANGENT circles with coincident points (lines 411 to 514), and the two TANGENT bonds of the second
    /// part (lines 534 to 791).
    ///
    /// # Panics
    ///
    /// For the first and the third act path: task X.4.
    pub(crate) fn guard_prune_implied_identical_circles(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.circles == 0 {
            return;
        }
        let circle = |s: &Self, g: Id<GNode>| matches!(s.geometry(g).kind.0, 2 | 12);
        for v in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !circle(self, v) {
                continue;
            }
            let active = usize::try_from(self.g_nodes[v].bond_counts.0[0]).unwrap_or(0);
            let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[v].bonds);
            for h in bonds.into_iter().take(active) {
                // Test 3 needs a partner that is not a circle for the type 42, and test 4 needs a circle. Thus a bond
                // of the type 42 cannot act.
                if self.d_nodes[self.bonds[h].d_node].kind.0 == 42 {
                    continue;
                }
                let w = self.partner(h);
                let kind = self.geometry(w).kind.0;
                let concentric_geometry = u32::try_from(kind).is_ok_and(|t| t <= 17 && (0x2_100D >> t) & 1 != 0);
                let (cv, cw) = (self.g_nodes[v].identity_class, self.g_nodes[w].identity_class);
                let other_class = cv <= 0 || cw != cv;
                let implication = !circle(self, w) || self.allowed_implication(v, w);
                let [_, concentric_v, radius_v, _] = self.g_nodes[v].classes;
                let [_, concentric_w, radius_w, _] = self.g_nodes[w].classes;
                let identical = concentric_v != 0
                    && concentric_w == concentric_v
                    && radius_v != 0
                    && radius_w == radius_v
                    && (circle(self, w) || kind == self.geometry(v).kind.0);
                let tests = concentric_geometry && other_class && implication;
                assert!(
                    !(tests && identical),
                    "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of two concentric circles with \
                     an equal radius: comes with task X.4"
                );
                let coincident = self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
                let coincident_point = coincident && kind == 0;
                assert!(
                    !(tests && coincident_point && self.second_concentric_circle(v, w, h)),
                    "DCM2_prune_implied_identical_circles (0xa3bd00) makes an IDENTICAL of two concentric circles \
                     through a coincident point: comes with task X.4"
                );
            }
        }
    }

    /// The tests of the third act path of `DCM2_prune_implied_identical_circles` (0xa3bd00, decompiled lines 291 to
    /// 392) for the circle `v`, its COINCIDENT bond `h`, and the point `w` at the other end. O(b) in the bonds of `w`.
    ///
    /// `store_all_active(w, COINCIDENT)` puts the active COINCIDENT bonds of `w` on a stack. For each bond k that is
    /// not the pair of `h`, the partner x of k acts if x is a circle (the type 2 or 12), the identity class of x is 0
    /// or less or different from v, `allowed_implication(v, x)`, and `concentric(x, v)`. The guard does not read
    /// `fixed_set` of the two circles and `causes_tc_contradiction`, which the port does not have. Measured with `gdb`
    /// in `cad_19616_30`: the rule acts through this path (the return address 0xa3c871) in the first solve.
    fn second_concentric_circle(&self, v: Id<GNode>, w: Id<GNode>, h: Id<Bond>) -> bool {
        let back = self.bonds[h].pair;
        let active = usize::try_from(self.g_nodes[w].bond_counts.0[0]).unwrap_or(0);
        let class_v = self.g_nodes[v].identity_class;
        let concentric_v = self.g_nodes[v].classes[1];
        nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[w].bonds)
            .into_iter()
            .take(active)
            .filter(|&k| Some(k) != back && self.d_nodes[self.bonds[k].d_node].kind == ConstraintKind::COINCIDENT)
            .map(|k| self.partner(k))
            .any(|x| {
                let class_x = self.g_nodes[x].identity_class;
                matches!(self.geometry(x).kind.0, 2 | 12)
                    && (class_x <= 0 || class_x != class_v)
                    && self.allowed_implication(v, x)
                    && concentric_v != 0
                    && self.g_nodes[x].classes[1] == concentric_v
            })
    }

    /// The guard of `DCM2_imply_identical_ellipses(unknown_list, system_dimension_list, global data)` (0xa36ab0,
    /// decompiled line 828 of `prune_overconstrained`). O(d).
    ///
    /// The rule returns at once if the ellipse count (+16) is 0. The static `imply_identical_ellipses_one(e, list)`
    /// (0xa26a90) on each ellipse e returns at once if +16 is 1 or less. Else it puts the active CONCENTRIC bonds of
    /// the concentric point of e (`DCM2_g_node::concentric_point(e, 0)`) and of e on a stack. For each bond to an
    /// ellipse f with no identity class (+144) or a class different from e, the rule reads `allowed_implication`,
    /// `parallel`, `perpendicular`, and `tangent_to`. Then it can make an IDENTICAL (8) between e and f, or keep the
    /// bond for the second part, which can also make an IDENTICAL.
    ///
    /// Each path that acts needs an active CONCENTRIC with an ellipse at one end (e or f). The port has no
    /// `concentric_point`, thus the guard stops for each such CONCENTRIC of `dimension_list` and
    /// `system_dimension_list`. It can stop also where the original does not act.
    ///
    /// # Panics
    ///
    /// For an active CONCENTRIC with an ellipse at one end, if +16 is more than 1: task B.4.
    pub(crate) fn guard_imply_identical_ellipses(&self, p: Id<Partition>) {
        if self.partitions[p].global_data.ellipses <= 1 {
            return;
        }
        for d in self.prune_d_nodes(p) {
            let node = &self.d_nodes[d];
            let active = node.bonds.iter().any(|&h| !self.bonds[h].passive);
            let ellipse = node
                .bonds
                .iter()
                .any(|&h| self.geometry(self.bonds[h].g_node).kind == GeometryKind::ELLIPSE);
            assert!(
                node.kind != ConstraintKind::CONCENTRIC || !active || !ellipse,
                "DCM2_imply_identical_ellipses (0xa36ab0) for a CONCENTRIC of an ellipse comes with task B.4"
            );
        }
    }

    /// The guard of `DCM2_prune_identical_pins(unknown_list)` (0x847510, decompiled line 696 of
    /// `prune_overconstrained`). O(n·k²) for n nodes with k pins each.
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
    /// # Panics
    ///
    /// For a pair of bonds that goes to slot 279, and for a circular pattern in the list: task B.4.
    pub(crate) fn guard_prune_identical_pins(&self, p: Id<Partition>) {
        let data = &self.partitions[p].global_data;
        if data.patterned <= 1 && data.type_30 <= 1 {
            return;
        }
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
        assert!(
            nodes
                .iter()
                .all(|&g| self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN),
            "slot 138 and slot 373 of a circular pattern in DCM2_prune_identical_pins (0x847510) come with task B.4"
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

    #[test]
    fn a_zero_distance_that_is_not_rigid_passes_the_guard() {
        let (s, _, _) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([0.0, 0.0])],
            DType::Distance,
            0.0,
        );
        s.guard_process_zero_distance_rigid(s.main);
        s.guard_occ_circle_radius_distances(s.main);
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

    #[test]
    #[should_panic(expected = "DCM2_occ_circle_radius_distances (0xa10d50)")]
    fn a_rigid_distance_stops_at_the_circle_radius_rule_with_the_type_classes() {
        let (mut s, _, d) = two_with_dimension(
            &[Shape::Point([0.0, 0.0]), Shape::Point([1.0, 0.0])],
            DType::Distance,
            1.0,
        );
        s.d_nodes[d].rigid = true;
        s.globals.options.set_key(EQUIVALENCE_PROCESSING, 1, || false);
        s.guard_occ_circle_radius_distances(s.main);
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
        s.guard_occ_circle_radius_distances(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_prune_reflexive (0xa2e4c0) for a d node of the type 7")]
    fn a_tangent_in_one_identity_class_stops_at_the_reflexive_rule() {
        let (mut s, g, _) = two_with_dimension(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([2.0, 0.0], 1.0)],
            DType::Tangent,
            0.0,
        );
        s.g_nodes[g[0]].identity_class = 3;
        s.g_nodes[g[1]].identity_class = 3;
        s.guard_prune_reflexive(s.main);
    }

    #[test]
    fn a_tangent_between_two_identity_classes_passes_the_reflexive_guard() {
        let (mut s, g, d) = two_with_dimension(
            &[Shape::Circle([0.0, 0.0], 1.0), Shape::Circle([2.0, 0.0], 1.0)],
            DType::Tangent,
            0.0,
        );
        s.g_nodes[g[0]].identity_class = 3;
        s.g_nodes[g[1]].identity_class = 4;
        s.guard_prune_reflexive(s.main);
        // A passive first bond gives no test, also in one class.
        s.g_nodes[g[1]].identity_class = 3;
        let first = s.d_nodes[d].bonds[0];
        s.bonds[first].passive = true;
        s.guard_prune_reflexive(s.main);
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_equal_radii_from_rigid_radii (0x8dd550)")]
    fn a_rigid_radius_stops_at_the_rigid_radii_rule() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Circle([0.0, 0.0], 2.0));
        app.dimensions.insert(10, (DType::Radius, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let r = s.add_r(AppPtr::from_addr(10), g).expect("a radius");
        s.guard_imply_equal_radii_from_rigid_radii(s.main);
        s.r_nodes[r].rigid = true;
        s.guard_imply_equal_radii_from_rigid_radii(s.main);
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
    #[should_panic(expected = "DCM2_imply_in_parallel_with_dependence (0xa1e2c0): the rule can act with the count 1")]
    fn a_parametric_count_stops_at_the_geometry_count_rules() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.guard_geometry_count_rules(main);
        s.partitions[main]
            .global_data
            .count_geometry(crate::model::kinds::GeometryKind::PARAMETRIC);
        s.guard_geometry_count_rules(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_process_offset_angle_constraints (0xa36b40)")]
    fn an_offset_count_stops_at_the_geometry_count_rules() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.partitions[main]
            .global_data
            .count_geometry(crate::model::kinds::GeometryKind::OFFSET_SPLINE);
        s.guard_geometry_count_rules(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_move_passive_in_set before the rules")]
    fn a_set_count_stops_at_the_geometry_count_rules() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.partitions[main]
            .global_data
            .count_geometry(crate::model::kinds::GeometryKind::UNI_SCALABLE_SET);
        s.guard_geometry_count_rules(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_identical_ellipses (0xa36ab0) for a CONCENTRIC of an ellipse")]
    fn two_concentric_ellipses_stop_at_the_identical_ellipses_rule() {
        let ellipses = [
            Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0),
            Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0),
        ];
        let (mut s, _, d) = two_with_dimension(&ellipses, DType::Concentric, 0.0);
        let main = s.main;
        // One ellipse in the count: the rule returns at once.
        s.partitions[main].global_data.ellipses = 1;
        s.guard_imply_identical_ellipses(main);
        s.partitions[main].global_data.ellipses = 2;
        // A CONCENTRIC with the two bonds passive gives no test.
        let bonds = s.d_nodes[d].bonds;
        for h in bonds {
            s.bonds[h].passive = true;
        }
        s.guard_imply_identical_ellipses(main);
        s.bonds[bonds[1]].passive = false;
        s.guard_imply_identical_ellipses(main);
    }

    #[test]
    #[should_panic(expected = "DCM2_imply_identical_ellipses (0xa36ab0) for a CONCENTRIC of an ellipse")]
    fn an_ellipse_concentric_to_a_point_stops_at_the_identical_ellipses_rule() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        app.dimensions.insert(10, (DType::Concentric, 0.0));
        app.dimensions.insert(11, (DType::Concentric, 0.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        // A CONCENTRIC of two points gives no test.
        s.add_d(AppPtr::from_addr(11), g[1], g[2]).expect("a concentric");
        let main = s.main;
        s.partitions[main].global_data.ellipses = 2;
        s.guard_imply_identical_ellipses(main);
        s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a concentric");
        s.guard_imply_identical_ellipses(main);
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
        s.guard_prune_identical_pins(main);
        // The partners in the class of the node itself give no test.
        s.g_nodes[g[0]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        s.guard_prune_identical_pins(main);
        s.g_nodes[g[0]].identity_class = 1;
        s.guard_prune_identical_pins(main);
    }

    #[test]
    fn one_relative_transform_returns_at_once_from_the_identical_pins_rule() {
        let (mut s, g) = two_relative_transforms_from_one_point();
        let main = s.main;
        s.g_nodes[g[1]].identity_class = 5;
        s.g_nodes[g[2]].identity_class = 5;
        s.partitions[main].global_data.type_30 = 1;
        s.guard_prune_identical_pins(main);
    }
}
