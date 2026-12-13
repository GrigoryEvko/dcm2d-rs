//! The rules of `DCM2_idimension_system::prune_overconstrained` (0x644410) that change the graph in the recorded
//! COMSOL scenarios (task B.5, part z).
//!
//! The module `prune_rules` gives the measured weight of each rule and the measured paths of the rules that act. Each
//! submodule ports one rule, as far as the recorded scenarios need it. A path of a rule that no scenario takes stops
//! with a named panic.
//!
//! - `parameter_bonds`: the prune of a d node with a fixed parameter (`DCM2_d_node::prune_fixed_parameter_bonds`,
//!   0x4077d0, and `prune_without_equal_parameter`, 0x407e00).
//! - `spline_controls`: `DCM2_imply_spline_control_constraints` (0x9ab940, decompiled lines 1061 and 1801).
//! - `implied_perpendiculars`: `DCM2_prune_imply_perpendiculars_from_circles_ellipses` (0x9e3690, decompiled lines
//!   983 and 1683).
//! - `circle_on_curve`: `DCM2_prune_implied_circle_on_curve` (0x9f1920, decompiled line 1232 and through
//!   `DCM2_prune_overconstrained_circle_and_ellipse_cases`, 0xa41d80, at line 1676).
//! - `circle_star_tangents`: the inline circle case of `LABEL_106` of 0xa41d80 (decompiled lines 1014 to 1088): a
//!   TANGENT of a circle to the star partner of a tangent line.
//! - `allowed_merge`: `DCM2_g_node_util::allowed_merge` (0x60b9d0) with its helpers, the test of the IDENTICAL of two
//!   points of the circle loop of `DCM2_strip_zero_diamonds`.
//! - `circle_case_9`: the line walk of 0xa41d80 with `prune_circle_case_9` (0xa2c690): the TANGENT of a second
//!   circle of the same radius to a line that is parallel to the line through the two centres.
//! - `ellipse_cases`: the ellipse cases of `DCM2_prune_overconstrained_circle_and_ellipse_cases` (0xa41d80, decompiled
//!   lines 1234 to 1869), with `DCM2_process_circle_ellipse_concentrics` (0xa0fb40) and
//!   `prune_ellipse_rigid_distances` (0xa2aa60).
//! - `ellipse_cardinal`: `DCM2_process_ellipse_cardinal_points` (0x454620, decompiled lines 997 and 1660) with the
//!   class `DCM2_ellipse_cardinal`.
//! - `implied_coincidences`: `DCM2_add_implied_line_point_coincidences` (0x9f2340, decompiled line 804) with
//!   `solve_geometry` (0x9eabd0) and `DCM2_fixed_finder` (0x4c2290).
//! - `implied_parallels`: the loop of slot 253 (`DCM2_d_node::add_implied_parallel`, 0x408890, decompiled lines 709
//!   to 785).
//! - `concentric_points`: `DCM2_imply_identical_concentric_points` (0xa3ed10, decompiled line 843) with
//!   `collect_concentric_points` (0xa2b710).
//! - `identical_circles`: `DCM2_prune_implied_identical_circles` (0xa3bd00, decompiled line 819).
//! - `identical_equal_distances`: `DCM2_prune_identical_equal_distances` (0x8c59b0, decompiled line 684) with
//!   `DCM2_prune_equal_distance_case_2` (0x87e600).
//! - `prune_identical`: `DCM2_prune_identical` (0xa405e0, decompiled lines 616 and 1577) with `gn_prune_identical`
//!   (0xa3f4e0) and `DCM2_id_pruner::do_prune` (0xa3e740).
//! - `symmetry_diamonds`: the diamond rule of `DCM2_symmetry_diamonds` (0xa79340, decompiled line 1199), with the
//!   symmetry tests of the g nodes in `symmetry_tests`.
//! - `pins`: `DCM2_constraints_implied_by_pin` (0x84ea50, decompiled line 1038) with `DCM2_concentric_pins`,
//!   `DCM2_tangent_pins`, and the pin ladder of `imply_simple_constraints` (0x84c9c0).
//! - `self_pattern_triangles`: `DCM2_self_pattern_triangles` (0x7f2e50), the first part of the pin rule.
//! - `pin_prune`: `DCM2_prune_implied_by_pin` (0x847600, decompiled line 1852) with the ladder of
//!   `DCM2_prune_repeated_constraint` (0x8e70d0) on the pins of the patterns.
//! - `zero_diamonds`: the search of `DCM2_zero_diamonds::find_all_diamonds` (0x37cfa0) in `DCM2_strip_zero_diamonds`
//!   (0x37d230, decompiled lines 1142 and 1189), with its abort tests and the measured path of its rules.
//! - `zero_diamond_circles`: the circle loop of `DCM2_strip_zero_diamonds` after the search (0x37d230, decompiled lines
//!   302 to 780): the IDENTICAL of two circles through three COINCIDENT points, and the tangent circles of
//!   `DCM2_zero_circle_diam_1_data::make_decision` (0x36a800).
//! - `zero_diamond_analysis`: the diamonds of `impose_coincidents_from_stacks` (0x37bbf0) with a start that is not a
//!   circle: `find_directly_constrained_line` (0x366f90), `analyse_diamond` (0x378ce0), and the new IDENTICAL.
//! - `symmetry_identicals`: the rules of a symmetry star d node in `strip_zero_triangles` (0xa288e0),
//!   `DCM2_imply_symmetry_identicals` (0xa63980) and `DCM2_symmetry_triangle` (0xa63fd0).
//! - `part_symmetries`: `DCM2_prune_part_symmetries` (0xa9b8d0, decompiled line 1915) with its sub-rules on the
//!   symmetry stars.
//! - `self_symmetry_triangle`: the rules of `self_symmetry_triangle` (0xa65070) for one pair of a type 41 star d node
//!   in `self_symmetry_triangles` (0xa7c860, decompiled lines 1026 and 1210).
//! - `parallel_geometry_symmetry`: `parallel_geometry_symmetry` (0xa7c090) in the first walk of
//!   `self_symmetry_triangles`.
//! - `pseudo_fixed_lines`: `DCM2_imply_constraints_to_pseudo_fixed_lines` (0x9e3900, decompiled line 918) with
//!   `pseudo_fixed_lines_case_1` (0x9dcdc0).
//! - `midpoint_identities`: `DCM2_replace_midpoint_with_identities` (0x6ee770, decompiled line 623) with the rules
//!   of `DCM2_midstar_preprocess`.
//! - `midpoint_polygon`: `DCM2_imply_from_midpoint_polygon` (0x6ef400, decompiled line 1249) with
//!   `is_midpoint_on_line_and_circle` (0x6e3ab0) and `stack_polygon` (0x6e3f10).
//! - `align_imply`: `DCM2_align_imply::imply_parallels_from_symmetries` (0x2674b0, decompiled line 691) with
//!   `DCM2_pp_alignment_handler::add_one` (0x85d390).
//! - `alignable_pairs`: the classes of `DCM2_alignable_pair` with `align_non_aligned_pairs` (0x266b10), for the
//!   alignment rules of the symmetry ladders.
//! - `pin_identical`: `DCM2_pin_implies_identical` (0x84ffe0, decompiled line 867) with `id_from_equal_mult`
//!   (0x84f9f0) and its pin loop.
//! - `closed_patterns`: `DCM2_determine_closed_circular_patterns` (0x7d68a0, step 3 of `DCM2_pin_implies_identical`)
//!   with `DCM2_closed_pattern_loop_processor` (0x7d6510) and `set_closed_circular` (0x7a49b0).
//! - `pattern_angle`: `DCM2_pattern_implies_angle` (0x7e5ba0, decompiled line 873) with `pattern_implies_parallel`
//!   (0x7d6a60), `imply_angles_from_closed_circular` (0x7d6e40), and `pattern_imply_prune_angle_case_one`
//!   (0x7e4f00).
//! - `collapsed_linear`: `DCM2_imply_collapsed_linear_pattern` (0x7e1c30, decompiled line 837) with
//!   `DCM2_pattern_node::collapse` (0x7a4680) and `zero_r_node` (0x7a0610).
//! - `conic_controls`: `DCM2_imply_and_prune_conic_control_constraints` (0x3146b0, decompiled lines 1434 and 1802)
//!   with its four static functions.

mod align_imply;
mod alignable_pairs;
mod allowed_merge;
mod circle_case_9;
mod circle_on_curve;
mod circle_star_tangents;
mod closed_patterns;
mod collapsed_linear;
mod concentric_points;
mod conic_controls;
mod ellipse_cardinal;
mod ellipse_cases;
mod equivalent_patterned;
mod equivalent_symmetric;
mod identical_circles;
mod identical_ellipses;
mod identical_equal_distances;
mod implied_by_symmetry;
mod implied_coincidences;
mod implied_parallels;
mod implied_perpendiculars;
mod imply_pattern_misc;
mod mark_misc_circles;
mod midpoint_identities;
mod midpoint_polygon;
mod parallel_geometry_symmetry;
mod parameter_bonds;
mod part_pins;
mod part_symmetries;
mod pattern_angle;
mod pattern_misc;
mod pin_identical;
mod pin_prune;
mod pins;
mod prune_identical;
mod pseudo_fixed_lines;
mod self_pattern_triangles;
mod self_symmetry_triangle;
mod singular_rewrite;
mod spline_controls;
mod spline_dependee_symmetry;
mod spline_tangents;
mod sym_top_diamond;
mod symmetric_rectangles;
mod symmetry_cases;
mod symmetry_diamonds;
mod symmetry_fans;
mod symmetry_identicals;
mod symmetry_implies_identical;
mod symmetry_ladder;
mod symmetry_late_guards;
mod symmetry_prune;
mod symmetry_prune_rules;
mod symmetry_q_classes;
mod symmetry_queries;
mod symmetry_self_rules;
mod symmetry_sym_sym;
mod symmetry_tests;
mod tangency_identical;
mod zero_diamond_analysis;
mod zero_diamond_angle;
mod zero_diamond_checker;
mod zero_diamond_circles;
mod zero_diamond_misc;
mod zero_diamonds;

pub use concentric_points::ConcentricPointLoop;
pub use identical_circles::{CircleLoopStep, IdenticalCircleLoop};
pub use pin_prune::RepeatingSymmetricLoop;
pub use pseudo_fixed_lines::PseudoFixedLineLoop;
pub(crate) use self_symmetry_triangle::TrianglePair;
pub use zero_diamond_analysis::ZeroDiamondLoop;
