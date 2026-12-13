//! The plan of a partition: `resolve_geometries` (0x64f210), `prepare_for_resolve` (0x64eaf0), and the main loop
//! `resolve_more` (0x64a0a0) with its level lists and its level-1 heap (notes sections 29, 31, 32, 34, 103, 107,
//! 115, and 119).
//!
//! `DCM_evaluate` and `DCM_re_evaluate` give the mode 1 (`DCM_STANDARD_SOLVE`). The port has the full path of
//! the mode 1. The paths of the other modes that are not short stop with the name of task K.5. The node functions
//! are in [`super::resolve`].

use std::collections::HashMap;

use dcm_frustum::app::Application;

use super::nodes::{GNode, Geometry};
use super::{Partition, System};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::{Arena, Id};
use crate::model::geometry::GeometryValue;
use crate::model::heap::Heap;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_all, move_to_head, move_to_list, nodes_of};
use crate::model::transform::Transform2d;
use crate::options::keys;
use crate::resolve::level1::{Level1Context, Level1Entry, Level1Nodes, level_1_sort_criterion};
use crate::resolve::rank::{RankGeometry, RankNode, relative_rank};
use crate::resolve::s_index::SIndexCase;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`).
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The type bits of a set geometry (0x4000380).
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The internal status 11 (`RESOLVED`) of a node.
const RESOLVED_STATUS: i32 = 11;

/// The heap object of the level-1 heap.
pub type Level1Item = Level1Entry<Id<GNode>>;

/// The state of the resolve stage of one partition. Each field gives its offset in `DCM2_idimension_system`.
#[derive(Debug, Default)]
pub struct PlanState {
    /// The level-1 list (+64): `add_to_level_1` moves each node of the heap here. The port makes it at the first
    /// solve.
    pub level_1_list: Option<Id<NodeList<GNode>>>,
    /// The unresolvable list (+88): `end_of_resolve` moves it into `unresolved_list`.
    pub unresolvable: Option<Id<NodeList<GNode>>>,
    /// The level-1 heap (+224)
    pub level_1_heap: Heap<Level1Item>,
    /// The heap objects of the level-1 heap
    pub level_1_items: Arena<Level1Item>,
    /// The hash table of the heap objects (+2832): the object of each node
    pub level_1_table: HashMap<Id<GNode>, Id<Level1Item>>,
    /// The undesirable heap (+232): `initialise_nodes` (0x640540) makes it with `level_1_sort_criterion`, as the
    /// level-1 heap
    pub undesirable_heap: Heap<Level1Item>,
    /// The heap objects of the undesirable heap
    pub undesirable_items: Arena<Level1Item>,
    /// The hash table of the heap objects of the undesirable heap (+2848)
    pub undesirable_table: HashMap<Id<GNode>, Id<Level1Item>>,
    /// The dword +2656: `resolve_more` writes 1
    pub dword_2656: i32,
    /// The byte +2660: `resolve_geometries` writes 0
    pub byte_2660: bool,
    /// The status of the active types table (global data +272 + 8·(+216)): `prepare_for_resolve` writes 2
    pub types_table_status: i32,
    /// The dwords +2512 and +2516: `prune_overconstrained` writes the class count plus the sum of
    /// `prune_equivalent`, and the count of the distance and equal radius classes. The constructor of a split child
    /// (0x35f530) adds 1 to +2512 and writes the result into the equal radius class (+156) of the child.
    pub class_counts: (i32, i32),
    /// The dword +2508: `pre_process_constraints` writes the result of `prune_identity` (the count of the identity
    /// classes). The constructor of a split child adds 1 and writes the result into the identity class (+144) of the
    /// child.
    pub identity_count: i32,
    /// The depth manager (+2608): `subdiagram_decomposition` (0x649990) resets it before its numeric step.
    pub depth_manager: super::decomposition::DepthManager,
    /// The dword +2528: `new_equal_size_class` (0x634ad0) adds 1 and gives the result as the class of a new equal
    /// size
    pub equal_size_classes: i32,
    /// The `DCM2_constraint_loop` objects that slot 89 of an EQUAL_DISTANCE d node (0x4664b0) puts into the loop
    /// list of the partition (+256): the two internal distances of each loop
    pub equal_distance_loops: Vec<[Id<super::nodes::DNode>; 2]>,
    /// The `DCM2_constraint_loop` objects that `lock_direction` (0x942240) puts into the loop list of the partition
    /// (+256): the internal PARALLEL of each loop. `clean_up_nodes` (0x640850) empties the loop list.
    pub lock_loops: Vec<Id<super::nodes::DNode>>,
    /// The `DCM2_constraint_loop` objects (kind 4, "prune_zero_triangle") that `zero_triangle` (0xa261c0) puts into the
    /// loop list of the partition (+256): the d nodes of the adds in their sequence. They are the COINCIDENT d node of
    /// the rule, the d nodes of `add_path(L, M, 1)` (0x318e10) before the make, the pruned COINCIDENT, and the new
    /// COINCIDENT of the two lines (the implied d node). `prune_excess_intersection_points` (0xa24080) and
    /// `zero_tangent_triangle` (0xa27cf0, the loops "zero_tangent_triangle" and "make_status_dependences") also put
    /// their loops here. `clean_up_nodes` (0x640850) empties the loop list.
    pub zero_triangle_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects that `DCM2_directed_distance_constructor::construct` (0x3bd930) puts into
    /// the loop list of the partition (+256): the original DISTANCE and the d nodes of the d stack of the
    /// constructor. Refer to [`super::directed::DirectedLoop`].
    pub directed_loops: Vec<super::directed::DirectedLoop>,
    /// The `DCM2_constraint_loop` objects ("implied_circle_on_line_1") that `implied_circle_on_line_1` (0x9e6900)
    /// puts into the loop list of the partition (+256): the d nodes of `add_implied_circle_on_line_1_loop` (0x9d8b70)
    /// with each path resolved at the time of the rule (the TANGENT of the circle C and the line L, the COINCIDENT of
    /// C and the point P, the COINCIDENT of P and the identity class of L, the COINCIDENT of P and the line M, and
    /// the d nodes of the seven paths), then the COINCIDENT of M and the centre of C. `clean_up_nodes` (0x640850)
    /// empties the loop list.
    pub circle_on_line_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("implied_circle_on_line_1") of the make of `implied_circle_on_line_1`
    /// (0x9e6900, `LABEL_49`): the calls of `add_implied_circle_on_line_1_loop` (0x9d8b70) with each path resolved to
    /// its d nodes, and the new COINCIDENT of `add_implied`. `clean_up_nodes` (0x640850) empties the loop list.
    pub circle_on_line_make_loops: Vec<super::graph_rules::IdenticalCircleLoop>,
    /// The `DCM2_constraint_loop` objects ("imply_identical_concentric_points") that
    /// `DCM2_imply_identical_concentric_points` (0xa3ed10) puts into the loop list of the partition (+256): the d
    /// nodes of the path between the two points and the new IDENTICAL. `clean_up_nodes` (0x640850) empties the loop
    /// list.
    pub concentric_point_loops: Vec<super::graph_rules::ConcentricPointLoop>,
    /// The `DCM2_constraint_loop` objects ("DCM2_prune_implied_identical_circles") that
    /// `DCM2_prune_implied_identical_circles` (0xa3bd00) puts into the loop list of the partition (+256): the calls on
    /// each loop before the make and the new IDENTICAL. `clean_up_nodes` (0x640850) empties the loop list.
    pub identical_circle_loops: Vec<super::graph_rules::IdenticalCircleLoop>,
    /// The `DCM2_constraint_loop` objects ("copy_bond") that `copy_bond` (0x9b52f0) puts into the loop list of the
    /// partition (+256): the splitting equivalence and its copy (the implied d node). `clean_up_nodes` (0x640850)
    /// empties the loop list.
    pub copy_bond_loops: Vec<[Id<super::nodes::DNode>; 2]>,
    /// The `DCM2_constraint_loop` objects ("DCM2_symmetry_ladder::propagate_ladder") that the imply mode of
    /// `propagate_ladder` (0xa9e600) puts into the loop list of the partition (+256): the d node of the ladder (the
    /// ladder +32) and the new d node of the rung (the implied d node). `clean_up_nodes` (0x640850) empties the loop
    /// list.
    pub symmetry_ladder_loops: Vec<[Id<super::nodes::DNode>; 2]>,
    /// The `DCM2_constraint_loop` objects ("zero_diamond") that `impose_coincidents_from_stacks` (0x37bbf0) puts into
    /// the loop list of the partition (+256): the calls on each loop and the new d node. `clean_up_nodes` (0x640850)
    /// empties the loop list.
    pub zero_diamond_loops: Vec<super::graph_rules::ZeroDiamondLoop>,
    /// The stack of g nodes of `DCM2_artificially_fixed` (the object at +3216, its stack at +1024), in its read order
    /// from the top. `fix_g_nodes` (0xb42a30) writes it, `unfix_and_resolve` (0xb41720) releases each node and takes
    /// the counted nodes off the top, and `is_this_AF` (0xb41a50) reads it. Refer to [`System::fix_g_nodes`].
    pub artificially_fixed: Vec<Id<GNode>>,
    /// The stack of p nodes of `DCM2_artificially_fixed` (its stack at +2080), in its read order from the top.
    /// `fix_p_nodes` (0xb41320) pushes each p node that it fixes, and `unfix_and_resolve` (0xb41720) releases each
    /// node and empties the stack. Refer to [`System::fix_p_nodes`].
    pub artificially_fixed_p_nodes: Vec<Id<super::p_node::PNode>>,
    /// The `DCM2_constraint_loop` objects ("imply_identical_ellipses_one") that `DCM2_imply_identical_ellipses`
    /// (0xa36ab0) puts into the loop list of the partition (+256): the calls on each loop before the make and the new
    /// IDENTICAL. `clean_up_nodes` (0x640850) empties the loop list.
    pub identical_ellipse_loops: Vec<super::graph_rules::IdenticalCircleLoop>,
    /// The `DCM2_constraint_loop` objects ("pseudo_fixed_lines_case_1") that `pseudo_fixed_lines_case_1` (0x9dcdc0)
    /// puts into the loop list of the partition (+256): the calls on each loop. `clean_up_nodes` (0x640850) empties
    /// the loop list.
    pub pseudo_fixed_line_loops: Vec<super::graph_rules::PseudoFixedLineLoop>,
    /// The `DCM2_constraint_loop` objects ("DCM2_add_implied_line_point_coincidences") that
    /// `DCM2_add_implied_line_point_coincidences` (0x9f2340) puts into the loop list of the partition (+256): the calls
    /// on each loop before the make and the new COINCIDENT. `clean_up_nodes` (0x640850) empties the loop list.
    pub implied_coincidence_loops: Vec<super::graph_rules::IdenticalCircleLoop>,
    /// The `DCM2_constraint_loop` objects ("imply_ed_case_2") that `imply_ed_constraints_case_2` (0x8ce850) puts into
    /// the loop list of the partition (+256): the calls on each loop after the make, and the new IDENTICAL.
    /// `clean_up_nodes` (0x640850) empties the loop list.
    pub zero_equal_distance_loops: Vec<super::graph_rules::IdenticalCircleLoop>,
    /// The nodes with the bit of the `DCM2_auto_reset_flag` of `resolve_more` (0x64a0a0, the decompiled line 212):
    /// `resolve_level` (0x637bb0) marks a node with a low s index in the singular mode, and `DCM2_scalable` reads the
    /// flag. The destructor at the end of `resolve_more` clears the bit of each node.
    pub resolve_flag: std::collections::BTreeSet<Id<GNode>>,
    /// The `DCM2_constraint_loop` objects ("DCM2_repeating_constraint::prune_symmetric") of the prune of a symmetric
    /// repeat (0x8e6530). Each loop has `add_path` steps. `clean_up_nodes` (0x640850) empties the loop list.
    pub repeating_symmetric_loops: Vec<super::graph_rules::RepeatingSymmetricLoop>,
    /// The `DCM2_constraint_loop` objects ("DCM2_imply_symmetry_identicals" and
    /// "DCM2_self_symmetry_identical::process") of the rules of a symmetry star d node in `strip_zero_triangles`
    /// (0xa288e0): the star d node (its `add` gives the star), the d nodes of the `add_path` after the make, and the
    /// new d node. `clean_up_nodes` (0x640850) empties the loop list.
    pub symmetry_identical_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects (kind 2, "DCM2_symmetric_d_node::prepare_for_resolve") that slot 89 of a
    /// SYMMETRIC d node (0x413700) puts into the loop list of the partition (+256): the SYMMETRIC d node, the third
    /// d node of its star, and the new equal radius d node of two circles. Also the loops of the type 3 of the two
    /// symmetry branches of `split_angular` (0x902220): the new SYMMETRIC d node and the third d node of the old star.
    /// `clean_up_nodes` (0x640850) empties the loop list.
    pub symmetry_star_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("DCM2_imply_zero_radii") that `DCM2_imply_zero_radii` (0xa1ef80) puts into
    /// the loop list of the partition (+256): refer to [`super::zero_radii::ZeroRadiusLoop`]. `clean_up_nodes`
    /// (0x640850) empties the loop list.
    pub zero_radius_loops: Vec<super::zero_radii::ZeroRadiusLoop>,
    /// The `DCM2_constraint_loop` objects ("imply_half_hotdogs") that `DCM2_imply_half_hotdogs` (0xa0e6c0) and its
    /// `add_constraint_loop` (0x9fb1f0) put into the loop list of the partition (+256): the d nodes of the adds and
    /// of the paths, each path read after the make. `clean_up_nodes` (0x640850) empties the loop list.
    pub half_hotdog_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("prune_circle_case_9") that `prune_circle_case_9` (0xa2c690) puts into the
    /// loop list of the partition (+256): the d nodes of the adds and of the paths. `clean_up_nodes` (0x640850)
    /// empties the loop list.
    pub circle_case_9_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("prune_coi_on_self_symmetric_circle") of
    /// `prune_coi_on_self_symmetric_circle` (0xa69010): the d nodes of the adds and of the path. `clean_up_nodes`
    /// (0x640850) empties the loop list.
    pub self_symmetric_circle_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("imply_equal_radii_from_rigid_radii") of
    /// `DCM2_imply_equal_radii_from_rigid_radii` (0x8dd550): the two RADIUS r nodes and the new EQUAL_RADIUS.
    /// `clean_up_nodes` (0x640850) empties the loop list.
    pub rigid_radii_loops: Vec<super::rigid_radii::RigidRadiiLoop>,
    /// The `DCM2_constraint_loop` objects ("imply_zero_radius_circle_case_1") of
    /// `DCM2_constraints_implied_by_zero_radius_circles` (0xa0d600): the d nodes of the path from the circle to its
    /// centre, the COINCIDENT of the point, and the new IDENTICAL. `clean_up_nodes` (0x640850) empties the loop list.
    pub zero_radius_circle_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("prune_equal_distances_defined_by_rigid_radius") of
    /// `DCM2_prune_equal_distances_defined_by_rigid_radius` (0x880710): the v nodes of its loop stack, from the top.
    /// `clean_up_nodes` (0x640850) empties the loop list.
    pub rigid_radius_loops: Vec<Vec<super::nodes::VNode>>,
    /// The `DCM2_constraint_loop` objects ("imply_ed_case_fourteen") of `imply_ed_case_14` (0x8bf430): the internal
    /// distance, the TANGENT and the COINCIDENT d nodes, the d nodes of the three paths, and the new internal
    /// distance. `clean_up_nodes` (0x640850) empties the loop list.
    pub ed_case_14_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("circle_coincident_due_to_symmetry") of
    /// `DCM2_constraints_implied_by_symmetry` (0xa7ca30): the star d node, the two COINCIDENT d nodes, the path of the
    /// concentric point and the circle, and the new COINCIDENT. `clean_up_nodes` (0x640850) empties the loop list.
    pub circle_symmetry_loops: Vec<Vec<Id<super::nodes::DNode>>>,
    /// The `DCM2_constraint_loop` objects ("imply_angles_from_closed_circular") of `add_dependency_to_r_node`
    /// (0x7c16d0): the value r node of the closed circular pattern, the d nodes of the pattern path, and the new
    /// PARALLEL or PERPENDICULAR. Also the loops "DCM2_determine_closed_circular_patterns" of `process_loops`
    /// (0x7d5e90): the r node of the pattern value and the d nodes of the dependencies. `clean_up_nodes` (0x640850)
    /// empties the loop list.
    pub closed_circular_angle_loops: Vec<Vec<super::nodes::VNode>>,
    /// The `DCM2_constraint_loop` objects (kind 1) "DCM2_imply_collapsed_linear_pattern" of the static
    /// `imply_collapsed_linear_pattern` (0x7c6f70), "DCM2_pattern_node::collapse" of `DCM2_pattern_node::collapse`
    /// (0x7a4680), and "DCM2_closed_pattern_loop_processor::collapse_pattern_bonds_from" (0x7d4380): the v nodes of
    /// the adds and of the paths, read at the time of the rule. `clean_up_nodes` (0x640850) empties the loop list.
    pub collapse_loops: Vec<Vec<super::nodes::VNode>>,
    /// The `DCM2_constraint_loop` objects (kind 2) "conic_apex_coincidence" of `conic_apex_coincidence` (0x3129d0): the
    /// two COINCIDENT d nodes, the two TANGENT d nodes, the path of the two points, and the new COINCIDENT.
    /// `clean_up_nodes` (0x640850) empties the loop list.
    pub conic_control_loops: Vec<Vec<super::nodes::VNode>>,
    /// The `DCM2_constraint_loop` objects (kind 0) "DCM2_rewrite_singular::process_point_case_2(implied)" and
    /// "(occ)" of `replace_point_distances` (0x925650): the pruned DISTANCE, and the new DISTANCE or the COINCIDENT
    /// d node and the existing DISTANCE. `clean_up_nodes` (0x640850) empties the loop list.
    pub singular_loops: Vec<Vec<super::nodes::VNode>>,
    /// The `DCM2_constraint_loop` objects "imply_sym_axes_pat_centre", "imply_pattern_misc_case_23" (kind 1), and
    /// "imply_tangent_line_to_patterned_circles" (kind 0) of `DCM2_imply_pattern_misc` (0x7f8160): the v nodes of the
    /// adds and of the paths, read at the time of the rule. `clean_up_nodes` (0x640850) empties the loop list.
    pub pattern_misc_loops: Vec<Vec<super::nodes::VNode>>,
}

/// The four temporary lists of `resolve_more`: I, Z, P, and U.
#[derive(Clone, Copy, Debug)]
struct LevelLists {
    /// `immediate_list`
    immediate: Id<NodeList<GNode>>,
    /// `level_0_list`
    level_0: Id<NodeList<GNode>>,
    /// `level_1_pending_list`
    pending: Id<NodeList<GNode>>,
    /// `level_undesirable_list`
    undesirable: Id<NodeList<GNode>>,
}

/// One of the two heaps of the resolve stage. The two heaps use `level_1_sort_criterion` (0x62db50).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum LevelHeap {
    /// The level-1 heap (+224) and its hash table (+2832)
    Level1,
    /// The undesirable heap (+232) and its hash table (+2848)
    Undesirable,
}

/// The node facts that the level-1 comparison reads.
struct Facts<'a, F> {
    /// The system
    system: &'a System<F>,
}

impl<F: Application> Level1Nodes<Id<GNode>> for Facts<'_, F> {
    fn s_value(&self, node: &Id<GNode>) -> f64 {
        self.system.g_nodes[*node].s_index
    }
    fn own_depth(&self, node: &Id<GNode>) -> i32 {
        self.system.g_nodes[*node].depth
    }
    /// `worst_depth` (0x62d7d0): the own depth (+272) with the depths of the nodes of slot 172
    /// ([`System::get_what_will_be_resolved`]), the signed maximum (`pmaxsd`). O(n·b) in the nodes of slot 172.
    fn worst_depth(&self, node: &Id<GNode>) -> i32 {
        let system = self.system;
        crate::resolve::level1::worst_depth(
            system.g_nodes[*node].depth,
            system
                .get_what_will_be_resolved(*node)
                .into_iter()
                .map(|g| system.g_nodes[g].depth),
        )
    }
    /// `draggable_index` (0x5eec70): refer to [`System::draggable_index`].
    fn draggable_index(&self, node: &Id<GNode>) -> i32 {
        self.system.draggable_index(*node)
    }
    fn geometry_kind(&self, node: &Id<GNode>) -> GeometryKind {
        self.system.geometry(*node).kind
    }
    fn relative_rank(&self, node: &Id<GNode>, other: &Id<GNode>) -> i32 {
        let r = &self.system.globals.resolutions;
        let a = RankFacts::of(self.system, *node);
        let b = RankFacts::of(self.system, *other);
        relative_rank(&a, &b, r.linear, r.angular)
    }
}

/// The rank facts of one g node of the slice: a geometry node or a variable g node, not an external equal distance,
/// and not a t node. The second value is the geometry with its cached value and its transform slots (`None` with no
/// cached value), and the fourth value is the view of the present apply-transforms state. The third value is the
/// value of a variable g node in the present apply state (`variable_g_value_of`), or `None`.
///
/// `DCM2_gm_relative_rank` (0x5c2250) reads each value with the transform of the present state (the argument 1 of
/// the slots 51, 54, 57, 58, 169, and 172). In a drag, the dragged point and its split copies have the transform to
/// the target (`set_drag_transform`). Thus the rank compares the target positions (measured with `gdb` in the CAD seed
/// 16445: the copy 50 of the dragged point 9 at its target ranks before the point 6). A part child has no cache: each
/// read of its line records a read of the application (`record_frustum_read`).
struct RankFacts<'a>(&'a Geometry, Option<BondGeometry<'a>>, Option<f64>, ViewContext);

impl<'a> RankFacts<'a> {
    /// Make the rank facts of a g node. O(k) in the copies.
    fn of<F: Application>(system: &'a System<F>, g: Id<GNode>) -> Self {
        let variable = super::variables::variable_g_value_of(&system.g_nodes[g], system.globals.apply_state);
        let bond = system.read_value(g).is_some().then(|| system.bond_geometry(g));
        Self(system.geometry(g), bond, variable, system.bond_globals().view)
    }
}

impl RankGeometry for RankFacts<'_> {
    fn kind(&self) -> GeometryKind {
        self.0.kind
    }
    fn creation_number(&self) -> i32 {
        self.0.creation_number
    }
    /// Slot 51, `line_base_point(true)`.
    fn line_base_point(&self) -> d3u::geom::Vec2 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Line { .. },
                    ..
                },
            ) => bond.line_base_point(&self.3),
            _ => d3u::geom::Vec2::ZERO,
        }
    }
    /// Slot 169, `value(true)`: the position of a point, or the centre of a circle or of an ellipse.
    fn position(&self) -> d3u::geom::Vec2 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Point { .. } | GeometryValue::Circle { .. } | GeometryValue::Ellipse { .. },
                    ..
                },
            ) => bond.value(&self.3),
            _ => d3u::geom::Vec2::ZERO,
        }
    }
    /// Slot 54, `circle_radius(true)`.
    fn radius(&self) -> f64 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Circle { .. },
                    ..
                },
            ) => bond.radius(&self.3),
            _ => 0.0,
        }
    }
    /// Slot 57 of an ellipse, `ellipse_major_radius(true)`.
    fn major_radius(&self) -> f64 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Ellipse { .. },
                    ..
                },
            ) => bond.ellipse_major_radius(&self.3, true),
            _ => 0.0,
        }
    }
    /// Slot 58 of an ellipse, `ellipse_minor_radius(true)`.
    fn minor_radius(&self) -> f64 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Ellipse { .. },
                    ..
                },
            ) => bond.ellipse_minor_radius(&self.3, true),
            _ => 0.0,
        }
    }
    /// Slot 172, `direction(true, true)` of a line or of an ellipse.
    fn direction(&self) -> d3u::geom::Vec2 {
        match &self.1 {
            Some(
                bond @ BondGeometry {
                    value: GeometryValue::Line { .. } | GeometryValue::Ellipse { .. },
                    ..
                },
            ) => bond.direction(&self.3),
            _ => d3u::geom::Vec2::ZERO,
        }
    }
}

impl RankNode for RankFacts<'_> {
    type Geometry = Self;
    /// Slot 310 (`variable_g`): only a `DCM2_variable_g_node` (0x287ba0) gives the node.
    fn is_variable(&self) -> bool {
        self.2.is_some()
    }
    fn is_external_equal_distance(&self) -> bool {
        false
    }
    fn is_t_node(&self) -> bool {
        false
    }
    fn geometry(&self) -> &Self {
        self
    }
    fn variable_value(&self) -> f64 {
        self.2
            .unwrap_or_else(|| panic!("the value (0xb7d720) of a node that is not a variable g node"))
    }
}

impl<F: Application> System<F> {
    /// Slot 141 of the g node `a` with the node `b`: `DCM2_g_node::relative_rank` (0x591450) and the overrides of
    /// the variable g node, with the rank facts of the level-1 order. O(k) in the copies.
    ///
    /// A size of the application has its own slot 141 ([`Self::external_relative_rank`]). The base function and the
    /// function of a variable give the negated rank of a size `b` against `a` (the base) or 1 (a variable, because a
    /// size is not a variable). The rank facts give `false` for slot 149, thus this function selects the size first.
    pub(crate) fn g_relative_rank(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        let variable = |g: Id<GNode>| super::variables::variable_g_value_of(&self.g_nodes[g], self.globals.apply_state);
        if variable(a).is_none() {
            if self.is_external_equal_dist(a) {
                return self.external_relative_rank(a, b);
            }
            if self.is_external_equal_dist(b) {
                return -self.external_relative_rank(b, a);
            }
        }
        let r = &self.globals.resolutions;
        relative_rank(&RankFacts::of(self, a), &RankFacts::of(self, b), r.linear, r.angular)
    }

    /// `DCM2_external_equal_dist::relative_rank(other)` (slot 141, 0x4bdcd0) of the size `a`. O(1).
    ///
    /// The port has no t node (slot 279 of `b`). If `b` is not a size (slot 149), the result is 1. Else the sizes s
    /// (slot 377) of `a` and of `b` give 1 if s(a) is not more than s(b) (`comisd` with `jbe` at 0x4bdd42: a NaN gives
    /// 1), else −1.
    fn external_relative_rank(&self, a: Id<GNode>, b: Id<GNode>) -> i32 {
        if !self.is_external_equal_dist(b) {
            return 1;
        }
        if crate::branch::jbe(self.equal_scalar_size(a), self.equal_scalar_size(b)) {
            1
        } else {
            -1
        }
    }

    /// The level-1 list (+64) and the unresolvable list (+88) of a partition. The port makes them at the first
    /// call, and the owner map gets them.
    pub(crate) fn plan_lists(&mut self, p: Id<Partition>) -> (Id<NodeList<GNode>>, Id<NodeList<GNode>>) {
        let plan = &self.partitions[p].plan;
        if let (Some(a), Some(b)) = (plan.level_1_list, plan.unresolvable) {
            return (a, b);
        }
        let (a, b) = (
            self.g_lists.insert(NodeList::new()),
            self.g_lists.insert(NodeList::new()),
        );
        self.owner.insert(a, p);
        self.owner.insert(b, p);
        let plan = &mut self.partitions[p].plan;
        (plan.level_1_list, plan.unresolvable) = (Some(a), Some(b));
        (a, b)
    }

    /// `DCM2_idimension_system::resolve_geometries(0, null, 0, false, false)` (0x64f210, notes sections 29 and
    /// 119.3): the plan of a partition. The result is `false` if the preparation or `resolve_more` stops.
    ///
    /// The steps that do nothing for the slice, with the condition:
    ///
    /// - The `DCM2_spline_freedoms` object: no spline. `solving_for_foa`: false.
    ///
    /// `store_hub_gnode_data` (0x81eae0) runs after the preparation: refer to [`crate::pgm::hub_resolve`].
    /// - `DCM2_artificially_fixed::do_fix` (0xb43ef0, [`Self::do_fix`]) outside the modes 4 and 5: `fix_g_nodes`
    ///   (0xb42a30) acts only on a 2D pattern node in `resolved_list`, and `fix_p_nodes` (0xb41320) acts only with the
    ///   option 10290 at 1 ([`Self::fix_p_nodes`]). `gdb` measured a call for each partition.
    /// - `unfix_and_resolve` (0xb42550): no fixed spline freedom. With a fix of `do_fix`, it calls
    ///   `DCM2_artificially_fixed::unfix_and_resolve(n == 0)` ([`Self::unfix_artificially_fixed`]) first.
    /// - After `end_of_resolve`, [`Self::update_degree_of_singularity`] (0x97d050) writes +3088 = 0 and adds the
    ///   singular counts of the numerical nodes (slot 124) of `resolved_list`. Slot 81 (`update_solve_sigs`) of each
    ///   resolved node gives no callback: it writes the solve statuses ([`Self::update_solve_sigs`]).
    ///
    /// O(n²) in the nodes for the slice: each resolve tests the partners again.
    pub fn resolve_geometries(&mut self, p: Id<Partition>) -> bool {
        self.resolve_geometries_with(p, &[], false)
    }

    /// `DCM2_idimension_system::resolve_geometries(n, list, n, false, jiggle)` (0x64f210): the call of `drag`
    /// (0x438850) gives the dragged nodes and `jiggle` = `true`. O(n²) in the nodes, as [`Self::resolve_geometries`].
    ///
    /// The drag steps (the decompiled lines 32 thru 50 and 109 thru 126):
    ///
    /// - The jiggle flag of `prepare_for_resolve` is `jiggle` outside the modes 4 and 5, and without `use_t_nodes`.
    /// - After `prepare_for_resolve`, with `jiggle`: `jiggle_dragged_geometries(false, false)` again if the jiggle
    ///   flag of `prepare_for_resolve` was clear or the global data has a fixed node (+0).
    /// - Then [`Self::do_fix`] outside the modes 4 and 5 (`solving_for_foa` is false).
    /// - `resolve_more` gets `true` only for an empty list with no fix of `do_fix`, because no spline freedom is
    ///   fixed.
    /// - With a fix of `do_fix`: `DCM2_idimension_system::unfix_and_resolve(n, sf, true)` (0xb42550) calls
    ///   [`Self::unfix_artificially_fixed`] with `true` for an empty list (n = 0, no spline freedom), else with
    ///   `false`. Then, with a drag command (3 or 5): its drag part, [`Self::unfix_and_resolve`]. `gdb` measured the
    ///   `wide` model of the seed 2932: the fixed p node of a NORMAL gives `unfix_and_resolve(false)` in each drag.
    /// - With the second jiggle: geometry slot 27 (`reset_transform(false)`) on each listed node with a drag status
    ///   that is not 4.
    ///
    /// # Panics
    ///
    /// For a fix of `do_fix` in the mode 3, which no scenario measured (task K.3).
    pub fn resolve_geometries_with(&mut self, p: Id<Partition>, list: &[Id<GNode>], jiggle: bool) -> bool {
        self.resolve_geometries_counted(p, list, !list.is_empty(), jiggle)
    }

    /// `DCM2_idimension_system::resolve_geometries(n, list, 0, false, false)` (0x64f210): the call of `evaluate`
    /// (0x64f570) and of `re_evaluate_compute` (0x64f940). The list goes only to `prepare_for_resolve`, because the
    /// third argument (the count of the nodes that `resolve_more` and `unfix_and_resolve` read) is 0. O(n²) in the
    /// nodes, as [`Self::resolve_geometries`].
    ///
    /// # Panics
    ///
    /// Where [`Self::resolve_geometries_with`] panics.
    pub fn resolve_geometries_listed(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        self.resolve_geometries_counted(p, list, false, false)
    }

    /// `resolve_geometries(n, list, k, false, jiggle)` (0x64f210), with `counted` for k > 0. Refer to
    /// [`Self::resolve_geometries_with`]. O(n²) in the nodes.
    fn resolve_geometries_counted(
        &mut self,
        p: Id<Partition>,
        list: &[Id<GNode>],
        counted: bool,
        jiggle: bool,
    ) -> bool {
        // With `use_t_nodes`, the original clears the two flags of the jiggle (decompiled lines 34 thru 40).
        let first = jiggle && !matches!(self.partitions[p].mode, 4 | 5) && !self.use_t_nodes(p);
        if !self.prepare_for_resolve_with(p, list, first) {
            return false;
        }
        self.partitions[p].plan.byte_2660 = false;
        self.store_hub_gnode_data_of(p);
        let second = jiggle && (!first || self.partitions[p].global_data.fixed != 0);
        if second {
            self.jiggle_dragged_geometries(p, false, false);
        }
        // With `solving_for_foa`, the original calls no `do_fix` (decompiled lines 53 thru 61).
        let fixed = !matches!(self.partitions[p].mode, 4 | 5) && !self.solving_for_foa(p) && self.do_fix(p);
        assert!(
            !fixed || self.partitions[p].mode != 3,
            "the artificially fixed nodes of do_fix (0xb43ef0) in the mode 3 come with task K.3"
        );
        if !self.resolve_more(p, !fixed && !counted) {
            return false;
        }
        if self.globals.all_numerical && counted {
            self.resolve_isolated_dragged_nodes(p, list.len());
        }
        if fixed && !self.unfix_artificially_fixed(p, !counted) {
            return false;
        }
        if self.is_dragging(p) && !self.unfix_and_resolve(p) {
            return false;
        }
        if second {
            for &g in list {
                if self.drag_status(g) != super::drag_plan::DRAG_NOT_APPLIED {
                    self.reset_transform(g, false);
                }
            }
        }
        self.end_of_resolve(p);
        self.update_degree_of_singularity(p);
        // Slot 81 (`update_solve_sigs`) of each node of the resolved list, from the head.
        self.update_solve_sigs(p);
        true
    }

    /// The step of `resolve_geometries` (0x64f210, the decompiled lines 82 thru 96, 0x64f38e thru 0x64f421) after
    /// `resolve_more`, with the manager globals byte +237 (`DCM2_set_all_numerical`) and `count` > 0 dragged nodes.
    /// O(count).
    ///
    /// Each of the first `count` dragged nodes (+2560) with no active bond (the count +16 of the list +168), no set
    /// type bit (0x4000380), a drag status that is not 4, and a status that is not 11 gets slot 29
    /// (`DCM2_g_node::set_status(11, false)`, 0x930f20). Thus `unfix_drag_freedom` then sees a resolved node and
    /// makes no drag partner.
    ///
    /// Measured with `gdb` in the feat session 1219 (the drag of the line app#20 at the step 10): the numeric
    /// subdiagram of the two points resolves the bonds of the line, and this step writes the status 11 at 0x64f41b.
    /// Then `unfix_line_rotate` (0xb41140) gives 0, and no subdiagram of the line and its partner follows.
    fn resolve_isolated_dragged_nodes(&mut self, p: Id<Partition>, count: usize) {
        let nodes: Vec<Id<GNode>> = self.partitions[p]
            .drag_arrays
            .nodes
            .iter()
            .copied()
            .take(count)
            .collect();
        for g in nodes {
            let isolated = self.g_nodes[g].bond_counts.0[0] == 0;
            let set = self.geometry(g).type_bit & SET_TYPE_BITS != 0;
            if isolated
                && !set
                && self.drag_status(g) != super::drag_plan::DRAG_NOT_APPLIED
                && self.s_status(g) != RESOLVED_STATUS
            {
                self.set_g_status(g, RESOLVED_STATUS);
            }
        }
    }

    /// `DCM2_idimension_system::prepare_for_resolve(n, list, false, false)` (0x64eaf0, notes sections 103.4 and
    /// 119). O(n) for the slice.
    ///
    /// The calls that do nothing for the slice, with the condition:
    ///
    /// - [`Self::process_simple_dependence_constraints`] comes first. The manager globals byte +247 is 0.
    /// - `prepare_drag`, `apply_drag`, and the drag analyser: only with a drag command (refer to
    ///   [`Self::prepare_for_resolve_with`]).
    /// - Slot 3 of +3280: the pointer is null.
    /// - [`Self::pre_process_constraints`] (0x644050): ported, with the gates of its calls in its doc. Then
    ///   [`Self::pre_resolve`] and [`Self::replace_2d_patterns`].
    /// - [`Self::pre_resolve`]: it does nothing for the slice.
    /// - [`Self::prune_overconstrained`] has the two steps of the slice: the equivalence classes and their buckets.
    /// - The non-rigid sets: the counts of the global data +104, +108, and +112 are 0.
    /// - `pre_res_dim_list` and `pre_res_sys_dim_list` go back to the dimension lists after the first abort test
    ///   ([`Self::move_pre_res_lists_back`]). Then option 1038100 makes the model box of the g2 globals (+72,
    ///   [`super::model_box`]).
    /// - [`Self::count_constraints`] (0x64ce10) runs after `set_depths` without a drag. It writes the balance of the
    ///   partition (+2428, +2448, +2452, and +2456), which the resolve does not read (notes section 119.6).
    /// - `process_help_parameters`: no `equal_para` node. The partial resolve is not permitted.
    ///
    /// With [`Self::chain_solving`], [`Self::chain_finder_find`] runs after the second abort test. Then the localised
    /// modes 4 and 5 call [`Self::set_depths_for_localised_solving`]. The
    /// function does three abort tests (0x64ec23, 0x64efdc, and 0x64f123): after `prune_overconstrained`, after the
    /// drag steps, and at the end (step 18).
    ///
    /// # Panics
    ///
    /// For the panics of the model box (`make_model_box`), and for a closed chain that the chain finder
    /// divides (task K.6b).
    pub fn prepare_for_resolve(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        self.prepare_for_resolve_with(p, list, false)
    }

    /// `DCM2_idimension_system::prepare_for_resolve(n, list, false, jiggle)` (0x64eaf0) with the drag steps (notes
    /// section 103.4): with a drag command (3 or 5), [`Self::prepare_drag_nodes`] before `pre_process_constraints`
    /// and [`Self::apply_drags`] after the status of the types table. With `jiggle`,
    /// `jiggle_dragged_geometries(false, false)` runs after `pre_resolve`. A drag skips [`Self::count_constraints`]. O(n),
    /// as [`Self::prepare_for_resolve`].
    pub fn prepare_for_resolve_with(&mut self, p: Id<Partition>, list: &[Id<GNode>], jiggle: bool) -> bool {
        self.process_simple_dependence_constraints(p);
        // The manager globals byte +247 (`DCM2_set_maintain_dependee_constraints`, 1 by default).
        if self.globals.backdoor.maintain_dependee_constraints {
            let unknown = self.partitions[p].unknown;
            self.initialise_dependee_solvers(unknown);
        }
        let drag = self.is_dragging(p);
        if drag {
            self.prepare_drag_nodes(p);
        }
        self.pre_process_constraints(p);
        self.pre_resolve(p);
        // 0x64ebd3: `replace_2d_patterns`.
        self.replace_2d_patterns(p);
        if jiggle {
            self.jiggle_dragged_geometries(p, false, false);
        }
        if !self.prune_overconstrained(p) {
            return false;
        }
        if self.user_abort(false) {
            return false;
        }
        // 0x64edd8 and 0x64edeb: the pre-resolve lists go back to the dimension lists.
        self.move_pre_res_lists_back(p);
        // 0x64edf0 thru 0x64ee58: option 1038100 replaces the model box of the g2 globals (+72).
        if self.globals.options.flag(X2D_BEHAVIOUR) {
            self.globals.x2d_model_box = Some(self.make_model_box(p));
        }
        if !self.set_depths(p, list) {
            return false;
        }
        // 0x64ee75 thru 0x64ee81 and 0x64f0a3: without a drag, `count_constraints`.
        if !drag {
            self.count_constraints(p);
        }
        self.set_types_status(p, crate::system::type_classes::TtStatus::READ_ONLY);
        if drag {
            self.apply_drags(p);
        }
        if self.user_abort(false) {
            return false;
        }
        if self.chain_solving(p) {
            self.chain_finder_find(p);
        }
        // 0x64f0f6: `collection_of_partial_resolving_allowed` is false, thus the localised modes 4 and 5 call
        // `set_depths_for_localised_solving` with `a3` for a move (the last command 4 or 7).
        let partition = &self.partitions[p];
        if matches!(partition.mode, 4 | 5) {
            let a3 = matches!(partition.last_command, 4 | 7);
            self.set_depths_for_localised_solving(p, list, a3);
        }
        // Step 18: the third abort test (0x64f123). The result is `true` if no abort occurs.
        !self.user_abort(false)
    }

    /// `DCM2_idimension_system::chain_solving()` (0x2d98d0): option 10180 (`FCHAIN_SOLVING`, the manager function
    /// 0x68b980) is on, and the mode of the partition is not 2 (`DCM_RELAXATION_SOLVE`). Measured with `gdb` in
    /// `api_2016_30`: the drag of `DCM_old_transform_and_evaluate3` in the mode 2 calls no function of the chain
    /// finder. O(1).
    #[must_use]
    pub fn chain_solving(&self, p: Id<Partition>) -> bool {
        self.globals.options.flag(keys::CHAIN_SOLVING) && self.partitions[p].mode != 2
    }

    /// `DCM2_idimension_system::pre_resolve()` (0x864d40, notes section 31.2, step 5). O(1) for the slice.
    ///
    /// The byte +2723 is 1 during the call and 0 at the end. The slice has no reader of it, thus the port has no
    /// field. The original has two branches:
    ///
    /// - With a localised mode, with the manager globals byte +234 clear, or with `solving_for_foa`:
    ///   `just_pre_resolve_patt2d_nodes` (0x85f920) on `unknown_list`. It acts only on the nodes of the type 25 (2D
    ///   pattern), and the slice has none.
    /// - Else: `DCM2_pre_resolve_general` if the last command (+2800) is not 8 or 9, and if the converted option
    ///   10280 is not 2 or 3 or the mode m is not 0. Then `DCM2_pre_resolve_2d_patterns`.
    ///
    /// The port has no field for the manager globals byte +234. With the options of the oracle the second branch
    /// runs: `gdb` shows `DCM2_pre_resolve_2d_patterns` in `p4_pattern_2d`. The first-order test takes the first
    /// branch ([`Self::solving_for_foa`]).
    ///
    /// # Panics
    ///
    /// For a localised mode (4 or 5) or `solving_for_foa` with a 2D pattern node: `just_pre_resolve_patt2d_nodes`
    /// (0x85f920) comes with task B.4.
    pub fn pre_resolve(&mut self, p: Id<Partition>) {
        // `a_localised_solving_mode` (0x635b20): the first branch, which acts only on the 2D pattern nodes.
        if matches!(self.partitions[p].mode, 4 | 5) || self.solving_for_foa(p) {
            assert!(
                self.partitions[p].global_data.patterns == 0,
                "just_pre_resolve_patt2d_nodes (0x85f920) of a localised mode or of the first-order test comes with \
                 task B.4"
            );
            return;
        }
        let partition = &self.partitions[p];
        if !matches!(partition.last_command, 8 | 9) {
            // `conv_pre_resolving_level` (0x336230): the option values 1 to 4 give 0 to 3. The default 4 gives 3.
            let level = self.globals.options.get(keys::PRE_RESOLVE_LEVEL);
            // The unsigned test `level − 2 > 1` of the original.
            if !(2..=3).contains(&level) || partition.mode != 0 {
                self.pre_resolve_general(p, level);
            }
        }
        self.pre_resolve_2d_patterns(p);
    }

    /// The entry test of `DCM2_pre_resolve_general` (0x861a20, 0x861a7d thru 0x861a9f and 0x861d90 thru
    /// 0x861da8). O(1).
    ///
    /// For a converted level that is not 1 to 3, the function returns if the global data count +168 (the type 30)
    /// is 0. For the levels 1 to 3, it returns if the sum of the counts +52 (SYMMETRIC), +80 (PATTERNED), and +168 is
    /// 2 or less. Else the body follows: refer to `pre_resolve_general_body` (`pre_resolve_general.rs`).
    ///
    /// # Panics
    ///
    /// Where the body panics.
    fn pre_resolve_general(&mut self, p: Id<Partition>, level: i32) {
        let data = &self.partitions[p].global_data;
        // The unsigned test `level − 1 > 2` (`ja` at 0x861a83).
        let returns = if !(1..=3).contains(&level) {
            data.type_30 == 0
        } else {
            data.symmetric + data.patterned + data.type_30 <= 2
        };
        if !returns {
            self.pre_resolve_general_body(p, level);
        }
    }

    /// `DCM2_pre_resolve_2d_patterns(sys)` (0x86a6e0): the function returns if the global data count +84 (the type
    /// 25) is 0 or `unknown_list` is empty (decompiled lines 402 to 408). Else the body follows
    /// (`pre_resolve_2d_patterns_body`). O(n·b).
    fn pre_resolve_2d_patterns(&mut self, p: Id<Partition>) {
        let partition = &self.partitions[p];
        if partition.global_data.patterns == 0 || self.g_lists[partition.unknown].is_empty() {
            return;
        }
        self.pre_resolve_2d_patterns_body(p);
    }

    /// `DCM2_idimension_system::set_depths(n, list)` (0x63a110, notes sections 103.5 and 119.4). O(n).
    ///
    /// The mode 3 writes `n − i` into the depth of the node i of the list, each after an abort test (an abort ends the
    /// walk, and the result stays `true`). The modes 1 and 2 write no depth. The mode 0 gives the depths of
    /// `set_depth`, and the modes 4 and 5 collect the depth root seeds ([`Self::set_minimum_move_depths`]).
    ///
    /// # Panics
    ///
    /// Where [`Self::set_minimum_move_depths`] panics.
    pub fn set_depths(&mut self, p: Id<Partition>, list: &[Id<GNode>]) -> bool {
        match self.partitions[p].mode {
            3 => {
                for (depth, &g) in (1..=i32::try_from(list.len()).unwrap_or(i32::MAX)).rev().zip(list) {
                    if self.user_abort(false) {
                        break;
                    }
                    self.g_nodes[g].depth = depth;
                }
                true
            }
            0 | 4 | 5 => self.set_minimum_move_depths(p, list),
            _ => true,
        }
    }

    /// `DCM2_idimension_system::resolve_more(global)` (0x64a0a0, notes section 107.1). The result is `false` if
    /// the user aborts. O(n²) in the nodes.
    ///
    /// The steps that do nothing for the slice: `move_disconnected_nodes` (the partial resolve is not permitted),
    /// the numeric path of the manager bytes +236 and +237 (0), and `passify_scaling_bonds` (no scaling bond). The PGM
    /// hub rule before the decomposition is `best_resolvable_pgm_hub` of [`crate::pgm::hub_resolve`].
    ///
    /// # Panics
    ///
    /// Where [`Self::subdiagram_decomposition`] panics (task N.3), and at the undesirable heap (task K.5).
    pub fn resolve_more(&mut self, p: Id<Partition>, global: bool) -> bool {
        self.partitions[p].plan.dword_2656 = 1;
        self.plan_lists(p);
        let lists = LevelLists {
            immediate: self.g_lists.insert(NodeList::new()),
            level_0: self.g_lists.insert(NodeList::new()),
            pending: self.g_lists.insert(NodeList::new()),
            undesirable: self.g_lists.insert(NodeList::new()),
        };
        // The four lists belong to the partition (list +16): `idim_sys` (slot 28) of a node in them gives `p`.
        for l in [lists.immediate, lists.level_0, lists.pending, lists.undesirable] {
            self.owner.insert(l, p);
        }
        self.partitions[p].plan.resolve_flag.clear();
        // The manager globals byte +237 (`DCM2_set_all_numerical`) or +236 (`DCM2_set_verify_derivatives`): no
        // construction (task N.3).
        let result = if self.numerical_backdoor() {
            self.resolve_all_numerically(p, global)
        } else {
            self.resolve_more_loop(p, lists, global)
        };
        for l in [lists.immediate, lists.level_0, lists.pending, lists.undesirable] {
            debug_assert!(
                self.g_lists[l].is_empty(),
                "a temporary list of resolve_more is not empty"
            );
            self.owner.remove(&l);
            self.g_lists.remove(l);
        }
        self.partitions[p].plan.resolve_flag.clear();
        result
    }

    /// The `do … while` loop of `resolve_more`.
    fn resolve_more_loop(&mut self, p: Id<Partition>, lists: LevelLists, global: bool) -> bool {
        loop {
            if !self.empty_unknown_list(p, lists) {
                let unresolved = self.partitions[p].unresolved;
                self.move_back_to_unknown(p, lists, Some(unresolved));
                return false;
            }
            let go = if self.g_lists[lists.immediate].head().is_some() {
                self.resolve_all(p, lists.immediate);
                true
            } else if self.g_lists[lists.level_0].head().is_some() {
                self.resolve_all(p, lists.level_0);
                true
            } else if self.resolve_best_level_1(p, lists.pending) {
                true
            } else if self.g_lists[lists.undesirable].head().is_some()
                && let Some(n) = self.best_level_undesirable(p, lists.undesirable)
            {
                // The decompiled lines 278 thru 296 of `resolve_more`: the node of the root goes to slot 174, or to
                // `unresolved_list`. With no root in U, the loop goes on to the unresolved nodes.
                self.resolve_or_drop(p, n);
                true
            } else if let Some(hub) = self.best_resolvable_pgm_hub(p) {
                // The decompiled lines 299 thru 359 of `resolve_more`: `passify_scaling_bonds` gives `false` (no
                // scaling bond), and the resolvable hub of the unresolved list with the largest s index goes to slot
                // 174, or back to `unresolved_list`.
                self.resolve_or_drop(p, hub);
                true
            } else if self.g_lists[self.partitions[p].unresolved].head().is_some() {
                // `resolve_more` does not read the abort output of the decomposition.
                self.subdiagram_decomposition(p, global).0
            } else {
                false
            };
            if !go {
                return true;
            }
        }
    }

    /// Resolve the nodes of a list from its head. A node that does not resolve goes to the head of
    /// `unresolved_list`. O(n) resolves.
    fn resolve_all(&mut self, p: Id<Partition>, list: Id<NodeList<GNode>>) {
        while let Some(n) = self.g_lists[list].head() {
            self.resolve_or_drop(p, n);
        }
    }

    /// R(n) of section 107.1: slot 174, then the move to `unresolved_list` if R(n) gives `false`.
    fn resolve_or_drop(&mut self, p: Id<Partition>, n: Id<GNode>) -> bool {
        let unknown = self.partitions[p].unknown;
        if self.resolve_node(p, n, unknown) {
            return true;
        }
        let unresolved = self.partitions[p].unresolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, n, Some(unresolved), None);
        false
    }

    /// The abort path: I, Z, the list +64, P, U, and (for `resolve_more`) `unresolved_list` go into
    /// `unknown_list`, in this order. O(n).
    fn move_back_to_unknown(&mut self, p: Id<Partition>, lists: LevelLists, unresolved: Option<Id<NodeList<GNode>>>) {
        let unknown = self.partitions[p].unknown;
        let level_1 = self.partitions[p].plan.level_1_list;
        let sources = [
            Some(lists.immediate),
            Some(lists.level_0),
            level_1,
            Some(lists.pending),
            Some(lists.undesirable),
            unresolved,
        ];
        for source in sources.into_iter().flatten() {
            move_all(
                &mut self.g_nodes,
                &mut self.g_lists,
                source,
                Some(unknown),
                |nodes, l, node, target| {
                    move_to_list(nodes, l, node, target, None);
                },
            );
        }
    }

    /// `DCM2_idimension_system::empty_unknown_list(I, Z, P, U, flag)` (0x640260, notes sections 107.2 and 115.1).
    /// The result is `false` if the user aborts. O(n) levels.
    ///
    /// Each node goes from the head of `unknown_list` to the head of the list of its level:
    ///
    /// | Level | List |
    /// |---|---|
    /// | 1 | P if (m = 3 and a depth) or the bias kind 2. Else, in the modes 0, 4, and 5, the s index case 4 and P. Else Z |
    /// | 2 | `unresolved_list` in the mode 2, else P |
    /// | 3 | P |
    /// | 4 | I, but P in the mode 3 with a depth |
    /// | 5 | U, with the undesirable heap ([`Self::add_to_level_undesirable`]) |
    /// | 6 | I |
    /// | other | `unresolved_list` |
    fn empty_unknown_list(&mut self, p: Id<Partition>, lists: LevelLists) -> bool {
        if self.user_abort(false) {
            return false;
        }
        let unknown = self.partitions[p].unknown;
        while let Some(n) = self.g_lists[unknown].head() {
            let level = self.partition_resolve_level(p, n);
            let (mode, unresolved) = (self.partitions[p].mode, self.partitions[p].unresolved);
            let depth = self.g_nodes[n].depth != -1;
            let target = match level {
                1 if (mode == 3 && depth) || self.resolving_bias_kind(n) == 2 => lists.pending,
                1 if matches!(mode, 0 | 4 | 5) => {
                    self.set_s_index_case(n, SIndexCase::LARGE);
                    lists.pending
                }
                1 => lists.level_0,
                2 if mode == 2 => unresolved,
                2 | 3 => lists.pending,
                4 if mode == 3 && depth => lists.pending,
                4 | 6 => lists.immediate,
                5 => {
                    self.add_to_level_undesirable(p, n, lists.undesirable);
                    lists.undesirable
                }
                _ => unresolved,
            };
            move_to_list(&mut self.g_nodes, &mut self.g_lists, n, Some(target), None);
            if self.user_abort(false) {
                self.move_back_to_unknown(p, lists, None);
                return false;
            }
        }
        true
    }

    /// The context of the level-1 comparison.
    fn level_1_context(&self, p: Id<Partition>) -> Level1Context {
        let r = &self.globals.resolutions;
        Level1Context {
            mode: self.partitions[p].mode,
            linear: r.linear,
            angular: r.angular,
            relative: r.relative,
            bias_count: self.partitions[p].global_data.biased,
            midstar_count: self.partitions[p].global_data.midstar_centres,
        }
    }

    /// The midstar counts of a heap object of level 1 (`DCM2_level_1_heap_object`, 0x618390, +80 and +84): the
    /// active bonds with the types `MIDSTAR_CEN` (48) and `MIDSTAR_END` (47) from `store_all_active(48, 47, stack,
    /// null)` (0x5eaf30, [`Self::store_active_bonds_of_kinds`]), which also reads the bonds of the identicals of the
    /// node. Only when the count at +92 of the global data is more than 0. O(n + b) in the identicals.
    ///
    /// Measured with `gdb` in the CAD model of seed 14856 (`re_evaluate` 14): `level_1_sort_criterion` (0x62db50)
    /// puts the midstar centre 35 nearer the root than the point 22 with no call of the rank. The point 22 has no
    /// midstar bond, but a COINCIDENT (an identity) to the midstar end 16.
    pub(super) fn level_1_midstar_counts(&self, p: Id<Partition>, n: Id<GNode>) -> (i32, i32) {
        if self.partitions[p].global_data.midstar_centres <= 0 {
            return (0, 0);
        }
        let mut stack = Vec::new();
        let kinds = (ConstraintKind::MIDSTAR_CEN, ConstraintKind::MIDSTAR_END);
        self.store_active_bonds_of_kinds(n, kinds, None, &mut stack);
        stack.iter().fold((0, 0), |(cen, end), &h| {
            match self.d_nodes[self.bonds[h].d_node].kind.0 {
                48 => (cen + 1, end),
                47 => (cen, end + 1),
                _ => (cen, end),
            }
        })
    }

    /// `DCM2_idimension_system::resolve_best_level_1(P)` (0x63fcf0, notes section 107.3). O(n log n).
    ///
    /// The nodes of P go into the heap from the tail of P. In the modes other than 0, 4, and 5, and for a node with
    /// no depth, `set_s_index()` runs first. Then `best_level_1` gives the node to resolve.
    ///
    /// The modes 4 and 5 take [`Self::localised_resolve_best_level_1`].
    fn resolve_best_level_1(&mut self, p: Id<Partition>, pending: Id<NodeList<GNode>>) -> bool {
        let mode = self.partitions[p].mode;
        if matches!(mode, 4 | 5) {
            return self.localised_resolve_best_level_1(p, pending);
        }
        while let Some(head) = self.g_lists[pending].head() {
            let n = self.g_nodes[head].links.prev().unwrap_or(head);
            if mode != 0 || self.g_nodes[n].depth == -1 {
                self.set_s_index(n);
            }
            self.add_to_level_1(p, n);
        }
        let Some(n) = self.best_level_1(p) else {
            return false;
        };
        self.resolve_or_drop(p, n);
        true
    }

    /// `DCM2_idimension_system::add_to_level_1(n, heap)` (0x63f910): make or update the heap object of the node,
    /// insert it, and move the node to the head of the level-1 list (+64). O(log n).
    ///
    /// The key is the s value in the modes 1 to 3, or for a node with no depth. Else it is the double at +264. The
    /// bias comes from the working record (+520, its +16). The midstar counts come from `level_1_midstar_counts`. In
    /// the modes 4 and 5, the depth of the heap object is [`Self::effective_depth`], which can also change the key.
    ///
    /// # Panics
    ///
    /// Where [`Self::effective_depth`] panics.
    pub fn add_to_level_1(&mut self, p: Id<Partition>, n: Id<GNode>) {
        let (level_1, _) = self.plan_lists(p);
        let depth = self.g_nodes[n].depth;
        self.add_to_level_heap(p, n, LevelHeap::Level1, depth, level_1);
    }

    /// `DCM2_idimension_system::add_to_level_undesirable(n, heap, U)` (0x63ff80): as [`Self::add_to_level_1`] with
    /// the undesirable heap (+232), its hash table (+2848), and the list `undesirable`. Outside the modes 4 and 5, the
    /// depth of the heap object (+88) is −1, which the comparison reads only in the modes 4 and 5. O(log n).
    ///
    /// # Panics
    ///
    /// Where [`Self::effective_depth`] panics.
    pub fn add_to_level_undesirable(&mut self, p: Id<Partition>, n: Id<GNode>, undesirable: Id<NodeList<GNode>>) {
        self.add_to_level_heap(p, n, LevelHeap::Undesirable, -1, undesirable);
    }

    /// The body of `add_to_level_1` (0x63f910) and `add_to_level_undesirable` (0x63ff80): make or update the heap
    /// object of `n` with the depth `depth`, insert it into the heap `which`, and move `n` to the head of `list`.
    /// O(log n).
    fn add_to_level_heap(
        &mut self,
        p: Id<Partition>,
        n: Id<GNode>,
        which: LevelHeap,
        depth: i32,
        list: Id<NodeList<GNode>>,
    ) {
        let mode = self.partitions[p].mode;
        let localised = matches!(mode, 4 | 5);
        let midstar = self.level_1_midstar_counts(p, n);
        let node = &self.g_nodes[n];
        let mut key = if (mode != 0 && !localised) || node.depth == -1 {
            node.s_index
        } else {
            node.heap_key
        };
        let s_index = node.s_index;
        // The modes 4 and 5: `DCM2_g_node::effective_depth(&key)` (0x431b50) gives the depth of the heap object and can
        // change the key.
        let depth = if localised {
            self.effective_depth(n, &mut key)
        } else {
            depth
        };
        let entry = Level1Entry::new(
            n,
            key,
            false,
            self.globals.resolutions.relative,
            self.bias_of(n),
            depth,
            s_index,
            key,
            midstar,
        );
        let ctx = self.level_1_context(p);
        let (mut heap, mut items) = self.take_level_heap(p, which);
        let existing = self.level_table(p, which).get(&n).copied();
        let facts = Facts { system: self };
        let greater = |a: &Level1Item, b: &Level1Item| level_1_sort_criterion(&ctx, &facts, a, b);
        let item = match existing {
            Some(item) => {
                heap.remove(&mut items, item, greater);
                let index = items[item].heap_index;
                items[item] = Level1Entry {
                    heap_index: index,
                    ..entry
                };
                item
            }
            None => items.insert(entry),
        };
        heap.insert(&mut items, item, greater);
        self.put_level_heap(p, which, heap, items);
        self.level_table_mut(p, which).insert(n, item);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, n, Some(list), None);
    }

    /// `DCM2_idimension_system::best_level_1()` (0x63fbe0): take the roots of the heap until a node is in the
    /// level-1 list (+64), and move that node to the head of the list. Each object leaves the hash table. O(k log n)
    /// for k stale objects.
    pub fn best_level_1(&mut self, p: Id<Partition>) -> Option<Id<GNode>> {
        let (level_1, _) = self.plan_lists(p);
        self.best_level_heap(p, LevelHeap::Level1, level_1)
    }

    /// `DCM2_idimension_system::best_level_undesirable(U)` (0x63fdf0): as [`Self::best_level_1`] with the undesirable
    /// heap (+232), its hash table (+2848), and the list `undesirable`. O(k log n) for k stale objects.
    pub fn best_level_undesirable(&mut self, p: Id<Partition>, undesirable: Id<NodeList<GNode>>) -> Option<Id<GNode>> {
        self.best_level_heap(p, LevelHeap::Undesirable, undesirable)
    }

    /// The body of `best_level_1` (0x63fbe0) and `best_level_undesirable` (0x63fdf0) for the heap `which` and its
    /// list `list`. O(k log n) for k stale objects.
    fn best_level_heap(&mut self, p: Id<Partition>, which: LevelHeap, list: Id<NodeList<GNode>>) -> Option<Id<GNode>> {
        self.best_level_object(p, which, list).map(|entry| entry.node)
    }

    /// `best_level_1_object` (0x63fa60) for the heap `which` and its list `list`: the body of
    /// [`Self::best_level_heap`] with the heap object of the node as the result. O(k log n) for k stale objects.
    fn best_level_object(
        &mut self,
        p: Id<Partition>,
        which: LevelHeap,
        list: Id<NodeList<GNode>>,
    ) -> Option<Level1Item> {
        let ctx = self.level_1_context(p);
        let (mut heap, mut items) = self.take_level_heap(p, which);
        let mut popped = Vec::new();
        let mut found = None;
        {
            let facts = Facts { system: self };
            let greater = |a: &Level1Item, b: &Level1Item| level_1_sort_criterion(&ctx, &facts, a, b);
            while let Some(root) = heap.remove_root(&mut items, greater) {
                let entry = items[root];
                items.remove(root);
                popped.push(entry.node);
                if self.g_nodes[entry.node].links.list() == Some(list) {
                    found = Some(entry);
                    break;
                }
            }
        }
        self.put_level_heap(p, which, heap, items);
        let table = self.level_table_mut(p, which);
        for node in popped {
            table.remove(&node);
        }
        let entry = found?;
        move_to_head(&mut self.g_nodes, &mut self.g_lists, entry.node);
        Some(entry)
    }

    /// The return of a heap object to the level-1 heap in `localised_resolve_best_level_1` (0x47a8b0): the hash
    /// table (+2832) gets the node again, and `DCM2_heap::insert` puts the object into the heap (+224). The node stays
    /// in its list. O(log n).
    fn reinsert_level_1(&mut self, p: Id<Partition>, entry: Level1Item) {
        let ctx = self.level_1_context(p);
        let (mut heap, mut items) = self.take_level_heap(p, LevelHeap::Level1);
        let item = items.insert(Level1Entry {
            heap_index: -1,
            ..entry
        });
        {
            let facts = Facts { system: self };
            let greater = |a: &Level1Item, b: &Level1Item| level_1_sort_criterion(&ctx, &facts, a, b);
            heap.insert(&mut items, item, greater);
        }
        self.put_level_heap(p, LevelHeap::Level1, heap, items);
        self.level_table_mut(p, LevelHeap::Level1).insert(entry.node, item);
    }

    /// `DCM2_idimension_system::localised_resolve_best_level_1(P)` (0x47a8b0): the resolve of the level 1 in the modes
    /// 4 and 5. The result is `false` if the heap gives no node. O(n log n).
    ///
    /// 1. The nodes of P go into the heap from the tail of P ([`Self::add_to_level_1`]).
    /// 2. The first heap object `first` comes from `best_level_1_object` ([`Self::best_level_object`]).
    /// 3. The objects that follow come out of the heap while each one has the depth (+88) of `first` that is not −1,
    ///    and a key (+24) that differs from the key of `first` by not more than the linear resolution (manager globals
    ///    +88). The first object that does not goes back into the heap ([`Self::reinsert_level_1`]). An equally local
    ///    node of `first` (bit 0 of +472) stops the walk at once, but the port has no equally local pair.
    /// 4. For `first` and then the other objects in the sequence of their removal: a node that is not resolved, that
    ///    is in no set (`my_set(false)`), and that is in the level-1 list (+64) gets `resolve_node`: slot 174, and the
    ///    unresolved list if it does not resolve.
    fn localised_resolve_best_level_1(&mut self, p: Id<Partition>, pending: Id<NodeList<GNode>>) -> bool {
        while let Some(head) = self.g_lists[pending].head() {
            let n = self.g_nodes[head].links.prev().unwrap_or(head);
            self.add_to_level_1(p, n);
        }
        let (level_1, _) = self.plan_lists(p);
        let Some(first) = self.best_level_object(p, LevelHeap::Level1, level_1) else {
            return false;
        };
        let linear = self.globals.resolutions.linear;
        let mut equal = Vec::new();
        while let Some(next) = self.best_level_object(p, LevelHeap::Level1, level_1) {
            let differs = next.depth != first.depth || next.depth == -1 || (next.key - first.key).abs() > linear;
            if differs {
                self.reinsert_level_1(p, next);
                break;
            }
            equal.push(next);
        }
        for entry in std::iter::once(first).chain(equal) {
            let g = entry.node;
            if !self.g_resolved(g) && self.my_set(g).is_none() && self.g_nodes[g].links.list() == Some(level_1) {
                self.resolve_or_drop(p, g);
            }
        }
        true
    }

    /// Take the heap `which` and its objects out of the plan of `p`. O(1).
    fn take_level_heap(&mut self, p: Id<Partition>, which: LevelHeap) -> (Heap<Level1Item>, Arena<Level1Item>) {
        let plan = &mut self.partitions[p].plan;
        match which {
            LevelHeap::Level1 => (
                std::mem::take(&mut plan.level_1_heap),
                std::mem::take(&mut plan.level_1_items),
            ),
            LevelHeap::Undesirable => (
                std::mem::take(&mut plan.undesirable_heap),
                std::mem::take(&mut plan.undesirable_items),
            ),
        }
    }

    /// Put the heap `which` and its objects back into the plan of `p`. O(1).
    fn put_level_heap(&mut self, p: Id<Partition>, which: LevelHeap, heap: Heap<Level1Item>, items: Arena<Level1Item>) {
        let plan = &mut self.partitions[p].plan;
        match which {
            LevelHeap::Level1 => (plan.level_1_heap, plan.level_1_items) = (heap, items),
            LevelHeap::Undesirable => (plan.undesirable_heap, plan.undesirable_items) = (heap, items),
        }
    }

    /// The hash table of the heap `which` of `p`. O(1).
    fn level_table(&self, p: Id<Partition>, which: LevelHeap) -> &HashMap<Id<GNode>, Id<Level1Item>> {
        let plan = &self.partitions[p].plan;
        match which {
            LevelHeap::Level1 => &plan.level_1_table,
            LevelHeap::Undesirable => &plan.undesirable_table,
        }
    }

    /// The hash table of the heap `which` of `p`, for a change. O(1).
    fn level_table_mut(&mut self, p: Id<Partition>, which: LevelHeap) -> &mut HashMap<Id<GNode>, Id<Level1Item>> {
        let plan = &mut self.partitions[p].plan;
        match which {
            LevelHeap::Level1 => &mut plan.level_1_table,
            LevelHeap::Undesirable => &mut plan.undesirable_table,
        }
    }

    /// `DCM2_idimension_system::end_of_resolve()` (0x637e30). O(n).
    ///
    /// The unresolvable list (+88) moves into `unresolved_list`. With +3280 null, slot 35
    /// (`set_statuses_from_current(true)`, 0x9d6ae0) runs on each node of these lists, in this order (the decompiled
    /// lines 28 to 35): `dimension_list` (+104), `system_dimension_list` (+144), the radius list (+160), the system
    /// radius list (+152), `resolved_list` (+72), `unresolved_list` (+80), and `e_node_list` (+184). The status of the
    /// slot of the apply-transforms state goes into each slot. Slot 35 of a d node and of an e node is the same s node
    /// function (the vtables 0xdb7590 and 0xdbea40), and slot 26 (`glist`) of the two is null, thus the walk has no
    /// member list. With the nodes info cache of the PGM (manager +2464), the status record at s node +104 points to
    /// the entry of the node, and slot 35 also writes the entry (`update_info_entries_from_current`). The port
    /// has no system equation list
    /// (+200). Then `end_of_resolving` on `unknown_list`, `resolved_list`, and `unresolved_list`, also on the members
    /// of each set: the five transform slots of each geometry become the identity, or the directed identity of the
    /// scale direction for the types 8 and 9.
    pub fn end_of_resolve(&mut self, p: Id<Partition>) {
        let (_, unresolvable) = self.plan_lists(p);
        let partition = &self.partitions[p];
        let (unknown, resolved, unresolved, dimensions, system_dimensions, equations) = (
            partition.unknown,
            partition.resolved,
            partition.unresolved,
            partition.dimensions,
            partition.system_dimensions,
            partition.equations,
        );
        move_all(
            &mut self.g_nodes,
            &mut self.g_lists,
            unresolvable,
            Some(unresolved),
            |nodes, l, node, target| {
                move_to_list(nodes, l, node, target, None);
            },
        );
        let k = super::edit::status_slot(self.globals.apply_state.0);
        // The nodes of `set_statuses_from_current(true)` with their present status, for the entries of the nodes info
        // cache of the PGM (refer to `update_info_entries_from_current`). Empty with no cache.
        let cached = self.pgm.info_cache.is_some();
        let mut walked = Vec::new();
        for list in [dimensions, system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                let node = &mut self.d_nodes[d];
                node.s_status = [node.s_status[k]; 3];
                node.stored_status = [node.s_status[k]; 2];
                if cached {
                    walked.push((crate::pgm::InfoNode::D(d), node.s_status[k]));
                }
            }
        }
        // The radius list (+160) comes after `system_dimension_list` (0x637e30, task G.7). Then the system radius list
        // (+152) of a radius drag (task K.5).
        for radii in [self.partitions[p].radii, self.partitions[p].system_radii]
            .into_iter()
            .flatten()
        {
            for r in nodes_of(&self.r_nodes, &self.r_lists, radii) {
                let node = &mut self.r_nodes[r];
                node.s_status = [node.s_status[k]; 3];
                node.stored_status = [node.s_status[k]; 2];
                if cached {
                    walked.push((crate::pgm::InfoNode::R(r), node.s_status[k]));
                }
            }
        }
        // `DCM2_s_node_list::copy_status_to_computing_slots` (0x9d75c0) and `set_statuses_from_current` (0x9d7220) also
        // walk the member list (slot 26) of each set, after the set. Measured with `gdb` in the `wide` model of the
        // seed 11329: the spline in the internal rigid set gets the stored status 11, which `undo` gives back.
        for list in [resolved, unresolved] {
            for g in self.g_list_tree(list) {
                let node = &mut self.g_nodes[g];
                node.s_status = [node.s_status[k]; 3];
                node.stored_status = [node.s_status[k]; 2];
                if cached {
                    walked.push((crate::pgm::InfoNode::G(g), node.s_status[k]));
                }
            }
        }
        if let Some(list) = equations {
            for e in nodes_of(&self.e_nodes, &self.e_lists, list) {
                let node = &mut self.e_nodes[e];
                node.s_status = [node.s_status[k]; 3];
                node.stored_status = [node.s_status[k]; 2];
                if cached {
                    walked.push((crate::pgm::InfoNode::E(e), node.s_status[k]));
                }
            }
        }
        self.update_info_entries_from_current(&walked);
        // `DCM2_s_node_list::copy_status_to_computing_slots` (0x9d75c0) of the auto-dimension r list (+2920) and d list
        // (+2912): the status of the slot of the state goes into the three slots. The stored statuses do not change.
        if let Some(list) = self.partitions[p].auto_radii {
            for r in nodes_of(&self.r_nodes, &self.r_lists, list) {
                let node = &mut self.r_nodes[r];
                node.s_status = [node.s_status[k]; 3];
            }
        }
        for d in nodes_of(&self.d_nodes, &self.d_lists, self.partitions[p].auto_dimensions) {
            let node = &mut self.d_nodes[d];
            node.s_status = [node.s_status[k]; 3];
        }
        for list in [unknown, resolved, unresolved] {
            // `DCM2_g_node_list::end_of_resolving` (0x72d470) also walks the member list of each set.
            for g in self.g_list_tree(list) {
                let geometry = self.geometry_mut(g);
                if geometry.is_not_geometry() {
                    continue;
                }
                if matches!(geometry.kind.0, 8 | 9) {
                    // `DCM2_geometry::end_of_resolving` (0x5b5460): slot 77 or 78 with (false, true) for each slot.
                    for k in 0..5 {
                        let e = self.aniso_set_direction(g, true);
                        self.geometry_mut(g).slots.slots[k].set_directed_identity(e);
                    }
                    continue;
                }
                geometry.slots.slots = [Transform2d::IDENTITY; 5];
            }
        }
    }

    /// `DCM2_g_node::draggable_index()` (0x5eec70): the index of the level-1 comparison of a node with the code
    /// (+288) 6, 8, or 9. The other codes give 1. O(b) in the bonds of the stack.
    ///
    /// 1. The stack: for the code 8, `get_symmetric_pair_bonds(stack, null, false, false)`, and for the code 9 the
    ///    same with `true` as the third argument. For the code 6, a node that is not a variable radius set
    ///    (`variable_radius_set(+292)`) gives 1, else `get_active_bonds` gives the stack.
    /// 2. A stack with 2 bonds or less gives 1. Else the three bonds from the top go to the pattern of
    ///    [`crate::resolve::level1::draggable_index`]: the types 48 and 47, or a bond to a partner with its type
    ///    bits, its alias (geometry slot 3), and `would_be_to_circle_centre(bond, node)`.
    ///
    /// The original stops at the first partner that is not a geometry (a type bit of 0xA703800) or has an alias more
    /// than 1, thus `would_be_to_circle_centre` of the next bonds does not run.
    ///
    /// # Panics
    ///
    /// Where `get_symmetric_pair_bonds`, `variable_radius_set`, `get_active_bonds`, and
    /// `would_be_to_circle_centre` panic.
    #[must_use]
    pub fn draggable_index(&self, g: Id<GNode>) -> i32 {
        use crate::resolve::level1::DragBond;
        let node = &self.g_nodes[g];
        let stack = match node.resolvable_type {
            8 => self.get_symmetric_pair_bonds(g, false, false).0,
            9 => self.get_symmetric_pair_bonds(g, true, false).0,
            6 if self.variable_radius_set(g, node.set_bond_type) => self.get_active_bonds(g),
            _ => return 1,
        };
        if stack.len() <= 2 {
            return 1;
        }
        let mut bonds = Vec::with_capacity(3);
        for &h in stack.iter().rev().take(3) {
            let bond = match self.d_nodes[self.bonds[h].d_node].kind.0 {
                48 => DragBond::MidstarCentre,
                47 => DragBond::MidstarEnd,
                _ => {
                    let other = self.geometry(self.other_node(h));
                    let not_ranked = other.type_bit & crate::resolve::rank::NOT_RANKED_MASK != 0;
                    let alias = other.kind.class_alias();
                    if not_ranked || !matches!(alias.0, 0 | 1) {
                        bonds.push(DragBond::Partner {
                            not_ranked,
                            alias,
                            to_circle_centre: false,
                        });
                        break;
                    }
                    DragBond::Partner {
                        not_ranked,
                        alias,
                        to_circle_centre: self.would_be_to_circle_centre(h, g),
                    }
                }
            };
            bonds.push(bond);
        }
        // A partner that stops the walk gives 1, also with less than three bonds in the vector.
        if bonds.len() < 3 {
            return 1;
        }
        crate::resolve::level1::draggable_index(self.geometry(g).kind, &bonds)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// One dimension of a model: the application id, the type, the value, and the two geometry ids.
    type Dim = (usize, DType, f64, usize, usize);

    #[test]
    fn the_chain_finder_needs_the_option_and_a_mode_other_than_2() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let main = s.main;
        s.globals.options.set_key(keys::CHAIN_SOLVING, 0, || false);
        s.partitions[main].mode = 1;
        assert!(!s.chain_solving(main));
        s.globals.options.set_key(keys::CHAIN_SOLVING, 1, || false);
        assert!(s.chain_solving(main));
        s.partitions[main].mode = 2;
        assert!(!s.chain_solving(main));
        s.partitions[main].mode = 0;
        assert!(s.chain_solving(main));
    }

    /// The step of `resolve_geometries` (0x64f38e thru 0x64f421) after `resolve_more` with `DCM2_set_all_numerical`:
    /// a dragged node with no active bond gets the status 11 (measured with `gdb` in the feat session 1219, where the
    /// dragged line app#20 changes from 1 to 11 at 0x64f41b). A node with active bonds, a node with the drag status 4,
    /// and a node after the count do not change.
    #[test]
    fn a_dragged_node_with_no_active_bond_becomes_resolved() {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 2.5], [1.0, 0.0])),
            (2, Shape::Point([0.0, 0.0])),
            (3, Shape::Point([1.5, 2.5])),
            (4, Shape::Point([3.0, 1.0])),
            (5, Shape::Line([0.0, 0.0], [0.0, 1.0])),
        ]);
        app.dimensions.insert(6, (DType::Distance, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        s.add_d(AppPtr::from_addr(6), g[2], g[3]).expect("a DISTANCE");
        let main = s.main;
        for &n in &g {
            s.init_drag(n, 0);
            s.set_drag_status(n, super::super::drag_plan::DRAG_APPLIED);
            s.set_g_status(n, 1);
        }
        s.set_drag_status(g[1], super::super::drag_plan::DRAG_NOT_APPLIED);
        s.partitions[main].drag_arrays.nodes = g.clone();
        s.resolve_isolated_dragged_nodes(main, 4);
        let statuses: Vec<i32> = g.iter().map(|&n| s.s_status(n)).collect();
        // The line 1 is isolated, the point 2 has the drag status 4, the points 3 and 4 have the DISTANCE, and the
        // line 5 is after the count.
        assert_eq!(statuses, [RESOLVED_STATUS, 1, 1, 1, 1]);
        // A second call changes nothing.
        s.resolve_isolated_dragged_nodes(main, 5);
        assert_eq!(s.s_status(g[4]), RESOLVED_STATUS);
        assert_eq!(s.s_status(g[0]), RESOLVED_STATUS);
    }

    /// A model of a scenario: the system and the g node of each application id.
    struct Model {
        s: System<TestApp>,
        ids: HashMap<usize, Id<GNode>>,
    }

    impl Model {
        /// Add the geometry in the given order, then the dimensions, then fix the fixed ids: the steps `add_all`
        /// and `fix` of the oracle scenario. Then the preparation of `evaluate` in the mode 1.
        fn new(geometry: &[(usize, Shape)], dims: &[Dim], fixed: &[usize]) -> Self {
            let mut app = TestApp::default();
            app.shapes.extend(geometry.iter().copied());
            app.dimensions.extend(dims.iter().map(|&(a, t, v, _, _)| (a, (t, v))));
            let mut s = System::new(app, 1.0e-8, 1000.0);
            let mut ids = HashMap::new();
            for &(a, _) in geometry {
                ids.insert(a, s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
            }
            for &(a, _, _, g1, g2) in dims {
                s.add_d(AppPtr::from_addr(a), ids[&g1], ids[&g2]).expect("a dimension");
            }
            for f in fixed {
                s.fix(ids[f]);
            }
            let main = s.main;
            assert!(s.evaluate_prepare(main, 1, &[]));
            Self { s, ids }
        }

        /// The application id of a g node.
        fn name(&self, g: Id<GNode>) -> usize {
            *self.ids.iter().find(|&(_, &n)| n == g).expect("a node of the model").0
        }

        /// The application ids of a list, from the head.
        fn names(&self, list: Id<NodeList<GNode>>) -> Vec<usize> {
            nodes_of(&self.s.g_nodes, &self.s.g_lists, list)
                .into_iter()
                .map(|g| self.name(g))
                .collect()
        }

        /// The application ids in the order of the resolve: the sequence +320 from 1.
        fn resolve_order(&self) -> Vec<usize> {
            let resolved = self.s.partitions[self.s.main].resolved;
            let mut nodes = nodes_of(&self.s.g_nodes, &self.s.g_lists, resolved);
            nodes.sort_by_key(|&g| self.s.g_nodes[g].sequence);
            nodes.into_iter().map(|g| self.name(g)).collect()
        }

        /// Make the plan.
        fn plan(&mut self) -> bool {
            let main = self.s.main;
            self.s.resolve_geometries(main)
        }

        /// The plan facts of the application ids 1, 2, and 3, as `plan_facts` of `dcm-oracle` reads them.
        fn facts(&self) -> [Fact; 3] {
            [1, 2, 3].map(|a| {
                let node = &self.s.g_nodes[self.ids[&a]];
                Fact {
                    sequence: node.sequence,
                    resolvable_type: node.resolvable_type,
                    s_index_bits: node.s_index.to_bits(),
                    s_index_case: node.s_index_case,
                }
            })
        }
    }

    /// The plan facts of one node: the sequence (+320), the resolvable type (+288), and the s index (the bits of
    /// the value and the case).
    #[derive(Clone, Copy, PartialEq, Eq, Debug)]
    struct Fact {
        /// The sequence of the resolve (+320)
        sequence: i32,
        /// The resolvable type (+288)
        resolvable_type: i32,
        /// The bits of the value of the s index
        s_index_bits: u64,
        /// The case of the s index
        s_index_case: SIndexCase,
    }

    impl From<(i32, i32, f64, SIndexCase)> for Fact {
        /// Make the facts from the sequence, the resolvable type, the value, and the case.
        fn from((sequence, resolvable_type, value, s_index_case): (i32, i32, f64, SIndexCase)) -> Self {
            Self {
                sequence,
                resolvable_type,
                s_index_bits: value.to_bits(),
                s_index_case,
            }
        }
    }

    fn point(a: usize, x: f64, y: f64) -> (usize, Shape) {
        (a, Shape::Point([x, y]))
    }

    /// The star of `r5_star`: F (1) fixed, DISTANCE 2.0 F–P1 and F–P2.
    fn star(swapped: bool) -> Model {
        let (f, p1, p2) = (point(1, 0.0, 0.0), point(2, 1.5, 0.3), point(3, -0.4, 1.7));
        let geometry = if swapped { [f, p2, p1] } else { [f, p1, p2] };
        let dims = [(10, DType::Distance, 2.0, 1, 2), (11, DType::Distance, 2.0, 1, 3)];
        Model::new(&geometry, &dims, &[1])
    }

    /// The codes other than 6, 8, and 9, and the code 6 of a node that is not a variable radius set, give 1.
    #[test]
    fn the_draggable_index_of_a_plain_node_is_1() {
        let mut m = star(false);
        let g = m.ids[&2];
        assert_eq!(m.s.draggable_index(g), 1);
        m.s.g_nodes[g].resolvable_type = 6;
        assert_eq!(m.s.draggable_index(g), 1);
    }

    /// The star: the facts that do not depend on the order of P1 and P2.
    #[test]
    fn the_star_resolves_all_nodes_and_the_fixed_node_last_for_the_two_add_orders() {
        for swapped in [false, true] {
            let mut m = star(swapped);
            let unknown = m.s.partitions[m.s.main].unknown;
            assert_eq!(m.names(unknown), [1, 2, 3], "the sort of section 103");
            assert!(m.plan());
            let order = m.resolve_order();
            // The fixed node F (1) resolves last, when it has no active bond.
            assert_eq!(order.len(), 3);
            assert_eq!(order[2], 1, "swapped: {swapped}");
            let main = m.s.main;
            assert!(m.s.g_lists[m.s.partitions[main].unresolved].is_empty());
            assert!(m.s.g_lists[m.s.partitions[main].unknown].is_empty());
            let sequences: Vec<i32> = order.iter().map(|a| m.s.g_nodes[m.ids[a]].sequence).collect();
            assert_eq!(sequences, [1, 2, 3]);
            assert_eq!(m.s.partitions[main].plan_counter, 4);
        }
    }

    /// The resolve order of section 116: P1 (2), then P2 (3), for the two add orders. The test
    /// `the_plan_of_the_star_and_of_the_chain_in_the_original` of `dcm-oracle` measures it (+320 of each node).
    ///
    /// `order_dcm` puts P1 (the larger x) before P2 in `unknown_list`, and Z takes the level-1 nodes from its head
    /// (decompiled lines 259 to 272 of 0x64a0a0). `prune_overconstrained` gives the classes 1, 2, and 3 to F, P1,
    /// and P2, and the class buckets reverse them: P2, P1, F. Thus Z holds P1, then P2.
    #[test]
    fn the_star_resolves_p1_then_p2_as_the_oracle_records() {
        for swapped in [false, true] {
            let mut m = star(swapped);
            assert!(m.plan());
            assert_eq!(m.resolve_order(), [2, 3, 1], "swapped: {swapped}");
            let classes: Vec<[i32; 4]> = [1, 2, 3].iter().map(|a| m.s.g_nodes[m.ids[a]].classes).collect();
            assert_eq!(classes, [[0, 1, 0, 0], [0, 2, 0, 0], [0, 3, 0, 0]]);
        }
    }

    #[test]
    fn the_resolve_makes_the_partner_bonds_passive_and_the_statuses_resolved() {
        let mut m = star(false);
        assert!(m.plan());
        let f = m.ids[&1];
        // P1 and P2 passify the two bonds of F. Their own bonds stay active.
        assert_eq!(m.s.g_nodes[f].bond_counts.0, [0, 2]);
        assert_eq!(m.s.g_nodes[m.ids[&2]].bond_counts.0, [1, 1]);
        for a in [1, 2, 3] {
            assert_eq!(m.s.g_nodes[m.ids[&a]].s_status, [11; 3], "node {a}");
        }
        let main = m.s.main;
        for d in nodes_of(&m.s.d_nodes, &m.s.d_lists, m.s.partitions[main].dimensions) {
            assert_eq!(m.s.d_nodes[d].s_status, [11; 3]);
        }
        // F has no support bond: the root 0. A point with one distance gets the root of `DCM2_r_p_p`, which
        // always gives 0.
        assert_eq!(m.s.g_nodes[f].root_number, 0);
        assert_eq!(m.s.g_nodes[m.ids[&2]].root_number, 0);
    }

    /// Two solves of the star. `tidy_up` (task S.3) writes `e_status` 1 after the compute (task S.2), and the test
    /// writes it after the plan. The second `prepare` then moves the nodes back into `unknown_list`, and
    /// `initialise_nodes` activates the passive bonds and resets the plan facts of each node.
    #[test]
    fn a_second_solve_activates_the_bonds_and_resets_the_plan_facts() {
        let mut m = star(false);
        assert!(m.plan());
        let first = m.resolve_order();
        let main = m.s.main;
        let (f, p1) = (m.ids[&1], m.ids[&2]);
        assert_eq!(m.s.g_nodes[f].bond_counts.0, [0, 2]);
        // A heap object of P1, an s index of the case 4, and a root number that is not 0.
        m.s.g_nodes[p1].root_number = 1;
        m.s.set_s_index_case(p1, SIndexCase::LARGE);
        m.s.add_to_level_1(main, p1);
        let resolved = m.s.partitions[main].resolved;
        move_to_list(&mut m.s.g_nodes, &mut m.s.g_lists, p1, Some(resolved), None);
        m.s.partitions[main].e_status = 1;
        assert!(m.s.evaluate_prepare(main, 1, &[]));
        let unknown = m.s.partitions[main].unknown;
        assert_eq!(m.names(unknown), [1, 2, 3]);
        for a in [1, 2, 3] {
            let node = &m.s.g_nodes[m.ids[&a]];
            let [active, total] = node.bond_counts.0;
            assert_eq!(active, total, "the bonds of node {a} are active again");
            let facts = (
                node.root_number,
                node.s_index,
                node.s_index_case,
                node.sequence,
                node.resolvable_type,
            );
            assert_eq!(facts, (0, 0.0, SIndexCase(2), -1, 0), "node {a}");
        }
        let plan = &m.s.partitions[main].plan;
        assert!(plan.level_1_table.is_empty());
        assert!(plan.level_1_heap.is_empty());
        assert!(m.plan());
        assert_eq!(m.resolve_order(), first);
        assert_eq!(m.s.g_nodes[f].bond_counts.0, [0, 2]);
    }

    /// The undesirable heap has its own objects and hash table: a node in it goes to the list U, and
    /// `best_level_undesirable` gives the root that is still in U. A root that left U is a stale object.
    #[test]
    fn the_undesirable_heap_gives_the_root_that_is_in_its_list() {
        let mut m = star(false);
        let main = m.s.main;
        let (p1, p2) = (m.ids[&2], m.ids[&3]);
        let u = m.s.g_lists.insert(NodeList::new());
        m.s.add_to_level_undesirable(main, p1, u);
        m.s.add_to_level_undesirable(main, p2, u);
        let plan = &m.s.partitions[main].plan;
        assert_eq!(plan.undesirable_table.len(), 2);
        assert!(plan.level_1_table.is_empty());
        assert_eq!(nodes_of(&m.s.g_nodes, &m.s.g_lists, u).len(), 2);
        let first = m.s.best_level_undesirable(main, u).expect("a root in U");
        assert_eq!(m.s.g_lists[u].head(), Some(first));
        let other = if first == p1 { p2 } else { p1 };
        let unknown = m.s.partitions[main].unknown;
        move_to_list(&mut m.s.g_nodes, &mut m.s.g_lists, other, Some(unknown), None);
        assert_eq!(m.s.best_level_undesirable(main, u), None);
        assert!(m.s.partitions[main].plan.undesirable_table.is_empty());
    }

    #[test]
    fn the_levels_of_the_star_and_of_the_fixed_node() {
        let mut m = star(false);
        let main = m.s.main;
        let (f, p1) = (m.ids[&1], m.ids[&2]);
        // F has two active bonds: the code 0 and the level 0.
        assert_eq!(m.s.partition_resolve_level(main, f), 0);
        // P1: the code 4, k = 1, R(F) = 0, and n_constraints 1 ≠ 2: the level 1.
        assert_eq!(m.s.partition_resolve_level(main, p1), 1);
        assert_eq!(m.s.g_nodes[p1].resolvable_type, 4);
        assert_eq!(m.s.g_nodes[p1].set_bond_type, 5);
        assert!(m.plan());
    }

    /// The chain of `r5_chain`: F (1) fixed, DISTANCE 2.0 F–P1 and P1–P2. The test
    /// `the_plan_of_the_star_and_of_the_chain_in_the_original` of `dcm-oracle` measures the s index of P1 (the
    /// case 3 with 0.04210821308224569) and of P2 (the case 4 with 2.0), and the resolve order P2, P1, F.
    #[test]
    fn the_chain_gives_the_s_index_of_two_bonds_and_the_resolve_order_of_the_original() {
        for swapped in [false, true] {
            let (f, p1, p2) = (point(1, 0.0, 0.0), point(2, 1.5, 0.2), point(3, 3.2, 0.5));
            let geometry = if swapped { [f, p2, p1] } else { [f, p1, p2] };
            let dims = [(10, DType::Distance, 2.0, 1, 2), (11, DType::Distance, 2.0, 2, 3)];
            let mut m = Model::new(&geometry, &dims, &[1]);
            let main = m.s.main;
            let (p1, p2) = (m.ids[&2], m.ids[&3]);
            // Section 116.4: P1 has the level 2 and P2 the level 3. The two go to P in the mode 1.
            assert_eq!(m.s.partition_resolve_level(main, p1), 2);
            assert_eq!(m.s.partition_resolve_level(main, p2), 3);
            // P2 has one bond: in the mode 1 the s index is the case 4 with the value 2.0, with no solver.
            m.s.set_s_index(p2);
            assert_eq!(
                (m.s.g_nodes[p2].s_index, m.s.g_nodes[p2].s_index_case),
                (2.0, SIndexCase::LARGE)
            );
            assert_ne!(m.s.g_nodes[p2].flags & super::super::resolve::S_INDEX_SET, 0);
            // P1 has two bonds: the solver of two bonds gives the bits of the original.
            m.s.set_s_index(p1);
            let s = (m.s.g_nodes[p1].s_index.to_bits(), m.s.g_nodes[p1].s_index_case);
            assert_eq!(
                s,
                (0.042_108_213_082_245_69_f64.to_bits(), SIndexCase::VALUE),
                "swapped: {swapped}"
            );
            assert!(m.plan());
            assert_eq!(m.resolve_order(), [3, 2, 1], "swapped: {swapped}");
            // The facts of the oracle after the solve: F keeps the s index of `construct`.
            let expected = [
                (3, 4, 0.0, SIndexCase::ZERO),
                (2, 4, 0.042_108_213_082_245_69, SIndexCase::VALUE),
                (1, 4, 2.0, SIndexCase::LARGE),
            ];
            assert_eq!(m.facts(), expected.map(Fact::from), "swapped: {swapped}");
        }
    }

    /// The facts of the oracle for a point and a line with two bonds (`the_s_index_of_line_partners_in_the_original`
    /// of `dcm-oracle`): the models a (a fixed line, a point with a distance to the line, a point on the line), b (a
    /// point with a distance to a fixed point and to a free line), and c (a line with a distance to a fixed point and
    /// to a free point). The first id is the fixed geometry.
    #[test]
    fn the_s_index_of_a_point_and_a_line_with_line_partners_agrees_with_the_original() {
        /// One model: the geometry, the dimensions, and the facts of the original.
        type Case<'a> = (&'a [(usize, Shape)], &'a [Dim], [Fact; 3]);
        let line = |a: usize, p: [f64; 2], d: [f64; 2]| (a, Shape::Line(p, d));
        let models: [Case<'_>; 3] = [
            (
                &[line(1, [0.0, 0.0], [1.0, 0.0]), point(2, 2.0, 3.0), point(3, 5.0, 0.5)],
                &[
                    (10, DType::Distance, 4.0, 2, 1),
                    (11, DType::Coincident, 0.0, 3, 1),
                    (12, DType::Distance, 6.0, 2, 3),
                ],
                [
                    Fact::from((3, 4, 0.0, SIndexCase::ZERO)),
                    Fact::from((2, 4, 0.768_221_279_597_375_7, SIndexCase::VALUE)),
                    Fact::from((1, 4, 0.768_221_279_597_375_7, SIndexCase::VALUE)),
                ],
            ),
            (
                &[point(1, 0.0, 0.0), point(2, 1.5, 0.2), line(3, [3.0, 1.0], [0.6, 0.8])],
                &[(10, DType::Distance, 2.0, 1, 2), (11, DType::Distance, 1.0, 2, 3)],
                [
                    Fact::from((3, 4, 0.0, SIndexCase::ZERO)),
                    Fact::from((2, 4, 0.700_467_716_482_395_1, SIndexCase::VALUE)),
                    Fact::from((1, 4, 2.0, SIndexCase::LARGE)),
                ],
            ),
            (
                &[point(1, 0.0, 0.0), line(2, [1.0, 0.3], [0.8, 0.6]), point(3, 3.2, 2.5)],
                &[(10, DType::Distance, 2.0, 1, 2), (11, DType::Distance, 1.0, 2, 3)],
                [
                    Fact::from((3, 4, 0.0, SIndexCase::ZERO)),
                    Fact::from((2, 4, 0.999_805_924_163_039_9, SIndexCase::VALUE)),
                    Fact::from((1, 4, 2.0, SIndexCase::LARGE)),
                ],
            ),
        ];
        for (i, (geometry, dims, expected)) in models.into_iter().enumerate() {
            let mut m = Model::new(geometry, dims, &[1]);
            assert!(m.plan(), "model {i}");
            assert_eq!(m.facts(), expected, "model {i}");
        }
    }

    #[test]
    fn a_point_with_two_distances_to_fixed_points_resolves_at_the_level_1() {
        let geometry = [point(1, 0.0, 0.0), point(2, 4.0, 0.0), point(3, 1.8, 1.2)];
        let dims = [(10, DType::Distance, 2.5, 3, 1), (11, DType::Distance, 2.5, 3, 2)];
        let mut m = Model::new(&geometry, &dims, &[1, 2]);
        let main = m.s.main;
        assert_eq!(m.s.partition_resolve_level(main, m.ids[&3]), 1);
        assert!(m.plan());
        // Measured in the original: the classes F2 1, F1 2, P 3, and the resolve order P, F2, F1.
        let classes: Vec<i32> = [1, 2, 3].iter().map(|a| m.s.g_nodes[m.ids[a]].classes[1]).collect();
        assert_eq!(classes, [2, 1, 3]);
        assert_eq!(m.resolve_order(), [3, 2, 1]);
    }

    #[test]
    fn a_line_with_an_angle_and_a_distance_resolves_at_the_level_1() {
        let geometry = [
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            point(2, 0.0, 3.0),
            (3, Shape::Line([1.0, 0.5], [0.9, 0.435_889_894_354_067_4])),
        ];
        let dims = [(10, DType::Angle, 0.5, 1, 3), (11, DType::Distance, 1.0, 3, 2)];
        let mut m = Model::new(&geometry, &dims, &[1, 2]);
        let main = m.s.main;
        assert_eq!(m.s.partition_resolve_level(main, m.ids[&3]), 1);
        assert!(m.plan());
        // Measured in the original: L, then F, then L0.
        assert_eq!(m.resolve_order(), [3, 2, 1]);
    }

    /// The classes of the circles of `r5_circle_radius_tangent` that the original gives (measured): C0 [0, 1, 1, 0]
    /// and C [0, 2, 2, 0]. The model of the test has no RADIUS, which does not change the classes.
    #[test]
    fn two_tangent_circles_have_the_classes_of_the_original() {
        let geometry = [(1, Shape::Circle([0.0, 0.0], 2.0)), (2, Shape::Circle([3.5, 0.4], 1.2))];
        let dims = [(10, DType::Tangent, 0.0, 2, 1)];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let main = m.s.main;
        assert!(m.s.prune_overconstrained(main));
        let classes: Vec<[i32; 4]> = [1, 2].iter().map(|a| m.s.g_nodes[m.ids[a]].classes).collect();
        assert_eq!(classes, [[0, 1, 1, 0], [0, 2, 2, 0]]);
    }

    /// A COINCIDENT between two points is an identity: the fixed point F and the point P share the class 1 of F,
    /// and Q gets the class 2.
    #[test]
    fn a_coincident_point_shares_the_class_of_its_partner() {
        let geometry = [point(1, 0.0, 0.0), point(2, 0.1, 0.2), point(3, 2.0, 1.0)];
        let dims = [(10, DType::Coincident, 0.0, 1, 2), (11, DType::Distance, 2.0, 1, 3)];
        let mut m = Model::new(&geometry, &dims, &[1]);
        let main = m.s.main;
        let unknown = m.s.partitions[main].unknown;
        assert_eq!(m.names(unknown)[0], 1);
        let counts = m.s.prune_equivalent(main, false);
        let classes: Vec<i32> = [1, 2, 3].iter().map(|a| m.s.g_nodes[m.ids[a]].classes[1]).collect();
        assert_eq!(classes, [1, 1, 2]);
        assert_eq!(counts.classes, 2);
    }

    /// The classes of `r5_line_angle_distance` that the original gives (measured at +148 to +163 after the solve):
    /// L0 1, F 2, L 3. The criterion of the original puts F before L0 (measured), thus `order_dcm` gives F, L0, L.
    /// `DCM2_between_fixed::add_equivalents` (0x25d930) puts the fixed line before the fixed point. It is not a
    /// reversal of the fixed nodes: the two fixed points of `r5_point_two_distances` keep the order of the sort
    /// (measured).
    #[test]
    fn the_line_model_has_the_classes_of_the_original() {
        let geometry = [
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            point(2, 0.0, 3.0),
            (3, Shape::Line([1.0, 0.5], [0.9, 0.435_889_894_354_067_4])),
        ];
        let dims = [(10, DType::Angle, 0.5, 1, 3), (11, DType::Distance, 1.0, 3, 2)];
        let mut m = Model::new(&geometry, &dims, &[1, 2]);
        assert!(m.plan());
        let classes: Vec<[i32; 4]> = [1, 2, 3].iter().map(|a| m.s.g_nodes[m.ids[a]].classes).collect();
        assert_eq!(classes, [[1, 0, 0, 1], [0, 2, 0, 0], [3, 0, 0, 2]]);
    }

    #[test]
    fn passify_moves_the_bond_to_the_tail_and_activate_to_the_head() {
        let m = star(false);
        let mut s = m.s;
        let f = m.ids[&1];
        let list = s.g_nodes[f].bonds;
        let bonds = nodes_of(&s.bonds, &s.bond_lists, list);
        s.passify_bond(bonds[0]);
        assert_eq!(nodes_of(&s.bonds, &s.bond_lists, list), [bonds[1], bonds[0]]);
        assert_eq!(s.g_nodes[f].bond_counts.0, [1, 2]);
        assert_eq!(s.active_bonds(f), [bonds[1]]);
        assert_eq!(s.n_constraints(f, true), 1);
        // A second passify does nothing.
        s.passify_bond(bonds[0]);
        assert_eq!(s.g_nodes[f].bond_counts.0, [1, 2]);
        s.activate_bond(bonds[0]);
        assert_eq!(nodes_of(&s.bonds, &s.bond_lists, list), [bonds[0], bonds[1]]);
        assert_eq!(s.g_nodes[f].bond_counts.0, [2, 2]);
    }

    #[test]
    fn the_plain_resolve_gives_the_status_11_through_a_passive_bond() {
        let mut m = star(false);
        assert!(m.plan());
        let (main, f) = (m.s.main, m.ids[&1]);
        // After the plan, the two bonds of F are passive.
        assert!(m.s.active_bonds(f).is_empty());
        let d = nodes_of(&m.s.d_nodes, &m.s.d_lists, m.s.partitions[main].dimensions)[0];
        let k = super::super::edit::status_slot(m.s.globals.apply_state.0);
        // The bit 2 of d +296, as a d node between two fixed geometries has it.
        m.s.d_nodes[d].flags |= 2;
        m.s.d_nodes[d].s_status = [1; 3];
        let unknown = m.s.partitions[main].unknown;
        assert!(m.s.resolve_node(main, f, unknown));
        // Measured (task X.6, `k3b_point_on_fixed_circle`): the loop 0x90f514 gives the status 11 at 0x90f547.
        assert_eq!(m.s.d_nodes[d].s_status[k], 11);
    }

    #[test]
    fn end_of_resolve_sets_the_statuses_of_the_system_dimension_list() {
        let mut m = star(false);
        let main = m.s.main;
        let (dimensions, system) = (m.s.partitions[main].dimensions, m.s.partitions[main].system_dimensions);
        let d = nodes_of(&m.s.d_nodes, &m.s.d_lists, dimensions)[0];
        crate::model::list::move_to_list(&mut m.s.d_nodes, &mut m.s.d_lists, d, Some(system), None);
        let k = super::super::edit::status_slot(m.s.globals.apply_state.0);
        let mut statuses = [1; 3];
        statuses[k] = 11;
        m.s.d_nodes[d].s_status = statuses;
        m.s.end_of_resolve(main);
        // Measured (task X.6, `x2_comsol_model3`): the system PARALLEL of `split_angular` gets [11, 11, 11].
        assert_eq!(m.s.d_nodes[d].s_status, [11; 3]);
        assert_eq!(m.s.d_nodes[d].stored_status, [11; 2]);
    }

    #[test]
    fn the_heap_skips_the_objects_of_nodes_that_left_the_level_1_list() {
        let mut m = star(false);
        let main = m.s.main;
        let (p1, p2) = (m.ids[&2], m.ids[&3]);
        for n in [p1, p2] {
            m.s.set_s_index_case(n, SIndexCase::LARGE);
            m.s.add_to_level_1(main, n);
        }
        // The two keys are 2.0. The rank decides: the point with the larger x (P1) ranks first.
        let unknown = m.s.partitions[main].unknown;
        let first = m.s.best_level_1(main).expect("a node");
        let other = if first == p1 { p2 } else { p1 };
        // The other node leaves the level-1 list: its object is stale.
        m.s.move_to_unknown_list(main, other, unknown);
        assert_eq!(m.s.best_level_1(main), None);
        assert!(m.s.partitions[main].plan.level_1_table.is_empty());
        assert!(m.s.partitions[main].plan.level_1_heap.is_empty());
    }

    /// The rank of two ellipses reads their centres, radii, and directions (`DCM2_gm_relative_rank`, 0x5c2250).
    /// Measured with `gdb` in the CAD seed 2315: `relative_rank` of the ellipse 2 at x = -0.5 with the ellipse 7 at
    /// x = 0.7 gives -1.
    #[test]
    fn the_rank_of_two_ellipses_reads_their_values() {
        let left = Shape::Ellipse([-0.5, 0.0], [1.0, 0.0], 2.0, 1.0);
        let right = Shape::Ellipse([0.7, 0.0], [1.0, 0.0], 2.0, 1.0);
        let m = Model::new(&[(1, left), (2, right)], &[], &[]);
        assert_eq!(m.s.g_relative_rank(m.ids[&1], m.ids[&2]), -1);
        assert_eq!(m.s.g_relative_rank(m.ids[&2], m.ids[&1]), 1);
        // The same centres: the larger major radius ranks first, then the larger minor radius.
        let major = Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 1.0);
        let minor = Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.5);
        let m = Model::new(&[(1, minor), (2, major)], &[], &[]);
        assert_eq!(m.s.g_relative_rank(m.ids[&1], m.ids[&2]), -1);
        let small = Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 2.0, 1.0);
        let m = Model::new(&[(1, small), (2, minor)], &[], &[]);
        assert_eq!(m.s.g_relative_rank(m.ids[&1], m.ids[&2]), -1);
    }
}
