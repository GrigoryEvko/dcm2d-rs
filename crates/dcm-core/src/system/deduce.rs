//! The deduce of constraints: `DCM_deduce_constraints0` thru `DCM_deduce_constraints4` (task C.1fe).
//!
//! The five C functions call `dimension_system::deduce_constraints` (0x3b3810 and the next four), then the manager
//! (`DCM2_idim_sys_manager::deduce_constraints`, 0x6967f0, and `deduce_constraints_on_1` thru `_on_4`, 0x696900,
//! 0x696a20, 0x696c50, 0x696df0). The manager merges the partitions of the geometries, and the partition functions
//! (`DCM2_idimension_system::deduce_constraints`, 0x34f5d0, and `deduce_constraints_on_1` thru `_on_4`, 0x34f960,
//! 0x34fed0, 0x34de60, 0x34e090) find the constraints that hold in the present geometry. Each found constraint and
//! each found class goes to the application: the frustum fields `deduced_constraint`, `deduced_constraint4`, and
//! `deduced_class`. The result is the number of the found constraints or classes. The deduce adds no d node.
//!
//! # The deduce object
//!
//! Each partition has a `DCM2_deduce` (partition +2712, [`DeduceState`]). It keeps the two tolerances of the last
//! call, the "done" flags of the four class types, and the changed flag (+64). `evaluate`, `re_evaluate`,
//! `move_and_evaluate`, `add_g`, `erase_node`, and `constraint_balance` set the changed flag. A changed object
//! (or a change of option 10300) clears the equivalence classes of the nodes and the done flags, and sorts the
//! unknown list by creation number. Else the classes of the last call stay valid, also if the geometry moved.
//!
//! The deduce moves nodes between lists, and these moves change the order of the unknown list for the next calls
//! (`create_lists`, 0x34e350, and `restore_lists`, 0x34e560):
//!
//! - A node with an identity class more than 0 goes to the identical list (+48), and a set goes to the "don't need"
//!   list (+56). The members of a set leave the member list of the set: a member with an identity class goes to the
//!   identical list, and each other member goes to the head of the unknown list. The integer of the member (+48)
//!   keeps the number of its set.
//! - At the end, the identical list and then the "don't need" list go to the head of the unknown list, each in the
//!   opposite order. Then each member goes back to the head of the member list of its set.
//!
//! # The tables
//!
//! Refer to [`tables`] for the types and the pairs of geometry types that each constraint type permits.

pub mod tables;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;
use dcm_types::{AppPtr, ffi, handles};

use super::nodes::GNode;
use super::partition::measures::geometries_tangent;
use super::{Partition, System};
use crate::branch;
use crate::construct::bond::BondGlobals;
use crate::construct::ellipse::help_parameter_of_vector;
use crate::construct::geometry::BondGeometry;
use crate::measure::allowed::{allowed_four, allowed_three};
use crate::measure::dimension_points::{HelpVector, gm_near_point_with_globals};
use crate::measure::generate_dimensions::{GeneratedHelp, gm_generate_dimensions};
use crate::model::arena::Id;
use crate::model::heap::{Heap, HeapItem};
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_head, move_to_list, nodes_of};
use tables::{constrainable_pair, possible};

/// The constraint types of the deduce (the numbers of `DCM_d_type` and `DCM2_dimension_type`).
mod kinds {
    /// `CONCENTRIC`
    pub const CONCENTRIC: i32 = 2;
    /// `PARALLEL`
    pub const PARALLEL: i32 = 4;
    /// `PERPENDICULAR`
    pub const PERPENDICULAR: i32 = 5;
    /// `COINCIDENT`
    pub const COINCIDENT: i32 = 6;
    /// `TANGENT`
    pub const TANGENT: i32 = 7;
    /// `IDENTICAL`
    pub const IDENTICAL: i32 = 8;
    /// `SYMMETRIC`
    pub const SYMMETRIC: i32 = 9;
    /// `EQUAL_RADIUS`
    pub const EQUAL_RADIUS: i32 = 12;
    /// `EQUAL_DISTANCE`
    pub const EQUAL_DISTANCE: i32 = 13;
    /// `MIDPOINT`
    pub const MIDPOINT: i32 = 14;
    /// `NORMAL`
    pub const NORMAL: i32 = 18;
}
use kinds::*;

/// The key of option 10300 (`FDEDUCE_CONSTRAINTS_LEVEL`). The typed value is 1 for the raw value 2, else 0.
const DEDUCE_LEVEL: i32 = 10300;

/// The type bits of the sets: the types 7 thru 10 (bits 7, 8, 9, and 26).
const SET_BITS: u32 = 0x400_0380;

/// The type bits of the curves that `deduce_constraint` gives to `DCM2_gm_generate_dimensions` for COINCIDENT: the
/// parametric curves (the types 4, 5, 6, 18, 20, and 21).
const CURVE_BITS: u32 = 0xD_0070;

/// The geometry types with a help parameter in `output_deduced_constraints` (0x34c970): the bits of 0x340070.
const HELP_PARAMETER_TYPES: u32 = 0x34_0070;

/// The geometry types with a help vector in `output_deduced_constraints`: the bits of 0x8000C (the types 2, 3, and
/// 19).
const HELP_VECTOR_TYPES: u32 = 0x8_000C;

/// The `DCM2_deduce` object of a partition (+2712, the constructor 0x34c7f0). Refer to the module documentation.
#[derive(Clone, Debug, PartialEq)]
pub struct DeduceState {
    /// The done flags of the four class types: IDENTICAL (+16), PARALLEL (+17), CONCENTRIC (+18), and EQUAL_RADIUS
    /// (+19). `done` (0x34c920) reads them.
    pub done: [bool; 4],
    /// The number of the nodes of the unknown list after `create_lists` (+20): the size of the class arrays
    pub count: i32,
    /// The linear and the angular tolerance of the last call (+24 and +32). The constructor writes 0.
    pub tolerances: [f64; 2],
    /// The changed flag (+64). The constructor writes 1.
    pub changed: bool,
    /// The number of the sets of the last `create_lists` (+68)
    pub sets: i32,
    /// The typed value of option 10300 at the last reset (+72). The constructor reads the option.
    pub level: i32,
    /// The identical list (+48, "identical_list"). The port makes the list at the first use.
    pub identical: Option<Id<NodeList<GNode>>>,
    /// The "don't need" list (+56, "don't_need_list"). The port makes the list at the first use.
    pub dont_need: Option<Id<NodeList<GNode>>>,
}

impl DeduceState {
    /// The object of the constructor (0x34c7f0) with the typed value `level` of option 10300.
    #[must_use]
    pub const fn new(level: i32) -> Self {
        Self {
            done: [false; 4],
            count: 0,
            tolerances: [0.0; 2],
            changed: true,
            sets: 0,
            level,
            identical: None,
            dont_need: None,
        }
    }
}

impl Default for DeduceState {
    fn default() -> Self {
        Self::new(0)
    }
}

/// The index of the done flag of a class type in [`DeduceState::done`], or `None` for the other types.
const fn done_index(d_type: i32) -> Option<usize> {
    match d_type {
        IDENTICAL => Some(0),
        PARALLEL => Some(1),
        CONCENTRIC => Some(2),
        EQUAL_RADIUS => Some(3),
        _ => None,
    }
}

/// The type that the deduce gives to the application: `DCM2_deduce::output_type` (0x34e6b0) gives COINCIDENT for
/// IDENTICAL, and each other type as it is.
fn output_type(d_type: i32) -> DType {
    let t = if d_type == IDENTICAL { COINCIDENT } else { d_type };
    DType::try_from(ffi::DCM_d_type(t)).expect("the deduce gives a public constraint type")
}

/// Return the public handle of a g node for the frustum.
fn public(g: Id<GNode>) -> handles::GNode {
    match super::delete::g_handle(g) {
        handles::AnyNode::G(node) => node,
        _ => unreachable!("g_handle gives a g handle"),
    }
}

/// Stop the process for a path of the deduce that the port does not have.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str, address: u32, task: &str) -> ! {
    panic!("{what} ({address:#x}) in the deduce of constraints comes with task {task}")
}

/// One item of the heap of `DCM2_ds_g_node_list::sort_by_creation` (0x724ae0): a `DCM2_g_heap_object` with the
/// creation number of its node as a double (+24).
struct CreationItem {
    /// The node
    node: Id<GNode>,
    /// The creation number (g node slot 22)
    value: f64,
    /// The heap index (+8)
    index: i32,
}

impl HeapItem for CreationItem {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// The help points of the found constraints of `deduce_constraint` (0x34cdd0): the arrays of the first and of the
/// second geometry (v63 and v64, 30 entries each). A `None` entry is a null help point.
type HelpPairs = Vec<(Option<GeneratedHelp>, Option<GeneratedHelp>)>;

impl<F: Application + Automatic> System<F> {
    // ---------------------------------------------------------------------------------------------------------
    // The manager functions
    // ---------------------------------------------------------------------------------------------------------

    /// `DCM_deduce_constraints0(ds, linear, angular, type)`: `DCM2_idim_sys_manager::deduce_constraints` (0x6967f0).
    /// The result is the number of the found constraints and classes. O(n²) in the nodes of the merged partition.
    ///
    /// `allowed_to_deduce_constraints` (0x6a0650) of the manager gives 1. The manager merges all partitions
    /// (`merge_all`, 0x6a7540). After a merge, the two checkers go. Then the deduce of the main partition.
    ///
    /// # Panics
    ///
    /// For the paths that the port does not have: the ellipses and the curves of `DCM2_gm_generate_dimensions`
    /// (0x5aca50), NORMAL (`DCM2_gm_generate_intersections`, 0x5adf50), the help
    /// parameters, and the curves of the geometric tests.
    pub fn deduce_constraints(&mut self, linear: f64, angular: f64, d_type: i32) -> i32 {
        let p = self.deduce_merge_all();
        let result = self.idim_deduce_constraints(p, linear, angular, d_type);
        self.send_frustum_reads();
        result
    }

    /// `DCM_deduce_constraints1(ds, linear, angular, type, g)`: `DCM2_idim_sys_manager::deduce_constraints_on_1`
    /// (0x696900). The manager merges all partitions, as [`Self::deduce_constraints`]. O(n) in the nodes.
    ///
    /// # Panics
    ///
    /// As [`Self::deduce_constraints`].
    pub fn deduce_constraints_on_1(&mut self, linear: f64, angular: f64, d_type: i32, g: Id<GNode>) -> i32 {
        let p = self.deduce_merge_all();
        let result = self.idim_deduce_on_1(p, linear, angular, d_type, g);
        self.send_frustum_reads();
        result
    }

    /// `DCM_deduce_constraints2(ds, linear, angular, type, g1, g2)`: `DCM2_idim_sys_manager::deduce_constraints_on_2`
    /// (0x696a20). O(n²) for EQUAL_DISTANCE, else O(n) in the nodes.
    ///
    /// For EQUAL_DISTANCE, MIDPOINT, and SYMMETRIC, the manager merges all partitions. For each other type, it takes
    /// the part replacements of the two nodes (`DCM2_part_replacement`, 0x797290) and merges their two partitions
    /// (`merge(A, B, null, null, &merged)`, 0x6a6ed0, with the partition of g2 read first). After a merge, the two
    /// checkers go.
    ///
    /// # Panics
    ///
    /// As [`Self::deduce_constraints`].
    pub fn deduce_constraints_on_2(
        &mut self,
        linear: f64,
        angular: f64,
        d_type: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> i32 {
        let result = if matches!(d_type, EQUAL_DISTANCE | MIDPOINT | SYMMETRIC) {
            let p = self.deduce_merge_all();
            self.idim_deduce_on_2(p, linear, angular, d_type, g1, g2)
        } else {
            let [g1, g2] = self.part_replacements([g1, g2]);
            let (p2, p1) = (self.partition_of(g2), self.partition_of(g1));
            let p = self.deduce_merge(p1, p2, None, None);
            self.idim_deduce_on_2(p, linear, angular, d_type, g1, g2)
        };
        self.send_frustum_reads();
        result
    }

    /// `DCM_deduce_constraints3(ds, linear, angular, type, g1, g2, g3)`:
    /// `DCM2_idim_sys_manager::deduce_constraints_on_3` (0x696c50): the part replacements of the three nodes, then the
    /// merge of their partitions (read in the order g3, g2, g1). O(1) plus the merge.
    ///
    /// # Panics
    ///
    /// As [`Self::deduce_constraints`].
    pub fn deduce_constraints_on_3(&mut self, linear: f64, angular: f64, d_type: i32, g: [Id<GNode>; 3]) -> i32 {
        let [g1, g2, g3] = self.part_replacements(g);
        let (p3, p2, p1) = (self.partition_of(g3), self.partition_of(g2), self.partition_of(g1));
        let p = self.deduce_merge(p1, p2, Some(p3), None);
        let result = self.idim_deduce_on_3(p, linear, angular, d_type, [g1, g2, g3]);
        self.send_frustum_reads();
        result
    }

    /// `DCM_deduce_constraints4(ds, linear, angular, type, g1, g2, g3, g4)`:
    /// `DCM2_idim_sys_manager::deduce_constraints_on_4` (0x696df0): the part replacements of the four nodes, then the
    /// merge of their partitions (read in the order g4, g3, g2, g1). O(1) plus the merge.
    ///
    /// # Panics
    ///
    /// As [`Self::deduce_constraints`].
    pub fn deduce_constraints_on_4(&mut self, linear: f64, angular: f64, d_type: i32, g: [Id<GNode>; 4]) -> i32 {
        let [g1, g2, g3, g4] = self.part_replacements(g);
        let (p4, p3) = (self.partition_of(g4), self.partition_of(g3));
        let (p2, p1) = (self.partition_of(g2), self.partition_of(g1));
        let p = self.deduce_merge(p1, p2, Some(p3), Some(p4));
        let result = self.idim_deduce_on_4(p, linear, angular, d_type, [g1, g2, g3, g4]);
        self.send_frustum_reads();
        result
    }

    /// `merge_all(&merged)` (0x6a7540), then the delete of the two checkers if a merge occurred. The result is the
    /// main partition. O(n) in the nodes.
    fn deduce_merge_all(&mut self) -> Id<Partition> {
        let merged = self.partition_list.len() > 1;
        self.merge_all();
        if merged {
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
        }
        self.main
    }

    /// `DCM2_idim_sys_manager::merge(a, b, c, d, &merged)` (0x6a6ed0) with the output flag, then the delete of the two
    /// checkers if the flag is set. The result is the partition T. O(n) in the nodes of the merged partitions.
    ///
    /// T is the main partition if it is one of the four (its place gets `a`), else `a`. With the flag, the function
    /// differs from the form with no flag ([`Self::merge_many`]):
    ///
    /// - If B is T, the partitions C and D that are different go into T with no reset of T, no `undo_splits`, and no
    ///   push to the repartition stack, and the flag is 0.
    /// - Else, T gets `reset(false, true, true, false)`, B goes into T, then C and D if they are different. Then
    ///   `undo_splits(T)`, the push of T (unless it is main), and the flag 1.
    ///
    /// Each merge of a partition O is `reset(false, false, true, false)` of O, `move_nodes(O, T)`, and `safe_delete(O)`.
    fn deduce_merge(
        &mut self,
        a: Id<Partition>,
        b: Id<Partition>,
        c: Option<Id<Partition>>,
        d: Option<Id<Partition>>,
    ) -> Id<Partition> {
        let (t, merged) = self.merge_with_flag(a, b, c, d);
        if merged {
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
        }
        t
    }

    /// The body of [`Self::deduce_merge`]: the partition T and the output flag of the merge. O(n) in the nodes of the
    /// merged partitions.
    fn merge_with_flag(
        &mut self,
        a: Id<Partition>,
        b: Id<Partition>,
        c: Option<Id<Partition>>,
        d: Option<Id<Partition>>,
    ) -> (Id<Partition>, bool) {
        if !self.partitioned {
            return (a, false);
        }
        let main = self.main;
        let (mut t, mut b, mut c, mut d) = (main, b, c, d);
        if main != a {
            if main == b {
                b = a;
            } else if c == Some(main) {
                c = Some(a);
            } else if d == Some(main) {
                d = Some(a);
            } else {
                t = a;
            }
        }
        // v12 and v13 of the decompiled text: C is a different partition.
        let c_differs = c.is_some_and(|c| c != b && c != t);
        let d_present = d.is_some_and(|d| d != t);
        // v26: D is not C and not B. The test runs only if D is not T.
        let d_differs = d_present && d != c && d != Some(b);
        if t == b {
            if c_differs {
                self.merge_into(t, c.expect("C is present"));
            }
            if d_present && d_differs {
                self.merge_into(t, d.expect("D is present"));
            }
            return (t, false);
        }
        self.reset_with_clean_up(t);
        self.merge_into(t, b);
        if c_differs {
            self.merge_into(t, c.expect("C is present"));
        }
        if d_present && d_differs {
            self.merge_into(t, d.expect("D is present"));
        }
        self.undo_splits(t);
        self.set_requires_partitioning(t);
        (t, true)
    }

    // ---------------------------------------------------------------------------------------------------------
    // The partition functions
    // ---------------------------------------------------------------------------------------------------------

    /// The common start of the partition functions that reset the deduce: `re_initialise`, `set_e_status(5)`,
    /// `set_executing(10)`, and the new tolerances (`DCM2_deduce::new_tolerances`, 0x34e310): if the change of a
    /// tolerance is more than the relative resolution (manager globals +104), the object gets the new tolerances and
    /// the changed flag. O(n) in the nodes.
    fn deduce_start(&mut self, p: Id<Partition>, linear: f64, angular: f64) {
        self.re_initialise_partition(p);
        self.partitions[p].e_status = 5;
        self.partitions[p].last_command = 10;
        let relative = self.globals.resolutions.relative;
        let state = &mut self.partitions[p].deduce;
        let [l, a] = state.tolerances;
        if !branch::jbe((linear - l).abs(), relative) || !branch::jbe((angular - a).abs(), relative) {
            state.changed = true;
            state.tolerances = [linear, angular];
        }
    }

    /// `DCM2_idimension_system::deduce_constraints(L, A, type)` (0x34f5d0) on the partition `p`. O(n²) in the nodes.
    ///
    /// 1. The types SYMMETRIC, MIDPOINT, and the types 13, 17, 19 thru 22, 36, and 67 give 0.
    /// 2. [`Self::deduce_start`], then [`Self::deduce_reset`]. If the reset gives 0, the partition gets the full refresh
    ///    `update_cache(true, 1, 0, 15)` (0x63acd0).
    /// 3. `determine_equivalence_classes(type, true)` gives the result for the class types CONCENTRIC, PARALLEL,
    ///    IDENTICAL, and EQUAL_RADIUS.
    /// 4. For each other type: each pair of the unknown list (the second node after the first) that the tables permit,
    ///    with an application geometry, and for PERPENDICULAR with a parallel class of 0 or less, gets
    ///    `deduce_constraint(type, g1, g2, L, A, true)`. The result is the sum of the class count and of the pairs.
    /// 5. `restore_lists`.
    fn idim_deduce_constraints(&mut self, p: Id<Partition>, linear: f64, angular: f64, d_type: i32) -> i32 {
        self.use_g2(p);
        if d_type == SYMMETRIC || d_type == MIDPOINT {
            return 0;
        }
        // The unsigned compare of `type − 13` with 0x36 (`ja`): a type less than 13 gives a large value.
        let shifted = u32::from_ne_bytes(d_type.wrapping_sub(13).to_ne_bytes());
        if shifted <= 0x36 && 0x0040_0000_0080_03D1_u64 >> shifted & 1 != 0 {
            return 0;
        }
        self.deduce_start(p, linear, angular);
        if !self.deduce_reset(p) {
            self.refresh_partition_with(p, true, 1, 15);
        }
        let classes = self.deduce_determine_classes(p, d_type, true);
        let class_type = (0..=12).contains(&d_type) && 0x1114_u32 >> d_type & 1 != 0;
        let mut result = classes;
        if !class_type {
            let nodes = self.deduce_main_nodes(p);
            let mut pairs = 0;
            for (i, &g1) in nodes.iter().enumerate() {
                let t1 = self.geometry(g1).kind.0;
                if !possible(d_type, t1) || !self.app_frustum(g1) || !self.perpendicular_free(d_type, g1) {
                    continue;
                }
                for &g2 in &nodes[i + 1..] {
                    if !constrainable_pair(d_type, t1, self.geometry(g2).kind.0) {
                        continue;
                    }
                    if self.app_frustum(g2) && self.perpendicular_free(d_type, g2) {
                        pairs += self.deduce_constraint_pair(p, d_type, g1, g2, [linear, angular], true);
                    }
                }
            }
            result = pairs + classes;
        }
        self.deduce_restore_lists(p);
        result
    }

    /// The test of PERPENDICULAR in `deduce_constraints` (0x34f5d0): the parallel class (+148) of the node is 0 or
    /// less. Each other type gives `true`. O(1).
    fn perpendicular_free(&self, d_type: i32, g: Id<GNode>) -> bool {
        d_type != PERPENDICULAR || self.g_nodes[g].classes[0] <= 0
    }

    /// `DCM2_idimension_system::deduce_constraints_on_1(L, A, type, g)` (0x34f960) on the partition `p`. O(n) in the
    /// nodes, O(n²) for SYMMETRIC and MIDPOINT.
    ///
    /// 1. EQUAL_DISTANCE, the type 67, and the types 17, 19 thru 22, and 36 give 0. A node with no application
    ///    geometry gives 0.
    /// 2. [`Self::deduce_start`] and [`Self::deduce_reset`]. If the reset gives 0, the offset base of `g` gets
    ///    `update_cache(true, true, true, 1)` (slot 45), then the partition gets the full refresh.
    /// 3. With the level 0 of option 10300, `determine_equivalence_classes(IDENTICAL, false)`.
    /// 4. SYMMETRIC of a line `g`: `deduce_symmetrics(g, n, false)` for each other node n. MIDPOINT of a point `g`:
    ///    `deduce_midpoints(g, n, false)`. Each other type: `deduce_constraint(type, g, n, L, A, true)` for each other
    ///    node n of a permitted pair, then for IDENTICAL also for each node of the identical list.
    /// 5. `restore_lists`. SYMMETRIC of a geometry that is not a line, and MIDPOINT of a geometry that is not a point,
    ///    give 0 with no `restore_lists` (as the original).
    fn idim_deduce_on_1(&mut self, p: Id<Partition>, linear: f64, angular: f64, d_type: i32, g: Id<GNode>) -> i32 {
        self.use_g2(p);
        if d_type == EQUAL_DISTANCE || d_type == 67 {
            return 0;
        }
        if (0..=36).contains(&d_type) && 0x10_007A_0000_u64 >> d_type & 1 != 0 {
            return 0;
        }
        if !self.app_frustum(g) {
            return 0;
        }
        self.deduce_start(p, linear, angular);
        if !self.deduce_reset(p) {
            let base = self.offset_base(g);
            self.update_g_cache(base, true, 1);
            self.refresh_partition_with(p, true, 1, 15);
        }
        let kind = self.geometry(g).kind.0;
        if self.partitions[p].deduce.level == 0 {
            self.deduce_determine_classes(p, IDENTICAL, false);
        }
        let mut result = 0;
        match d_type {
            SYMMETRIC => {
                if kind != 1 {
                    return 0;
                }
                for n in self.deduce_main_nodes(p) {
                    if n != g {
                        result += self.deduce_symmetrics(p, g, n, false);
                    }
                }
            }
            MIDPOINT => {
                if kind != 0 {
                    return 0;
                }
                for n in self.deduce_main_nodes(p) {
                    if n != g {
                        result += self.deduce_midpoints(p, g, n, false);
                    }
                }
            }
            _ => {
                if possible(d_type, kind) {
                    let tolerances = [linear, angular];
                    for n in self.deduce_main_nodes(p) {
                        if n != g && constrainable_pair(d_type, kind, self.geometry(n).kind.0) {
                            result += self.deduce_constraint_pair(p, d_type, g, n, tolerances, true);
                        }
                    }
                    if d_type == IDENTICAL {
                        let identical = self.deduce_lists(p).0;
                        for n in nodes_of(&self.g_nodes, &self.g_lists, identical) {
                            if n != g && constrainable_pair(IDENTICAL, kind, self.geometry(n).kind.0) {
                                result += self.deduce_constraint_pair(p, IDENTICAL, g, n, tolerances, true);
                            }
                        }
                    }
                }
            }
        }
        self.deduce_restore_lists(p);
        result
    }

    /// `DCM2_idimension_system::deduce_constraints_on_2(L, A, type, g1, g2)` (0x34fed0) on the partition `p`. O(1),
    /// O(n) for SYMMETRIC and MIDPOINT, and O(n²) for EQUAL_DISTANCE.
    ///
    /// 1. If a node has no application geometry and no PGM-controlled parametric (slot 204, `false` in the port), the
    ///    result is 0. EQUAL_PARAMETER and the type 67 give 0.
    /// 2. SYMMETRIC (g1 a line), MIDPOINT (g1 a point), and EQUAL_DISTANCE (two different nodes, a permitted type of
    ///    g1): [`Self::deduce_start`], [`Self::deduce_reset`] with no refresh, the identical classes with the level
    ///    0, `deduce_symmetrics(g1, g2, true)`, `deduce_midpoints(g1, g2, true)`, or `deduce_equal_distances(g1, g2)`,
    ///    then `restore_lists`.
    /// 3. Each other type of a permitted pair: slot 46 (`update_cache_on_required(1)`) of g1 and g2, the `e_status`
    ///    4, then `deduce_constraint(type, g1, g2, L, A, true)`. If the `e_status` is still 4, it gets its old value.
    ///    The deduce object does not change.
    fn idim_deduce_on_2(
        &mut self,
        p: Id<Partition>,
        linear: f64,
        angular: f64,
        d_type: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) -> i32 {
        self.use_g2(p);
        if !self.app_frustum(g1) || !self.app_frustum(g2) {
            return 0;
        }
        let kind = self.geometry(g1).kind.0;
        match d_type {
            17 | 67 => 0,
            SYMMETRIC => {
                if kind != 1 {
                    return 0;
                }
                self.deduce_start(p, linear, angular);
                self.deduce_reset(p);
                self.deduce_identical_classes_at_level_0(p);
                let result = self.deduce_symmetrics(p, g1, g2, true);
                self.deduce_restore_lists(p);
                result
            }
            MIDPOINT => {
                if kind != 0 {
                    return 0;
                }
                self.deduce_start(p, linear, angular);
                self.deduce_reset(p);
                self.deduce_identical_classes_at_level_0(p);
                let result = self.deduce_midpoints(p, g1, g2, true);
                self.deduce_restore_lists(p);
                result
            }
            EQUAL_DISTANCE => {
                if g1 == g2 || !possible(EQUAL_DISTANCE, kind) {
                    return 0;
                }
                self.deduce_start(p, linear, angular);
                self.deduce_reset(p);
                self.deduce_identical_classes_at_level_0(p);
                let result = self.deduce_equal_distances(p, g1, g2);
                self.deduce_restore_lists(p);
                result
            }
            _ => {
                if !possible(d_type, kind) || !constrainable_pair(d_type, kind, self.geometry(g2).kind.0) {
                    return 0;
                }
                self.update_on_required(g1);
                self.update_on_required(g2);
                let old = self.partitions[p].e_status;
                self.partitions[p].e_status = 4;
                self.enable_g_cacheing(g1);
                self.enable_g_cacheing(g2);
                let result = self.deduce_constraint_pair(p, d_type, g1, g2, [linear, angular], true);
                if self.partitions[p].e_status == 4 {
                    self.partitions[p].e_status = old;
                }
                result
            }
        }
    }

    /// `DCM2_idimension_system::deduce_constraints_on_3(L, A, type, g1, g2, g3)` (0x34de60) on the partition `p`. O(1).
    ///
    /// Each node must have an application geometry, and `DCM2_dm_allowed(type, G2, G3, G1)` (0x38ba40) must permit
    /// the geometries. Then slot 46 of g1, g2, and g3, the `e_status` 4, and the test: SYMMETRIC
    /// (`DCM2_geometries_symmetric(G2, G3, G1, L, A)`, 0x5c9eb0) or MIDPOINT (`DCM2_geometries_midpoint(G2, G3, G1, L)`,
    /// 0x5c3410). A found constraint goes to `output_deduced_constraint(type, g2, g3, g1, null)`, and the result is 1.
    /// At the end, an `e_status` of 4 gets its old value.
    fn idim_deduce_on_3(&mut self, p: Id<Partition>, linear: f64, angular: f64, d_type: i32, g: [Id<GNode>; 3]) -> i32 {
        self.use_g2(p);
        let [g1, g2, g3] = g;
        if !self.app_frustum(g1) || !self.app_frustum(g2) || !self.app_frustum(g3) {
            return 0;
        }
        let allowed = {
            use super::dimension_edit::Facts;
            let facts = |n: Id<GNode>| Facts {
                geometry: self.geometry(n),
                node: n,
            };
            allowed_three(ConstraintKind(d_type), &facts(g2), &facts(g3), &facts(g1))
        };
        if !allowed {
            return 0;
        }
        for n in g {
            self.update_on_required(n);
        }
        let old = self.partitions[p].e_status;
        self.partitions[p].e_status = 4;
        let found = match d_type {
            SYMMETRIC => self.nodes_symmetric(g2, g3, g1, linear, angular),
            MIDPOINT => self.nodes_midpoint(g2, g3, g1, linear),
            _ => false,
        };
        if found {
            self.deduce_output_constraint(d_type, g2, g3, g1, None);
        }
        if self.partitions[p].e_status == 4 {
            self.partitions[p].e_status = old;
        }
        i32::from(found)
    }

    /// `DCM2_idimension_system::deduce_constraints_on_4(L, A, type, g1, g2, g3, g4)` (0x34e090) on the partition `p`.
    /// O(1).
    ///
    /// Each node must have an application geometry, and `DCM2_dm_allowed(type, G1, G2, G3, G4)` (0x38bcb0) must
    /// permit the geometries. Then slot 46 of the four nodes, the `e_status` 4, and
    /// `DCM2_geometries_equal_distance(G1, G2, G3, G4, L, A)` (0x5cd840). A found constraint goes to
    /// `output_deduced_constraint(type, g1, g2, g3, g4)`, and the result is 1. At the end, an `e_status` of 4 gets its
    /// old value.
    fn idim_deduce_on_4(&mut self, p: Id<Partition>, linear: f64, angular: f64, d_type: i32, g: [Id<GNode>; 4]) -> i32 {
        self.use_g2(p);
        if g.iter().any(|&n| !self.app_frustum(n)) {
            return 0;
        }
        let [g1, g2, g3, g4] = g;
        let allowed = {
            use super::dimension_edit::Facts;
            let facts = |n: Id<GNode>| Facts {
                geometry: self.geometry(n),
                node: n,
            };
            allowed_four(ConstraintKind(d_type), &facts(g1), &facts(g2), &facts(g3), &facts(g4))
        };
        if !allowed {
            return 0;
        }
        for n in g {
            self.update_on_required(n);
        }
        let old = self.partitions[p].e_status;
        self.partitions[p].e_status = 4;
        let found = self.nodes_equal_distance(g, linear, angular);
        if found {
            self.deduce_output_constraint(d_type, g1, g2, g3, Some(g4));
        }
        if self.partitions[p].e_status == 4 {
            self.partitions[p].e_status = old;
        }
        i32::from(found)
    }

    // ---------------------------------------------------------------------------------------------------------
    // The deduce object
    // ---------------------------------------------------------------------------------------------------------

    /// The identical list and the "don't need" list of the deduce object of `p`. The port makes them at the first
    /// use, as lists of `p` (the constructor of `DCM2_ds_g_node_list`, 0x72d840, writes the partition at +16). O(1).
    fn deduce_lists(&mut self, p: Id<Partition>) -> (Id<NodeList<GNode>>, Id<NodeList<GNode>>) {
        let state = &self.partitions[p].deduce;
        if let (Some(identical), Some(dont_need)) = (state.identical, state.dont_need) {
            return (identical, dont_need);
        }
        let identical = self.g_lists.insert(NodeList::new());
        let dont_need = self.g_lists.insert(NodeList::new());
        self.owner.insert(identical, p);
        self.owner.insert(dont_need, p);
        let state = &mut self.partitions[p].deduce;
        state.identical = Some(identical);
        state.dont_need = Some(dont_need);
        (identical, dont_need)
    }

    /// The nodes of the unknown list of `p` (the list +40 of the deduce object), from the head. O(n).
    fn deduce_main_nodes(&self, p: Id<Partition>) -> Vec<Id<GNode>> {
        nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown)
    }

    /// The identical classes of the steps of `deduce_constraints_on_2` (0x34fed0): `determine_equivalence_classes
    /// (IDENTICAL, false)` with the level 0 of option 10300. O(n²).
    fn deduce_identical_classes_at_level_0(&mut self, p: Id<Partition>) {
        if self.partitions[p].deduce.level == 0 {
            self.deduce_determine_classes(p, IDENTICAL, false);
        }
    }

    /// `DCM2_deduce::reset()` (0x34e490). The result is `true` if the object was changed. O(n log n) in the nodes.
    ///
    /// 1. If the typed value of option 10300 is not the level of the object, the object gets it and the changed flag.
    /// 2. A changed object: the done flags and the count go to 0, `reset_all_equivalence_classes` of the unknown list
    ///    (each node and each member of a set: +144 thru +163 = 0), and the full refresh of the partition.
    /// 3. `create_lists`.
    /// 4. A changed object: `sort_by_creation` of the unknown list (slot 13 of the list, 0x724ae0), and the changed
    ///    flag goes to 0.
    fn deduce_reset(&mut self, p: Id<Partition>) -> bool {
        let level = self.globals.options.get(DEDUCE_LEVEL);
        let state = &mut self.partitions[p].deduce;
        if state.level != level {
            state.changed = true;
            state.level = level;
        }
        let changed = state.changed;
        if changed {
            state.done = [false; 4];
            state.count = 0;
            let unknown = self.partitions[p].unknown;
            for g in self.g_list_tree(unknown) {
                self.g_nodes[g].identity_class = 0;
                self.g_nodes[g].classes = [0; 4];
            }
            self.refresh_partition_with(p, true, 1, 15);
        }
        self.deduce_create_lists(p);
        if self.partitions[p].deduce.changed {
            self.sort_by_creation(self.partitions[p].unknown);
            self.partitions[p].deduce.changed = false;
        }
        changed
    }

    /// `DCM2_ds_g_node_list::sort_by_creation()` (0x724ae0): a heap of the nodes with the comparison `a > b` of the
    /// creation numbers (`sort_function`, 0x7248d0), then `move_to_head` of each node in the order of the removes.
    /// Thus the list goes from the smallest creation number. O(n log n).
    pub(crate) fn sort_by_creation(&mut self, list: Id<NodeList<GNode>>) {
        let greater = |a: &CreationItem, b: &CreationItem| a.value > b.value;
        let mut items = crate::model::arena::Arena::new();
        let mut heap = Heap::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            let value = f64::from(self.g_creation_number(g));
            let id = items.insert(CreationItem {
                node: g,
                value,
                index: -1,
            });
            heap.insert(&mut items, id, greater);
        }
        while let Some(id) = heap.remove_root(&mut items, greater) {
            move_to_head(&mut self.g_nodes, &mut self.g_lists, items[id].node);
        }
    }

    /// `DCM2_deduce::create_lists()` (0x34e350): the moves of the identical nodes, of the sets, and of their members.
    /// Refer to the module documentation. O(n) in the nodes and the members.
    ///
    /// The walk reads the next node and the head before the work on each node, and it stops when the next node is
    /// that head. A variable node (slot 310 is not null) goes to the "don't need" list. A set goes there too, after
    /// each member leaves its member list (from the head of that list): a member gets the number of the set (+48), and
    /// a member with an identity class of 0 or less counts and goes to the head of the unknown list, else to the
    /// identical list. Each other node gets the integer 0: with an identity class of 0 or less it counts, else it goes
    /// to the identical list.
    fn deduce_create_lists(&mut self, p: Id<Partition>) {
        let (identical, dont_need) = self.deduce_lists(p);
        let unknown = self.partitions[p].unknown;
        self.partitions[p].deduce.count = 0;
        self.partitions[p].deduce.sets = 0;
        let Some(mut next) = self.g_lists[unknown].head() else {
            return;
        };
        loop {
            let g = next;
            self.g_nodes[g].number = 0;
            next = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            let head = self.g_lists[unknown].head().expect("the list holds the node");
            let variable = self.g_nodes[g].public_variable.is_some() || self.g_nodes[g].variable.is_some();
            if !variable && self.geometry(g).type_bit & SET_BITS == 0 {
                if self.g_nodes[g].identity_class <= 0 {
                    self.partitions[p].deduce.count += 1;
                } else {
                    move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(identical), None);
                }
            } else {
                if !variable {
                    self.partitions[p].deduce.sets += 1;
                    let number = self.partitions[p].deduce.sets;
                    let members = self.set_members_list(g);
                    while let Some(member) = self.g_lists[members].head() {
                        self.g_nodes[member].number = number;
                        if self.g_nodes[member].identity_class <= 0 {
                            move_to_list(&mut self.g_nodes, &mut self.g_lists, member, Some(unknown), None);
                            self.partitions[p].deduce.count += 1;
                        } else {
                            move_to_list(&mut self.g_nodes, &mut self.g_lists, member, Some(identical), None);
                        }
                    }
                }
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(dont_need), None);
            }
            if next == head {
                return;
            }
        }
    }

    /// `DCM2_deduce::restore_lists()` (0x34e560). Refer to the module documentation. O(n) in the nodes.
    ///
    /// 1. With the level 1 of option 10300: `reset_identity_class` of the identical list (slot 8, 0x724ef0: +144 = 0
    ///    of each node and of each member of a set), and the done flag of IDENTICAL goes to 0.
    /// 2. `DCM2_node_list::move_to_list` (0x730b20) of the identical list, then of the "don't need" list, into the
    ///    unknown list.
    /// 3. With sets: the sets of the unknown list, in the order of the list, give the array of the set numbers.
    /// 4. The walk of the unknown list: each node with a number more than 0 goes to the head of the member list of its
    ///    set and gets the number 0. The walk reads the next node first, and it stops when the next node is the head
    ///    of the last move (or the first head).
    fn deduce_restore_lists(&mut self, p: Id<Partition>) {
        let (identical, dont_need) = self.deduce_lists(p);
        let unknown = self.partitions[p].unknown;
        if self.partitions[p].deduce.level == 1 {
            for g in self.g_list_tree(identical) {
                self.g_nodes[g].identity_class = 0;
            }
            self.partitions[p].deduce.done[0] = false;
        }
        for list in [identical, dont_need] {
            while let Some(head) = self.g_lists[list].head() {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, head, Some(unknown), None);
            }
        }
        let Some(first) = self.g_lists[unknown].head() else {
            return;
        };
        let sets: Vec<Id<GNode>> = if self.partitions[p].deduce.sets == 0 {
            Vec::new()
        } else {
            nodes_of(&self.g_nodes, &self.g_lists, unknown)
                .into_iter()
                .filter(|&g| self.geometry(g).type_bit & SET_BITS != 0)
                .collect()
        };
        let mut g = first;
        let mut head = first;
        loop {
            let number = self.g_nodes[g].number;
            let next = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            if number > 0 {
                let index = usize::try_from(number - 1).expect("the number is more than 0");
                let set = *sets
                    .get(index)
                    .expect("the number of a member is the position of its set in the unknown list");
                let members = self.set_members_list(set);
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(members), None);
                self.g_nodes[g].number = 0;
                head = self.g_lists[unknown].head().expect("the unknown list holds the set");
            }
            if next == head {
                return;
            }
            g = next;
        }
    }

    /// The equivalence class of a node for a type: `DCM2_g_node::equivalence_class(type)` (0x48cf80). CONCENTRIC is
    /// +152, PARALLEL +148, IDENTICAL +144 (the identity class), EQUAL_RADIUS and the type 44 +156, the type 45 +160,
    /// and each other type 0. O(1).
    fn deduce_class(&self, g: Id<GNode>, d_type: i32) -> i32 {
        let node = &self.g_nodes[g];
        match d_type {
            CONCENTRIC => node.classes[1],
            PARALLEL => node.classes[0],
            IDENTICAL => node.identity_class,
            EQUAL_RADIUS | 44 => node.classes[2],
            45 => node.classes[3],
            _ => 0,
        }
    }

    /// `DCM2_g_node::set_equivalence_class(type, value)` (0x48cff0): the field of [`Self::equivalence_class`]. O(1).
    fn set_deduce_class(&mut self, g: Id<GNode>, d_type: i32, value: i32) {
        let node = &mut self.g_nodes[g];
        match d_type {
            CONCENTRIC => node.classes[1] = value,
            PARALLEL => node.classes[0] = value,
            IDENTICAL => node.identity_class = value,
            EQUAL_RADIUS | 44 => node.classes[2] = value,
            45 => node.classes[3] = value,
            _ => {}
        }
    }

    /// `DCM2_ds_g_node_list::reset_equivalence_class(type)` (0x72d870) of the unknown list of `p`: IDENTICAL clears
    /// +144, EQUAL_RADIUS +156, CONCENTRIC +152, and PARALLEL and PERPENDICULAR +148. O(n).
    fn reset_equivalence_class(&mut self, p: Id<Partition>, d_type: i32) {
        for g in self.deduce_main_nodes(p) {
            let node = &mut self.g_nodes[g];
            match d_type {
                IDENTICAL => node.identity_class = 0,
                EQUAL_RADIUS => node.classes[2] = 0,
                CONCENTRIC => node.classes[1] = 0,
                PARALLEL | PERPENDICULAR => node.classes[0] = 0,
                _ => {}
            }
        }
    }

    /// `DCM2_deduce::determine_equivalence_classes(type, output)` (0x34f3b0). The result is the number of the found or
    /// the output classes. O(n²).
    ///
    /// The identical classes come first if they are not done and the level is 0 (or the type is IDENTICAL): the
    /// classes of `determine_equivalence_class(IDENTICAL, output and IDENTICAL)`, then each node of the unknown list
    /// with an identity class more than 0 goes to the identical list. Then the classes of the type: PARALLEL also for
    /// PERPENDICULAR (with no output), CONCENTRIC, or EQUAL_RADIUS, if they are not done. If the classes of the type
    /// were done at the start and `output` is set, `output_equivalence_classes(type)` gives them again.
    fn deduce_determine_classes(&mut self, p: Id<Partition>, d_type: i32, output: bool) -> i32 {
        let state = &self.partitions[p].deduce;
        let identical_done = state.done[0];
        let level = state.level;
        let again = output && done_index(d_type).is_some_and(|i| state.done[i]);
        let mut result = 0;
        let identical_first = if d_type == IDENTICAL {
            !identical_done
        } else {
            !identical_done && level == 0
        };
        if identical_first {
            result = self.deduce_determine_class(p, IDENTICAL, output && d_type == IDENTICAL);
            self.partitions[p].deduce.done[0] = true;
            self.move_identicals(p);
        }
        let done = self.partitions[p].deduce.done;
        if !done[1] && (d_type == PARALLEL || d_type == PERPENDICULAR) {
            if level == 0 || d_type == PARALLEL {
                result += self.deduce_determine_class(p, PARALLEL, output && d_type == PARALLEL);
                self.partitions[p].deduce.done[1] = true;
            }
        } else if !done[2] && d_type == CONCENTRIC {
            result += self.deduce_determine_class(p, CONCENTRIC, output);
            self.partitions[p].deduce.done[2] = true;
        } else if !done[3] && d_type == EQUAL_RADIUS {
            result += self.deduce_determine_class(p, EQUAL_RADIUS, output);
            self.partitions[p].deduce.done[3] = true;
        }
        if again {
            result += self.deduce_output_classes(p, d_type);
        }
        result
    }

    /// The moves of `determine_equivalence_classes` (0x34f3b0, after the label 25): each node of the unknown list with
    /// an identity class more than 0 goes to the head of the identical list. The walk reads the next node first. After
    /// a move it reads the head again, and it stops when the next node is that head. O(n).
    fn move_identicals(&mut self, p: Id<Partition>) {
        let (identical, _) = self.deduce_lists(p);
        let unknown = self.partitions[p].unknown;
        let Some(mut g) = self.g_lists[unknown].head() else {
            return;
        };
        let mut head = g;
        loop {
            let next = self.g_nodes[g].links.next().expect("a node of a list has a next node");
            if self.g_nodes[g].identity_class > 0 {
                move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(identical), None);
                head = match self.g_lists[unknown].head() {
                    Some(h) => h,
                    None => return,
                };
            }
            if next == head {
                return;
            }
            g = next;
        }
    }

    /// `DCM2_deduce::determine_equivalence_class(type, output)` (0x34ef60). With `output`, the result is the number of
    /// the classes with two or more members, and each such class goes to the application. Else the result is 0.
    /// O(n²) in the nodes.
    ///
    /// The classes of the type go to 0 first. For each node A of the unknown list that the table permits and that has
    /// an application geometry, a new class k (from 1) starts. Each node B after A with a permitted pair, an
    /// application geometry, and the class 0 joins the class if `deduce_constraint(type, A, B, L, A, false)` finds the
    /// constraint, with the tolerances of the object. Then A gets the class −k and B the class k. For PARALLEL, B is
    /// not tested if the offset bases of A and B have the same identity class more than 0.
    fn deduce_determine_class(&mut self, p: Id<Partition>, d_type: i32, output: bool) -> i32 {
        self.reset_equivalence_class(p, d_type);
        let nodes = self.deduce_main_nodes(p);
        let tolerances = self.partitions[p].deduce.tolerances;
        let mut classes: Vec<Vec<Id<GNode>>> = Vec::new();
        let mut k = 0;
        for (i, &a) in nodes.iter().enumerate() {
            let ka = self.geometry(a).kind.0;
            if !possible(d_type, ka) || !self.app_frustum(a) {
                continue;
            }
            let class = k + 1;
            let mut members = vec![a];
            for &b in &nodes[i + 1..] {
                if !constrainable_pair(d_type, ka, self.geometry(b).kind.0) {
                    continue;
                }
                if !self.app_frustum(b) || self.deduce_class(b, d_type) != 0 {
                    continue;
                }
                if d_type == PARALLEL {
                    let base_class = self.g_nodes[self.offset_base(a)].identity_class;
                    if base_class > 0 && base_class == self.g_nodes[self.offset_base(b)].identity_class {
                        continue;
                    }
                }
                if self.deduce_constraint_pair(p, d_type, a, b, tolerances, false) != 0 {
                    self.set_deduce_class(a, d_type, -class);
                    self.set_deduce_class(b, d_type, class);
                    members.push(b);
                }
            }
            classes.push(members);
            k = class;
        }
        if !output {
            return 0;
        }
        let mut result = 0;
        for members in classes {
            if members.len() > 1 {
                result += 1;
                self.output_class(d_type, &members);
            }
        }
        result
    }

    /// `DCM2_equivalence_class::output(type)` (0x34c6a0): the part parent of each member (slot 316), the application
    /// pointer of its geometry, and the frustum field `deduced_class` with the output type. O(m).
    fn output_class(&mut self, d_type: i32, members: &[Id<GNode>]) {
        let nodes: Vec<Id<GNode>> = members.iter().map(|&g| self.part_parent(g)).collect();
        let apps: Vec<AppPtr> = nodes.iter().map(|&g| self.geometry(g).app).collect();
        let handles: Vec<handles::GNode> = nodes.iter().map(|&g| public(g)).collect();
        self.send_frustum_reads();
        self.app.deduced_class(output_type(d_type), &handles, &apps);
    }

    /// `DCM2_deduce::output_equivalence_classes(type)` (0x34d660): the classes of the last determine go to the
    /// application again. The result is the number of the classes. O(n²).
    ///
    /// Each node of the unknown list with a negative class −k starts the array. For IDENTICAL, each node of the
    /// identical list with the class k follows it, else each later node of the unknown list with the class k. Then
    /// the array goes to the application as for [`Self::output_class`].
    fn deduce_output_classes(&mut self, p: Id<Partition>, d_type: i32) -> i32 {
        let nodes = self.deduce_main_nodes(p);
        let mut result = 0;
        for (i, &a) in nodes.iter().enumerate() {
            let class = self.deduce_class(a, d_type);
            if class >= 0 {
                continue;
            }
            result += 1;
            let mut members = vec![a];
            if d_type == IDENTICAL {
                let (identical, _) = self.deduce_lists(p);
                members.extend(
                    nodes_of(&self.g_nodes, &self.g_lists, identical)
                        .into_iter()
                        .filter(|&b| self.deduce_class(b, IDENTICAL) == -class),
                );
            } else {
                members.extend(
                    nodes[i + 1..]
                        .iter()
                        .copied()
                        .filter(|&b| self.deduce_class(b, d_type) == -class),
                );
            }
            self.output_class(d_type, &members);
        }
        result
    }

    /// `DCM2_deduce::deduce_constraint(type, g1, g2, L, A, output)` (0x34cdd0): the number of the constraints of the
    /// type between g1 and g2 in the present geometry, with the linear tolerance L and the angular tolerance A. With
    /// `output`, each found constraint goes to `output_deduced_constraints`. O(1).
    ///
    /// | Type | Test |
    /// |---|---|
    /// | CONCENTRIC | `DCM2_geometries_concentric(G1, G2, L, A)` (0x5c0580) |
    /// | PARALLEL | `DCM2_geometries_parallel` (0x5c00e0) |
    /// | PERPENDICULAR | `DCM2_geometries_perpendicular` (0x5c0160) |
    /// | COINCIDENT | `DCM2_geometries_coincident` (0x5c4ab0), and a help point on a circle |
    /// | TANGENT | two nodes of different offset trees: `DCM2_geometries_tangent` (0x5cd530) of a line and a circle or an ellipse, and a help point on the curve |
    /// | IDENTICAL | `DCM2_geometry::identical(G1, G2, L, A, false)` (0x5c35e0) |
    /// | EQUAL_RADIUS | `DCM2_equal_radii(G1, G2, L)` (0x5c0600) |
    ///
    /// COINCIDENT of a point P and a circle C (or the types 3 and 19): the help point of C is the near point of P on C
    /// (`DCM2_gm_near_point(&R, &Q, C, P)`, 0x5ccef0). COINCIDENT of a circle C and a point P: the help point of C is
    /// the near point Q on the point, that is the position of P. TANGENT of a line and a curve: the help point of
    /// the curve is the near point on the second geometry.
    ///
    /// COINCIDENT with a parametric curve, and TANGENT of two geometries that are not a line and a curve, take the
    /// pairs of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, 30, false)` (0x5aca50, [`Self::generated_pairs`]). The
    /// result is the number of the kept pairs, and each kept pair is one output.
    ///
    /// # Panics
    ///
    /// For the pairs of `DCM2_gm_generate_dimensions` that the port does not have (the ellipses and the curves), and
    /// for NORMAL (`DCM2_gm_generate_intersections`, 0x5adf50).
    fn deduce_constraint_pair(
        &mut self,
        p: Id<Partition>,
        d_type: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
        tolerances: [f64; 2],
        output: bool,
    ) -> i32 {
        let [linear, angular] = tolerances;
        let globals = self.bond_globals();
        let view = globals.view;
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let mut helps: HelpPairs = vec![(None, None)];
        let found = match d_type {
            CONCENTRIC => super::failure::rig::geometries_concentric(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                linear,
                &view,
            ),
            PARALLEL => super::failure::rig::geometries_parallel(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                angular,
                &view,
            ),
            PERPENDICULAR => super::failure::rig::geometries_perpendicular(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                angular,
                &view,
            ),
            COINCIDENT => {
                let curve = |kind: GeometryKind| kind.type_bit() & CURVE_BITS != 0;
                if curve(k1) || curve(k2) {
                    helps = self.generated_pairs(g1, g2, linear);
                    return self.deduce_generated(d_type, g1, g2, &helps, output);
                }
                let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
                if !super::effectively_fixed::geometries_coincident(&b1, &b2, linear, angular, &self.bond_globals()) {
                    return 0;
                }
                let near_kind = |k: GeometryKind| matches!(k.0, 2 | 3 | 19);
                if k1 == GeometryKind::POINT {
                    if near_kind(k2) {
                        let (_, q, _) = gm_near_point_with_globals(&b2, &b1, globals.linear, &globals);
                        helps[0].1 = Some(new_help(&b2, q, &globals));
                    }
                } else if k2 == GeometryKind::POINT && near_kind(k1) {
                    let (_, q, _) = gm_near_point_with_globals(&b2, &b1, globals.linear, &globals);
                    helps[0].0 = Some(new_help(&b1, q, &globals));
                }
                true
            }
            TANGENT => {
                if self.offset_base(g1) == self.offset_base(g2) {
                    return 0;
                }
                let curve = |k: GeometryKind| matches!(k.0, 2 | 3);
                let (line_first, line_second) = (
                    k1 == GeometryKind::LINE && curve(k2),
                    k2 == GeometryKind::LINE && curve(k1),
                );
                if !line_first && !line_second {
                    helps = self.generated_pairs(g1, g2, linear);
                    return self.deduce_generated(d_type, g1, g2, &helps, output);
                }
                let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
                if !geometries_tangent(&b1, &b2, linear, &globals) {
                    return 0;
                }
                let (_, q, _) = gm_near_point_with_globals(&b2, &b1, globals.linear, &globals);
                if line_first {
                    helps[0].1 = Some(new_help(&b2, q, &globals));
                } else {
                    helps[0].0 = Some(new_help(&b1, q, &globals));
                }
                true
            }
            IDENTICAL => {
                super::failure::rig::identical(&self.bond_geometry(g1), &self.bond_geometry(g2), linear, angular, &view)
            }
            EQUAL_RADIUS => crate::construct::identical::equal_radii(
                &self.bond_geometry(g1),
                &self.bond_geometry(g2),
                linear,
                &view,
            ),
            NORMAL => {
                if self.offset_base(g1) == self.offset_base(g2) {
                    return 0;
                }
                not_ported("DCM2_gm_generate_intersections of NORMAL", 0x5a_df50, "C.1fe")
            }
            _ => false,
        };
        if !found {
            return 0;
        }
        let _ = p;
        if output {
            self.deduce_output_constraints(d_type, g1, g2, &helps);
        }
        1
    }

    /// The pairs of help points of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, 30, false)` (0x5aca50) that
    /// `deduce_constraint` keeps: the two points of a pair are nearer than L (`comisd` with `ja`: a NaN removes the
    /// pair). The test reads the vector (slot 3 with `true`) of the help point on G2 first. O(1).
    ///
    /// # Panics
    ///
    /// For the pairs of types that [`gm_generate_dimensions`] does not port.
    fn generated_pairs(&self, g1: Id<GNode>, g2: Id<GNode>, linear: f64) -> HelpPairs {
        let globals = self.bond_globals();
        let view = globals.view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        gm_generate_dimensions(&b1, &b2, 30, false, &globals)
            .into_iter()
            .filter(|(h1, h2)| {
                let (v2, v1) = (h2.vector(&b2, &view), h1.vector(&b1, &view));
                !branch::jbe(linear, (v1 - v2).length())
            })
            .map(|(h1, h2)| (Some(h1), Some(h2)))
            .collect()
    }

    /// The end of `deduce_constraint` (0x34cdd0) for the pairs of `DCM2_gm_generate_dimensions`: no pair gives 0.
    /// Else, with `output`, `output_deduced_constraints` gets the pairs, and the result is the number of the pairs.
    /// O(n) in the pairs.
    fn deduce_generated(&mut self, d_type: i32, g1: Id<GNode>, g2: Id<GNode>, helps: &HelpPairs, output: bool) -> i32 {
        if helps.is_empty() {
            return 0;
        }
        if output {
            self.deduce_output_constraints(d_type, g1, g2, helps);
        }
        i32::try_from(helps.len()).unwrap_or(i32::MAX)
    }

    /// `DCM2_deduce::output_deduced_constraints(type, g1, g2, helps1, helps2, n)` (0x34c970): one frustum call
    /// `deduced_constraint` for each found constraint. O(n).
    ///
    /// For COINCIDENT, TANGENT, and NORMAL, the help points give the arguments: the parameter (slot 4,
    /// `parameter(true)`) of a help point of the mask 0x340070 (the types 4, 5, 6, 18, 20, and 21), or the vector
    /// (slot 3, `vector(true)`) of a help point of the mask 0x8000C (the types 2, 3, and 19), of the first and of the
    /// second geometry. A type more than 21 gives no argument. The two parameters (v36 and v37), the vector of the
    /// first help point (si128), and the two vector pointers (p_si128 and v38) keep their values from one constraint
    /// to the next. The call gives the part parents of g1 and g2, a null third node, the application pointers, the
    /// two vectors, and the two parameters.
    ///
    /// For each pair, the sequence of the reads is the sequence of the original (the labels 20, 21, 31, and 33):
    ///
    /// 1. A first geometry of the parameter mask: v36 is the parameter of the first help point. Then the second
    ///    geometry gives its argument.
    /// 2. A first geometry of the vector mask with a help point: si128 is its vector, and p_si128 points to it. Then a
    ///    second geometry of one of the two masks gives its argument, and other types give nothing.
    /// 3. Each other first geometry (also a vector type with no help point): the second geometry gives its argument.
    ///
    /// The second geometry: a parameter type writes v37. A vector type with a help point writes v65, and v38 points
    /// to it. O(n) in the pairs, plus the evaluations of the curves.
    fn deduce_output_constraints(&mut self, d_type: i32, g1: Id<GNode>, g2: Id<GNode>, helps: &HelpPairs) {
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let with_help = d_type == NORMAL || d_type == COINCIDENT || d_type == TANGENT;
        let mask = |t: i32, bits: u32| (0..=21).contains(&t) && bits >> t & 1 != 0;
        let parameter_types = |t: i32| mask(t, HELP_PARAMETER_TYPES);
        let vector_types = |t: i32| mask(t, HELP_VECTOR_TYPES);
        let mut values = [0.0, 0.0];
        let (mut first, mut second): (Option<Vec2>, Option<Vec2>) = (None, None);
        for &(h1, h2) in helps {
            if with_help {
                let view = self.bond_globals().view;
                let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
                let parameter = |h: Option<GeneratedHelp>| {
                    h.and_then(|h| h.parameter(&view))
                        .expect("a curve of the mask 0x340070 has a help parameter in output_deduced_constraints")
                };
                let read_second = if parameter_types(t1) {
                    values[0] = parameter(h1);
                    true
                } else if vector_types(t1)
                    && let Some(h) = h1
                {
                    first = Some(h.vector(&b1, &view));
                    parameter_types(t2) || vector_types(t2)
                } else {
                    true
                };
                if read_second {
                    if parameter_types(t2) {
                        values[1] = parameter(h2);
                    } else if vector_types(t2)
                        && let Some(h) = h2
                    {
                        second = Some(h.vector(&b2, &view));
                    }
                }
            }
            let point1 = first.map(|v| [v.x, v.y]);
            let point2 = second.map(|v| [v.x, v.y]);
            let (n1, n2) = (self.part_parent(g1), self.part_parent(g2));
            let apps = [self.geometry(g1).app, self.geometry(g2).app, AppPtr::NULL];
            self.send_frustum_reads();
            self.app.deduced_constraint(
                output_type(d_type),
                [Some(public(n1)), Some(public(n2)), None],
                apps,
                [point1, point2],
                values,
            );
        }
    }

    /// `DCM2_deduce::output_deduced_constraint(type, g1, g2, g3, g4)` (0x34d970): with g4, the frustum field
    /// `deduced_constraint4` with the part parents of the four nodes and their application pointers. Else
    /// `deduced_constraint` with the three nodes, no help points, and the values 0.0. O(1).
    fn deduce_output_constraint(
        &mut self,
        d_type: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
        g3: Id<GNode>,
        g4: Option<Id<GNode>>,
    ) {
        let t = output_type(d_type);
        self.send_frustum_reads();
        if let Some(g4) = g4 {
            let nodes = [g1, g2, g3, g4];
            let apps = nodes.map(|g| self.geometry(g).app);
            let parents = nodes.map(|g| Some(public(self.part_parent(g))));
            self.app.deduced_constraint4(t, parents, apps);
        } else {
            let nodes = [g1, g2, g3];
            let apps = nodes.map(|g| self.geometry(g).app);
            let parents = nodes.map(|g| Some(public(self.part_parent(g))));
            self.app.deduced_constraint(t, parents, apps, [None, None], [0.0, 0.0]);
        }
    }

    /// `DCM2_deduce::deduce_symmetrics(axis, g, from_head)` (0x34e9e0): each node n of the unknown list (from the
    /// head, or after `g` with `from_head` false) that is not the axis and not `g`, with a permitted pair, gets the
    /// test `DCM2_geometries_symmetric(G, N, axis, L, A)` with the tolerances of the object. A found constraint goes to
    /// `output_deduced_constraint(SYMMETRIC, g, n, axis, null)`. The result is the number of the found constraints.
    /// O(n).
    fn deduce_symmetrics(&mut self, p: Id<Partition>, axis: Id<GNode>, g: Id<GNode>, from_head: bool) -> i32 {
        self.deduce_three(p, SYMMETRIC, axis, g, from_head)
    }

    /// `DCM2_deduce::deduce_midpoints(midpoint, g, from_head)` (0x34eb60): as [`Self::deduce_symmetrics`], with the
    /// test `DCM2_geometries_midpoint(G, N, midpoint, L)` and the type MIDPOINT. O(n).
    fn deduce_midpoints(&mut self, p: Id<Partition>, midpoint: Id<GNode>, g: Id<GNode>, from_head: bool) -> i32 {
        self.deduce_three(p, MIDPOINT, midpoint, g, from_head)
    }

    /// The body of [`Self::deduce_symmetrics`] and [`Self::deduce_midpoints`]. O(n).
    ///
    /// `g` must have an application geometry and a permitted type. The walk starts at the head of the unknown list or
    /// at the node after `g`, and it stops at the head.
    fn deduce_three(&mut self, p: Id<Partition>, d_type: i32, third: Id<GNode>, g: Id<GNode>, from_head: bool) -> i32 {
        if !self.app_frustum(g) {
            return 0;
        }
        let kind = self.geometry(g).kind.0;
        if !possible(d_type, kind) {
            return 0;
        }
        let [linear, angular] = self.partitions[p].deduce.tolerances;
        let nodes = self.deduce_main_nodes(p);
        // The walk of the original is a do-while from the node after `g` to the head. If `g` is the tail, its next node
        // is the head, and the walk visits each node.
        let start = if from_head {
            0
        } else {
            nodes
                .iter()
                .position(|&n| n == g)
                .map_or(0, |i| i + 1)
                .rem_euclid(nodes.len().max(1))
        };
        let mut result = 0;
        for &n in &nodes[start..] {
            if n == third || n == g || !constrainable_pair(d_type, kind, self.geometry(n).kind.0) {
                continue;
            }
            let found = if d_type == SYMMETRIC {
                self.nodes_symmetric(g, n, third, linear, angular)
            } else {
                self.nodes_midpoint(g, n, third, linear)
            };
            if found {
                result += 1;
                self.deduce_output_constraint(d_type, g, n, third, None);
            }
        }
        result
    }

    /// `DCM2_deduce::deduce_equal_distances(g1, g2)` (0x34ecd0): each ordered pair (a, b) of different nodes of the
    /// unknown list that is not (g1, g2) and not (g2, g1), with a permitted type of a, a permitted pair, and for two
    /// nodes of one type a creation number of b not less than that of a, gets the test
    /// `DCM2_geometries_equal_distance(G1, G2, A, B, L, A)` with the tolerances of the object. A found constraint goes
    /// to `output_deduced_constraint(EQUAL_DISTANCE, g1, g2, a, b)`. The result is the number of the found
    /// constraints. O(n²).
    fn deduce_equal_distances(&mut self, p: Id<Partition>, g1: Id<GNode>, g2: Id<GNode>) -> i32 {
        if !self.app_frustum(g2) {
            return 0;
        }
        let (k1, k2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        if !possible(EQUAL_DISTANCE, k1) || !constrainable_pair(EQUAL_DISTANCE, k1, k2) {
            return 0;
        }
        let [linear, angular] = self.partitions[p].deduce.tolerances;
        let nodes = self.deduce_main_nodes(p);
        let mut result = 0;
        for &a in &nodes {
            let ka = self.geometry(a).kind.0;
            if !possible(EQUAL_DISTANCE, ka) {
                continue;
            }
            for &b in &nodes {
                if a == b || (g1 == a && g2 == b) || (g2 == a && g1 == b) {
                    continue;
                }
                let kb = self.geometry(b).kind.0;
                if ka == kb && self.g_creation_number(b) < self.g_creation_number(a) {
                    continue;
                }
                if constrainable_pair(EQUAL_DISTANCE, ka, kb)
                    && self.nodes_equal_distance([g1, g2, a, b], linear, angular)
                {
                    self.deduce_output_constraint(EQUAL_DISTANCE, g1, g2, a, Some(b));
                    result += 1;
                }
            }
        }
        result
    }

    // ---------------------------------------------------------------------------------------------------------
    // The helpers of the nodes
    // ---------------------------------------------------------------------------------------------------------

    /// Slot 8 of the geometry freedom (`DCM2_geometry_freedom::app_frustum`, 0x2741d0): bit 0 of +32, which is set for
    /// a geometry that is not internal. A copy geometry (a split child) has +32 = 0. O(1).
    fn app_frustum(&self, g: Id<GNode>) -> bool {
        !self.geometry(g).internal
    }

    /// Slot 46 of a g node: `update_cache_on_required(1)` (0x5e3f70), the slot 45 refresh
    /// `update_cache(true, true, true, 1)` of the original of the node (slot 62, then slot 308). O(1) plus the reads.
    fn update_on_required(&mut self, g: Id<GNode>) {
        let base = self.split_original(g);
        self.update_g_cache(base, true, 1);
    }

    /// `DCM2_g_node::enable_cacheing()` (0x5f5e00): only a geometry of the type 4 with no type bit of 0xA703800 acts.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a geometry of the type 4 (task B.3).
    fn enable_g_cacheing(&self, g: Id<GNode>) {
        let geometry = self.geometry(g);
        if geometry.type_bit & 0xA70_3800 == 0 && geometry.kind.0 == 4 {
            not_ported("DCM2_g_node::enable_cacheing of a parametric curve", 0x5f_5e00, "B.3");
        }
    }

    /// `DCM2_geometries_symmetric(A, B, axis, L, A)` (0x5c9eb0) of the geometries of three nodes. O(1).
    ///
    /// # Panics
    ///
    /// For the curve types that the port does not have.
    fn nodes_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>, linear: f64, angular: f64) -> bool {
        let view = self.bond_globals().view;
        super::symmetric::geometries_symmetric(
            &self.bond_geometry(a),
            &self.bond_geometry(b),
            &self.bond_geometry(axis),
            linear,
            angular,
            &view,
        )
        .unwrap_or_else(|| not_ported("DCM2_geometries_symmetric of a curve", 0x5c_9eb0, "K.3"))
    }

    /// `DCM2_geometries_midpoint(A, B, midpoint, L)` (0x5c3410) of the geometries of three nodes. O(1).
    fn nodes_midpoint(&self, a: Id<GNode>, b: Id<GNode>, midpoint: Id<GNode>, linear: f64) -> bool {
        let view = self.bond_globals().view;
        crate::measure::geometries::geometries_midpoint(
            &self.bond_geometry(a),
            &self.bond_geometry(b),
            &self.bond_geometry(midpoint),
            linear,
            &view,
        )
    }

    /// `DCM2_geometries_equal_distance(G1, G2, G3, G4, L, A)` (0x5cd840) of the geometries of four nodes: `true` if the
    /// distance of G1 and G2 and the distance of G3 and G4 differ by less than L. O(1).
    ///
    /// The distance of a pair:
    ///
    /// - Two lines: if A is not more than |d1 × d2| (`D3U_vec2::operator*`, the cross product of the directions, slot
    ///   172), the result is `false`. Else the distance of the base point of the first line (slot 51) to the second
    ///   line (`DCM2_gm_distance_to_point`, 0x5c2ec0).
    /// - Two geometries with different roots (slot 177 of slot 114, the original of the offset parent): |R − Q| of
    ///   `DCM2_gm_near_point(&R, &Q, G2, G1)`.
    /// - One root: the difference of the offset distances (slot 129), 0.0 for a geometry that is not an offset curve.
    ///
    /// The first pair reads its distance first. The compare is `comisd` with `ja`: a NaN gives `false`.
    ///
    /// # Panics
    ///
    /// For an offset curve (task B.3), and for the panics of the near point.
    fn nodes_equal_distance(&self, g: [Id<GNode>; 4], linear: f64, angular: f64) -> bool {
        if g.iter().any(|&n| self.geometry(n).offset.is_some()) {
            not_ported("DCM2_geometries_equal_distance of an offset curve", 0x5c_d840, "B.3");
        }
        let globals = self.bond_globals();
        let view = globals.view;
        let pair = |a: Id<GNode>, b: Id<GNode>| -> Option<f64> {
            let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
            if ga.kind == GeometryKind::LINE && gb.kind == GeometryKind::LINE {
                let (db, da) = (gb.direction(&view), ga.direction(&view));
                if branch::jbe(angular, da.cross(db).abs()) {
                    return None;
                }
                let base = ga.line_base_point(&view);
                return Some(crate::measure::geometries::gm_distance_to_point(base, &gb, &view));
            }
            if self.root_geometry(a) == self.root_geometry(b) {
                return Some(0.0);
            }
            let (r, q, _) = gm_near_point_with_globals(&gb, &ga, globals.linear, &globals);
            Some((r - q).length())
        };
        let Some(first) = pair(g[0], g[1]) else {
            return false;
        };
        let Some(second) = pair(g[2], g[3]) else {
            return false;
        };
        !branch::jbe(linear, (first - second).abs())
    }

    /// Slot 177 of slot 114 of the geometry of a node: the original geometry of the offset parent. A geometry that is
    /// not an offset curve is its own offset parent, and a copy gives its original. O(1).
    fn root_geometry(&self, g: Id<GNode>) -> Id<super::nodes::Geometry> {
        let id = self.g_nodes[g].geometry;
        self.geometries[id].original.unwrap_or(id)
    }
}

/// `DCM2_new_help_point(G, false)` (0x61c610) with the vector `q` (slot 7, `new_vector`). O(1) for a circle, O(k) in
/// the iterations of the projection for an offset ellipse.
///
/// A circle gets a help vector with the base `q`. An ellipse (the type 3) and an offset ellipse (the type 19) get a
/// help parameter (the mask 0x3C0078), and `DCM2_help_parameter::new_vector` (0x61a140,
/// [`help_parameter_of_vector`]) writes its base parameter.
///
/// # Panics
///
/// For a type with no help point (the original gives a null pointer), and for the panics of
/// [`help_parameter_of_vector`].
fn new_help(g: &BondGeometry, q: Vec2, globals: &BondGlobals) -> GeneratedHelp {
    if let Some(mut help) = HelpVector::new_vector_help(g.kind) {
        help.new_vector(q);
        return GeneratedHelp::Vector(help);
    }
    let mut help = HelpParameter::new(false);
    match help_parameter_of_vector(g, q, globals) {
        Some(t) => help.base = t,
        None => not_ported(
            &format!(
                "the help parameter of the geometry type {} in deduce_constraint",
                g.kind.0
            ),
            0x61_a140,
            "B.3",
        ),
    }
    GeneratedHelp::Parameter(help)
}

#[cfg(test)]
mod tests;
