//! The auto-constrain: `DCM_autoconstrain` and `DCM_autoconstrain2` (task C.1fe).
//!
//! The two C functions call `dimension_system::autoconstrain` (0x3b4360 and 0x3b4de0), then the manager
//! (`DCM2_idim_sys_manager::autoconstrain`, 0x6990c0). The manager merges all partitions, and the partition function
//! (`DCM2_idimension_system::autoconstrain`, 0x2a22d0) tries each selected constraint type in the order of the table
//! at 0xb883a0: IDENTICAL, SYMMETRIC, COINCIDENT, CONCENTRIC, PARALLEL, PERPENDICULAR, TANGENT, EQUAL_RADIUS, NORMAL,
//! and EQUAL_DISTANCE. The bits 1 thru 512 of the mask select the types.
//!
//! The work of one type (`DCM2_idimension_system::autoconstrain(L, A, type, ...)`, 0x2a2050) finds the candidate
//! constraints, adds them one at a time with solves of the model, and gives the kept constraints and classes to the
//! application (the frustum fields `autocon_weight`, `automatic_constraint`, `automatic_class`, and the others of
//! [`dcm_frustum::automatic::Automatic`]). That work has no port yet: it is a named stop.
//!
//! The result is a `DCM_autocon_result`: 0 (`DCM_AUTOCON_SUCCEEDED`), or 2 (`DCM_AUTOCON_ABORTED`) after a user abort.
//! The PGM test of `dimension_system` (the object at manager globals +344) is null in the port, thus the result 1
//! (`DCM_AUTOCON_FAILED_PGM`) does not occur.

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::{AutoconResult, EvaluationType};

use super::effectively_fixed::a_concentric_geometry;
use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::list::nodes_of;

/// `FAUTOCON_V49` (option 10110): the auto-constrain of version 49
const AUTOCON_V49: i32 = 10110;

/// `FAUTOCON_MAX_CONSTRAINTS` (option 10100)
const AUTOCON_MAX_CONSTRAINTS: i32 = 10100;

/// The constraint types of the table at 0xb883a0 and their mask bits (the table at 0xb883c0), in the order of the
/// loop.
const TYPES: [(i32, i32); 10] = [
    (8, 1),
    (9, 2),
    (6, 4),
    (2, 8),
    (4, 16),
    (5, 32),
    (7, 64),
    (12, 128),
    (18, 256),
    (13, 512),
];

/// The type bits of the nodes that are not geometries (`DCM2_geometry::zero_transform` is not called for them).
const NOT_GEOMETRY_BITS: u32 = 0xA70_3800;

/// The arguments of one auto-constrain: the fields of `DCM_autocon_options`, or the arguments of
/// `DCM_autoconstrain` with the defaults of `dimension_system::autoconstrain` (0x3b4360).
#[derive(Clone, Debug, PartialEq)]
pub struct AutoconRequest {
    /// The linear tolerance
    pub linear: f64,
    /// The angular tolerance
    pub angular: f64,
    /// The mask of the types (the bits 1 thru 512)
    pub mask: i32,
    /// The second mask: `min(mask2, 63)` for `DCM_AUTOCON_VERSION_2` (an unsigned minimum, `pminud` with the
    /// constant 0xb8ef60), else 63
    pub mask2: i32,
    /// The six lists of g nodes. The original takes a list with a count of 0 or less, or with a null array, as an
    /// empty list
    pub lists: [Vec<Id<GNode>>; 6],
    /// The `DCM2_solving_mode` (1 for `DCM_autoconstrain`)
    pub mode: i32,
    /// `true` for `DCM_AUTOCON_CHECK_MOVEMENT_LEVEL_1` (`false` for `DCM_autoconstrain`)
    pub check_movement: bool,
    /// The linear and the angular tolerance of the movement check (0.0 for `DCM_autoconstrain`)
    pub movement: [f64; 2],
}

impl AutoconRequest {
    /// The request of `DCM_autoconstrain(ds, L, A, mask, lists...)`: `dimension_system::autoconstrain` (0x3b4360)
    /// gives the mode 1, no movement check, the movement tolerances 0.0, and the second mask 63.
    #[must_use]
    pub const fn from_lists(linear: f64, angular: f64, mask: i32, lists: [Vec<Id<GNode>>; 6]) -> Self {
        Self {
            linear,
            angular,
            mask,
            mask2: 63,
            lists,
            mode: 1,
            check_movement: false,
            movement: [0.0; 2],
        }
    }
}

/// The saved statuses of `DCM2_autocon_status_cache` (the constructor 0x296e50): each g node of the unknown, the
/// resolved, and the unresolved list that is not a system node (slot 55), with its public status (+496) and its
/// under-defined bit set (+508).
struct StatusCache {
    /// The node, the status, and the under-defined bit set
    nodes: Vec<(Id<GNode>, i32, i32)>,
}

impl<F: Application + Automatic> System<F> {
    /// `DCM_autoconstrain` and `DCM_autoconstrain2`: `DCM2_idim_sys_manager::autoconstrain` (0x6990c0). The result is a
    /// `DCM_autocon_result`. O(n) in the nodes, plus the work of each type.
    ///
    /// 1. The two checkers go, and the result of the last evaluation (manager +1124) becomes `DCM_NOT_EVAL`. The check
    ///    of the flags and the unlock, the reset, and the lock of the solve statuses give no callback.
    /// 2. The user abort test with the reset: an abort gives `DCM_AUTOCON_ABORTED`.
    /// 3. `merge_all`, then the partition function on the main partition (`DCM2_idimension_system::autoconstrain`,
    ///    0x2a22d0). After a merge, `set_requires_partitioning(main)` does nothing.
    /// 4. The result is `DCM_AUTOCON_ABORTED` if the user abort test without the reset gives `true`.
    ///
    /// # Panics
    ///
    /// For the work of a type (task C.1fe), and for the panics of the steps.
    pub fn autoconstrain(&mut self, request: &AutoconRequest) -> AutoconResult {
        self.open_master_statuses();
        let result = self.autoconstrain_window(request);
        self.close_master_statuses();
        self.send_frustum_reads();
        result
    }

    /// The steps of [`Self::autoconstrain`] between the unlock of the master solve statuses and their lock. After
    /// `merge_all`, the main partition gets `DCM2_unlock_ids_solve_statuses` (0x63cea0, 0x63ced0) until the second
    /// abort test.
    fn autoconstrain_window(&mut self, request: &AutoconRequest) -> AutoconResult {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        self.last_result = EvaluationType::NotEval;
        if self.user_abort(true) {
            return AutoconResult::Aborted;
        }
        self.merge_all();
        let main = self.main;
        self.unlock_partition_statuses(&[main]);
        self.idim_autoconstrain(main, request);
        let result = if self.user_abort(false) {
            AutoconResult::Aborted
        } else {
            AutoconResult::Succeeded
        };
        self.lock_partition_statuses(&[main]);
        result
    }

    /// `DCM2_idimension_system::autoconstrain(L, A, mask, mask2, lists..., mode, check, mL, mA)` (0x2a22d0) on the
    /// partition `p`. O(n) in the nodes, plus the work of each type.
    ///
    /// 1. `set_solving_mode(mode)`, the byte +2436 = 0, and the user abort test (an abort returns).
    /// 2. The lists go into the partition (+2968 thru +3040). `DCM2_autocon_status_cache` saves the statuses
    ///    ([`Self::autocon_status_cache`]). Then the full refresh `update_cache(true, 3, 0, 15)` (0x63acd0), the byte
    ///    +2532 = 0, and `splines_and_conics_previous_eq_current(true, false)` (0x63c620).
    /// 3. With a first list, the mask keeps only the types that its geometries can have
    ///    ([`Self::autocon_type_mask`]).
    /// 4. For each type of the table with its bit in the mask: SYMMETRIC needs a fourth list and EQUAL_DISTANCE a sixth
    ///    list. The work of the type runs one time, or two times with option 10110 on and option 10100 not 1, until it
    ///    gives `false`. After each entry of the table (but not after a skipped SYMMETRIC or EQUAL_DISTANCE), a user
    ///    abort stops the loop.
    /// 5. The jiggler gets `new_jiggle_number(10)`. The original geometry (slot 62) of each node of the unknown list
    ///    that is a geometry gets `zero_transform(true)`. Then the destructor of the status cache sends the changes of
    ///    the statuses.
    fn idim_autoconstrain(&mut self, p: Id<Partition>, request: &AutoconRequest) {
        self.use_g2(p);
        self.set_solving_mode(p, request.mode);
        self.partitions[p].compute_statuses = false;
        if self.user_abort(false) {
            return;
        }
        let cache = self.autocon_status_cache(p);
        self.refresh_partition_with(p, true, 3, 15);
        self.partitions[p].bias_propagated = false;
        self.autocon_previous_eq_current(p);
        let mask = if request.lists[0].is_empty() {
            request.mask
        } else {
            self.autocon_type_mask(&request.lists[0]) & request.mask
        };
        let v49 = self.globals.options.flag(AUTOCON_V49);
        let repeats = if !v49 || self.globals.options.get(AUTOCON_MAX_CONSTRAINTS) == 1 {
            1
        } else {
            2
        };
        for (d_type, bit) in TYPES {
            if bit & mask != 0 {
                if (d_type == 9 && request.lists[3].is_empty()) || (d_type == 13 && request.lists[5].is_empty()) {
                    continue;
                }
                for pass in 0..repeats {
                    if !self.autoconstrain_type(p, request, d_type, pass) {
                        break;
                    }
                }
            }
            if self.user_abort(false) {
                break;
            }
        }
        self.partitions[p].jiggler.new_jiggle_number(10);
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            let original = self.split_original(g);
            if self.geometry(original).type_bit & NOT_GEOMETRY_BITS == 0 {
                self.zero_geometry_transforms(original);
            }
        }
        self.autocon_status_output(cache);
    }

    /// The mask of the types of the first list (the decompiled lines 120 thru 165 of 0x2a22d0). The start is 519
    /// (IDENTICAL, SYMMETRIC, COINCIDENT, and EQUAL_DISTANCE). For each node, until the mask is 1023: a concentric
    /// geometry (`a_concentric_geometry`, 0x5913b0) adds CONCENTRIC (8), a type bit of 0xF407A adds PARALLEL and
    /// PERPENDICULAR (0x30), a line, a circle, the type 12, or an alias parametric offset base
    /// (`an_alias_parametric`, 0x591380) adds TANGENT and NORMAL (0x140), and a circle or the type 12 adds
    /// EQUAL_RADIUS (0x80). O(n).
    fn autocon_type_mask(&self, list: &[Id<GNode>]) -> i32 {
        let mut mask = 519;
        for (i, &g) in list.iter().enumerate() {
            let geometry = self.geometry(g);
            let kind = geometry.kind;
            if a_concentric_geometry(kind) {
                mask |= 8;
            }
            if geometry.type_bit & 0xF_407A != 0 {
                mask |= 0x30;
            }
            if matches!(kind.0, 1 | 2 | 12) || self.an_alias_parametric(self.offset_base(g)) {
                mask |= 0x140;
            }
            if matches!(kind.0, 2 | 12) {
                mask |= 0x80;
            }
            if i + 1 < list.len() && mask == 1023 {
                break;
            }
        }
        mask
    }

    /// The constructor of `DCM2_autocon_status_cache` (0x296e50): `reset(false, false, true, false)` of the partition,
    /// then the status and the under-defined bit set of each node of the unknown, the resolved, and the unresolved list
    /// (from the head of each) for which `system(false)` (slot 55) is `false`. O(n).
    fn autocon_status_cache(&mut self, p: Id<Partition>) -> StatusCache {
        self.reset(p, true);
        let partition = &self.partitions[p];
        let mut nodes = Vec::new();
        for list in [partition.unknown, partition.resolved, partition.unresolved] {
            for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
                if !self.system_node(g) {
                    let node = &self.g_nodes[g];
                    nodes.push((g, node.status, node.underdefined));
                }
            }
        }
        StatusCache { nodes }
    }

    /// The destructor of `DCM2_autocon_status_cache` (0x296d80): for each saved node, in the order of the save, slot
    /// 209 (`frustum_change_status(saved, now)`, 0x5ee710) if the status changed, then slot 210
    /// (`frustum_change_underdef_status(saved, now)`, 0x5ee740) if the under-defined bit set changed. O(n).
    fn autocon_status_output(&mut self, cache: StatusCache) {
        for (g, status, underdefined) in cache.nodes {
            let node = &self.g_nodes[g];
            let (now_status, now_underdefined) = (node.status, node.underdefined);
            let ag = self.geometry(g).app;
            if now_status != status {
                self.change_status(status, now_status, ag);
            }
            if now_underdefined != underdefined {
                self.change_underdefined_status(underdefined, now_underdefined, ag);
            }
        }
    }

    /// `splines_and_conics_previous_eq_current(true, false)` (0x63c620) of the auto-constrain: with the argument
    /// `true`, the walk of the three g lists runs also with no spline and no conic in the global data. A plain
    /// geometry has no work, thus only a spline or a conic changes the model. O(n).
    ///
    /// # Panics
    ///
    /// For a spline or a conic (task C.1fe): the reload of the copies "previous" in the apply state 0.
    fn autocon_previous_eq_current(&mut self, p: Id<Partition>) {
        assert!(
            !self.splines_or_conics(p),
            "splines_and_conics_previous_eq_current(true, false) (0x63c620) of a spline or a conic in the \
             auto-constrain comes with task C.1fe"
        );
    }

    /// `DCM2_idimension_system::autoconstrain(L, A, type, mask2, pass, check, mL, mA)` (0x2a2050): the work of one
    /// constraint type. The result is `true` if the type found classes that the loop can try again.
    ///
    /// # Panics
    ///
    /// Always: `initialise_autoconstraining` (0x2979f0), the candidates (`generate_constraints`, 0x29fd20), the
    /// apply loop (`apply_all_constraints`, 0x2a1430), and the outputs have no port (task C.1fe, part b).
    fn autoconstrain_type(&mut self, p: Id<Partition>, request: &AutoconRequest, d_type: i32, pass: i32) -> bool {
        let _ = (p, request, pass);
        panic!(
            "the auto-constrain of the type {d_type} (DCM2_idimension_system::autoconstrain, 0x2a2050: \
             initialise_autoconstraining 0x2979f0, generate_constraints 0x29fd20, and apply_all_constraints 0x2a1430) \
             comes with task C.1fe, part b"
        )
    }
}
