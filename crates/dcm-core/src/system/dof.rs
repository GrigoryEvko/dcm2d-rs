//! The freedoms of an under-defined geometry: `DCM_underdefined_dof(ds, g, &rot, &trans, &int1, &int2, &type1,
//! values1, &type2, values2)` (0x39aa90).
//!
//! The path of the original: `dimension_system::underdefined_dof` (0x3a46b0) makes a `DCM2_dof_info` (0x41bab0) for
//! the geometry, calls `DCM2_idim_sys_manager::underdefined_dof` (0x69a930), and writes the outputs with
//! `DCM2_dof_info::get_info` (0x41bfa0). The manager calls `DCM2_idimension_system::underdefined_dof` (0x642bc0) on
//! the partition of `g`, which calls `DCM2_dof_calculator::calculate` (0x41da80).
//!
//! The port has the paths that give the result with no support search. The support search of a geometry that can move
//! stops by name: `DCM2_known_dof_point` (0x41c0b0) for a point, which reads the type classes, and
//! `DCM2_dof_find_supports` (0x420e20) for the other types. The calculator keeps a cache of the results of that search
//! (`DCM2_cached_dof_info`), which the port does not need: only the search adds to it.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::DofResultStatus;

use super::nodes::{FixedState, GNode};
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;

/// The type bits of a node that is not a geometry (0xA703800): the result is `DCM_DOF_UNKNOWN` with zero outputs.
const NOT_GEOMETRY_TYPES: u32 = 0x0A70_3800;

/// The type bits of a set (0x4000380): the second type and the second values must have a pointer.
const SET_TYPES: u32 = 0x0400_0380;

/// The manager call of `update_cache_for_non_fully_updated` in `underdefined_dof`.
const UNDERDEFINED_DOF: ManagerCall = ManagerCall(7);

/// The option `FUNDERDEFINED_DOF_ALWAYS_ENQUIRES_GEOMETRY_DATA`.
const ALWAYS_ENQUIRES: i32 = 10610;

/// The option `FCACHEING`.
const CACHEING: i32 = 10000;

/// The node status `DCM2_s_node::status` of a geometry that cannot move (`DCM2_geom_can_move`, 0x428eb0).
const CANNOT_MOVE_STATUS: i32 = 12;

/// `DCM2_dof_info` (0x38 bytes): the freedoms of a geometry, two information types, and their two vectors.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DofInfo {
    /// The rotational freedoms (+0)
    pub rotations: i32,
    /// The translational freedoms (+4)
    pub translations: i32,
    /// The two internal freedoms (+8, +9): the radius of a circle, the two radii of an ellipse
    pub internal: [bool; 2],
    /// The two `DCM_dof_info_type` values (+48, +52)
    pub types: [i32; 2],
    /// The vector of each information type (+16, +32)
    pub values: [Vec2; 2],
}

impl DofInfo {
    /// `DCM2_dof_info::DCM2_dof_info(geometry)` (0x41bab0): the freedoms of a free geometry of the type `kind`. O(1).
    ///
    /// The types 0 and 12 give (0, 2), the line (1, 1), the circle (0, 2) and the first internal freedom, the
    /// ellipse (1, 2) and the two internal freedoms, and the types 5, 6, and 10 give (1, 2). Each other type gives
    /// zeros.
    #[must_use]
    pub fn new(kind: GeometryKind) -> Self {
        let (rotations, translations, internal) = match kind.0 {
            0 | 12 => (0, 2, [false, false]),
            1 => (1, 1, [false, false]),
            2 => (0, 2, [true, false]),
            3 => (1, 2, [true, true]),
            5 | 6 | 10 => (1, 2, [false, false]),
            _ => (0, 0, [false, false]),
        };
        Self {
            rotations,
            translations,
            internal,
            types: [0, 0],
            values: [Vec2::ZERO, Vec2::ZERO],
        }
    }

    /// `DCM2_dof_info::set_well_defined()` (0x41bc90): no freedom. The types and the vectors do not change. O(1).
    pub const fn set_well_defined(&mut self) {
        self.rotations = 0;
        self.translations = 0;
        self.internal = [false, false];
    }
}

/// The writes of `dimension_system::underdefined_dof` (0x3a46b0) to the outputs of the C function.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum DofWrite {
    /// A null geometry or a node that is not a geometry: the four counts 0, the first type `DCM_DOF_NO_INFO`, the
    /// second type `DCM_DOF_NO_INFO` if its pointer is not null, and the two first values 0.0. The second values do
    /// not change.
    Cleared,
    /// A set with a null second type or null second values: no output changes.
    Nothing,
    /// `DCM2_dof_info::get_info` (0x41bfa0): each output, and the second type and values only if the pointer is not
    /// null
    Info(DofInfo),
}

impl<F: Application> System<F> {
    /// The work of `dimension_system::underdefined_dof(g, …)` (0x3a46b0). `second` tells if the pointers of the second
    /// type and of the second values are not null. O(n) in the partitions, plus the refresh. Refer to the module
    /// documentation.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::underdefined_dof`].
    pub fn underdefined_dof_outputs(&mut self, g: Option<Id<GNode>>, second: bool) -> (DofResultStatus, DofWrite) {
        let Some(g) = g.filter(|&g| self.geometry(g).type_bit & NOT_GEOMETRY_TYPES == 0) else {
            return (DofResultStatus::Unknown, DofWrite::Cleared);
        };
        if self.geometry(g).type_bit & SET_TYPES != 0 && !second {
            return (DofResultStatus::Unknown, DofWrite::Nothing);
        }
        let mut info = DofInfo::new(self.geometry(g).kind);
        let status = self.underdefined_dof(g, &mut info);
        (status, DofWrite::Info(info))
    }

    /// `DCM2_idim_sys_manager::underdefined_dof(g, info)` (0x69a930). O(n) in the partitions, plus the refresh.
    ///
    /// 1. Slot 12 (`allowed_to_underdefined_dof`, 0x6a0660) gives true.
    /// 2. The byte +2785 of the partition of `g` (`set_solved_statuses` wrote it) must be set, else the result is
    ///    `DCM_DOF_NOT_EVALUATED` and `info` does not change.
    /// 3. `update_cache_for_non_fully_updated(7)` (0x69a6b0): refer to `Self::update_non_fully_updated`.
    /// 4. `DCM2_idimension_system::underdefined_dof` (0x642bc0): the calculator of the partition (made at the first
    ///    call) runs `calculate` (0x41da80). Refer to `Self::calculate_dof`.
    ///
    /// # Panics
    ///
    /// For the panics of the refresh and of `Self::calculate_dof`.
    pub fn underdefined_dof(&mut self, g: Id<GNode>, info: &mut DofInfo) -> DofResultStatus {
        let p = self.partition_of(g);
        if !self.partitions[p].solved_statuses_set {
            return DofResultStatus::NotEvaluated;
        }
        self.update_non_fully_updated(UNDERDEFINED_DOF);
        self.calculate_dof(g, info)
    }

    /// The cache status of the partition `p` (g2 globals +108). A partition with no saved g2 globals has the value of
    /// the constructor, 0. O(1).
    fn partition_cache_status(&self, p: Id<Partition>) -> i32 {
        if p == self.g2_owner {
            self.globals.cache_status
        } else {
            self.partitions[p].g2.map_or(0, |g2| g2.cache_status)
        }
    }

    /// `DCM2_idim_sys_manager::update_cache_for_non_fully_updated(call)` (0x69a6b0). O(n) in the partitions, plus
    /// the refresh.
    ///
    /// With all partitions at the cache status 1, or with all partitions at the status 4 and the option 10610
    /// (`FUNDERDEFINED_DOF_ALWAYS_ENQUIRES_GEOMETRY_DATA`) off, nothing occurs (`DCM2_global_cache_status::
    /// all_partitions_at`, 0x5a5eb0). Else each partition from the head of the list with a status other than 1 goes
    /// on a stack, and `update_cache(stack, call, 0, 15)` refreshes them from the last push.
    ///
    /// # Panics
    ///
    /// For a partition at the cache status 2: the debug message "the DCM internal cache might be in an inconsistent
    /// state" (slot 114 of the frustum wrapper) comes with task T.4. For the panics of [`Self::update_cache`].
    fn update_non_fully_updated(&mut self, call: ManagerCall) {
        let statuses: Vec<(Id<Partition>, i32)> = self
            .partition_list
            .iter()
            .map(|&p| (p, self.partition_cache_status(p)))
            .collect();
        let all_at = |s: i32| statuses.iter().all(|&(_, status)| status == s);
        if (!self.globals.options.flag(ALWAYS_ENQUIRES) && all_at(4)) || all_at(1) {
            return;
        }
        assert!(
            statuses.iter().all(|&(_, status)| status != 2),
            "the debug message of a partition at the cache status 2 in \
             DCM2_idim_sys_manager::update_cache_for_non_fully_updated (0x69a6b0) comes with task T.4"
        );
        let stack: Vec<Id<Partition>> = statuses
            .iter()
            .rev()
            .filter(|&&(_, status)| status != 1)
            .map(|&(p, _)| p)
            .collect();
        if !stack.is_empty() {
            self.update_cache(&stack, call, 15);
        }
    }

    /// `DCM2_dof_calculator::calculate(g, info)` (0x41da80). O(1) for the paths of the port.
    ///
    /// 1. The g2 globals of the partition of `g` become active. `DCM2_at_normal_dof` (0x429c30) gives the state 4 if
    ///    the option 10000 (`FCACHEING`) is on and the cache status is 4, else 0 (the manager globals +344 is null in
    ///    the port). `DCM2_apply_transforms` sets that state during the calculation.
    /// 2. A spline or a conic that is a member of a set (`find_set_of_curve`) stops by name, with the other paths of
    ///    those types (task T.4).
    /// 3. `DCM2_is_supported_dof_type` (0x428b80): the types 0 to 3, 10, and 12 (the table `CSWTCH_105`). Each other
    ///    type gives `DCM_DOF_UNKNOWN`.
    /// 4. A geometry that cannot move (`DCM2_geom_can_move` is false: the fixed state +140 is 1 or less, or the node
    ///    status is 12) is well defined, and the result is `DCM_DOF_SUCCESS`.
    /// 5. A bad output status (`DCM2_geom_bad_output_status`, 0x428f10: the status +496 is 0 or 3 to 9) gives
    ///    `DCM_DOF_UNKNOWN`.
    /// 6. A set geometry (`DCM2_calc_set_dof`, 0x425590) and a single geometry (`DCM2_calc_single_geom_dof`,
    ///    0x41d4f0) search the supports: refer to the module documentation.
    ///
    /// # Panics
    ///
    /// At step 2, and at the support searches of step 6 (task T.4).
    fn calculate_dof(&mut self, g: Id<GNode>, info: &mut DofInfo) -> DofResultStatus {
        let p = self.partition_of(g);
        self.use_g2(p);
        let normal = if self.globals.options.flag(CACHEING) && self.globals.cache_status == 4 {
            ApplyState(4)
        } else {
            ApplyState(0)
        };
        let saved = self.globals.apply_state;
        self.globals.apply_state = normal;
        let kind = self.geometry(g).kind;
        assert!(
            !matches!(kind, GeometryKind::SPLINE | GeometryKind::CONIC),
            "the spline and conic paths of DCM2_dof_calculator::calculate (0x41da80) come with task T.4"
        );
        let status = if !matches!(kind.0, 0..=3 | 10 | 12) {
            DofResultStatus::Unknown
        } else if !self.geometry_can_move(g) {
            info.set_well_defined();
            DofResultStatus::Success
        } else if matches!(self.g_nodes[g].status, 0 | 3..=9) {
            DofResultStatus::Unknown
        } else if self.geometry(g).type_bit & SET_TYPES != 0 {
            panic!("DCM2_calc_set_dof (0x425590) of DCM_underdefined_dof comes with task T.4")
        } else if kind == GeometryKind::POINT {
            panic!(
                "DCM2_known_dof_point (0x41c0b0) of a point that can move in DCM_underdefined_dof comes with task T.4"
            )
        } else {
            panic!(
                "DCM2_dof_find_supports (0x420e20) of a geometry of the type {} that can move in DCM_underdefined_dof \
                 comes with task T.4",
                kind.0
            )
        };
        self.globals.apply_state = saved;
        status
    }

    /// `DCM2_geom_can_move(g)` (0x428eb0): the fixed state (+140) is more than 1 (unsigned), and the node status in
    /// the present state is not 12. O(1).
    fn geometry_can_move(&self, g: Id<GNode>) -> bool {
        let FixedState(fixed) = self.g_nodes[g].fixed;
        // A negative state is a large unsigned value, thus more than 1.
        u32::try_from(fixed).map_or(true, |fixed| fixed > 1) && self.s_status(g) != CANNOT_MOVE_STATUS
    }
}
