//! The freedoms of an under-defined geometry: `DCM_underdefined_dof(ds, g, &rot, &trans, &int1, &int2, &type1,
//! values1, &type2, values2)` (0x39aa90).
//!
//! The path of the original: `dimension_system::underdefined_dof` (0x3a46b0) makes a `DCM2_dof_info` (0x41bab0) for
//! the geometry, calls `DCM2_idim_sys_manager::underdefined_dof` (0x69a930), and writes the outputs with
//! `DCM2_dof_info::get_info` (0x41bfa0). The manager calls `DCM2_idimension_system::underdefined_dof` (0x642bc0) on
//! the partition of `g`, which calls `DCM2_dof_calculator::calculate` (0x41da80).
//!
//! A single geometry that can move goes to `DCM2_calc_single_geom_dof` (0x41d4f0): the known case of a point
//! (submodule `known_point`), the support searches (submodule `supports`) with the removal of the equivalent supports
//! (submodule `equivalence`), the rotation (submodule `rotation`), and
//! the directions and centres that agree with the jiggle (submodule `matching`). The calculator and the partition keep
//! caches of the results (submodule `cache`).

pub mod cache;
mod equivalence;
mod known_point;
mod matching;
mod parameter_data;
mod rotation;
pub mod supports;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::enums::{DebugMessageType, DofResultStatus};

use super::nodes::{FixedState, GNode};
use super::refresh::ManagerCall;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use supports::{DOF_GEOMETRY_TYPES, SupportType};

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

    /// `DCM2_dof_info::set_rot_well_defined()` (0x41bc60): no rotational freedom. O(1).
    pub const fn set_rot_well_defined(&mut self) {
        self.rotations = 0;
    }

    /// `DCM2_dof_info::set_trans_well_defined()` (0x41bc70): no translational freedom. O(1).
    pub const fn set_trans_well_defined(&mut self) {
        self.translations = 0;
    }

    /// The translation setters (`set_trans_dir`, 0x41bd10, the type 2; `set_trans_inst_dir`, 0x41bd30, the type 3;
    /// `set_trans_centre`, 0x41bd50, the type 4): one translational freedom, the first type, and the first vector.
    /// O(1).
    const fn set_translation(&mut self, kind: i32, value: Vec2) {
        self.translations = 1;
        self.types[0] = kind;
        self.values[0] = value;
    }

    /// `DCM2_dof_info::set_rot_centre(centre)` (0x41bcc0): one rotational freedom, the first type 1, and the first
    /// vector. O(1).
    const fn set_rot_centre(&mut self, centre: Vec2) {
        self.rotations = 1;
        self.types[0] = 1;
        self.values[0] = centre;
    }

    /// `DCM2_dof_info::set_rot_secret_centre()` (0x41bce0): one rotational freedom, no translational freedom, and the
    /// two types 0. The vectors do not change. O(1).
    const fn set_rot_secret_centre(&mut self) {
        self.rotations = 1;
        self.translations = 0;
        self.types = [0, 0];
    }

    /// `DCM2_dof_info::rot_centre_set()` (0x41bd00): the first type is 1. O(1).
    #[must_use]
    pub const fn rot_centre_set(&self) -> bool {
        self.types[0] == 1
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
        // The reads of a geometry with no cache in the support searches (for example the parallel finder of
        // `DCM2_slist_gn_remove_equiv`) are callbacks of this call, thus they go to the application before the return.
        self.send_frustum_reads();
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
    /// on a stack, and `update_cache(stack, call, 0, 15)` refreshes them from the last push. Each partition at the
    /// status 2 first sends the debug message "the DCM internal cache might be in an inconsistent state" (slot 114 of
    /// the frustum wrapper, `integration_debug_message` with `DCM_DEBUG_MESSAGE_NEED_FULL_UPDATE_CACHE`). The messages
    /// come before the refresh.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::update_cache`].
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
        for _ in statuses.iter().filter(|&&(_, status)| status == 2) {
            self.app.integration_debug_message(
                self.ds_app,
                DebugMessageType::NeedFullUpdateCache,
                c"the DCM internal cache might be in an inconsistent state",
                c"performing a full update of the internal cache",
            );
        }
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
    /// 2. A spline (slot 59, the spline node data) or a conic (slot 69, the conic node data) that is rigid (slot 24 of
    ///    the node data: the rigidity +36 is 0) becomes its set ([`Self::find_set_of_curve`]). With no set the result
    ///    is `DCM_DOF_UNKNOWN`. A curve that is not rigid continues, and step 3 gives `DCM_DOF_UNKNOWN`.
    /// 3. `DCM2_is_supported_dof_type` (0x428b80): the types 0 to 3, 10, and 12 (the table `CSWTCH_105`). Each other
    ///    type gives `DCM_DOF_UNKNOWN`.
    /// 4. A geometry that cannot move (`DCM2_geom_can_move` is false: the fixed state +140 is 1 or less, or the node
    ///    status is 12) is well defined, and the result is `DCM_DOF_SUCCESS`.
    /// 5. A bad output status (`DCM2_geom_bad_output_status`, 0x428f10: the status +496 is 0 or 3 to 9) gives
    ///    `DCM_DOF_UNKNOWN`.
    /// 6. A set geometry (`DCM2_calc_set_dof`, 0x425590) stops (task T.4). A single geometry goes to
    ///    [`Self::calc_single_geom_dof`] with the calculator of the partition, which the first call makes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::find_set_of_curve`], for a set at step 6 (task T.4), and for the panics of
    /// [`Self::calc_single_geom_dof`].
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
        let curve = self.geometry(g).kind;
        let rigid_curve = match curve {
            GeometryKind::SPLINE => self.spline(g).rigidity == 0,
            GeometryKind::CONIC => self.conic(g).rigidity == 0,
            _ => false,
        };
        let g = if rigid_curve {
            self.find_set_of_curve(g)
        } else {
            Some(g)
        };
        let Some(g) = g else {
            self.globals.apply_state = saved;
            return DofResultStatus::Unknown;
        };
        let kind = self.geometry(g).kind;
        let status = if !matches!(kind.0, 0..=3 | 10 | 12) {
            DofResultStatus::Unknown
        } else if !self.geometry_can_move(g) {
            info.set_well_defined();
            DofResultStatus::Success
        } else if matches!(self.g_nodes[g].status, 0 | 3..=9) {
            DofResultStatus::Unknown
        } else if self.geometry(g).type_bit & SET_TYPES != 0 {
            panic!("DCM2_calc_set_dof (0x425590) of DCM_underdefined_dof comes with task T.4")
        } else {
            self.calc_single_geom_dof(g, info);
            DofResultStatus::Success
        };
        self.globals.apply_state = saved;
        status
    }

    /// `DCM2_dof_calculator::find_set_of_curve<T>(data, &set)` (0x41cf40 for a spline, 0x41ce00 for a conic) of a
    /// rigid curve `g` (the rigidity +36 of the node data is 0): the set of `g` (`my_set(false)`), else the first set
    /// of the nodes of `DCM2_g_node_util::stack_children(g)` (0x607c40) from the top. With no split children the stack
    /// holds only `g`. O(1).
    ///
    /// # Panics
    ///
    /// For a curve with split children (the walk of `stack_children`): task T.4.
    fn find_set_of_curve(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        if let Some(set) = self.my_set(g) {
            return Some(set);
        }
        assert!(
            self.split_nodes.children.get(&g).is_none_or(Vec::is_empty),
            "the split children of find_set_of_curve (stack_children, 0x607c40) come with task T.4"
        );
        None
    }

    /// `DCM2_calc_single_geom_dof(g, data, info)` (0x41d4f0). O((n + b) log n) for the support searches.
    ///
    /// 1. A geometry that cannot move is well defined. A cached result of the calculator (`DCM2_cached_dof_info::
    ///    lookup`, the creation number of `g`) is copied into `info`.
    /// 2. Else a `DCM2_dof_auto_cacher` puts `info` into the cache at the end (`add` does not replace an entry).
    /// 3. A geometry with a type bit of 0xF047F tries the known case of a point ([`Self::known_dof_point`]). Each other
    ///    geometry stops here, and `info` does not change.
    /// 4. Else the three support searches ([`Self::dof_find_supports`], the types 0, 1, and 2). A rotational freedom:
    ///    if the geometry does not rotate ([`Self::check_if_rotating`]), the rotation is well defined. Else a matching
    ///    centre ([`Self::find_matching_rot_centre`]) gives `set_rot_centre` and no translational freedom, and else a
    ///    line that rotates about a parametric support ([`Self::line_rotates_about_para`]) gives
    ///    `set_rot_secret_centre`. A translational freedom: the centre of a rotation, or else the jiggled
    ///    centre ([`Self::find_jiggled_centre`]). With a jiggle ([`Self::find_trans_dir`]), the first of
    ///    [`Self::find_matching_trans_dir`] (`set_trans_dir`), [`Self::find_matching_trans_centre`]
    ///    (`set_trans_centre`), and [`Self::find_matching_inst_dir`] (`set_trans_inst_dir`) that matches gives the
    ///    information. With no jiggle, the translations are well defined.
    /// 5. The internal freedoms: a circle and the type 12 get bit 0 of the under-defined bits (+508), and an ellipse
    ///    gets bit 1 and bit 2.
    ///
    /// # Panics
    ///
    /// For the panics of the callees.
    fn calc_single_geom_dof(&mut self, g: Id<GNode>, info: &mut DofInfo) {
        if !self.geometry_can_move(g) {
            info.set_well_defined();
            return;
        }
        let p = self.partition_of(g);
        let key = self.dof_key(g);
        if let Some(cached) = self.partitions[p]
            .dof_calculator
            .as_ref()
            .and_then(|c| c.infos.get(&key))
        {
            *info = *cached;
            return;
        }
        // A type bit outside 0xF047F (for example the type 10) gives no search and no change of `info`.
        if self.geometry(g).type_bit & DOF_GEOMETRY_TYPES != 0 && !self.known_dof_point(g, info) {
            self.single_geom_dof_search(g, info);
        }
        self.partitions[p]
            .dof_calculator
            .get_or_insert_default()
            .infos
            .entry(key)
            .or_insert(*info);
    }

    /// Steps 4 and 5 of [`Self::calc_single_geom_dof`]: the support searches and the information. Refer to that
    /// function.
    fn single_geom_dof_search(&mut self, g: Id<GNode>, info: &mut DofInfo) {
        let singles = self.dof_find_supports(g, SupportType::Single, None);
        let fulls = self.dof_find_supports(g, SupportType::PairwiseFull, None);
        let angles = self.dof_find_supports(g, SupportType::PairwiseAngle, None);
        if info.rotations != 0 {
            if !self.check_if_rotating(g) {
                info.set_rot_well_defined();
            } else if let Some(centre) = self.find_matching_rot_centre(g, &singles) {
                info.set_rot_centre(centre);
                info.set_trans_well_defined();
            } else if self.line_rotates_about_para(g, &singles) {
                info.set_rot_secret_centre();
            }
        }
        if info.translations != 0 {
            // `extra_info` of a rotation centre, or the jiggled centre: only the line case of `find_trans_dir` reads it.
            let centre = if info.rot_centre_set() {
                info.values[0]
            } else {
                self.find_jiggled_centre(g)
            };
            let trans = self.find_trans_dir(g, centre);
            if !trans.found {
                info.set_trans_well_defined();
            } else if let Some(direction) = self.find_matching_trans_dir(&trans, &singles, &fulls, &angles) {
                info.set_translation(2, direction);
            } else if let Some(centre) = self.find_matching_trans_centre(g, &singles) {
                info.set_translation(4, centre);
            } else if let Some(direction) = self.find_matching_inst_dir(g, &singles) {
                info.set_translation(3, direction);
            }
        }
        let bits = self.g_nodes[g].underdefined;
        match self.geometry(g).kind.0 {
            2 | 12 => info.internal[0] = bits & 1 != 0,
            3 => info.internal = [bits & 2 != 0, bits & 4 != 0],
            _ => {}
        }
    }

    /// `DCM2_geom_can_move(g)` (0x428eb0): the fixed state (+140) is more than 1 (unsigned), and the node status in
    /// the present state is not 12. O(1).
    fn geometry_can_move(&self, g: Id<GNode>) -> bool {
        let FixedState(fixed) = self.g_nodes[g].fixed;
        // A negative state is a large unsigned value, thus more than 1.
        u32::try_from(fixed).map_or(true, |fixed| fixed > 1) && self.s_status(g) != CANNOT_MOVE_STATUS
    }
}
