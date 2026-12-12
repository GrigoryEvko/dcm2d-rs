//! The backdoors of the original: the exported C++ functions `DCM2_*` that debug and test the library (task C.1fj).
//!
//! A backdoor takes the `dimension_system *` as a `void *`, or a public node pointer as the internal node (a `g_node *`
//! of `DCM_add_g` is the `DCM2_g_node *` of the library). Most backdoors that take the system write one value of the
//! manager globals and two journal lines (refer to [`crate::journal::backdoor`]). The C layer (`dcm-cpp`) and the port
//! runner of the test oracle call the functions of this module.
//!
//! # The values that only the backdoors change
//!
//! [`BackdoorGlobals`] keeps the values of the manager globals that no API function changes. The solver of the port
//! reads only their defaults. Thus a backdoor that changes one of them makes the next partition of the system stop with
//! a named panic ([`System::assert_backdoor_defaults`]), until the readers of the value have a port. The values that the
//! port reads are fields of [`super::Globals`]: `allow_num_occ` (+233), `all_numerical` (+237),
//! `decompose_before_numeric` (+239), `order_in_prepare` (+244), `singular_mode` (+251), `please_check_constraints`
//! (+232), and `max_partition_size` (+256). The byte +16 of `DCM2_set_use_t_nodes` stays in [`BackdoorGlobals`], and
//! the port reads it in [`System::use_t_nodes`] and [`System::use_type_classes`] (refer to [`super::t_nodes`]).

use std::ffi::CStr;
use std::sync::atomic::{AtomicU8, Ordering};

use dcm_frustum::app::Application;
use dcm_types::handles::AnyNode;

use super::System;
use super::delete::{d_handle, e_handle, g_handle, r_handle};
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode};
use crate::journal;
use crate::model::arena::Id;

/// The bit of the flag word +488 of a g node that `DCM2_set_force_fail` (0x2b1070) writes and `DCM2_force_fail`
/// (0x2b1240) reads: bit 19.
pub const FORCE_FAIL: u32 = 0x8_0000;

/// The values of the manager globals (`DCM2_manager_globals`, constructor 0x5a6ba0) that only the backdoors change,
/// and that the solver of the port reads only as their defaults. Each field gives its offset and its default. The
/// constructor copies the 16 bytes +232 thru +247 from 0xb98680, and writes the qword 0x1000100010001 at +248.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BackdoorGlobals {
    /// The byte +16: `set_create_t_nodes` (0x5a6800) of `DCM2_set_use_t_nodes`. The constructor writes 0 when the
    /// environment variable of the t nodes is not set.
    pub create_t_nodes: bool,
    /// The byte +17: `set_temp_create_t_nodes` (0x5a6810). `consider_t_nodes` (0xaf7ba0) sets it with the byte +16, and
    /// `switch_off_temp_t_nodes` (0xaf7c60) clears the two bytes. The constructor writes 0.
    pub temp_create_t_nodes: bool,
    /// The byte +18: `set_create_t_nodes(true)` writes 1
    pub t_nodes_used: bool,
    /// The dword +36: the level of the graph pictures. The constructor writes 0.
    pub graph_pictures_level: i32,
    /// The dword +128: the cutoff of LAPACK, `set_lapack_cutoff` (0x5a6830). The constructor writes −1.
    pub lapack_cutoff: i32,
    /// The dword +132: the `DCM2_abort_test_type` of `set_force_abort` (0x5a6840). The constructor writes 0.
    pub force_abort: i32,
    /// The byte +234: `DCM2_idimension_system::pre_resolve` (0x864d40) runs only if it is set. Default 1.
    pub pre_resolve_on: bool,
    /// The byte +235: the preprocess of the rigid dimensions (`DCM2_prune_rigid_dimensions` 0x4fad80, and the
    /// analyses of `DCM2_constrained_to_fixed`). Default 1.
    pub preprocess_rigid_dimensions: bool,
    /// The byte +236: the check of the derivatives in `resolve_more` (0x64a0a0) and `seek_numerical` (0x648f90).
    /// Default 0.
    pub verify_derivatives: bool,
    /// The byte +238: the curve length scaling (`move_now_resolvable_to_unknown_list` 0x909200, and
    /// `DCM2_curve_length_solve_object::possibly_scalable` 0x2f50b0). Default 0.
    pub curve_length_scaling: bool,
    /// The byte +240: the computation of the singular values (`DCM2_subdiagram_nr::post_process_result` 0xad7260).
    /// Default 0.
    pub compute_singular: bool,
    /// The byte +241: no propagation of the transforms (`propagate_transforms` 0x638720). Default 0.
    pub no_transform_propagation: bool,
    /// The byte +242: the partitioning of `DCM2_idim_sys_manager::partition` (0x6ac5a0). Default 1.
    pub partitioning: bool,
    /// The byte +243: the solve signatures of the partitions (`update_partition_solve_sigs` 0x68c3d0, the only
    /// reader, refer to `System::update_partition_solve_sigs`). Default 0.
    pub partition_solve_sigs: bool,
    /// The byte +245: the minimum distance drag (`DCM2_g_node::set_drag_position` 0x433db0,
    /// `DCM2_g_node::set_drag_translate` 0x433e70, and `DCM2_subdiagram::minimise` 0x6f3730). Default 0. The port
    /// reads it in the three readers, thus a change does not stop the partition.
    pub force_min_dist_drag: bool,
    /// The byte +246: the order by the creation numbers (`order_dcm` 0x635cc0, and the sorts by creation). Default 0.
    pub order_by_creation: bool,
    /// The byte +247: keep the constraints of the dependees (`constraint_balance` 0x64d670, and
    /// `prepare_for_resolve` 0x64eaf0). Default 1.
    pub maintain_dependee_constraints: bool,
    /// The byte +248: the movement of the failing geometries (`tidy_up` 0x6486b0). Default 1.
    pub movement_of_failing_geometries: bool,
    /// The byte +249: the splines of version 4.5.0 (`DCM2_idim_sys_manager::add_spline_g` 0x68c7b0). Default 0.
    pub splines_450: bool,
    /// The byte +250: the reparameterisation of the splines (`new_parameterisation` 0x99b050). Default 1.
    pub reparameterisation_allowed: bool,
    /// The byte +252: the analytical resolve of the linear inequalities (`resolvable_within_set` 0x9014c0,
    /// `DCM2_g_node_data::resolvable` 0x90a110, and the variable g nodes). Default 1.
    pub linear_inequalities_analytical: bool,
    /// The byte +388: the simplex for the inequalities (the constructor of `DCM2_subdiagram`, 0xabd7d0). Default 0.
    pub simplex_for_inequalities: bool,
    /// The byte +408: the journal replay of `DCM2_set_journal_replay` (0x2b0950). Default 0.
    pub journal_replay: bool,
}

impl Default for BackdoorGlobals {
    /// The values of the constructor of the manager globals (0x5a6ba0).
    fn default() -> Self {
        Self {
            create_t_nodes: false,
            temp_create_t_nodes: false,
            t_nodes_used: false,
            graph_pictures_level: 0,
            lapack_cutoff: -1,
            force_abort: 0,
            pre_resolve_on: true,
            preprocess_rigid_dimensions: true,
            verify_derivatives: false,
            curve_length_scaling: false,
            compute_singular: false,
            no_transform_propagation: false,
            partitioning: true,
            partition_solve_sigs: false,
            force_min_dist_drag: false,
            order_by_creation: false,
            maintain_dependee_constraints: true,
            movement_of_failing_geometries: true,
            splines_450: false,
            reparameterisation_allowed: true,
            linear_inequalities_analytical: true,
            simplex_for_inequalities: false,
            journal_replay: false,
        }
    }
}

impl BackdoorGlobals {
    /// Return the name of the backdoor and the offset of the first value that a solve reads and that is not its
    /// default, or `None`. The graph pictures level and the journal replay change no result of a solve: no reader
    /// of the solver reads them. The byte +243 (`DCM2_partition_solve_sigs`) has its reader in the port. O(1).
    ///
    /// The byte +252 (`DCM2_set_linear_inequalities_analytical_resolving`) changes no result while the system has no
    /// inequality e node, and the port stops at the add of an inequality e node. Its readers are:
    /// - `DCM2_variable_g_node::resolvable` (0xb7c6c0), `mark_resolved` (0xb7c840), and
    ///   `n_active_coefficients_for_resolving` (0xb7c7b0): with +252 and option 10420, they count the active cf
    ///   nodes with `n_active_coefficients_collapsing_inequalities` (0xb7c610). That function counts each active cf
    ///   node of an owner that is not an inequality e node, thus it gives the count of the active cf nodes.
    /// - `DCM2_g_node::resolvable_within_set` (0x9014c0) and `DCM2_g_node_data::resolvable` (0x90a110): they read +252
    ///   only after `DCM2_resolving_util::any_inequalities` (0x923b50), which tests the bit 0 of +228 of the v nodes.
    ///   Only `mark_dependents` of the two inequality e nodes (0x65afb0, 0x65b030) sets that bit.
    ///
    /// The byte +388 (`DCM2_toggle_simplex_for_inequalities`) has its reader in the port: the constructor of the
    /// subdiagram copies it into +372 ([`crate::numeric::subdiagram::Subdiagram::with_simplex`]).
    ///
    /// The byte +16 (`DCM2_set_use_t_nodes`) has its readers in the port: `use_t_nodes` and the gate of the type
    /// classes (refer to [`super::t_nodes`]). No reader of the solver reads the byte +18 (measured with a watch point
    /// of `gdb` in the session `feat` 456).
    ///
    /// The bytes +236 (`DCM2_set_verify_derivatives`) and +238 (`DCM2_set_curve_length_scaling`) have their readers in
    /// the port. Watch points of `gdb` in the `feat` sessions 1940 and 4731 see these readers only: `resolve_more`
    /// (0x64a0a0) and `seek_numerical` (0x648f90) read +236 together with +237 ([`System::numerical_backdoor`]),
    /// `move_now_resolvable_to_unknown_list` (0x909200) reads +238, and
    /// `DCM2_curve_length_solve_object::possibly_scalable` (0x2f50b0) reads +238 for a CURVE_LENGTH d node, which the
    /// port does not make (`add_d` with one geometry is a named stop).
    #[must_use]
    pub fn first_changed(&self) -> Option<(&'static str, &'static str)> {
        let default = Self::default();
        let checks = [
            (
                self.lapack_cutoff == default.lapack_cutoff,
                "DCM2_set_lapack_cutoff",
                "+128",
            ),
            (self.force_abort == default.force_abort, "DCM2_set_force_abort", "+132"),
            (
                self.pre_resolve_on == default.pre_resolve_on,
                "DCM2_pre_resolve_on",
                "+234",
            ),
            (
                self.preprocess_rigid_dimensions == default.preprocess_rigid_dimensions,
                "DCM2_preprocess_rigid_dimensions",
                "+235",
            ),
            (
                self.compute_singular == default.compute_singular,
                "DCM2_set_compute_singular",
                "+240",
            ),
            (
                self.no_transform_propagation == default.no_transform_propagation,
                "DCM2_set_no_tform_prop",
                "+241",
            ),
            (
                self.partitioning == default.partitioning,
                "DCM2_enable_partitioning or DCM2_disable_partitioning",
                "+242",
            ),
            (
                self.order_by_creation == default.order_by_creation,
                "DCM2_set_order_by_creation",
                "+246",
            ),
            (
                self.maintain_dependee_constraints == default.maintain_dependee_constraints,
                "DCM2_set_maintain_dependee_constraints",
                "+247",
            ),
            (
                self.movement_of_failing_geometries == default.movement_of_failing_geometries,
                "DCM2_set_movement_of_failing_geometries",
                "+248",
            ),
            (self.splines_450 == default.splines_450, "DCM2_set_splines_450", "+249"),
            (
                self.reparameterisation_allowed == default.reparameterisation_allowed,
                "DCM2_set_reparameterisation_allowed",
                "+250",
            ),
        ];
        checks
            .into_iter()
            .find(|(same, ..)| !same)
            .map(|(_, name, offset)| (name, offset))
    }
}

/// A backdoor with the system and one `int`, and with the journal lines `ds n` (refer to [`System::system_int_backdoor`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SystemInt {
    /// `DCM2_allow_num_occ(ds, n)` (0x2ae320): +233 = n != 0
    AllowNumOcc,
    /// `DCM2_pre_resolve_on(ds, n)` (0x2ae170): +234 = n != 0
    PreResolveOn,
    /// `DCM2_preprocess_rigid_dimensions(ds, n)` (0x2ae4d0): +235 = n != 0
    PreprocessRigidDimensions,
    /// `DCM2_set_verify_derivatives(ds, n)` (0x2aed00): +236 = n != 0
    VerifyDerivatives,
    /// `DCM2_set_all_numerical(ds, n)` (0x2aeeb0): +237 = n != 0
    AllNumerical,
    /// `DCM2_set_curve_length_scaling(ds, n)` (0x2ae9e0): +238 = n != 0
    CurveLengthScaling,
    /// `DCM2_set_do_splitting(ds, n)` (0x2af060): +239 = n != 0
    DoSplitting,
    /// `DCM2_set_compute_singular(ds, n)` (0x2af210): +240 = n != 0
    ComputeSingular,
    /// `DCM2_set_no_tform_prop(ds, n)` (0x2af3c0): +241 = n != 0
    NoTformProp,
    /// `DCM2_partition_solve_sigs(ds, n)` (0x2af870): +243 = n != 0
    PartitionSolveSigs,
    /// `DCM2_set_order_dcm(ds, n)` (0x2b0230): +244 = n != 0
    OrderDcm,
    /// `DCM2_set_force_min_dist_drag(ds, n)` (0x2b03e0): +245 = n != 0
    ForceMinDistDrag,
    /// `DCM2_set_order_by_creation(ds, n)` (0x2b0590): +246 = n != 0
    OrderByCreation,
    /// `DCM2_set_maintain_dependee_constraints(ds, n)` (0x2b0740): +247 = n != 0
    MaintainDependeeConstraints,
    /// `DCM2_set_movement_of_failing_geometries(ds, n)` (0x2afcf0): +248 = n != 0
    MovementOfFailingGeometries,
    /// `DCM2_set_splines_450(ds, n)` (0x2ae680): +249 = n != 0
    Splines450,
    /// `DCM2_set_reparameterisation_allowed(ds, n)` (0x2ae830): +250 = n != 0
    ReparameterisationAllowed,
    /// `DCM2_prevent_low_s_index_resolves(ds, n)` (0x2b1590): +251 = n == 1
    PreventLowSIndexResolves,
    /// `DCM2_set_linear_inequalities_analytical_resolving(ds, n)` (0x2b3250): +252 = n != 0
    LinearInequalitiesAnalytical,
    /// `DCM2_set_force_abort(ds, type)` (0x2b13f0): `set_force_abort(type)`, +132. The journal writes the type as its
    /// text.
    ForceAbort,
    /// `DCM2_set_lapack_cutoff(ds, n)` (0x2b1250): `set_lapack_cutoff(n)`, +128
    LapackCutoff,
    /// `DCM2_set_use_t_nodes(ds, n)` (0x2b2ea0): `set_create_t_nodes(n == 1)`, +16 and +18
    UseTNodes,
}

impl SystemInt {
    /// Each backdoor of this kind, in the sequence of the variants.
    pub const ALL: [Self; 22] = [
        Self::AllowNumOcc,
        Self::PreResolveOn,
        Self::PreprocessRigidDimensions,
        Self::VerifyDerivatives,
        Self::AllNumerical,
        Self::CurveLengthScaling,
        Self::DoSplitting,
        Self::ComputeSingular,
        Self::NoTformProp,
        Self::PartitionSolveSigs,
        Self::OrderDcm,
        Self::ForceMinDistDrag,
        Self::OrderByCreation,
        Self::MaintainDependeeConstraints,
        Self::MovementOfFailingGeometries,
        Self::Splines450,
        Self::ReparameterisationAllowed,
        Self::PreventLowSIndexResolves,
        Self::LinearInequalitiesAnalytical,
        Self::ForceAbort,
        Self::LapackCutoff,
        Self::UseTNodes,
    ];

    /// Return the name of the backdoor, which is also the entry name of its journal lines.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::AllowNumOcc => "DCM2_allow_num_occ",
            Self::PreResolveOn => "DCM2_pre_resolve_on",
            Self::PreprocessRigidDimensions => "DCM2_preprocess_rigid_dimensions",
            Self::VerifyDerivatives => "DCM2_set_verify_derivatives",
            Self::AllNumerical => "DCM2_set_all_numerical",
            Self::CurveLengthScaling => "DCM2_set_curve_length_scaling",
            Self::DoSplitting => "DCM2_set_do_splitting",
            Self::ComputeSingular => "DCM2_set_compute_singular",
            Self::NoTformProp => "DCM2_set_no_tform_prop",
            Self::PartitionSolveSigs => "DCM2_partition_solve_sigs",
            Self::OrderDcm => "DCM2_set_order_dcm",
            Self::ForceMinDistDrag => "DCM2_set_force_min_dist_drag",
            Self::OrderByCreation => "DCM2_set_order_by_creation",
            Self::MaintainDependeeConstraints => "DCM2_set_maintain_dependee_constraints",
            Self::MovementOfFailingGeometries => "DCM2_set_movement_of_failing_geometries",
            Self::Splines450 => "DCM2_set_splines_450",
            Self::ReparameterisationAllowed => "DCM2_set_reparameterisation_allowed",
            Self::PreventLowSIndexResolves => "DCM2_prevent_low_s_index_resolves",
            Self::LinearInequalitiesAnalytical => "DCM2_set_linear_inequalities_analytical_resolving",
            Self::ForceAbort => "DCM2_set_force_abort",
            Self::LapackCutoff => "DCM2_set_lapack_cutoff",
            Self::UseTNodes => "DCM2_set_use_t_nodes",
        }
    }

    /// Return the backdoor with the name `name`, or `None`. O(n) in the 22 backdoors.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|backdoor| backdoor.name() == name)
    }

    /// Write the value `n` into the globals of `s`.
    fn apply<F>(self, s: &mut System<F>, n: i32) {
        let on = n != 0;
        let globals = &mut s.globals;
        let flags = &mut globals.backdoor;
        match self {
            Self::AllowNumOcc => globals.allow_num_occ = on,
            Self::PreResolveOn => flags.pre_resolve_on = on,
            Self::PreprocessRigidDimensions => flags.preprocess_rigid_dimensions = on,
            Self::VerifyDerivatives => flags.verify_derivatives = on,
            Self::AllNumerical => globals.all_numerical = on,
            Self::CurveLengthScaling => flags.curve_length_scaling = on,
            Self::DoSplitting => globals.decompose_before_numeric = on,
            Self::ComputeSingular => flags.compute_singular = on,
            Self::NoTformProp => flags.no_transform_propagation = on,
            Self::PartitionSolveSigs => flags.partition_solve_sigs = on,
            Self::OrderDcm => globals.order_in_prepare = on,
            Self::ForceMinDistDrag => flags.force_min_dist_drag = on,
            Self::OrderByCreation => flags.order_by_creation = on,
            Self::MaintainDependeeConstraints => flags.maintain_dependee_constraints = on,
            Self::MovementOfFailingGeometries => flags.movement_of_failing_geometries = on,
            Self::Splines450 => flags.splines_450 = on,
            Self::ReparameterisationAllowed => flags.reparameterisation_allowed = on,
            Self::PreventLowSIndexResolves => globals.singular_mode = n == 1,
            Self::LinearInequalitiesAnalytical => flags.linear_inequalities_analytical = on,
            Self::ForceAbort => flags.force_abort = n,
            Self::LapackCutoff => flags.lapack_cutoff = n,
            Self::UseTNodes => {
                flags.create_t_nodes = n == 1;
                if n == 1 {
                    flags.t_nodes_used = true;
                }
            }
        }
    }
}

/// A backdoor with the system only, and with the journal lines `ds` (refer to [`System::system_backdoor`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SystemOnly {
    /// `DCM2_please_check_constraints(ds)` (0x2adff0): +232 = 1
    PleaseCheckConstraints,
    /// `DCM2_enable_partitioning(ds)` (0x2af570): +242 = 1
    EnablePartitioning,
    /// `DCM2_disable_partitioning(ds)` (0x2af6f0): +242 = 0
    DisablePartitioning,
    /// `DCM2_toggle_simplex_for_inequalities(ds)` (0x2b2d20): +388 changes
    ToggleSimplex,
    /// `DCM2_reset_tag(ds)` (0x2b0af0): the journal lines only
    ResetTag,
}

impl SystemOnly {
    /// Each backdoor of this kind.
    pub const ALL: [Self; 5] = [
        Self::PleaseCheckConstraints,
        Self::EnablePartitioning,
        Self::DisablePartitioning,
        Self::ToggleSimplex,
        Self::ResetTag,
    ];

    /// Return the name of the backdoor, which is also the entry name of its journal lines.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::PleaseCheckConstraints => "DCM2_please_check_constraints",
            Self::EnablePartitioning => "DCM2_enable_partitioning",
            Self::DisablePartitioning => "DCM2_disable_partitioning",
            Self::ToggleSimplex => "DCM2_toggle_simplex_for_inequalities",
            Self::ResetTag => "DCM2_reset_tag",
        }
    }

    /// Return the backdoor with the name `name`, or `None`. O(n) in the five backdoors.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|backdoor| backdoor.name() == name)
    }
}

/// A node kind of the backdoors `DCM2_X_int` and `DCM2_set_X_int`: the integer +48 of a node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IntNode {
    /// A g node: `DCM2_g_int` (0x2ad8e0) and `DCM2_set_g_int` (0x2ace80)
    G(Id<GNode>),
    /// A d node: `DCM2_d_int` (0x2ad900) and `DCM2_set_d_int` (0x2ad030)
    D(Id<DNode>),
    /// An r node: `DCM2_r_int` (0x2ad920) and `DCM2_set_r_int` (0x2ad1e0)
    R(Id<RNode>),
    /// An e node: `DCM2_e_int` (0x2ad940) and `DCM2_set_e_int` (0x2ad390)
    E(Id<ENode>),
}

impl IntNode {
    /// Return the public handle of the node, whose pointer the journal writes.
    fn handle(self) -> AnyNode {
        match self {
            Self::G(g) => g_handle(g),
            Self::D(d) => d_handle(d),
            Self::R(r) => r_handle(r),
            Self::E(e) => e_handle(e),
        }
    }

    /// Return the name of the setter, which is also the entry name of its journal lines.
    const fn setter(self) -> &'static str {
        match self {
            Self::G(_) => "DCM2_set_g_int",
            Self::D(_) => "DCM2_set_d_int",
            Self::R(_) => "DCM2_set_r_int",
            Self::E(_) => "DCM2_set_e_int",
        }
    }
}

/// The value of the global `DCM2_error_output`: 0 is null, 1 is `stdout`, and 2 is `stderr`.
static ERROR_OUTPUT: AtomicU8 = AtomicU8::new(0);

/// The stream of the warnings of `DCM2_internal_warning` (0x2b0a70): the global `DCM2_error_output`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorOutput {
    /// No warning text (null)
    None,
    /// The standard output stream
    Stdout,
    /// The standard error stream
    Stderr,
}

/// `DCM2_send_errors_to_stdout(ds, n)` (0x2b09b0) and `DCM2_send_errors_to_stderr(ds, n)` (0x2b0a10): write `stream`
/// into the global of the process if `on`, else null. The global is not a value of one system.
pub fn send_errors_to(stream: ErrorOutput, on: bool) {
    let value = match (on, stream) {
        (false, _) | (true, ErrorOutput::None) => 0,
        (true, ErrorOutput::Stdout) => 1,
        (true, ErrorOutput::Stderr) => 2,
    };
    ERROR_OUTPUT.store(value, Ordering::Relaxed);
}

/// Return the stream of the warnings: the global `DCM2_error_output`.
#[must_use]
pub fn error_output() -> ErrorOutput {
    match ERROR_OUTPUT.load(Ordering::Relaxed) {
        1 => ErrorOutput::Stdout,
        2 => ErrorOutput::Stderr,
        _ => ErrorOutput::None,
    }
}

/// An enum type of `DCM2_bd_enum_to_string` (0x2b0c90 thru 0x2b0cc0): the four overloads call `DCM2_enum_to_string`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EnumKind {
    /// `DCM_m_and_e_outcome` (0x653b20)
    MAndEOutcome,
    /// `DCM_node_type` (0x653b60)
    NodeType,
    /// `d_node_status` (0x652200)
    DNodeStatus,
    /// `DCM2_abort_test_type` (0x654bb0)
    AbortTestType,
}

/// The texts of `DCM2_enum_to_string(DCM_node_type)` (0x653b60) for the values 0 thru 5.
const NODE_TYPES: [&CStr; 6] = [
    c"DCM_G_NODE",
    c"DCM_D_NODE",
    c"DCM_R_NODE",
    c"DCM_E_NODE",
    c"DCM_V_NODE",
    c"DCM_P_NODE",
];

/// The texts of `DCM2_enum_to_string(d_node_status)` (0x652200) for the values 0 thru 11.
const D_NODE_STATUSES: [&CStr; 12] = [
    c"D_UNKNOWN",
    c"D_BETWEEN_FIXED",
    c"D_BETWEEN_SET_MEMBERS",
    c"D_OVER_DEFINED",
    c"D_NON_ALGEBRAIC",
    c"D_NOT_CONSISTENT",
    c"D_NOT_CONSISTENT_DIMENSIONS",
    c"D_NOT_CONSISTENT_OTHER",
    c"D_NOT_CONSISTENT_UNKNOWN",
    c"D_NOT_SOLVED",
    c"D_NOT_CHANGED",
    c"D_SOLVED",
];

/// The texts of `DCM2_enum_to_string(DCM_m_and_e_outcome)` (0x653b20) for the values 0 thru 3. The function compares
/// the value as an unsigned number, thus a negative value has no text.
const M_AND_E_OUTCOMES: [&CStr; 4] = [
    c"DCM_M_AND_E_SOLVED",
    c"DCM_M_AND_E_SOLVED_EXACTLY",
    c"DCM_M_AND_E_FAILED",
    c"DCM_M_AND_E_ABORTED",
];

/// The texts of `DCM2_enum_to_string(DCM2_abort_test_type)` (0x654bb0) for the values 0 thru 6.
const ABORT_TEST_TYPES: [&CStr; 7] = [
    c"ABORT_OFF",
    c"ABORT_FROM_SPLITTING",
    c"ABORT_FROM_SOLVE_CONSTRAINTS",
    c"ABORT_FROM_CREATE_CANDIDATE_DIM",
    c"ABORT_FROM_RESOLVABLE_1",
    c"ABORT_FROM_RESOLVABLE_2",
    c"ABORT_FROM_PRE_PROCESSING",
];

/// `DCM2_bd_enum_to_string(value)` of the enum `kind`: the text of the value, or `None` (the null result of the
/// original) for a value with no text. O(1).
#[must_use]
pub fn enum_text(kind: EnumKind, value: i32) -> Option<&'static CStr> {
    let table: &[&CStr] = match kind {
        EnumKind::MAndEOutcome => &M_AND_E_OUTCOMES,
        EnumKind::NodeType => &NODE_TYPES,
        EnumKind::DNodeStatus => &D_NODE_STATUSES,
        EnumKind::AbortTestType => &ABORT_TEST_TYPES,
    };
    usize::try_from(value).ok().and_then(|index| table.get(index)).copied()
}

/// Return the text of a `DCM2_abort_test_type` for a journal line, or `None` for `enum_error`.
fn abort_text(value: i32) -> Option<&'static str> {
    enum_text(EnumKind::AbortTestType, value).and_then(|text| text.to_str().ok())
}

impl<F: Application> System<F> {
    /// The test of `resolve_more` (0x64a0a0, decompiled lines 216 and 383) and of `seek_numerical` (0x648f90, lines
    /// 206 and 379): the manager globals byte +237 (`DCM2_set_all_numerical`) or +236
    /// (`DCM2_set_verify_derivatives`). O(1).
    #[must_use]
    pub const fn numerical_backdoor(&self) -> bool {
        self.globals.all_numerical || self.globals.backdoor.verify_derivatives
    }

    /// The manager globals byte +238 (`DCM2_set_curve_length_scaling`). O(1).
    #[must_use]
    pub const fn curve_length_scaling(&self) -> bool {
        self.globals.backdoor.curve_length_scaling
    }

    /// The manager globals byte +388 (`DCM2_toggle_simplex_for_inequalities`): the constructor of each subdiagram
    /// (0xabd7d0) reads it ([`crate::numeric::subdiagram::Subdiagram::with_simplex`]). O(1).
    ///
    /// The constructor also writes `use_t_nodes` of its system into the byte +376: the readers of the port ask
    /// [`System::subdiagram_t_nodes`] (task C.1pj ported the readers of the byte: the fixes of the rigid motions, the
    /// scaling fix, the occurrence rank, the tangent diag row, the singular tangent data, the parametric rows, the
    /// fixed help points, the star passify, `unfix_parameters`, and `not_resolvable`).
    ///
    /// # Panics
    ///
    /// With the manager globals byte +16 (the t nodes). Finding of task C.1pj: with this stop removed, 22 feat
    /// sessions give differences (for example the seeds 62, 114, 1219, 2903, and 3256). In the seed 1219 (the first
    /// `DCM_dynamic_evaluateg`, log index 64), the original resolves the subdiagram of two points with a fixed line
    /// (`fix_translational_freedom`, `fix_rotational_freedom`, and `correct_fix_scaling_freedom` give 1) and computes
    /// it two times. The port gives the same results of these three steps, but its `resolvable` (0xaca400) rejects
    /// the subdiagram after `process_for_resolve`, and two subdiagrams of one point follow. The point app#4 then gets
    /// `new_underdefined_status` in place of `transform`. The cause is a reader of the byte or of `use_t_nodes`
    /// between `process_for_resolve` and the end of `resolvable` that the port does not have yet.
    #[must_use]
    pub fn simplex(&self) -> bool {
        if self.create_t_nodes() {
            super::t_nodes::t_node_stop(
                "DCM2_subdiagram::DCM2_subdiagram (the byte +376, use_t_nodes)",
                0xab_d7d0,
            );
        }
        self.globals.backdoor.simplex_for_inequalities
    }

    /// Stop with a named panic if a backdoor changed a value of the manager globals that the solver of the port reads
    /// only as its default ([`BackdoorGlobals::first_changed`]). `site` names the function of the port that calls the
    /// check. The check is wider than the original: the original reads each value only in some branches of its
    /// readers.
    ///
    /// # Panics
    ///
    /// If a value is not its default.
    pub fn assert_backdoor_defaults(&self, site: &str) {
        if let Some((name, offset)) = self.globals.backdoor.first_changed() {
            panic!(
                "{site}: the backdoor {name} changed the byte {offset} of the manager globals, and its readers in the \
                 solver have no port (task C.1fj)"
            );
        }
    }

    /// A backdoor with the system and one `int` (refer to [`SystemInt`]): the journal lines `ds n`, and the write of
    /// the value between the two lines.
    pub fn system_int_backdoor(&mut self, backdoor: SystemInt, n: i32) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system);
            if backdoor == SystemInt::ForceAbort {
                l.enumeration(abort_text(n), n);
            } else {
                l.int(n);
            }
        };
        journal::backdoor(self, backdoor.name(), write, |s| backdoor.apply(s, n), |l, ()| write(l));
    }

    /// A backdoor with the system only (refer to [`SystemOnly`]): the journal lines `ds`, and the work between the two
    /// lines.
    pub fn system_backdoor(&mut self, backdoor: SystemOnly) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system);
        };
        let work = |s: &mut Self| match backdoor {
            SystemOnly::PleaseCheckConstraints => s.globals.please_check_constraints = true,
            SystemOnly::EnablePartitioning => s.globals.backdoor.partitioning = true,
            SystemOnly::DisablePartitioning => s.globals.backdoor.partitioning = false,
            SystemOnly::ToggleSimplex => {
                s.globals.backdoor.simplex_for_inequalities = !s.globals.backdoor.simplex_for_inequalities;
            }
            SystemOnly::ResetTag => {}
        };
        journal::backdoor(self, backdoor.name(), write, work, |l, ()| write(l));
    }

    /// `DCM2_set_max_partition_size(ds, n)` (0x2afeb0): write `n` into the size limit of a partition (+256), and
    /// return the old limit. The second journal line also gives the old limit.
    pub fn set_max_partition_size(&mut self, n: i32) -> i32 {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).int(n);
        };
        let work = |s: &mut Self| core::mem::replace(&mut s.globals.max_partition_size, n);
        journal::backdoor(self, "DCM2_set_max_partition_size", write, work, |l, old| {
            write(l);
            l.returning().int(*old);
        })
    }

    /// `DCM2_seed_randomiser(ds, seed)` (0x2adcb0): `DCM2_seed_rand` (0x730ba0) sets the seed of the generator of the
    /// manager globals (+312). The journal writes the seed as an `unsigned int`.
    pub fn seed_randomiser(&mut self, seed: u32) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).uint(seed);
        };
        let work = |s: &mut Self| s.globals.random.set_seed(seed);
        journal::backdoor(self, "DCM2_seed_randomiser", write, work, |l, ()| write(l));
    }

    /// `DCM2_set_timing(ds, NULL)` (0x2b0cd0): `set_timing` (0x5a6850) keeps the timing manager (+416) if it is set,
    /// else it writes the argument. The port has no timing manager, thus a null argument changes nothing. The journal
    /// lines are `ds NULL`.
    pub fn set_timing_null(&mut self) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).pointer(0);
        };
        journal::backdoor(self, "DCM2_set_timing", write, |_| (), |l, ()| write(l));
    }

    /// `DCM2_set_X_int(node, n)` (0x2ace80, 0x2ad030, 0x2ad1e0, 0x2ad390): write `n` into the integer +48 of the
    /// node, with the journal lines `node n` of the system of the node.
    pub fn set_node_int(&mut self, node: IntNode, n: i32) {
        let pointer = self.app.journal_node_pointer(node.handle());
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(pointer).int(n);
        };
        let work = |s: &mut Self| match node {
            IntNode::G(g) => s.g_nodes[g].number = n,
            IntNode::D(d) => s.d_nodes[d].number = n,
            IntNode::R(r) => s.r_nodes[r].number = n,
            IntNode::E(e) => s.e_nodes[e].number = n,
        };
        journal::backdoor(self, node.setter(), write, work, |l, ()| write(l));
    }

    /// `DCM2_X_int(node)` (0x2ad8e0 thru 0x2ad940): the integer +48 of the node.
    #[must_use]
    pub fn node_int(&self, node: IntNode) -> i32 {
        match node {
            IntNode::G(g) => self.g_nodes[g].number,
            IntNode::D(d) => self.d_nodes[d].number,
            IntNode::R(r) => self.r_nodes[r].number,
            IntNode::E(e) => self.e_nodes[e].number,
        }
    }

    /// `DCM2_set_force_fail(g, n)` (0x2b1070): set bit 19 of the flag word +488 of the g node if `n` is not 0, else
    /// clear it, with the journal lines `g n`.
    pub fn set_force_fail(&mut self, g: Id<GNode>, n: i32) {
        let pointer = self.app.journal_node_pointer(g_handle(g));
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(pointer).int(n);
        };
        let work = |s: &mut Self| {
            let flags = &mut s.g_nodes[g].flags;
            *flags = if n == 0 {
                *flags & !FORCE_FAIL
            } else {
                *flags | FORCE_FAIL
            };
        };
        journal::backdoor(self, "DCM2_set_force_fail", write, work, |l, ()| write(l));
    }

    /// `DCM2_force_fail(g)` (0x2b1240): bit 19 of the flag word +488 of the g node, as 0 or 1.
    #[must_use]
    pub fn force_fail(&self, g: Id<GNode>) -> i32 {
        i32::from(self.g_nodes[g].flags & FORCE_FAIL != 0)
    }

    /// `DCM2_get_depth(g)` (0x2b0c60): the depth of the g node (+272).
    #[must_use]
    pub fn depth_of(&self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].depth
    }

    /// `DCM2_get_equation_type(e)` (0x2b2cf0): the type (+16) of the equation object (+264) of the e node.
    #[must_use]
    pub fn equation_type(&self, e: Id<ENode>) -> i32 {
        self.e_nodes[e].equation.kind.0
    }

    /// `DCM2_get_graph_pictures_level(ds)` (0x2afc40): the dword +36 of the manager globals.
    #[must_use]
    pub const fn graph_pictures_level(&self) -> i32 {
        self.globals.backdoor.graph_pictures_level
    }

    /// `DCM2_set_graph_pictures_level(ds, n)` (0x2afbe0): write the dword +36 of the manager globals, with no journal
    /// line.
    pub const fn set_graph_pictures_level(&mut self, n: i32) {
        self.globals.backdoor.graph_pictures_level = n;
    }

    /// `DCM2_set_journal_replay(ds, n)` (0x2b0950): write the byte +408 of the manager globals, with no journal line.
    pub const fn set_journal_replay(&mut self, n: i32) {
        self.globals.backdoor.journal_replay = n != 0;
    }

    /// `DCM2_reset_journalling(ds)` (0x2b08f0): `D3U_journaller::wipe_memory` (0xb6b000) of the journaller of the
    /// system, with no journal line.
    pub fn reset_journalling(&self) {
        self.app.journaller().wipe_memory();
    }

    /// `DCM2_number_of_partitions(ds)` (0x2b0080): `DCM2_idim_sys_manager::number_of_partitions` (0x698180), the count
    /// of the partitions that are not empty (`DCM2_idimension_system::empty`, 0x63c270). O(p) partitions.
    #[must_use]
    pub fn number_of_partitions(&self) -> i32 {
        let count = self
            .partition_list
            .iter()
            .filter(|&&p| !self.partition_is_empty(p))
            .count();
        i32::try_from(count).unwrap_or(i32::MAX)
    }

    /// `DCM2_freeze_p_node(ds, p)` (0x2b3050): the journal lines `ds p` and `ds p returning 1`, and between them
    /// `DCM2_idim_sys_manager::freeze(p)` (0x693020, refer to [`Self::freeze_p_node`]). The two branches of the test of
    /// the manager globals byte +16 (the t nodes) call the same function. A null p node does nothing, but the original
    /// writes the lines and gives 1.
    pub fn freeze_p_node_backdoor(&mut self, p: Option<Id<super::p_node::PNode>>) -> i32 {
        let system = self.app.journal_system();
        let pointer = p.map_or(0, |p| self.app.journal_node_pointer(super::delete::p_handle(p)));
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).pointer(pointer);
        };
        let work = |s: &mut Self| {
            if let Some(p) = p {
                s.freeze_p_node(p);
            }
            1
        };
        journal::backdoor(self, "DCM2_freeze_p_node", write, work, |l, result| {
            write(l);
            l.returning().int(*result);
        })
    }

    /// `DCM2_get_jiggled_compute_outcome(g)` (0x2aec70): 0 if the partition of `g` (slot 28) has not set its solved
    /// statuses (byte +2785). Else 1 if the jiggled t status of `g` (+224) is 0 (`Failed`), or if the computing object
    /// of `g` (+304) is a numeric node (slot 58 gives 3) whose jiggled t status is 0. Else 2. O(k) in the chain of the
    /// computing objects.
    #[must_use]
    pub fn jiggled_compute_outcome(&self, g: Id<GNode>) -> i32 {
        use crate::model::status::TStatus;
        let p = self.partition_of(g);
        if !self.partitions[p].solved_statuses_set {
            return 0;
        }
        let node = &self.g_nodes[g];
        if node.t_status[2] == TStatus::Failed {
            return 1;
        }
        let kind = self.lc_computing_object_type(g);
        match node.computing_object {
            Some(object) if kind == 3 && self.g_nodes[object].t_status[2] == TStatus::Failed => 1,
            _ => 2,
        }
    }

    /// `DCM2_get_equation_implicit_rigidity(e)` (0x2b2d00): slot 159 of the e node ([`Self::e_implicitly_rigid`]).
    /// O(t) in the terms.
    #[must_use]
    pub fn equation_implicit_rigidity(&self, e: Id<ENode>) -> bool {
        self.e_implicitly_rigid(e)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_name_finds_its_backdoor() {
        for backdoor in SystemInt::ALL {
            assert_eq!(SystemInt::from_name(backdoor.name()), Some(backdoor));
        }
        for backdoor in SystemOnly::ALL {
            assert_eq!(SystemOnly::from_name(backdoor.name()), Some(backdoor));
        }
        assert_eq!(SystemInt::from_name("DCM2_reset_tag"), None);
    }

    #[test]
    fn the_enum_texts_have_the_values_of_the_original() {
        assert_eq!(enum_text(EnumKind::MAndEOutcome, 3), Some(c"DCM_M_AND_E_ABORTED"));
        assert_eq!(enum_text(EnumKind::MAndEOutcome, 4), None);
        assert_eq!(enum_text(EnumKind::MAndEOutcome, -1), None);
        assert_eq!(enum_text(EnumKind::NodeType, 5), Some(c"DCM_P_NODE"));
        assert_eq!(enum_text(EnumKind::DNodeStatus, 11), Some(c"D_SOLVED"));
        assert_eq!(
            enum_text(EnumKind::AbortTestType, 6),
            Some(c"ABORT_FROM_PRE_PROCESSING")
        );
        assert_eq!(enum_text(EnumKind::AbortTestType, 7), None);
    }

    #[test]
    fn only_a_changed_value_is_reported() {
        let mut globals = BackdoorGlobals::default();
        assert_eq!(globals.first_changed(), None);
        globals.graph_pictures_level = 2;
        globals.journal_replay = true;
        globals.linear_inequalities_analytical = false;
        globals.simplex_for_inequalities = true;
        globals.create_t_nodes = true;
        globals.t_nodes_used = true;
        assert_eq!(globals.first_changed(), None);
        globals.splines_450 = true;
        assert_eq!(globals.first_changed(), Some(("DCM2_set_splines_450", "+249")));
    }

    #[test]
    fn the_error_output_follows_the_last_call() {
        send_errors_to(ErrorOutput::Stdout, true);
        assert_eq!(error_output(), ErrorOutput::Stdout);
        send_errors_to(ErrorOutput::Stderr, false);
        assert_eq!(error_output(), ErrorOutput::None);
    }
}
