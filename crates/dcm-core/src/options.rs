//! The option table of the manager: `DCM2_options` and `D3U_option_table` (notes sections 6.3, 84, and 95).
//!
//! `DCM2_options::initialise_options` (0x331230) makes 76 registrations, and
//! `initialise_product_specific_options` (0x330e10) adds 4. Thus a system has 80 keys. The public enum
//! `DCM_option` (71 values) is not the key list: [`Options::set_public`] maps each value to a key and a typed
//! target.
//!
//! An option keeps a raw value (+16). A read gives the conversion of the raw value (the function at +96).
//! Two setters change the raw value:
//!
//! - [`Options::set_key`]: `set_option2(key, value)` (0x966f30), then the virtual `set_option` (for example
//!   0x335440). It tests the permit function and the permitted values, and it gives a
//!   `DCM_set_option_return`.
//! - [`Options::set_public`]: `DCM2_idim_sys_manager::set_option(DCM_option)` (0x694a90). It sets a typed
//!   target, and it does not call the permit function.

use dcm_types::enums::{Option as DcmOption, SetOptionReturn};

/// The value type of an option: the template of its option object.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum OptionType {
    /// `bool` (vtable 0xd8d648)
    Bool,
    /// `int` (vtable 0xd8d6c8)
    Int,
    /// `DCM2_status_version` (vtable 0xd8d688)
    StatusVersion,
    /// `DCM_allow_circle_inversion` (vtable 0xd8d708)
    AllowCircleInversion,
    /// `DCM2_scaling_centre` (vtable 0xd8d748)
    ScalingCentre,
    /// `DCM2_pre_resolving_level` (vtable 0xd8d788)
    PreResolvingLevel,
    /// `DCM2_deduce_constraints_level` (vtable 0xd8d7c8)
    DeduceConstraintsLevel,
    /// `DCM2_autocon_equivalence_class_version` (vtable 0xd8d808)
    AutoconEquivalenceClassVersion,
    /// `DCM2_localised_solving_improvements` (vtable 0xd8d848)
    LocalisedSolvingImprovements,
}

/// The conversion function of an option (+96): it changes the raw value into the typed value.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Conversion {
    /// `default_conversion_function` of `bool` (0x334a10): `raw != 0`
    Bool,
    /// The identity (0x334a30)
    Identity,
    /// `conv_status_version` (0x3361c0): 400 → 0, 410 → 1, all other values → 2
    StatusVersion,
    /// `conv_allow_circle_inversion` (0x3361f0): 0 → 1, 1 → 0, 2 → 2, all other values → 1
    AllowCircleInversion,
    /// `conv_scaling_centre` (0x336220): `raw != 0`
    ScalingCentre,
    /// `conv_pre_resolving_level` (0x336230): 1 → 0, 2 → 1, 3 → 2, all other values → 3
    PreResolvingLevel,
    /// `conv_deduce_constraints_level` (0x3361e0): `raw == 2`
    DeduceConstraintsLevel,
    /// `conv_autocon_equivalence_class_version` (0x336210): `raw != 66`
    AutoconEquivalenceClassVersion,
    /// `conv_localised_solving_improvements` (0x3362a0): `CSWTCH_34` at 0xb8b340 for 1 to 15, else 0
    LocalisedSolvingImprovements,
    /// `conv_block_old_ineqs` (0x336290): `raw != 0 && raw != 382014`
    BlockOldInequalities,
}

/// `CSWTCH_34` at 0xb8b340: the typed values of the raw values 1 to 15.
const LOCALISED_TYPED: [i32; 15] = [1, 2, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 15];

impl Conversion {
    /// Return the typed value of a raw value. O(1).
    #[must_use]
    pub fn apply(self, raw: i32) -> i32 {
        match self {
            Self::Bool | Self::ScalingCentre => i32::from(raw != 0),
            Self::Identity => raw,
            Self::StatusVersion => match raw {
                400 => 0,
                410 => 1,
                _ => 2,
            },
            Self::AllowCircleInversion => match raw {
                0 => 1,
                1 => 0,
                2 => 2,
                _ => 1,
            },
            Self::PreResolvingLevel => match raw {
                1 => 0,
                2 => 1,
                3 => 2,
                _ => 3,
            },
            Self::DeduceConstraintsLevel => i32::from(raw == 2),
            Self::AutoconEquivalenceClassVersion => i32::from(raw != 66),
            Self::LocalisedSolvingImprovements => raw
                .checked_sub(1)
                .and_then(|i| usize::try_from(i).ok())
                .and_then(|i| LOCALISED_TYPED.get(i))
                .copied()
                .unwrap_or(0),
            Self::BlockOldInequalities => i32::from(raw != 0 && raw != 382_014),
        }
    }
}

/// The function that permits a change of an option (+120).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Permit {
    /// No function: all changes are permitted.
    Always,
    /// `allow_changing_block_old_ineqs` (0x3363c0): a change of the typed value is permitted only if no
    /// dimension system of the manager has inequalities.
    BlockOldInequalities,
    /// `allow_turning_off_x2d_snapping_option_in_client` (0x336450): it always gives `true`.
    X2dSnapping,
}

/// The registration of one option.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct OptionSpec {
    /// The key
    pub key: i32,
    /// The name. Key 1038300 has no name, and key 1000580 has the name "F".
    pub name: Option<&'static str>,
    /// The value type
    pub kind: OptionType,
    /// The conversion function
    pub conversion: Conversion,
    /// The default raw value
    pub default: i32,
    /// The permitted raw values. A null list in the original gives {0, 1} (0x32fa70).
    pub permitted: &'static [i32],
    /// `post_change_reset` (0x3363a0) resets the system after a set
    pub resets: bool,
    /// The function that permits a change
    pub permit: Permit,
    /// The transmit mode and the transmit type
    pub transmit: (u8, u8),
}

/// The permitted list of a registration with a null list.
const ZERO_ONE: &[i32] = &[0, 1];

/// Make one registration. A macro keeps the 80 rows short.
macro_rules! spec {
    ($key:literal, $name:expr, $kind:ident / $conv:ident, $default:literal, [$($p:literal),*], $resets:literal,
     $permit:ident, $m:literal / $t:literal) => {
        OptionSpec {
            key: $key,
            name: $name,
            kind: OptionType::$kind,
            conversion: Conversion::$conv,
            default: $default,
            permitted: spec!(@list $($p),*),
            resets: $resets,
            permit: Permit::$permit,
            transmit: ($m, $t),
        }
    };
    (@list) => { ZERO_ONE };
    (@list $($p:literal),+) => { &[$($p),+] };
}

/// All registrations, in the order of `initialise_options` (rows 1 to 76) and
/// `initialise_product_specific_options` (rows 77 to 80). Porting notes section 95.3.
pub const REGISTRATIONS: [OptionSpec; 80] = [
    spec!(10000, Some("FCACHEING"), Bool / Bool, 1, [], false, Always, 2 / 0),
    spec!(
        10010,
        Some("FANALYSE_UNSOLVED"),
        Bool / Bool,
        1,
        [],
        true,
        Always,
        2 / 0
    ),
    spec!(
        10020,
        Some("FANALYSE_OVERDEFINED"),
        Bool / Bool,
        1,
        [],
        true,
        Always,
        2 / 0
    ),
    spec!(
        10030,
        Some("FSOLVE_NON_ALGEBRAIC"),
        Bool / Bool,
        1,
        [],
        true,
        Always,
        2 / 0
    ),
    spec!(10040, Some("FCALL_ABORT"), Bool / Bool, 0, [], false, Always, 2 / 0),
    spec!(
        10050,
        Some("FALLOW_ZERO_RADIUS"),
        Bool / Bool,
        1,
        [],
        true,
        Always,
        2 / 0
    ),
    spec!(
        10060,
        Some("FVERSION_NUMBER"),
        StatusVersion / StatusVersion,
        420,
        [400, 410, 420, 1000],
        false,
        Always,
        2 / 2
    ),
    spec!(
        10070,
        Some("FRESOLVE_NOT_CONSISTENT_EVAL"),
        Bool / Bool,
        1,
        [],
        true,
        Always,
        2 / 0
    ),
    spec!(
        10080,
        Some("FRESOLVE_NOT_CONSISTENT_DRAG"),
        Int / Identity,
        2,
        [0, 1, 2],
        true,
        Always,
        2 / 0
    ),
    spec!(
        10280,
        Some("FPRE_RESOLVE_LEVEL"),
        PreResolvingLevel / PreResolvingLevel,
        4,
        [1, 2, 3, 4],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10300,
        Some("FDEDUCE_CONSTRAINTS_LEVEL"),
        DeduceConstraintsLevel / DeduceConstraintsLevel,
        1,
        [1, 2],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10090,
        Some("FAUTOCON_HELP_POINTS"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10100,
        Some("FAUTOCON_MAX_CONSTRAINTS"),
        Int / Identity,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(10110, Some("FAUTOCON_V49"), Bool / Bool, 0, [], false, Always, 2 / 0),
    spec!(
        10120,
        Some("FMINIMIZE_HELP_PARAMETER_CHANGE"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10130,
        Some("FALLOW_CIRCLE_INVERSION"),
        AllowCircleInversion / AllowCircleInversion,
        0,
        [0, 1, 2],
        true,
        Always,
        2 / 2
    ),
    spec!(
        10140,
        Some("FINCREMENTAL_HP_UPDATE"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10150,
        Some("FCHIRALITY_STRICT"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(10160, Some("FORDER_DRAG"), Bool / Bool, 1, [], false, Always, 2 / 0),
    spec!(
        10170,
        Some("FSOLVE_ALL_OVER_RIGID"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(10180, Some("FCHAIN_SOLVING"), Bool / Bool, 0, [], true, Always, 2 / 0),
    spec!(
        10190,
        Some("FMANAGE_CHANGING_SOFT_REFS"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10200,
        Some("FUSE_WORST_PARTIAL_STATUS"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10210,
        Some("FSCALING_CENTRE_ORIGIN"),
        ScalingCentre / ScalingCentre,
        1,
        [],
        false,
        Always,
        2 / 2
    ),
    spec!(
        10230,
        Some("FAUTODIM_ANGLES_BOTH"),
        Int / Identity,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(10240, Some("FAUTODIM_V56"), Bool / Bool, 0, [], false, Always, 2 / 0),
    spec!(10250, Some("FIDENTIFY_UDS"), Bool / Bool, 0, [], false, Always, 2 / 0),
    spec!(
        10260,
        Some("FLARGE_CHANGE_SOLVING"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(10270, Some("FMS_CHECK_HP"), Bool / Bool, 1, [], false, Always, 2 / 2),
    spec!(10275, Some("FMS_FAST_QUIT"), Bool / Bool, 0, [], false, Always, 2 / 0),
    spec!(
        10290,
        Some("FNORMAL_SOLVING_MODE"),
        Int / Identity,
        1,
        [],
        false,
        Always,
        2 / 2
    ),
    spec!(
        10310,
        Some("FINFER_RIGID_EQUATIONS"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10320,
        Some("FVER_AUTOCON_EQUIV_CLASS"),
        AutoconEquivalenceClassVersion / AutoconEquivalenceClassVersion,
        67,
        [66, 67, 1000],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10330,
        Some("FALLOW_RIGID_CURVE_LENGTH"),
        Int / Identity,
        0,
        [0, 1, 2],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10340,
        Some("FALLOW_RIGID_ARC_LENGTH"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10350,
        Some("FNEGATIVE_SCALING"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10370,
        Some("FBI_NEGATIVE_SCALING1"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10380,
        Some("FBI_NEGATIVE_SCALING2"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10390,
        Some("FFAIL_DEGENERATE_CONICS"),
        Int / Identity,
        0,
        [0, 1, 2],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10400,
        Some("FMULTITHREAD_PARTS_MODE"),
        Int / Identity,
        0,
        [0, 2, 1],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10410,
        Some("FMULTITHREAD_CURVELENGTH"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10500,
        Some("FM_AND_E_LIST_ORDERING"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10440,
        Some("FDIRECTED_DISTANCE_MODE"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10610,
        Some("FUNDERDEFINED_DOF_ALWAYS_ENQUIRES_GEOMETRY_DATA"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        1 / 0
    ),
    spec!(
        10510,
        Some("FEQUIVALENCE_PROCESSING"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17501,
        Some("FV75_SYMMETRY_DISTANCE_SOLVING"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(17701, Some("FV77_CP_VECTORS"), Bool / Bool, 1, [], false, Always, 1 / 0),
    spec!(
        17702,
        Some("FV77_ALWAYS_CONDITIONS"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        1000100,
        Some("FSETS_ROTATION_CENTRE_INTERNAL"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10420,
        Some("FBLOCK_OLD_INEQUALITIES"),
        Bool / BlockOldInequalities,
        1,
        [],
        false,
        BlockOldInequalities,
        2 / 0
    ),
    spec!(
        1000300,
        Some("INVERT_NON_INVERTIBLE"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000400,
        Some("FLOCALISED_SOLVE_MIN_MOVE_SEEDS"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000510,
        Some("FNUMERICAL_RESOLVE_METHOD"),
        Int / Identity,
        2,
        [1, 2],
        true,
        Always,
        2 / 0
    ),
    spec!(
        1000520,
        Some("FM_AND_E_RESHAPE_UNDO"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000530,
        Some("FCHECK_DERIVATIVES"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000560,
        Some("FHALF_SPACES_FOR_OFFSET_CIRCLES"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        17402,
        Some("FPOINT_ON_PERP_LINES_55074"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17201,
        Some("FRESET_XFORM_ON_SOME_OD_55102"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        1000590,
        Some("FNUMERICS_RESPECT_ALLOW_ZERO_RADIUS_CIRCLES"),
        Int / Identity,
        0,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17302,
        Some("FV73_OD_STATUSES"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(17403, Some("FV74_55154"), Int / Identity, 1, [], true, Always, 1 / 0),
    spec!(17303, Some("FV73_55153"), Int / Identity, 1, [], true, Always, 1 / 0),
    spec!(
        17401,
        Some("FCIRCLE_HELPPTS_55078"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17301,
        Some("FDCM_OPKEY_PROPAGATE_INVERSION_55064"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17802,
        Some("FDCM_OPKEY_LOCAL_SP_SOLVE"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        17703,
        Some("FDCM_OPKEY_STATUSES_MODE"),
        Int / Identity,
        1,
        [],
        true,
        Always,
        1 / 0
    ),
    spec!(
        1038300,
        None,
        LocalisedSolvingImprovements / LocalisedSolvingImprovements,
        0,
        [0, 1, 2, 3, 15],
        false,
        Always,
        2 / 0
    ),
    spec!(
        10430,
        Some("FINCREMENTAL_RIGID_DIMENSION_UPDATE"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1038600,
        Some("FALIGNED_SYMMETRIES"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000550,
        Some("FEARLY_X2D_OD_STATUSES"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        1 / 0
    ),
    spec!(
        10600,
        Some("FEQUAL_DISTANCE_OFFSET_HALFSPACE"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000570,
        Some("FCORRECT_BETWEEN_RIGID_STATUSES"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(
        1000571,
        Some("FINVERTED_CIRCLES_ARE_CLOCKWISE"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(17801, Some("FV78_54595"), Bool / Bool, 1, [], false, Always, 2 / 0),
    spec!(
        17803,
        Some("FLARGE_SUBDIAGRAM_V78"),
        Bool / Bool,
        1,
        [],
        false,
        Always,
        2 / 0
    ),
    spec!(1000580, Some("F"), Bool / Bool, 0, [], false, Always, 0 / 0),
    spec!(1038100, Some("FX2D_BEHAVIOUR"), Bool / Bool, 0, [], true, Always, 1 / 0),
    spec!(
        1038200,
        Some("FVTK_FRUSTUM_MODE"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        1 / 0
    ),
    spec!(
        1038700,
        Some("FX2D_CONSTRAINT_LOOPS_PHASE_2"),
        Bool / Bool,
        0,
        [],
        false,
        Always,
        1 / 0
    ),
    spec!(
        1038400,
        Some("FX2D_SNAPPING_MODE"),
        Bool / Bool,
        0,
        [],
        false,
        X2dSnapping,
        2 / 0
    ),
];

/// The keys of the options that the core reads by name.
pub mod keys {
    /// `FSOLVE_NON_ALGEBRAIC`: numeric solves and the last chance
    pub const SOLVE_NON_ALGEBRAIC: i32 = 10030;
    /// `FCALL_ABORT`: the abort callbacks
    pub const CALL_ABORT: i32 = 10040;
    /// `FALLOW_ZERO_RADIUS`
    pub const ALLOW_ZERO_RADIUS: i32 = 10050;
    /// `FVERSION_NUMBER`: the status version
    pub const VERSION_NUMBER: i32 = 10060;
    /// `FCHAIN_SOLVING`
    pub const CHAIN_SOLVING: i32 = 10180;
    /// `FMANAGE_CHANGING_SOFT_REFS`
    pub const MANAGE_CHANGING_SOFT_REFS: i32 = 10190;
    /// `FUSE_WORST_PARTIAL_STATUS`
    pub const USE_WORST_PARTIAL_STATUS: i32 = 10200;
    /// `FLARGE_CHANGE_SOLVING`: the homotopy
    pub const LARGE_CHANGE_SOLVING: i32 = 10260;
    /// `FPRE_RESOLVE_LEVEL`
    pub const PRE_RESOLVE_LEVEL: i32 = 10280;
    /// `FINFER_RIGID_EQUATIONS`: the implicitly rigid linear equations
    pub const INFER_RIGID_EQUATIONS: i32 = 10310;
    /// `FMULTITHREAD_PARTS_MODE`
    pub const MULTITHREAD_PARTS_MODE: i32 = 10400;
    /// `FBLOCK_OLD_INEQUALITIES`
    pub const BLOCK_OLD_INEQUALITIES: i32 = 10420;
    /// `FINCREMENTAL_RIGID_DIMENSION_UPDATE`
    pub const INCREMENTAL_RIGID_DIMENSION_UPDATE: i32 = 10430;
    /// `FDIRECTED_DISTANCE_MODE`
    pub const DIRECTED_DISTANCE_MODE: i32 = 10440;
    /// `FEQUAL_DISTANCE_OFFSET_HALFSPACE`
    pub const EQUAL_DISTANCE_OFFSET_HALFSPACE: i32 = 10600;
    /// `FRESET_XFORM_ON_SOME_OD_55102`
    pub const RESET_XFORM_ON_SOME_OD: i32 = 17201;
    /// `FDCM_OPKEY_STATUSES_MODE`: the post mode (1) or the pre-jiggle mode
    pub const STATUSES_MODE: i32 = 17703;
    /// `FNUMERICAL_RESOLVE_METHOD`
    pub const NUMERICAL_RESOLVE_METHOD: i32 = 1_000_510;
    /// `FM_AND_E_RESHAPE_UNDO`: the undo of the shape changes of splines and conics after a move and evaluate
    pub const M_AND_E_RESHAPE_UNDO: i32 = 1_000_520;
    /// `FCHECK_DERIVATIVES`
    pub const CHECK_DERIVATIVES: i32 = 1_000_530;
    /// `FHALF_SPACES_FOR_OFFSET_CIRCLES`
    pub const HALF_SPACES_FOR_OFFSET_CIRCLES: i32 = 1_000_560;
    /// `FX2D_BEHAVIOUR`
    pub const X2D_BEHAVIOUR: i32 = 1_038_100;
    /// `FVTK_FRUSTUM_MODE`
    pub const VTK_FRUSTUM_MODE: i32 = 1_038_200;
}

/// Return the key and the typed target of a public option, or `None` for `DCM_OP_USE_OPENMP_OFF` and
/// `DCM_OP_USE_OPENMP_ON`, which change nothing. The switch of 0x694a90 has 69 cases.
#[must_use]
pub fn public_option_target(option: DcmOption) -> Option<(i32, i32)> {
    use DcmOption as O;
    let pair = match option {
        O::CacheFrustumOff => (10000, 0),
        O::CacheFrustumOn => (10000, 1),
        O::AnalyseUnsolvedOff => (10010, 0),
        O::AnalyseUnsolvedOn => (10010, 1),
        O::AnalyseOverdefinedOff => (10020, 0),
        O::AnalyseOverdefinedOn => (10020, 1),
        O::SolveNonAlgebraicOff => (10030, 0),
        O::SolveNonAlgebraicOn => (10030, 1),
        O::AbortOn => (10040, 1),
        O::AbortOff => (10040, 0),
        O::AllowZeroRadiusOff => (10050, 0),
        O::AllowZeroRadiusOn => (10050, 1),
        O::Status400 => (10060, 0),
        O::Status410 => (10060, 1),
        O::Status420 | O::StatusCurrent => (10060, 2),
        O::EvalResolveNotConsistentOff => (10070, 0),
        O::EvalResolveNotConsistentOn => (10070, 1),
        O::DragResolveNotConsistentOff => (10080, 0),
        O::DragResolveNotConsistentOn => (10080, 2),
        O::AutoconHelpPointsOff => (10090, 0),
        O::AutoconHelpPointsOn => (10090, 1),
        O::AutoconMinConstraints => (10100, 0),
        O::AutoconMaxConstraints => (10100, 1),
        O::AutoconV49Off => (10110, 0),
        O::AutoconV49On => (10110, 1),
        O::MinimizeHelpParameterChangeOff => (10120, 0),
        O::MinimizeHelpParameterChangeOn => (10120, 1),
        O::AllowCircleInversionOff => (10130, 1),
        O::AllowCircleInversionOffStrict => (10130, 2),
        O::AllowCircleInversionOn => (10130, 0),
        O::IncrementalHelpPointUpdateOn => (10140, 1),
        O::IncrementalHelpPointUpdateOff => (10140, 0),
        O::ChiralityStrictOn => (10150, 1),
        O::ChiralityStrictOff => (10150, 0),
        O::DragConsistentBehaviourOff => (10160, 0),
        O::DragConsistentBehaviourOn => (10160, 1),
        O::SolveAllOverRigidOff => (10170, 0),
        O::SolveAllOverRigidOn => (10170, 1),
        O::ChainSolvingOff => (10180, 0),
        O::ChainSolvingOn => (10180, 1),
        O::ManageChangingSoftReferencesOff => (10190, 0),
        O::ManageChangingSoftReferencesOn => (10190, 1),
        O::UseWorstPartialStatusOff => (10200, 0),
        O::UseWorstPartialStatusOn => (10200, 1),
        O::ScalingCentreOrigin => (10210, 0),
        O::ScalingCentreEnquire => (10210, 1),
        O::AutodimAnglesOne => (10230, 0),
        O::AutodimAnglesBoth => (10230, 1),
        O::AutodimV56Off => (10240, 0),
        O::AutodimV56On => (10240, 1),
        O::IdentifySingularUnderdefinedOff => (10250, 0),
        O::IdentifySingularUnderdefinedOn => (10250, 1),
        O::LargeChangeSolvingOff => (10260, 0),
        O::LargeChangeSolvingOn => (10260, 1),
        O::ModelSatisfiedCheckHelpPointsOff => (10270, 0),
        O::ModelSatisfiedCheckHelpPointsOn => (10270, 1),
        O::PreResolveLevel1 => (10280, 0),
        O::PreResolveLevel2 => (10280, 1),
        O::PreResolveLevel3 => (10280, 2),
        O::NormalTranslation => (10290, 0),
        O::NormalRotation => (10290, 1),
        O::DeduceConstraintsLevel1 => (10300, 0),
        O::DeduceConstraintsLevel2 => (10300, 1),
        O::InferRigidEquationsOn => (10310, 1),
        O::InferRigidEquationsOff => (10310, 0),
        O::VerAutoconEquivClass66 => (10320, 0),
        O::VerAutoconEquivClass67 | O::VerAutoconEquivClassCurrent => (10320, 1),
        _ => return None,
    };
    Some(pair)
}

/// The result of [`Options::set_key`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SetOutcome {
    /// The return code of the C interface
    pub code: SetOptionReturn,
    /// `true` if the caller must call `post_change_reset`: the reset of the manager (slot 13 with (0, 0)).
    /// The key path calls it also when the value does not change.
    pub reset: bool,
}

/// The current raw values of the options of one system, in the order of the registrations.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Options {
    values: [i32; 80],
}

impl Default for Options {
    fn default() -> Self {
        Self::new()
    }
}

impl Options {
    /// Make the options with their registered defaults.
    #[must_use]
    pub fn new() -> Self {
        let mut values = [0; 80];
        for (value, spec) in values.iter_mut().zip(&REGISTRATIONS) {
            *value = spec.default;
        }
        Self { values }
    }

    /// Make the options with the five changes of COMSOL 6.4, in its order (notes section 6.3): three public
    /// options, then two keys.
    #[must_use]
    pub fn comsol() -> Self {
        let mut options = Self::new();
        for option in [
            DcmOption::UseWorstPartialStatusOn,
            DcmOption::ChainSolvingOn,
            DcmOption::AbortOn,
        ] {
            options.set_public(option);
        }
        for key in [keys::STATUSES_MODE, keys::DIRECTED_DISTANCE_MODE] {
            options.set_key(key, 0, || false);
        }
        options
    }

    /// Return the raw value of a key, or `None` for a key that the system does not have. O(80).
    #[must_use]
    pub fn raw(&self, key: i32) -> Option<i32> {
        position(key).map(|index| self.values[index])
    }

    /// Return the typed value of a key: the conversion of the raw value. O(80).
    ///
    /// # Panics
    ///
    /// If the system has no option with this key. The original dereferences a null table node in that case.
    #[must_use]
    pub fn get(&self, key: i32) -> i32 {
        let index = position(key).unwrap_or_else(|| panic!("the system has no option with the key {key}"));
        REGISTRATIONS[index].conversion.apply(self.values[index])
    }

    /// Return the typed value of a key as a `bool`. O(80).
    ///
    /// # Panics
    ///
    /// If the system has no option with this key.
    #[must_use]
    pub fn flag(&self, key: i32) -> bool {
        self.get(key) != 0
    }

    /// Set a raw value: `set_option2(key, value)` (0x966f30) and the template `set_option` (0x335440). O(80).
    ///
    /// The steps of the original:
    /// 1. A key that the system does not have gives `InvalidKey`.
    /// 2. If the permit function of the option refuses the change, the result is `Error`. `any_inequalities`
    ///    tells if a dimension system has inequalities. Only option 10420 calls it.
    /// 3. A value that is not in the permitted values gives `InvalidValue`.
    /// 4. If the typed value does not change, the result is `OkNoChange`. If not, the raw value becomes the
    ///    first permitted value with the same typed value, and the result is `OkChange`.
    ///
    /// In step 4, an option with `post_change_reset` resets the system in the two cases.
    pub fn set_key(&mut self, key: i32, value: i32, any_inequalities: impl FnOnce() -> bool) -> SetOutcome {
        let Some(index) = position(key) else {
            return SetOutcome {
                code: SetOptionReturn::InvalidKey,
                reset: false,
            };
        };
        let spec = &REGISTRATIONS[index];
        let convert = |raw: i32| spec.conversion.apply(raw);
        let current = self.values[index];
        let permitted = match spec.permit {
            Permit::Always | Permit::X2dSnapping => true,
            Permit::BlockOldInequalities => i32::from(value != 0) == convert(current) || !any_inequalities(),
        };
        if !permitted {
            return SetOutcome {
                code: SetOptionReturn::Error,
                reset: false,
            };
        }
        if !spec.permitted.contains(&value) {
            return SetOutcome {
                code: SetOptionReturn::InvalidValue,
                reset: false,
            };
        }
        let target = convert(value);
        let code = if target == convert(current) {
            SetOptionReturn::OkNoChange
        } else {
            if let Some(&raw) = spec.permitted.iter().find(|&&p| convert(p) == target) {
                self.values[index] = raw;
            }
            SetOptionReturn::OkChange
        };
        SetOutcome {
            code,
            reset: spec.resets,
        }
    }

    /// Set a public option: `DCM2_idim_sys_manager::set_option(DCM_option)` (0x694a90). O(80).
    ///
    /// If the typed value changes, the raw value becomes the first permitted value whose typed value is the
    /// target. The permit function is not called. Return `true` if the caller must reset the system: the option
    /// has `post_change_reset` and its value changed.
    pub fn set_public(&mut self, option: DcmOption) -> bool {
        let Some((key, target)) = public_option_target(option) else {
            return false;
        };
        let Some(index) = position(key) else {
            return false;
        };
        let spec = &REGISTRATIONS[index];
        let convert = |raw: i32| spec.conversion.apply(raw);
        let Some(&raw) = spec.permitted.iter().find(|&&p| convert(p) == target) else {
            return false;
        };
        if convert(self.values[index]) == target {
            return false;
        }
        self.values[index] = raw;
        spec.resets
    }
}

/// Return the position of a key in the registrations. O(80).
fn position(key: i32) -> Option<usize> {
    REGISTRATIONS.iter().position(|spec| spec.key == key)
}

/// The keys in the sequence of a walk of the hash table of the options (`D3U_option_table`, `get_option_keys`
/// 0x3300d0): the buckets 0 to 162, each chain from its head. The hash of a key is the key (`D3U_HashOfInt` 0xb69630),
/// and the bucket is the key modulo the bucket count. An insert (0x32f5e0) appends at the tail of its chain, and before
/// an insert into a table with as many entries as buckets, the resize (0x32f4e0) moves each entry, bucket by bucket
/// and each chain from its head, to the tail of its new chain. The bucket counts are 3, 7, 17, 37, 79, and 163 for the
/// 80 registrations. The test `the_hash_order_follows_the_inserts` makes the walk from [`REGISTRATIONS`]. The
/// oracle measured this sequence.
pub const HASH_ORDER: [i32; 80] = [
    10270, 10110, 10600, 10275, 10440, 10280, 10120, 10610, 1_000_510, 10290, 17301, 17302, 10130, 17303, 1_000_520,
    10300, 17801, 10140, 17802, 17803, 1_000_530, 10310, 10150, 10320, 1_038_200, 10160, 1_000_550, 10000, 17501,
    10330, 1_038_700, 10170, 1_000_560, 10010, 10500, 1_000_400, 10340, 10180, 1_000_570, 1_000_571, 10020, 10510,
    10350, 10190, 1_000_580, 17201, 10030, 1_038_400, 10200, 1_000_100, 1_000_590, 17701, 10040, 17702, 17703, 10370,
    10210, 10050, 10380, 1_038_100, 10060, 10390, 17401, 17402, 10230, 17403, 10070, 1_038_600, 10400, 1_000_300,
    10240, 10080, 10410, 10250, 10090, 10420, 1_038_300, 10260, 10100, 10430,
];

/// The text of a typed value of the seven options with a function to text (+104), or `None` for the other options.
/// The original writes the raw value with `%d` for an option with no function.
fn value_function_text(key: i32, typed: i32) -> Option<&'static str> {
    let text = match key {
        // `model_satisfied_check_hp_to_string` (0x336360)
        10270 if typed != 0 => "DCM_OP_MODEL_SATISFIED_CHECK_HELP_POINTS_ON",
        10270 => "DCM_OP_MODEL_SATISFIED_CHECK_HELP_POINTS_OFF",
        // `conv_numerical_resolve_method` (0x336250)
        1_000_510 if typed == 1 => "1",
        1_000_510 => "2",
        // `normal_solving_mode_to_string` (0x336380)
        10290 if typed == 0 => "DCM_OP_NORMAL_TRANSLATION",
        10290 => "DCM_OP_NORMAL_ROTATION",
        // `DCM_allow_circle_inversion_to_string` (0x3362e0)
        10130 if typed == 0 => "DCM_OP_ALLOW_CIRCLE_INVERSION_ON",
        10130 if typed == 2 => "DCM_OP_ALLOW_CIRCLE_INVERSION_OFF_STRICT",
        10130 => "DCM_OP_ALLOW_CIRCLE_INVERSION_OFF",
        // `DCM2_scaling_centre_to_string` (0x336310)
        10210 if typed == 0 => "DCM_OP_SCALING_CENTRE_ORIGIN",
        10210 => "DCM_OP_SCALING_CENTRE_ENQUIRE",
        // `DCM2_status_version_to_string` (0x336330)
        10060 if typed == 0 => "DCM_OP_STATUS_400",
        10060 if typed == 1 => "DCM_OP_STATUS_410",
        10060 => "DCM_OP_STATUS_420",
        // `resolve_not_constsient_drag_level_to_string` (0x3362c0)
        10080 if typed == 0 => "0",
        10080 => "1",
        _ => return None,
    };
    Some(text)
}

/// The strings of one option: `D3U_options_manager_base::get_option_strings` (0x330230).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct OptionStrings {
    /// The name (+80)
    pub name: &'static str,
    /// The text of the value (`option_value_as_string`): the function to text (+104) of the typed value, or `%d` of
    /// the raw value
    pub value: String,
    /// `xmt_type` (+92)
    pub transmit_type: i32,
    /// The flag: the transmit mode (+88) is 2, or it is 1 and the raw value is not the initial value (+12)
    pub flag: bool,
}

impl Options {
    /// The keys of `get_option_keys(all)` (0x3300d0) in the sequence of the table ([`HASH_ORDER`]). With `all` false,
    /// the options with no name are not in the result. O(80²).
    #[must_use]
    pub fn keys(all: bool) -> Vec<i32> {
        HASH_ORDER
            .iter()
            .copied()
            .filter(|&key| all || position(key).is_some_and(|index| REGISTRATIONS[index].name.is_some()))
            .collect()
    }

    /// `true` if the option of the key has a function to text (+104). O(1).
    #[must_use]
    pub fn has_value_function(key: i32) -> bool {
        value_function_text(key, 0).is_some()
    }

    /// The permitted raw values of a key (`get_option_valid_states`, 0x330380), or `None` for a key that the table
    /// does not have. O(80).
    #[must_use]
    pub fn valid_states(key: i32) -> Option<&'static [i32]> {
        position(key).map(|index| REGISTRATIONS[index].permitted)
    }

    /// The strings of a key (refer to [`OptionStrings`]), or `None` for a key that the table does not have or for an
    /// option with no name. O(80).
    #[must_use]
    pub fn strings(&self, key: i32) -> Option<OptionStrings> {
        let index = position(key)?;
        let spec = &REGISTRATIONS[index];
        let name = spec.name?;
        let raw = self.values[index];
        let value = value_function_text(key, spec.conversion.apply(raw)).map_or_else(|| raw.to_string(), str::to_owned);
        let (mode, transmit_type) = spec.transmit;
        Some(OptionStrings {
            name,
            value,
            transmit_type: i32::from(transmit_type),
            flag: mode == 2 || (mode == 1 && raw != spec.default),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_registrations_have_80_different_keys() {
        let mut keys: Vec<i32> = REGISTRATIONS.iter().map(|s| s.key).collect();
        keys.sort_unstable();
        keys.dedup();
        assert_eq!(keys.len(), 80);
    }

    #[test]
    fn each_default_is_permitted() {
        for spec in &REGISTRATIONS {
            assert!(spec.permitted.contains(&spec.default), "key {}", spec.key);
        }
    }

    #[test]
    fn the_defaults_of_the_notes() {
        let o = Options::new();
        assert!(o.flag(keys::SOLVE_NON_ALGEBRAIC));
        assert!(!o.flag(keys::CALL_ABORT));
        assert_eq!(o.raw(keys::VERSION_NUMBER), Some(420));
        assert_eq!(o.get(keys::VERSION_NUMBER), 2);
        assert_eq!(o.get(keys::PRE_RESOLVE_LEVEL), 3);
        assert_eq!(o.get(keys::STATUSES_MODE), 1);
        assert!(o.flag(keys::DIRECTED_DISTANCE_MODE));
        assert_eq!(o.get(keys::NUMERICAL_RESOLVE_METHOD), 2);
        assert!(!o.flag(keys::X2D_BEHAVIOUR));
        assert_eq!(o.raw(12345), None);
    }

    #[test]
    fn the_comsol_profile_changes_five_values() {
        let (d, c) = (Options::new(), Options::comsol());
        let changed: Vec<i32> = REGISTRATIONS
            .iter()
            .map(|s| s.key)
            .filter(|&k| d.raw(k) != c.raw(k))
            .collect();
        assert_eq!(changed, [10040, 10180, 10200, 10440, 17703]);
    }

    #[test]
    fn set_key_gives_the_return_codes_of_the_original() {
        let mut o = Options::new();
        let set = |o: &mut Options, key, value| o.set_key(key, value, || false);
        assert_eq!(
            set(&mut o, keys::CHAIN_SOLVING, 1),
            SetOutcome {
                code: SetOptionReturn::OkChange,
                reset: true
            }
        );
        // The key path resets also without a change.
        assert_eq!(
            set(&mut o, keys::CHAIN_SOLVING, 1),
            SetOutcome {
                code: SetOptionReturn::OkNoChange,
                reset: true
            }
        );
        assert_eq!(set(&mut o, keys::CALL_ABORT, 1).code, SetOptionReturn::OkChange);
        assert_eq!(
            set(&mut o, keys::VERSION_NUMBER, 405).code,
            SetOptionReturn::InvalidValue
        );
        assert_eq!(set(&mut o, 99, 0).code, SetOptionReturn::InvalidKey);
        // A null list permits only 0 and 1, also for an int option.
        assert_eq!(set(&mut o, 10100, 17).code, SetOptionReturn::InvalidValue);
        assert_eq!(set(&mut o, 10100, 1).code, SetOptionReturn::OkChange);
    }

    #[test]
    fn a_value_with_the_same_typed_value_changes_nothing() {
        let mut o = Options::new();
        // 1000 and 420 both convert to 2.
        assert_eq!(
            o.set_key(keys::VERSION_NUMBER, 1000, || false).code,
            SetOptionReturn::OkNoChange
        );
        assert_eq!(o.raw(keys::VERSION_NUMBER), Some(420));
        assert_eq!(
            o.set_key(keys::VERSION_NUMBER, 400, || false).code,
            SetOptionReturn::OkChange
        );
        assert_eq!(o.get(keys::VERSION_NUMBER), 0);
    }

    #[test]
    fn the_inequality_option_needs_a_system_without_inequalities() {
        let mut o = Options::new();
        assert_eq!(
            o.set_key(keys::BLOCK_OLD_INEQUALITIES, 0, || true).code,
            SetOptionReturn::Error
        );
        assert_eq!(
            o.set_key(keys::BLOCK_OLD_INEQUALITIES, 1, || true).code,
            SetOptionReturn::OkNoChange
        );
        assert_eq!(
            o.set_key(keys::BLOCK_OLD_INEQUALITIES, 0, || false).code,
            SetOptionReturn::OkChange
        );
        assert!(!o.flag(keys::BLOCK_OLD_INEQUALITIES));
    }

    #[test]
    fn set_public_sets_the_typed_target() {
        let mut o = Options::new();
        assert!(!o.set_public(DcmOption::PreResolveLevel1));
        assert_eq!(o.raw(keys::PRE_RESOLVE_LEVEL), Some(1));
        // The default raw value 0 converts to 1, which is "off". 10130 has post_change_reset.
        assert!(!o.set_public(DcmOption::AllowCircleInversionOff));
        assert!(o.set_public(DcmOption::AllowCircleInversionOn));
        assert_eq!(o.raw(10130), Some(1));
        assert!(o.set_public(DcmOption::AllowCircleInversionOff));
        assert_eq!(o.raw(10130), Some(0));
        assert!(o.set_public(DcmOption::AllowCircleInversionOffStrict));
        assert_eq!(o.raw(10130), Some(2));
        assert!(!o.set_public(DcmOption::UseOpenmpOn));
        assert!(!o.set_public(DcmOption::Status400));
        assert_eq!(o.raw(keys::VERSION_NUMBER), Some(400));
    }

    #[test]
    fn the_public_map_has_69_cases() {
        let mapped = (0..=70)
            .filter_map(|v| DcmOption::try_from(dcm_types::ffi::DCM_option(v)).ok())
            .filter(|&o| public_option_target(o).is_some())
            .count();
        assert_eq!(mapped, 69);
    }

    #[test]
    fn each_public_target_is_reachable() {
        for v in 0..=70 {
            let Ok(option) = DcmOption::try_from(dcm_types::ffi::DCM_option(v)) else {
                continue;
            };
            if let Some((key, target)) = public_option_target(option) {
                let index = position(key).expect("each public key exists");
                let spec = &REGISTRATIONS[index];
                assert!(
                    spec.permitted.iter().any(|&p| spec.conversion.apply(p) == target),
                    "option {v}"
                );
            }
        }
    }

    #[test]
    fn the_conversions() {
        assert_eq!(Conversion::LocalisedSolvingImprovements.apply(15), 15);
        assert_eq!(Conversion::LocalisedSolvingImprovements.apply(4), 0);
        assert_eq!(Conversion::LocalisedSolvingImprovements.apply(i32::MIN), 0);
        assert_eq!(Conversion::BlockOldInequalities.apply(382_014), 0);
        assert_eq!(Conversion::AllowCircleInversion.apply(7), 1);
    }

    #[test]
    fn the_two_odd_names() {
        let name = |key| REGISTRATIONS.iter().find(|s| s.key == key).map(|s| s.name);
        assert_eq!(name(1_038_300), Some(None));
        assert_eq!(name(1_000_580), Some(Some("F")));
    }

    /// The table of `D3U_option_table` (refer to [`HASH_ORDER`]): the inserts in the sequence of the registrations,
    /// with a resize before an insert into a full table, give the measured sequence.
    #[test]
    fn the_hash_order_follows_the_inserts() {
        let sizes = [3_usize, 7, 17, 37, 79, 163];
        let bucket = |key: i32, count: usize| usize::try_from(key).expect("a positive key") % count;
        let mut level = 0;
        let mut buckets: Vec<Vec<i32>> = vec![Vec::new(); sizes[0]];
        for (count, spec) in REGISTRATIONS.iter().enumerate() {
            if count == buckets.len() {
                level += 1;
                let mut resized = vec![Vec::new(); sizes[level]];
                for key in buckets.iter().flatten() {
                    resized[bucket(*key, sizes[level])].push(*key);
                }
                buckets = resized;
            }
            let size = buckets.len();
            buckets[bucket(spec.key, size)].push(spec.key);
        }
        let walk: Vec<i32> = buckets.into_iter().flatten().collect();
        assert_eq!(walk, HASH_ORDER);
        assert_eq!(Options::keys(false).len(), 79);
    }

    #[test]
    fn the_strings_follow_the_values() {
        let mut o = Options::new();
        let s = o.strings(17703).expect("a named option");
        assert_eq!((s.value.as_str(), s.transmit_type, s.flag), ("1", 0, false));
        o.set_key(17703, 0, || false);
        assert!(o.strings(17703).expect("a named option").flag);
        assert_eq!(o.strings(10060).expect("a named option").value, "DCM_OP_STATUS_420");
        assert!(o.strings(1_038_300).is_none());
        assert!(o.strings(99).is_none());
    }
}
