//! The data of one bond: `DCM2_bond_data` (328 bytes, notes sections 54 and 102.1).
//!
//! A bond connects the geometry that the solver moves (+0) to a fixed partner (+8) through the data of one
//! constraint (+16). A function name `t_<moving>_<fixed>` or `r_<moving>_<fixed>` reads the bond in this
//! direction.
//!
//! The original keeps pointers to the geometries and to the dimension data. This port keeps values: each
//! geometry is a [`BondGeometry`], and the bond holds a copy of the [`DimensionData`]. The root functions write
//! the roots and the flag 0x10 of that copy. The caller writes the copy back to its d node after the root
//! function. A construction writes only the help parameter of an end (`DCM2_t_p_pa`), and the caller writes the help
//! parameters back with `System::store_bond_help_parameters`.
//!
//! The bond does not keep these fields of the original, because the slice does not read them: +24 (the
//! dimension end), the bits of +132 other than bit 0, +224, +232 and +264 (the line and the data of a MIDSTAR_CEN conversion), +248
//! (the partner before a MIDSTAR_END conversion), +272 thru +311 (a small container), and +312 thru +327.

use d3u::geom::Vec2;
use dcm_types::enums::HalfSpace;

use super::geometry::{BondGeometry, ViewContext};
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};

pub use crate::measure::residual::effective_type;
pub use crate::model::dimension::flags;

/// The type bits of the geometries with a radius: the circle (2) and the fixed-radius circle (12).
pub const RADIUS_TYPE_BITS: u32 = 0x404;

/// The type bits of the geometries that have a position (`value(true)`, slot 169).
pub const POSITION_TYPE_BITS: u32 = 0xF847F;

/// The maximum count of the support relationships of one bond. A solver has three bonds or less, and one call of
/// `DCM2_g_node::add_support_relationships` (0x904cf0) adds one entry to each of two bonds.
pub const SUPPORT_CAPACITY: usize = 4;

/// One entry of the support relationships of a bond: `DCM2_support_relationship` (24 bytes, the list +304 and the
/// count +312 of `DCM2_bond_data`).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SupportEntry {
    /// The key of the other bond (+0, a pointer to the bond data): [`BondData::support_key`] of that bond
    pub other: u32,
    /// The constraint type of the relationship (+8)
    pub kind: ConstraintKind,
    /// The value of an ANGLE (+16), else 0.0
    pub value: f64,
}

/// The globals of a bond. The original reads them from the geometry at +32 (`globals_seed`, 0x2beb30): its
/// manager globals (+16) and its g2 globals (+8).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BondGlobals {
    /// L, the linear resolution (manager globals +88)
    pub linear: f64,
    /// A, the angular resolution (manager globals +96)
    pub angular: f64,
    /// E, 10 epsilon (manager globals +104)
    pub epsilon: f64,
    /// Lg, the linear accuracy (g2 globals +88)
    pub accuracy: f64,
    /// The byte "use best code" at manager globals +19. The localised modes 4 and 5 set it (notes section 20).
    pub best_code: bool,
    /// The byte at g2 globals +138: the `apply` argument of `DCM2_dimension_data::set_root`
    pub root_writes: bool,
    /// The state of the reads and writes of the geometry
    pub view: ViewContext,
    /// The byte "correct s indices required" at g2 globals +8: the s index functions read it
    pub correct_s_indices: bool,
    /// The option 10120 (`DCM_OPVAL_MINIMIZE_HELP_PARAMETER_CHANGE`): `ellipse_projected_point` (0x4451b0) gives it
    /// to `DCM2_newtraph_1D::run_solver`
    pub minimize_help_parameter_change: bool,
    /// The option 17401 (`FCIRCLE_HELPPTS_55078`, default 1): the turning point of two circles (0x5cea43) can write
    /// the help point of the second circle again
    pub circle_help_points: bool,
    /// The byte +136 of the g2 globals ([`crate::system::Globals::prepare_undone`]): `DCM2_dm_help_point` (0x38c5c0)
    /// reads it in `DCM2_get_dimension_points` (0x38dea0)
    pub prepare_undone: bool,
}

/// The data of one bond: `DCM2_bond_data`. Each field gives its offset.
///
/// The lifetime `'a` is the lifetime of the spline curves that the geometries borrow (refer to [`BondGeometry`]).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct BondData<'a> {
    /// The geometry that the solver moves (+0, and +32 for the globals)
    pub moving: Option<BondGeometry<'a>>,
    /// The fixed partner (+8)
    pub fixed: Option<BondGeometry<'a>>,
    /// A copy of the dimension data (+16)
    pub dimension: Option<DimensionData>,
    /// The order byte (+40). With 0, `DCM2_r_l_l_d` exchanges the two lines, and `DCM2_t_l_l_a` negates the
    /// value.
    pub order: bool,
    /// The root argument of the constructor with a root (+44)
    pub root_argument: i32,
    /// The third end, for the functions `*_three_ended` (+48)
    pub third: Option<BondGeometry<'a>>,
    /// The local root (+56): the root when the bond has no dimension data, or when [`Self::use_local_root`] is set
    pub local_root: i32,
    /// The value of the dimension (+64)
    pub value: f64,
    /// The value of `effective_value` (+72). `compute_from_one` copies it to +64 when [`Self::to_centre`] is clear.
    pub effective_value: f64,
    /// The solved value (+80)
    pub solved_value: f64,
    /// The result of `effective_value` (+88)
    pub value_valid: bool,
    /// The constraint type (+92)
    pub kind: ConstraintKind,
    /// The directed vector (+96)
    pub directed: Vec2,
    /// The half spaces of the two ends (+112, +116)
    pub half_spaces: [HalfSpace; 2],
    /// The sign of the value (+120): `false` when the value is less than −L
    pub positive: bool,
    /// The distance part (+121). A star loader writes d node slot 304.
    pub distance_part: bool,
    /// The angle part (+122). A star loader writes d node slot 303.
    pub angle_part: bool,
    /// Bit 0 of the dword +132: the constructor writes 3. The loader of a pattern d node (0x682e60) writes 0 for a
    /// d node whose first bond is on a closed circular pattern (+540 not 0). The root of a bond of a circular
    /// pattern then uses the `DCM2_r_oc_*` functions.
    pub open_pattern: bool,
    /// The count of constraints (+124): `n_constraints` of the d node
    pub n_constraints: i32,
    /// The minimum flag (+128): d node slot 122, `is_a_minimum`
    pub minimum: bool,
    /// The byte "to the centre" (+129)
    pub to_centre: bool,
    /// The byte that selects the local root (+130)
    pub use_local_root: bool,
    /// The circle root of chirality 0 (+136)
    pub circle_root: i32,
    /// The type of the geometry that moves (+140)
    pub moving_kind: GeometryKind,
    /// The alias of the geometry that moves (+144)
    pub moving_alias: GeometryKind,
    /// The type of the partner when the bond has no partner (+148)
    pub fixed_kind: GeometryKind,
    /// The alias of the partner when the bond has no partner (+152)
    pub fixed_alias: GeometryKind,
    /// The position when the bond has no geometry that moves (+160)
    pub stored_value: Vec2,
    /// The direction when the bond has no geometry that moves (+176)
    pub stored_direction: Vec2,
    /// The position when the bond has no partner (+192)
    pub stored_value_f: Vec2,
    /// The direction when the bond has no partner (+208)
    pub stored_direction_f: Vec2,
    /// The alignment state (+240)
    pub alignment: bool,
    /// An offset–offset bond (+241)
    pub offset_offset: bool,
    /// The byte +242: bit 0x40 of the dimension data of a symmetry star
    pub byte_242: bool,
    /// The type before `convert_from_midpoint` (+256)
    pub kind_before_midpoint: ConstraintKind,
    /// The globals of the geometry at +32
    pub globals: BondGlobals,
    /// The partner before `convert_from_midpoint` of a `MIDSTAR_END` bond (+248)
    pub partner_before_midpoint: Option<BondGeometry<'a>>,
    /// The dimension data of the MIDPOINT d node of a star bond (+264): `midstar_dimension_data` (slot 298)
    pub midstar_dimension: Option<DimensionData>,
    /// The multiplier of a bond of a pattern star: slot 22 of the `DCM2_patterned_dimension_data` (+16 of the bond),
    /// `pattern_multiplier(partner, geometry that moves)` (0x3801e0). The loader of a pattern d node writes it, and
    /// the other loaders write 0.
    pub pattern_multiplier: i32,
    /// The two multipliers of a bond of a 2D pattern star: slot 26 of the `DCM2_patt2d_dimension_data` (+16 of the
    /// bond), `patt2d_multipliers(partner, geometry that moves, &m1, &m2)` (0x380950). The loader of a 2D pattern
    /// star d node writes them, and the other loaders write 0.
    pub pattern_2d_multipliers: [i32; 2],
    /// The multiplier of the two ends of a pattern star bond whose pattern moves: slot 22 of the
    /// `DCM2_patterned_dimension_data` with `(partner +8, third end +48)`, which `DCM2_t_t_pp` (0x7b5ed0) and
    /// `DCM2_t_t_ll` (0x7b93c0) read. The loader of a pattern d node writes it, and the other loaders write 0. For a
    /// bond whose pattern moves, [`Self::pattern_multiplier`] is 0: the pair `(partner, pattern)` is not the pair of
    /// the d node.
    pub ends_multiplier: i32,
    /// The support relationships of the bond (+304, the count +312), in the order of the adds
    /// ([`Self::add_support_relationship`]). The constructors write an empty list.
    pub support: [Option<SupportEntry>; SUPPORT_CAPACITY],
    /// The key of the partner geometry of the bond (+8), for the test of [`Self::support_relationship`]: the
    /// original compares the pointer +8 of the other bond with the pointer +8 of the bond of an entry. The caller
    /// of [`Self::add_support_relationship`] writes the key (the slot of the partner g node), and the constructors
    /// write `None`.
    pub support_key: Option<u32>,
}

impl<'a> BondData<'a> {
    /// The values that all constructors write before their own values.
    fn base(
        moving: Option<BondGeometry<'a>>,
        fixed: Option<BondGeometry<'a>>,
        value: f64,
        globals: BondGlobals,
    ) -> Self {
        let (moving_kind, moving_alias) = moving.map_or((GeometryKind(0), GeometryKind(0)), |g| (g.kind, g.alias()));
        Self {
            moving,
            fixed,
            dimension: None,
            order: false,
            root_argument: 0,
            third: None,
            local_root: 0,
            value,
            effective_value: 0.0,
            solved_value: 0.0,
            value_valid: true,
            kind: ConstraintKind(0),
            directed: Vec2::ZERO,
            half_spaces: [HalfSpace::NotSpecified; 2],
            positive: true,
            distance_part: true,
            angle_part: true,
            open_pattern: true,
            n_constraints: 1,
            minimum: false,
            to_centre: true,
            use_local_root: false,
            circle_root: 0,
            moving_kind,
            moving_alias,
            fixed_kind: GeometryKind(0),
            fixed_alias: GeometryKind(0),
            stored_value: Vec2::ZERO,
            stored_direction: Vec2::ZERO,
            stored_value_f: Vec2::ZERO,
            stored_direction_f: Vec2::ZERO,
            alignment: false,
            offset_offset: false,
            byte_242: false,
            kind_before_midpoint: ConstraintKind(0),
            globals,
            partner_before_midpoint: None,
            midstar_dimension: None,
            pattern_multiplier: 0,
            pattern_2d_multipliers: [0, 0],
            ends_multiplier: 0,
            support: [None; SUPPORT_CAPACITY],
            support_key: None,
        }
    }

    /// Write the values that come from the dimension data: the tail of the three constructors.
    ///
    /// With dimension data and a geometry that moves: +92 is the type of the data, and +240 is the flag 0x10.
    /// With the flag 0x1000, +240 is the opposite of the flag 0x10 when only one of the two geometries has a
    /// radius. +120 becomes `false` if `−L > v`, only for DISTANCE (0) and DIRECTED_DISTANCE (43). With no
    /// dimension data, the sign test runs for each type, if the bond has a geometry that moves. Dimension data
    /// with no geometry that moves keeps +92 at 0 and does no test. A NaN value keeps +120 `true`.
    fn load_dimension(&mut self, dimension: Option<DimensionData>) {
        self.dimension = dimension;
        let test_sign = match (dimension, self.moving) {
            (Some(d), Some(g)) => {
                self.kind = d.kind;
                let f = d.flags;
                self.alignment = f & flags::MEASURED_SIDE != 0;
                if f & flags::RADIUS_INVERTS_ALIGNMENT != 0 {
                    let g_radius = g.type_bit() & RADIUS_TYPE_BITS != 0;
                    let f_radius = self.fixed.is_some_and(|f| f.type_bit() & RADIUS_TYPE_BITS != 0);
                    if g_radius != f_radius {
                        self.alignment = f & flags::MEASURED_SIDE == 0;
                    }
                }
                d.kind == ConstraintKind::DIRECTED_DISTANCE || d.kind == ConstraintKind::DISTANCE
            }
            (Some(_), None) => false,
            (None, g) => g.is_some(),
        };
        self.positive = true;
        if test_sign && -self.globals.linear > self.value {
            self.positive = false;
        }
    }

    /// Make an empty bond: `DCM2_bond_data()` (0x2bc810). O(1).
    ///
    /// The bond has no geometry, no partner, and no dimension data. The bytes +40 (the order), +88 (the result of
    /// `effective_value`), +120 thru +122, and +129 (to the centre) are 1, the count +124 is 1, and the dword +132 is
    /// 3. Each other field is 0.
    #[must_use]
    pub fn empty(globals: BondGlobals) -> Self {
        let mut bond = Self::base(None, None, 0.0, globals);
        bond.order = true;
        bond
    }

    /// Make a bond: `DCM2_bond_data(g, f, d, bool b, double v, DCM2_geometry *third)` (0x2bbcb0).
    ///
    /// `order` goes to +40, and `third` to +48. The other fields get the values of notes section 102.1.
    #[must_use]
    pub fn new(
        moving: Option<BondGeometry<'a>>,
        fixed: Option<BondGeometry<'a>>,
        dimension: Option<DimensionData>,
        order: bool,
        value: f64,
        third: Option<BondGeometry<'a>>,
        globals: BondGlobals,
    ) -> Self {
        let mut bond = Self::base(moving, fixed, value, globals);
        bond.order = order;
        bond.third = third;
        bond.load_dimension(dimension);
        bond
    }

    /// Make a bond from a dimension end with a root: `DCM2_bond_data(g, f, DCM2_dim_end *e, int root, double v)`
    /// (0x2bb550).
    ///
    /// `dimension` is the dimension data of the end (e +8), and `first_end` is `DCM2_dim_end::first_dim_end(e)`.
    /// The root goes to +44. The original also keeps e at +24.
    #[must_use]
    pub fn with_root(
        moving: Option<BondGeometry<'a>>,
        fixed: Option<BondGeometry<'a>>,
        dimension: Option<DimensionData>,
        first_end: bool,
        root: i32,
        value: f64,
        globals: BondGlobals,
    ) -> Self {
        let mut bond = Self::base(moving, fixed, value, globals);
        bond.order = first_end;
        bond.root_argument = root;
        bond.load_dimension(dimension);
        bond
    }

    /// Make a bond from a dimension end with two half spaces: `DCM2_bond_data(g, f, DCM2_dim_end *e,
    /// DCM_half_space h1, DCM_half_space h2, double v)` (0x2bba30).
    ///
    /// The arguments are as for [`Self::with_root`]. The two half spaces go to +112 and +116.
    #[must_use]
    pub fn with_half_spaces(
        moving: Option<BondGeometry<'a>>,
        fixed: Option<BondGeometry<'a>>,
        dimension: Option<DimensionData>,
        first_end: bool,
        half_spaces: [HalfSpace; 2],
        value: f64,
        globals: BondGlobals,
    ) -> Self {
        let mut bond = Self::base(moving, fixed, value, globals);
        bond.order = first_end;
        bond.half_spaces = half_spaces;
        bond.load_dimension(dimension);
        bond
    }

    /// The view of the reads of the geometry.
    #[must_use]
    pub const fn view(&self) -> &ViewContext {
        &self.globals.view
    }

    /// The geometry that moves.
    ///
    /// # Panics
    ///
    /// If the bond has no geometry that moves. The original reads a null pointer there.
    #[must_use]
    pub fn moving(&self) -> &BondGeometry<'a> {
        self.moving
            .as_ref()
            .expect("the bond has no geometry that moves (+0 is null)")
    }

    /// The fixed partner.
    ///
    /// # Panics
    ///
    /// If the bond has no partner. The original reads a null pointer there.
    #[must_use]
    pub fn fixed(&self) -> &BondGeometry<'a> {
        self.fixed.as_ref().expect("the bond has no partner (+8 is null)")
    }

    /// Return `true` for an angle: `DCM2_bond_data::angle` (0x2be390).
    ///
    /// ANGLE (1), PARALLEL (4), and PERPENDICULAR (5) give `true`. Other types give `+122 AND NOT +121`.
    #[must_use]
    pub fn angle(&self) -> bool {
        matches!(self.kind.0, 1 | 4 | 5) || (self.angle_part && !self.distance_part)
    }

    /// The effective type of the bond: `DCM2_bond_data::effective_type` (0x2be4a0).
    #[must_use]
    pub const fn effective_type(&self) -> ConstraintKind {
        effective_type(self.kind)
    }

    /// The alias of the partner: `DCM2_bond_data::gm_alias_f` (0x2be8b0). Slot 3 of the partner, or +152 when the
    /// bond has no partner.
    #[must_use]
    pub fn gm_alias_f(&self) -> GeometryKind {
        self.fixed.map_or(self.fixed_alias, |f| f.alias())
    }

    /// The type of the partner: `DCM2_bond_data::gm_type_f` (0x2beaf0). The partner +24, or +148 when the bond
    /// has no partner.
    #[must_use]
    pub fn gm_type_f(&self) -> GeometryKind {
        self.fixed.map_or(self.fixed_kind, |f| f.kind)
    }

    /// The alias of the geometry that moves, for the dispatch: `DCM2_bond_data::gm_dimensioned_to_alias`
    /// (0x2be5f0).
    ///
    /// The result is +144, but 0 (a point) when all these are true: +129 is set, the type is not 1, 4, or 5,
    /// not (+122 = 1 and +121 = 0), and the geometry that moves is an ellipse (type 3).
    ///
    /// # Panics
    ///
    /// If the last test runs and the bond has no geometry that moves.
    #[must_use]
    pub fn gm_dimensioned_to_alias(&self) -> GeometryKind {
        if !self.to_centre || matches!(self.kind.0, 1 | 4 | 5) || (self.angle_part && !self.distance_part) {
            return self.moving_alias;
        }
        if self.moving().kind == GeometryKind::ELLIPSE {
            GeometryKind::POINT
        } else {
            self.moving_alias
        }
    }

    /// Convert a midpoint bond: `DCM2_bond_data::convert_from_midpoint` (0x2be910).
    ///
    /// The type goes to +256 first, for all types. Then:
    ///
    /// - `MIDSTAR_END` (47): the type becomes 0 (DISTANCE), the partner goes to +248, and the third end (+48), which
    ///   is the centre g3, becomes the partner. +48 becomes null.
    /// - `MIDSTAR_CEN` (48): [`super::midstar::make_midstar_axis`] makes the axis of the partner (+8) and the third
    ///   end, with root 1 of the dimension data at +264. The axis becomes the partner (and +232, which owns it), the
    ///   type becomes 6 (COINCIDENT), the value (+64) becomes 0.0, and +48 becomes null.
    /// - Other types do not change.
    ///
    /// # Panics
    ///
    /// For `MIDSTAR_CEN`, if the bond has no partner, no third end, or no data at +264, and for the panics of
    /// [`super::midstar::make_midstar_axis`].
    pub fn convert_from_midpoint(&mut self) {
        self.kind_before_midpoint = self.kind;
        match self.kind.0 {
            47 => {
                self.kind = ConstraintKind(0);
                self.partner_before_midpoint = self.fixed;
                self.fixed = self.third.take();
            }
            48 => {
                let data = self.midstar_dimension.expect("a MIDSTAR_CEN bond has the data at +264");
                let third = self.third.take().expect("a MIDSTAR_CEN bond has the third end at +48");
                let axis = super::midstar::make_midstar_axis(self.fixed(), &third, data.root(1), &self.globals.view);
                self.fixed = Some(axis);
                self.kind = ConstraintKind::COINCIDENT;
                self.value = 0.0;
            }
            _ => {}
        }
    }

    /// The class of the bond in the two-bond tables: `DCM2_bond_data::classify_type` (0x2be3c0).
    ///
    /// The class of the effective type: 0 → 0 (9 if +128 is set), 1 → 1, 2 → 4, 40 → 2, 41 → 3, 42 → 6 if the
    /// geometry that moves has the type 16 or 17 (else 5), 47 → 11, 48 → 10, 64 → 7, 65 → 8, 66 → 12, and 13
    /// for all other types.
    ///
    /// # Panics
    ///
    /// For the effective type 42, if the bond has no geometry that moves.
    #[must_use]
    pub fn classify_type(&self) -> i32 {
        match self.effective_type().0 {
            0 => {
                if self.minimum {
                    9
                } else {
                    0
                }
            }
            1 => 1,
            2 => 4,
            40 => 2,
            41 => 3,
            42 => {
                let kind = self.moving().kind;
                if kind == GeometryKind::LINEAR_PATTERN || kind == GeometryKind::CIRCULAR_PATTERN {
                    6
                } else {
                    5
                }
            }
            47 => 11,
            48 => 10,
            64 => 7,
            65 => 8,
            66 => 12,
            _ => 13,
        }
    }

    /// Return `true` if the application specified an alignment: `DCM2_bond_data::alignment_specified` (0x2be100).
    /// The flag 0x40 of the dimension data. A bond with no dimension data gives `false`.
    #[must_use]
    pub fn alignment_specified(&self) -> bool {
        self.dimension
            .is_some_and(|d| d.flags & flags::ALIGNMENT_SPECIFIED != 0)
    }

    /// Return `true` if the alignment is locked: the test `*(char *)(d + 120) < 0` of the original, that is the
    /// flag 0x80 of the dimension data.
    ///
    /// # Panics
    ///
    /// If the bond has no dimension data. The original reads a null pointer there.
    #[must_use]
    pub fn alignment_locked(&self) -> bool {
        self.dimension
            .expect("the bond has no dimension data (+16 is null)")
            .flags
            & flags::ALIGNMENT_LOCKED
            != 0
    }

    /// The signed target of a distance to a side: the first step of `DCM2_t_p_l` (0xb21b20), `t_ll_pp`
    /// (0xb22580), and `t_ll_pp_translate` (0xb1e370).
    ///
    /// With a specified alignment, `−|v|` when the alignment byte (+240) is set, and `|v|` when it is clear. Else
    /// v for the kept root 1, and −v for the other roots.
    #[must_use]
    pub fn side_value(&self) -> f64 {
        if self.alignment_specified() {
            let magnitude = self.value.abs();
            if self.alignment { -magnitude } else { magnitude }
        } else if self.kept_root() != 1 {
            -self.value
        } else {
            self.value
        }
    }

    /// Return the bond with the two geometries exchanged: `DCM2_bond_data::swapped()` (0x2bd7f0).
    ///
    /// The partner becomes the geometry that moves, and the globals come from it. The two stored values and
    /// the two half spaces exchange, and the order byte (+40) inverts. The bond keeps the type, the dimension
    /// data, the value, the roots, and the bytes +88, +120 thru +122, +128, +130, +136, +240, and +241. The
    /// count (+124) is 1, the byte +129 is 1, the third end is null, and +72 is 0.0.
    #[must_use]
    pub fn swapped(&self) -> Self {
        let mut s = Self::base(self.fixed, self.moving, self.value, self.globals);
        s.stored_value = if self.fixed.is_none() {
            self.stored_value_f
        } else {
            Vec2::ZERO
        };
        s.stored_direction = if self.fixed.is_none() {
            self.stored_direction_f
        } else {
            Vec2::ZERO
        };
        s.stored_value_f = if self.moving.is_none() {
            self.stored_value
        } else {
            Vec2::ZERO
        };
        s.stored_direction_f = if self.moving.is_none() {
            self.stored_direction
        } else {
            Vec2::ZERO
        };
        if self.fixed.is_none() {
            s.moving_kind = self.fixed_kind;
            s.moving_alias = self.fixed_alias;
        }
        s.kind = self.kind;
        s.dimension = self.dimension;
        s.order = !self.order;
        s.half_spaces = [self.half_spaces[1], self.half_spaces[0]];
        s.root_argument = self.root_argument;
        s.local_root = self.local_root;
        s.solved_value = self.solved_value;
        s.directed = self.directed;
        s.distance_part = self.distance_part;
        s.angle_part = self.angle_part;
        s.alignment = self.alignment;
        s.offset_offset = self.offset_offset;
        s.use_local_root = self.use_local_root;
        s.value_valid = self.value_valid;
        s.positive = self.positive;
        s.minimum = self.minimum;
        s.circle_root = self.circle_root;
        s.kind_before_midpoint = self.kind_before_midpoint;
        s
    }

    /// Return `true` if the geometry that moves has a radius: the test `*(g + 28) & 0x404` of the original.
    ///
    /// # Panics
    ///
    /// If the bond has no geometry that moves.
    #[must_use]
    pub fn moving_has_radius(&self) -> bool {
        self.moving().type_bit() & RADIUS_TYPE_BITS != 0
    }

    /// Return `true` if the partner has a radius: `DCM2_bond_data::f_a_circle` (0x2beb10). No partner gives
    /// `false`.
    #[must_use]
    pub fn f_a_circle(&self) -> bool {
        self.fixed.is_some_and(|f| f.type_bit() & RADIUS_TYPE_BITS != 0)
    }

    /// The position of the geometry that moves: `DCM2_bond_data::gm_value` (0x2be4b0).
    ///
    /// `value(true)` (slot 169) if the type bit has a bit of 0xF847F, else the stored value (+160).
    #[must_use]
    pub fn gm_value(&self) -> Vec2 {
        match &self.moving {
            Some(g) if g.type_bit() & POSITION_TYPE_BITS != 0 => g.value(self.view()),
            _ => self.stored_value,
        }
    }

    /// The direction of the geometry that moves: `DCM2_bond_data::gm_direction` (0x2be500).
    ///
    /// `direction(true, true)` (slot 172), or the stored direction (+176) when the bond has no geometry that
    /// moves.
    #[must_use]
    pub fn gm_direction(&self) -> Vec2 {
        self.moving
            .as_ref()
            .map_or(self.stored_direction, |g| g.direction(self.view()))
    }

    /// The position of the partner: `DCM2_bond_data::gm_value_f` (0x2be550). As [`Self::gm_value`], with +192.
    #[must_use]
    pub fn gm_value_f(&self) -> Vec2 {
        match &self.fixed {
            Some(f) if f.type_bit() & POSITION_TYPE_BITS != 0 => f.value(self.view()),
            _ => self.stored_value_f,
        }
    }

    /// The direction of the partner: `DCM2_bond_data::gm_direction_f` (0x2be5a0). As [`Self::gm_direction`], with
    /// +208.
    #[must_use]
    pub fn gm_direction_f(&self) -> Vec2 {
        self.fixed
            .as_ref()
            .map_or(self.stored_direction_f, |f| f.direction(self.view()))
    }

    /// `DCM2_bond_data::identical_geom(other)` (0x2bdd60): `true` if the two bonds move the same geometry. O(1).
    ///
    /// - With a geometry that moves (+0), the original compares its pointer with the pointer of `other`. The port
    ///   compares the identities of the two geometries of the system ([`BondGeometry::identity`]). A geometry with
    ///   no identity is a copy that a construction makes for one bond (for example the two `DCM2_copy_geometry`
    ///   objects of `DCM2_rigid_set_g_g_compute`, 0x2fad50, one for each bond): it is not identical to a different
    ///   bond.
    /// - Else, for the type +140 of 0 (a point): the positions (`gm_value`) of the two bonds are the same (the length
    ///   of the difference is exactly 0.0).
    /// - For the type +140 of 1 (a line): the positions and then the directions (`gm_direction`) are the same.
    /// - Each other type gives `false`.
    #[must_use]
    pub fn identical_geom(&self, other: &Self) -> bool {
        if let Some(own) = &self.moving {
            return own.identity.is_some() && other.moving.as_ref().is_some_and(|g| g.identity == own.identity);
        }
        // The original reads `other` first, then this bond: a geometry with no cache logs its reads in that order.
        let same_value = || {
            let theirs = other.gm_value();
            (self.gm_value() - theirs).length() == 0.0
        };
        match self.moving_kind.0 {
            0 => same_value(),
            1 => {
                same_value() && {
                    let theirs = other.gm_direction();
                    (self.gm_direction() - theirs).length() == 0.0
                }
            }
            _ => false,
        }
    }

    /// The radius of the geometry that moves: slot 54 with `true`.
    ///
    /// # Panics
    ///
    /// If the bond has no geometry that moves, or if it is not a circle.
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.moving().radius(self.view())
    }

    /// The radius of the partner: slot 54 with `true`.
    ///
    /// # Panics
    ///
    /// If the bond has no partner, or if it is not a circle.
    #[must_use]
    pub fn radius_f(&self) -> f64 {
        self.fixed().radius(self.view())
    }

    /// The dimension point of the geometry that moves: `DCM2_bond_data::dimension_point` (0x2bdc60).
    ///
    /// A bond with no dimension data gives [`Self::gm_value`]. A bond with dimension data asks its dimension end (+24,
    /// the end [`Self::order`]): `DCM2_dim_end::dm_dimension_point(g)` (0x3906a0) makes a stack help point of the
    /// geometry that moves, writes it with `dm_help_point` (0x38c340), and gives `vector(true)`. An end with no help
    /// object gives `value(true)` of the geometry, plus the zero slot vector of the state, and an end with a help
    /// vector gives the help vector on the geometry ([`super::ellipse::dim_end_help_point`]).
    ///
    /// # Panics
    ///
    /// For an end with a help parameter, and for the panics of [`super::ellipse::dim_end_help_point`].
    #[must_use]
    pub fn dimension_point(&self) -> Vec2 {
        match &self.dimension {
            None => self.gm_value(),
            Some(d) => super::ellipse::dim_end_help_point(d, self.order, self.moving(), &self.globals)
                .vector(self.view().state, true),
        }
    }

    /// The dimension point of the partner: `DCM2_bond_data::dimension_point_f` (0x2bdcd0). As
    /// [`Self::dimension_point`], with [`Self::gm_value_f`], and with the other end of the dimension data
    /// (`other_dim_end`) on the partner.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::dimension_point`].
    #[must_use]
    pub fn dimension_point_f(&self) -> Vec2 {
        match &self.dimension {
            None => self.gm_value_f(),
            Some(d) => super::ellipse::dim_end_help_point(d, !self.order, self.fixed(), &self.globals)
                .vector(self.view().state, true),
        }
    }

    /// The root that the constructions read: root 1 (+104) of the dimension data, or the local root (+56) when the
    /// bond has no dimension data.
    ///
    /// `DCM2_t_p_l`, `DCM2_t_l_p`, and `DCM2_t_1d_1a` read the root in this form. They do not test +130.
    #[must_use]
    pub fn kept_root(&self) -> i32 {
        self.dimension.map_or(self.local_root, |d| d.root(1))
    }

    /// Set the root: `DCM2_bond_data::set_root(int)` (0x2bea40).
    ///
    /// With +130 set, or with no dimension data, the root goes to +56. Else `DCM2_dimension_data::set_root(r,
    /// g2 byte +138, chirality 0)` writes the two roots of the dimension data.
    pub fn set_root(&mut self, root: i32) {
        let root_writes = self.globals.root_writes;
        match &mut self.dimension {
            Some(d) if !self.use_local_root => d.set_root(root, root_writes, 0),
            _ => self.local_root = root,
        }
    }

    /// Write the measured side to the dimension data and to the alignment byte:
    /// `DCM2_bond_data::set_alignment_on_dim_data(bool measured, bool force)` (0x2be020).
    ///
    /// A bond with no dimension data does not change. Without `force`, the values do not change when the alignment
    /// is not specified (0x40). When the alignment is locked (0x80) and `force` is clear, the flag 0x10 does not change,
    /// but the byte +240 gets its value. In the other cases the flag 0x10 and the byte +240 get `measured`. Then,
    /// with the flag 0x1000, the byte +240 gets the opposite value when only one of the two geometries has a
    /// radius.
    ///
    /// # Panics
    ///
    /// With the flag 0x1000, if the bond has no geometry that moves.
    pub fn set_alignment_on_dim_data(&mut self, measured: bool, force: bool) {
        let Some(d) = self.dimension.as_mut() else {
            return;
        };
        let f = d.flags;
        if !force && f & flags::ALIGNMENT_SPECIFIED == 0 {
            return;
        }
        let side = if !force && f & flags::ALIGNMENT_LOCKED != 0 {
            f & flags::MEASURED_SIDE != 0
        } else {
            measured
        };
        let f = if side {
            f | flags::MEASURED_SIDE
        } else {
            f & !flags::MEASURED_SIDE
        };
        d.flags = f;
        self.alignment = side;
        if f & flags::RADIUS_INVERTS_ALIGNMENT != 0 {
            let f_radius = self.f_a_circle();
            if self.moving_has_radius() != f_radius {
                self.alignment = !side;
            }
        }
    }

    /// Load a new geometry that moves: `DCM2_bond_data::load_geom(DCM2_geometry *g, bool keep)` (0x2be640).
    ///
    /// The geometry goes to +0 and +32. Without `keep`, +140 and +144 get the type and the alias of `g`, and a
    /// geometry with no position (no bit of 0xF847F) sets the stored value (+160) to (0, 0).
    pub fn load_geom(&mut self, g: BondGeometry<'a>, keep: bool) {
        self.moving = Some(g);
        if !keep {
            self.moving_kind = g.kind;
            self.moving_alias = g.alias();
            if g.type_bit() & POSITION_TYPE_BITS == 0 {
                self.stored_value = Vec2::ZERO;
            }
        }
    }

    /// Load the direction of the geometry that moves: `DCM2_bond_data::load_gm_direction(d)` (0x2be850). O(1).
    ///
    /// +0 becomes null, thus the bond has no geometry that moves, and the stored direction (+176) gets `d`.
    pub fn load_gm_direction(&mut self, d: Vec2) {
        self.moving = None;
        self.stored_direction = d;
    }

    /// Load the position of the geometry that moves: `DCM2_bond_data::load_gm_value(v, g)` (0x2be830). O(1).
    ///
    /// +0 becomes null and the stored value (+160) gets `v`. The original also writes the geometry `g` into +32,
    /// which the port does not keep.
    pub fn load_gm_value(&mut self, v: Vec2) {
        self.moving = None;
        self.stored_value = v;
    }

    /// Load a new partner: `DCM2_bond_data::load_geom_f(DCM2_geometry *f)` (0x2be8d0).
    ///
    /// The geometry goes to +8. A geometry with no position (no bit of 0xF847F) sets the stored value of the
    /// partner (+192) to (0, 0).
    pub fn load_geom_f(&mut self, f: BondGeometry<'a>) {
        self.fixed = Some(f);
        if f.type_bit() & POSITION_TYPE_BITS == 0 {
            self.stored_value_f = Vec2::ZERO;
        }
    }

    /// Return `true` if the list of the support relationships of this bond has an entry for `other` with the type
    /// `kind`: `DCM2_bond_data::support_relationship(other, kind, null)` (0x2beff0). O(n) in the entries.
    ///
    /// The original keeps the list at +304 (the entries) and +312 (the count). An entry is for `other` if its bond is
    /// `other`, or if the partner geometry (+8) of its bond is the partner geometry of `other`. The solver holds
    /// copies of the bonds of its caller, thus only the second test can be true there. The port compares the keys
    /// of the partner geometries ([`Self::support_key`]). A bond with no key has no entry.
    ///
    /// Only `add_support_relationship` (0x2bed50, 0x2bee90) adds an entry: in the s index of a node,
    /// `DCM2_g_node::add_support_relationships` (0x904cf0) with the g2 globals byte +8 (correct s indices).
    /// `DCM2_variable_circle_set_g_g_g_root` (0x9474c0) also adds entries: the port keeps them in
    /// [`super::dispatch::GeometrySolver::support_relationships`], and no caller of this function sees that list.
    #[must_use]
    pub fn support_relationship(&self, other: &Self, kind: ConstraintKind) -> bool {
        self.support_relationship_value(other, kind).is_some()
    }

    /// The value (+16) of the first entry of [`Self::support_relationship`]: `support_relationship(other, kind, R)`
    /// (0x2beff0) copies the entry into R. `None` if the list has no such entry. O(n) in the entries.
    #[must_use]
    pub fn support_relationship_value(&self, other: &Self, kind: ConstraintKind) -> Option<f64> {
        let key = other.support_key?;
        self.support
            .iter()
            .flatten()
            .find(|e| e.other == key && e.kind == kind)
            .map(|e| e.value)
    }

    /// `DCM2_bond_data::add_support_relationship(other, kind, value)` (0x2bed50 with the value 0.0, and 0x2bee90): an
    /// entry for the bond with the key `other` goes onto the list. O(1).
    ///
    /// # Panics
    ///
    /// If the list has [`SUPPORT_CAPACITY`] entries.
    pub fn add_support_relationship(&mut self, other: u32, kind: ConstraintKind, value: f64) {
        let free = self
            .support
            .iter_mut()
            .find(|e| e.is_none())
            .expect("a bond has four support relationships or less");
        *free = Some(SupportEntry { other, kind, value });
    }

    /// The bond with no borrow of a spline curve: [`BondGeometry::detached`] of each geometry. O(1).
    ///
    /// A caller that changes its system while it keeps the bond uses this form. The other fields do not change.
    ///
    /// # Panics
    ///
    /// If a geometry of the bond is a spline: `function` (at `address`) of a spline comes with task `task`.
    #[must_use]
    pub fn detached(self, function: &str, address: u32, task: &str) -> BondData<'static> {
        let detach = |g: Option<BondGeometry<'a>>| g.map(|g| g.detached(function, address, task));
        BondData {
            moving: detach(self.moving),
            fixed: detach(self.fixed),
            dimension: self.dimension,
            order: self.order,
            root_argument: self.root_argument,
            third: detach(self.third),
            local_root: self.local_root,
            value: self.value,
            effective_value: self.effective_value,
            solved_value: self.solved_value,
            value_valid: self.value_valid,
            kind: self.kind,
            directed: self.directed,
            half_spaces: self.half_spaces,
            positive: self.positive,
            distance_part: self.distance_part,
            angle_part: self.angle_part,
            open_pattern: self.open_pattern,
            n_constraints: self.n_constraints,
            minimum: self.minimum,
            to_centre: self.to_centre,
            use_local_root: self.use_local_root,
            circle_root: self.circle_root,
            moving_kind: self.moving_kind,
            moving_alias: self.moving_alias,
            fixed_kind: self.fixed_kind,
            fixed_alias: self.fixed_alias,
            stored_value: self.stored_value,
            stored_direction: self.stored_direction,
            stored_value_f: self.stored_value_f,
            stored_direction_f: self.stored_direction_f,
            alignment: self.alignment,
            offset_offset: self.offset_offset,
            byte_242: self.byte_242,
            kind_before_midpoint: self.kind_before_midpoint,
            globals: self.globals,
            partner_before_midpoint: detach(self.partner_before_midpoint),
            midstar_dimension: self.midstar_dimension,
            pattern_multiplier: self.pattern_multiplier,
            pattern_2d_multipliers: self.pattern_2d_multipliers,
            ends_multiplier: self.ends_multiplier,
            support: self.support,
            support_key: self.support_key,
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::model::view::ApplyState;

    /// The globals of the tests: the defaults of the manager (L = 1e-8, A = 1e-11), state 4, and root writes.
    pub(crate) fn globals() -> BondGlobals {
        BondGlobals {
            linear: 1.0e-8,
            angular: 1.0e-11,
            epsilon: 10.0 * f64::EPSILON,
            accuracy: 4.440_892_098_500_626_7e-13,
            best_code: false,
            root_writes: true,
            view: ViewContext {
                state: ApplyState(4),
                angular: 1.0e-11,
                epsilon: 10.0 * f64::EPSILON,
                renorm: false,
            },
            correct_s_indices: false,
            minimize_help_parameter_change: false,
            circle_help_points: true,
            prepare_undone: false,
        }
    }

    /// `DCM2_bond_data()` (0x2bc810): the bytes +40, +88, +120 thru +122, and +129 are 1, the count +124 is 1, bit 0
    /// of +132 is 1, and the other fields are 0.
    #[test]
    fn the_empty_bond_has_the_fields_of_the_default_constructor() {
        let b = BondData::empty(globals());
        assert!(b.moving.is_none() && b.fixed.is_none() && b.dimension.is_none());
        assert!(b.order && b.value_valid && b.positive && b.distance_part && b.angle_part && b.to_centre);
        assert!(!b.minimum && !b.use_local_root && !b.alignment && !b.offset_offset);
        assert_eq!(
            (b.n_constraints, b.root_argument, b.local_root, b.circle_root),
            (1, 0, 0, 0)
        );
        assert!(b.open_pattern);
        assert_eq!(
            (b.kind, b.value.to_bits(), b.effective_value.to_bits()),
            (ConstraintKind(0), 0, 0)
        );
    }

    /// A point with identity transforms.
    pub(crate) fn point(x: f64, y: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::POINT,
            GeometryValue::Point {
                position: Vec2::new(x, y),
            },
        )
    }

    /// A line with identity transforms.
    pub(crate) fn line(p: (f64, f64), d: (f64, f64)) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(p.0, p.1),
                direction: Vec2::new(d.0, d.1),
            },
        )
    }

    /// A circle with identity transforms.
    pub(crate) fn circle(x: f64, y: f64, r: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: Vec2::new(x, y),
                radius: r,
            },
        )
    }

    /// The dimension data of a constraint.
    pub(crate) fn data(kind: ConstraintKind, value: f64) -> DimensionData {
        DimensionData::new(kind, true, value, 0, None, None)
    }

    #[test]
    fn the_constructor_writes_the_values_of_the_notes() {
        let b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(data(ConstraintKind::DISTANCE, 2.0)),
            true,
            2.0,
            None,
            globals(),
        );
        assert_eq!(b.kind, ConstraintKind::DISTANCE);
        assert!(b.positive && b.distance_part && b.angle_part && b.to_centre && b.value_valid);
        assert!(!b.minimum && !b.use_local_root && !b.alignment && !b.offset_offset);
        assert_eq!((b.n_constraints, b.local_root, b.circle_root), (1, 0, 0));
        assert_eq!(
            (b.moving_kind, b.moving_alias),
            (GeometryKind::POINT, GeometryKind::POINT)
        );
        assert_eq!(
            (b.gm_alias_f(), b.gm_type_f()),
            (GeometryKind::LINE, GeometryKind::LINE)
        );
    }

    #[test]
    fn the_sign_byte_tests_only_distances_and_directed_distances() {
        let make = |kind, v| {
            BondData::new(
                Some(point(0.0, 0.0)),
                Some(point(1.0, 0.0)),
                Some(data(kind, v)),
                true,
                v,
                None,
                globals(),
            )
        };
        assert!(!make(ConstraintKind::DISTANCE, -1.0).positive);
        assert!(!make(ConstraintKind::DIRECTED_DISTANCE, -1.0).positive);
        assert!(make(ConstraintKind::ANGLE, -1.0).positive);
        // −L > v is strict: −L itself and NaN keep the byte.
        assert!(make(ConstraintKind::DISTANCE, -1.0e-8).positive);
        assert!(make(ConstraintKind::DISTANCE, f64::NAN).positive);
        // With no dimension data, the test runs for each bond with a geometry that moves.
        let bare = BondData::new(Some(point(0.0, 0.0)), None, None, false, -1.0, None, globals());
        assert!(!bare.positive);
        let empty = BondData::new(None, None, None, false, -1.0, None, globals());
        assert!(empty.positive);
    }

    /// From reading `identical_geom` (0x2bdd60): two bonds of one geometry of the system are identical, two copies
    /// with no identity are not, and with no geometry that moves the positions of two points decide.
    #[test]
    fn identical_geom_compares_the_geometries_that_move() {
        let of = |identity: Option<usize>, x: f64| BondGeometry {
            identity,
            ..point(x, 0.0)
        };
        let bond = |g: Option<BondGeometry<'static>>| BondData::new(g, None, None, false, -1.0, None, globals());
        assert!(bond(Some(of(Some(3), 0.0))).identical_geom(&bond(Some(of(Some(3), 1.0)))));
        assert!(!bond(Some(of(Some(3), 0.0))).identical_geom(&bond(Some(of(Some(4), 0.0)))));
        assert!(!bond(Some(of(None, 0.0))).identical_geom(&bond(Some(of(None, 0.0)))));
        let mut a = bond(None);
        a.moving_kind = GeometryKind::POINT;
        let mut b = a;
        assert!(a.identical_geom(&b), "two stored positions (0, 0)");
        b.load_gm_value(Vec2::new(0.5, 0.0));
        assert!(!a.identical_geom(&b));
        a.moving_kind = GeometryKind(2);
        assert!(
            !a.identical_geom(&a),
            "a circle with no geometry that moves is not identical"
        );
    }

    #[test]
    fn the_alignment_byte_inverts_for_one_radius() {
        let mut d = data(ConstraintKind::DISTANCE, 1.0);
        d.flags |= flags::MEASURED_SIDE;
        let b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(circle(1.0, 0.0, 1.0)),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        );
        assert!(b.alignment);
        d.flags |= flags::RADIUS_INVERTS_ALIGNMENT;
        let b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(circle(1.0, 0.0, 1.0)),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        );
        assert!(!b.alignment);
        let b = BondData::new(
            Some(circle(0.0, 0.0, 1.0)),
            Some(circle(1.0, 0.0, 1.0)),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        );
        assert!(b.alignment);
    }

    #[test]
    fn the_two_end_constructors() {
        let d = data(ConstraintKind::DISTANCE, 1.0);
        let b = BondData::with_root(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            true,
            7,
            1.0,
            globals(),
        );
        assert_eq!((b.root_argument, b.order, b.third), (7, true, None));
        let h = [HalfSpace::Right, HalfSpace::Left];
        let b = BondData::with_half_spaces(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            false,
            h,
            1.0,
            globals(),
        );
        assert_eq!((b.half_spaces, b.order, b.root_argument), (h, false, 0));
    }

    #[test]
    fn angle_and_alias() {
        let mut b = BondData::new(
            Some(line((0.0, 0.0), (1.0, 0.0))),
            None,
            None,
            true,
            0.0,
            None,
            globals(),
        );
        for (kind, expected) in [(0, false), (1, true), (4, true), (5, true), (6, false)] {
            b.kind = ConstraintKind(kind);
            assert_eq!(b.angle(), expected, "type {kind}");
        }
        b.kind = ConstraintKind(40);
        b.distance_part = false;
        assert!(b.angle());
        // No partner: the stored alias and type.
        b.fixed_alias = GeometryKind(16);
        b.fixed_kind = GeometryKind(16);
        assert_eq!((b.gm_alias_f(), b.gm_type_f()), (GeometryKind(16), GeometryKind(16)));
    }

    #[test]
    fn an_ellipse_to_its_centre_counts_as_a_point() {
        let ellipse = BondGeometry::new(GeometryKind::ELLIPSE, GeometryValue::Point { position: Vec2::ZERO });
        let mut b = BondData::new(Some(ellipse), None, None, true, 0.0, None, globals());
        assert_eq!(b.gm_dimensioned_to_alias(), GeometryKind::POINT);
        b.to_centre = false;
        assert_eq!(b.gm_dimensioned_to_alias(), GeometryKind::ELLIPSE);
        b.to_centre = true;
        b.kind = ConstraintKind::PARALLEL;
        assert_eq!(b.gm_dimensioned_to_alias(), GeometryKind::ELLIPSE);
    }

    #[test]
    fn the_classes_of_classify_type() {
        let mut b = BondData::new(Some(point(0.0, 0.0)), None, None, true, 0.0, None, globals());
        let expected = [
            (0, 0),
            (1, 1),
            (2, 4),
            (4, 1),
            (5, 1),
            (6, 0),
            (7, 0),
            (18, 0),
            (40, 2),
            (41, 3),
            (42, 5),
            (43, 13),
            (47, 11),
            (48, 10),
            (64, 7),
            (65, 8),
            (66, 12),
            (3, 13),
        ];
        for (kind, class) in expected {
            b.kind = ConstraintKind(kind);
            assert_eq!(b.classify_type(), class, "type {kind}");
        }
        b.kind = ConstraintKind::DISTANCE;
        b.minimum = true;
        assert_eq!(b.classify_type(), 9);
        b.kind = ConstraintKind(42);
        b.moving = Some(BondGeometry::new(
            GeometryKind::LINEAR_PATTERN,
            GeometryValue::Point { position: Vec2::ZERO },
        ));
        assert_eq!(b.classify_type(), 6);
    }

    #[test]
    fn convert_from_midpoint_keeps_the_type() {
        let mut b = BondData::new(Some(point(0.0, 0.0)), None, None, true, 0.0, None, globals());
        b.kind = ConstraintKind::ANGLE;
        b.convert_from_midpoint();
        assert_eq!(
            (b.kind, b.kind_before_midpoint),
            (ConstraintKind::ANGLE, ConstraintKind::ANGLE)
        );
    }

    #[test]
    fn convert_from_midpoint_makes_a_distance_to_the_centre_and_a_coincidence_with_the_axis() {
        let (g1, g2, g3) = (point(0.0, 0.0), point(4.0, 0.0), point(2.0, 3.0));
        let mut end = BondData::new(Some(g1), Some(g2), None, true, 2.5, Some(g3), globals());
        end.kind = ConstraintKind::MIDSTAR_END;
        end.convert_from_midpoint();
        assert_eq!(
            (end.kind, end.kind_before_midpoint),
            (ConstraintKind::DISTANCE, ConstraintKind::MIDSTAR_END)
        );
        assert_eq!(
            (end.fixed, end.third, end.partner_before_midpoint),
            (Some(g3), None, Some(g2))
        );
        let mut centre = BondData::new(Some(g3), Some(g1), None, true, 2.5, Some(g2), globals());
        centre.kind = ConstraintKind::MIDSTAR_CEN;
        centre.midstar_dimension = Some(data(ConstraintKind::MIDPOINT, 0.0));
        centre.convert_from_midpoint();
        assert_eq!(
            (centre.kind, centre.value, centre.third),
            (ConstraintKind::COINCIDENT, 0.0, None)
        );
        let axis = centre.fixed.expect("the axis is the partner");
        assert_eq!(
            axis.value,
            crate::model::geometry::GeometryValue::Line {
                point: Vec2::new(2.0, 0.0),
                direction: Vec2::new(0.0, -1.0),
            }
        );
    }

    #[test]
    fn set_root_writes_the_dimension_data_or_the_local_root() {
        let d = data(ConstraintKind::DISTANCE, 1.0);
        let mut b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        );
        b.set_root(2);
        assert_eq!(
            (b.dimension.map(|d| d.roots), b.local_root, b.kept_root()),
            (Some([2, 2]), 0, 2)
        );
        b.use_local_root = true;
        b.set_root(1);
        assert_eq!((b.dimension.map(|d| d.roots), b.local_root), (Some([2, 2]), 1));
        // The construction reads the dimension data, also with +130.
        assert_eq!(b.kept_root(), 2);
        // The g2 byte +138 off: the dimension data does not change.
        let mut b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            true,
            1.0,
            None,
            globals(),
        );
        b.globals.root_writes = false;
        b.set_root(2);
        assert_eq!(b.dimension.map(|d| d.roots), Some([0, 0]));
        let mut bare = BondData::new(Some(point(0.0, 0.0)), None, None, true, 1.0, None, globals());
        bare.set_root(2);
        assert_eq!((bare.local_root, bare.kept_root()), (2, 2));
    }

    #[test]
    fn set_alignment_on_dim_data_follows_the_flags() {
        let make = |f: u32| {
            let mut d = data(ConstraintKind::DISTANCE, 1.0);
            d.flags |= f;
            BondData::new(
                Some(point(0.0, 0.0)),
                Some(line((0.0, 1.0), (1.0, 0.0))),
                Some(d),
                true,
                1.0,
                None,
                globals(),
            )
        };
        let side = |b: &BondData| b.dimension.is_some_and(|d| d.flags & flags::MEASURED_SIDE != 0);
        // Not specified: no change.
        let mut b = make(0);
        b.set_alignment_on_dim_data(true, false);
        assert!(!side(&b) && !b.alignment);
        // Specified: the measured side.
        let mut b = make(flags::ALIGNMENT_SPECIFIED);
        b.set_alignment_on_dim_data(true, false);
        assert!(side(&b) && b.alignment);
        // Locked: the flag stays, and the byte gets its value.
        let mut b = make(flags::ALIGNMENT_SPECIFIED | flags::ALIGNMENT_LOCKED);
        b.alignment = true;
        b.set_alignment_on_dim_data(true, false);
        assert!(!side(&b) && !b.alignment);
        // Force: also with no specified alignment.
        let mut b = make(0);
        b.set_alignment_on_dim_data(true, true);
        assert!(side(&b) && b.alignment);
        // One radius with the flag 0x1000: the byte inverts.
        let mut b = make(flags::ALIGNMENT_SPECIFIED | flags::RADIUS_INVERTS_ALIGNMENT);
        b.fixed = Some(circle(0.0, 1.0, 1.0));
        b.set_alignment_on_dim_data(true, false);
        assert!(side(&b) && !b.alignment);
    }

    #[test]
    fn the_reads_of_a_bond_with_no_geometry() {
        let mut b = BondData::new(None, None, None, true, 0.0, None, globals());
        b.stored_value = Vec2::new(1.0, 2.0);
        b.stored_direction = Vec2::new(0.0, 1.0);
        b.stored_value_f = Vec2::new(3.0, 4.0);
        b.stored_direction_f = Vec2::new(1.0, 0.0);
        assert_eq!(b.gm_value(), Vec2::new(1.0, 2.0));
        assert_eq!(b.gm_direction(), Vec2::new(0.0, 1.0));
        assert_eq!(b.gm_value_f(), Vec2::new(3.0, 4.0));
        assert_eq!(b.gm_direction_f(), Vec2::new(1.0, 0.0));
        assert_eq!(b.dimension_point(), Vec2::new(1.0, 2.0));
        assert!(!b.f_a_circle());
    }

    #[test]
    fn a_detached_bond_keeps_each_field() {
        let mut b = BondData::new(
            Some(point(1.0, 2.0)),
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(data(ConstraintKind::DISTANCE, 2.5)),
            true,
            2.5,
            Some(circle(0.0, 0.0, 1.0)),
            globals(),
        );
        b.partner_before_midpoint = Some(point(3.0, 4.0));
        b.pattern_2d_multipliers = [2, 3];
        b.stored_direction_f = Vec2::new(0.6, 0.8);
        assert_eq!(b.detached("the bond", 0x2b_bcb0, "B.3"), b);
    }

    #[test]
    fn load_geom_replaces_the_geometry() {
        let mut b = BondData::new(Some(point(0.0, 0.0)), None, None, true, 0.0, None, globals());
        b.load_geom(line((1.0, 1.0), (0.0, 1.0)), true);
        assert_eq!(b.moving_kind, GeometryKind::POINT);
        b.load_geom(line((1.0, 1.0), (0.0, 1.0)), false);
        assert_eq!(
            (b.moving_kind, b.moving_alias),
            (GeometryKind::LINE, GeometryKind::LINE)
        );
        assert_eq!(b.gm_value(), Vec2::new(1.0, 1.0));
    }

    #[test]
    fn swapped_exchanges_the_two_geometries() {
        let d = data(ConstraintKind::DISTANCE, 2.0);
        let h = [HalfSpace::Right, HalfSpace::Left];
        let mut b = BondData::with_half_spaces(
            Some(point(1.0, 2.0)),
            Some(line((0.0, 0.0), (1.0, 0.0))),
            Some(d),
            true,
            h,
            2.0,
            globals(),
        );
        b.local_root = 2;
        b.n_constraints = 3;
        b.to_centre = false;
        b.effective_value = 5.0;
        b.alignment = true;
        let s = b.swapped();
        assert_eq!((s.moving, s.fixed), (b.fixed, b.moving));
        assert_eq!(
            (s.moving_kind, s.moving_alias),
            (GeometryKind::LINE, GeometryKind::LINE)
        );
        assert_eq!(
            (s.gm_value(), s.gm_value_f()),
            (Vec2::new(0.0, 0.0), Vec2::new(1.0, 2.0))
        );
        assert_eq!(s.half_spaces, [HalfSpace::Left, HalfSpace::Right]);
        assert!(!s.order && s.alignment);
        assert_eq!(
            (s.kind, s.value, s.local_root, s.dimension),
            (b.kind, 2.0, 2, b.dimension)
        );
        // These fields get the values of the constructor, not of the bond.
        assert_eq!((s.n_constraints, s.to_centre, s.effective_value), (1, true, 0.0));
        // With no partner, the stored values of the partner and its type and alias move.
        let mut bare = BondData::new(Some(point(1.0, 2.0)), None, None, true, 0.0, None, globals());
        bare.stored_value_f = Vec2::new(7.0, 8.0);
        bare.fixed_kind = GeometryKind::LINEAR_PATTERN;
        bare.fixed_alias = GeometryKind::LINEAR_PATTERN;
        let s = bare.swapped();
        assert_eq!((s.moving, s.gm_value()), (None, Vec2::new(7.0, 8.0)));
        assert_eq!(s.moving_kind, GeometryKind::LINEAR_PATTERN);
    }

    #[test]
    fn side_value_follows_the_alignment_or_the_root() {
        let mut d = data(ConstraintKind::DISTANCE, -3.0);
        let mut b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            true,
            -3.0,
            None,
            globals(),
        );
        b.set_root(1);
        assert_eq!(b.side_value(), -3.0);
        b.set_root(2);
        assert_eq!(b.side_value(), 3.0);
        d.flags |= flags::ALIGNMENT_SPECIFIED;
        let mut b = BondData::new(
            Some(point(0.0, 0.0)),
            Some(point(1.0, 0.0)),
            Some(d),
            true,
            -3.0,
            None,
            globals(),
        );
        assert_eq!(b.side_value(), 3.0);
        b.alignment = true;
        assert_eq!(b.side_value(), -3.0);
        assert!(!b.alignment_locked());
    }
}
