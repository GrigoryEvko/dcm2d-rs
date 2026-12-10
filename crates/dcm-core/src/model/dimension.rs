//! The data of a constraint: `DCM2_dimension_data` (notes sections 44, 45, 55.2, and 94.5).
//!
//! The value reaches the solver as a magnitude with a separate sign. The sign counts only for a directed
//! dimension or a dimension with a half space. A constraint keeps two roots and a lock across solves.

use d3u::geom::Vec2;
use dcm_types::AppPtr;

use super::kinds::{ConstraintKind, GeometryKind};

/// The bits of the flag word `F` at +120.
pub mod flags {
    /// The type has a value.
    pub const HAS_VALUE: u32 = 0x1;
    /// The value V is a magnitude, and [`NOT_NEGATIVE`] holds the sign.
    pub const MAGNITUDE: u32 = 0x2;
    /// A DISTANCE or EQUAL_CONSTRAINT between two geometries of the raw mask 0x3C107D.
    pub const CURVE_DISTANCE: u32 = 0x4;
    /// The measured side of an alignment (notes section 23): set for `ALIGN` and cleared for `ANTI_ALIGN`.
    /// `set_alignment_on_dim_data` (0x2be020) and the alignment logicals write it.
    pub const MEASURED_SIDE: u32 = 0x10;
    /// The application specified an alignment: `DCM2_bond_data::alignment_specified` (0x2be100) reads it.
    pub const ALIGNMENT_SPECIFIED: u32 = 0x40;
    /// The alignment is locked: `set_alignment_on_dim_data` keeps the measured side.
    pub const ALIGNMENT_LOCKED: u32 = 0x80;
    /// The alignment byte inverts when only one of the two geometries has a radius (interpretation: the
    /// chirality bit of notes section 57).
    pub const RADIUS_INVERTS_ALIGNMENT: u32 = 0x1000;
    /// The `bool` argument of the value wrapper `DCM2_frustum_wrapper::dimension_value` (0x55e390). `false`
    /// calls the application frustum (manager globals +208, slot 27). `true` calls the object at manager
    /// globals +344 (slot 69), and its result 0 sets the output `bool`.
    pub const VALUE_ARGUMENT: u32 = 0x20;
    /// Bit 0 of byte 122: negate the value of a distance between two points (`DCM2_dm_effective_value`).
    pub const NEGATE_POINT_DISTANCE: u32 = 0x0001_0000;
    /// A geometry is a PGM loop parametric.
    pub const PGM_LOOP: u32 = 0x0020_0000;
    /// The root lock: `set_root` and `initialise` do not change the roots.
    pub const ROOT_LOCK: u32 = 0x0080_0000;
    /// Read the pp alignment again.
    pub const READ_PP_ALIGNMENT: u32 = 0x0200_0000;
    /// Read the ed alignment again.
    pub const READ_ED_ALIGNMENT: u32 = 0x0400_0000;
    /// Read the tangent alignment again.
    pub const READ_TAN_ALIGNMENT: u32 = 0x0800_0000;
    /// Read the rigidity again.
    pub const READ_RIGIDITY: u32 = 0x1000_0000;
    /// The value is not negative.
    pub const NOT_NEGATIVE: u32 = 0x2000_0000;
    /// Read the normal alignment again.
    pub const READ_NORM_ALIGNMENT: u32 = 0x4000_0000;
}

/// The types above 24 that have a value: `0x1F00178020405D`, tested at bit `type − 25` (0x384a60).
const VALUE_TYPES_ABOVE_24: u64 = 0x001F_0017_8020_405D;

/// The geometry types of the CURVE_DISTANCE flag: bits `1 << type` of 0x3C107D (all distance geometries but
/// the line).
const CURVE_DISTANCE_TYPES: u32 = 0x003C_107D;

/// The directed record at +64 (32 bytes): the cached answer of `DCM_directed_distance(ad, dir, line)`
/// (`update_cached_dir_dist_data`, 0x385520). Type 0 deletes the record.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DirectedRecord {
    /// The `DCM_directed_type`: 1 keeps the direction, 2 and 3 keep the line
    pub kind: i32,
    /// The direction for type 1, and (0, 0) for the types 2 and 3
    pub direction: Vec2,
    /// The application pointer of the line for the types 2 and 3 (interpretation: the record keeps the
    /// pointer that the callback gives)
    pub line: Option<AppPtr>,
}

/// The data of one constraint.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DimensionData {
    /// The constraint type (+8)
    pub kind: ConstraintKind,
    /// `true` if the dimension has an application pointer (+24)
    pub has_app: bool,
    /// V: the value (+48). With [`flags::MAGNITUDE`], the magnitude.
    pub value: f64,
    /// The state of the dd alignment (+56): f(`DCM_dd_alignment`) of notes section 97.4, with f(2) = 1,
    /// f(3) = 2, f(other values from 0 to 5) = 0, and f(values more than 5 or negative) = 2. The measured
    /// directed distance reads it: 0 gives |m|, 1 gives m, and 2 gives −m. It is 0 with no directed record.
    pub dd_alignment_state: i32,
    /// The directed record (+64), or `None` (a null pointer)
    pub directed: Option<DirectedRecord>,
    /// The cached alignments (+72 to +84): pp, ed, tan, norm
    pub alignments: [i32; 4],
    /// The cached rigidity (+88)
    pub rigidity: i32,
    /// The half spaces of g1 and g2 (+92, +96)
    pub half_spaces: [i32; 2],
    /// The roots of the chiralities 0 and 1 (+100, +104)
    pub roots: [i32; 2],
    /// The dword at +108: 0 after `initialise` and `just_constructed`
    pub dword_108: i32,
    /// O: the offset of the value (+112)
    pub offset: f64,
    /// F: the flag word (+120)
    pub flags: u32,
    /// The value of the internal source (+136, its +16), if the dimension has one
    pub internal_source: Option<f64>,
    /// The direction of an internal source that is a `DCM2_directed_dimension` of the vector form (0x387d70, the type
    /// 1 at its +8 and the vector at its +16), as `DCM_check_directed` makes it. Slot 9 of the source
    /// (`directed_distance`, 0x37fb60) gives the type and the vector to `update_cached_dir_dist_data`. `None` for a
    /// plain `DCM2_dimension`, whose slot 9 gives 0
    pub internal_direction: Option<Vec2>,
    /// The help point of each end (the end +24 is not null): the bits 0 and 1 of the code of
    /// `DCM2_encode_help_points`
    pub help_points: [bool; 2],
    /// The end (+32, +40) of each help point that is a help parameter (`DCM2_new_help_point` with a type of the mask
    /// 0x3C0078), or `None`
    pub parameters: [Option<super::help_parameter::ParameterEnd>; 2],
    /// The end (+32, +40) of each help point that is a help vector (`DCM2_new_help_point` with a type of the mask
    /// 0x2031007), or `None`
    pub vectors: [Option<super::help_vector::VectorEnd>; 2],
    /// The help points of an internal source that is a `DCM2_help_point_dimension` (+136): the help point 1 (its +8,
    /// on the geometry 1 at +16) and the help point 2 (its +24, on the geometry 2 at +32), at the index of the end of
    /// the constraint on the same geometry. `None` for an end with no help point in such a source.
    pub help_point_source: [Option<super::help_parameter::HelpParameter>; 2],
    /// The help vectors of an internal source that is a `DCM2_help_point_dimension` (+136), at the index of the end of
    /// the constraint on the same geometry: the help point of a circle in the support d nodes of a NORMAL. `None` for
    /// an end with no help vector in such a source.
    pub vector_source: [Option<super::help_vector::VectorEnd>; 2],
    /// `true` for a `DCM2_single_geometry_dimension_data` (vtable 0xdb6358, constructor 0x383ff0): the data of a d
    /// node with its two ends on one geometry (`DCM2_d_node::new_dd_from_hps`, 0x405580). Slot 6 (`single_geometry`,
    /// 0x388eb0) gives 1, and the help point slots 1 and 13 thru 21 are the functions of that class
    pub single_geometry: bool,
}

impl DimensionData {
    /// Make the data of a new constraint: the constructor (0x383d00) and `just_constructed` (0x384a60).
    ///
    /// `geometry_kinds` are the types of g1 and g2, if the constraint has two geometries. `value` and
    /// `rigidity` come from the `DCM2_dimension` argument (+16 and +24).
    ///
    /// This is [`Self::new_with_resolution`] with the linear resolution 0.0. Each caller of the port outside the tests
    /// gives a value that is not negative (0.0, a length, or an internal source of 0.0), and for such a value the
    /// resolution does not change the result. A caller with a negative value must use [`Self::new_with_resolution`].
    #[must_use]
    pub fn new(
        kind: ConstraintKind,
        has_app: bool,
        value: f64,
        rigidity: i32,
        internal_source: Option<f64>,
        geometry_kinds: Option<(GeometryKind, GeometryKind)>,
    ) -> Self {
        Self::new_with_resolution(kind, has_app, value, rigidity, internal_source, geometry_kinds, 0.0)
    }

    /// Make the data of a new constraint: the constructor (0x383d00) and `just_constructed` (0x384a60), with the
    /// linear resolution of the manager globals (+88).
    ///
    /// The constructor writes [`flags::NOT_NEGATIVE`] on each path (LABEL_13, LABEL_9, and the PARAMETER_VALUE
    /// path). With a `DCM2_dimension` argument, it then clears the bit if `−linear_resolution > value` (0x383e5e,
    /// `comisd` and `jbe`): thus a NaN or a value near zero keeps the bit. O(1).
    #[must_use]
    pub fn new_with_resolution(
        kind: ConstraintKind,
        has_app: bool,
        value: f64,
        rigidity: i32,
        internal_source: Option<f64>,
        geometry_kinds: Option<(GeometryKind, GeometryKind)>,
        linear_resolution: f64,
    ) -> Self {
        let mut data = Self {
            kind,
            has_app,
            value,
            dd_alignment_state: 0,
            directed: None,
            alignments: [0, 2, 3, 3],
            rigidity,
            half_spaces: [0, 0],
            roots: [0, 0],
            dword_108: 0,
            offset: 0.0,
            flags: flags::NOT_NEGATIVE,
            internal_source,
            internal_direction: None,
            help_points: [false, false],
            parameters: [None, None],
            vectors: [None, None],
            help_point_source: [None, None],
            vector_source: [None, None],
            single_geometry: false,
        };
        let distance_like = kind == ConstraintKind::DISTANCE || kind == ConstraintKind::EQUAL;
        let curve = |g: GeometryKind| u32::try_from(g.0).is_ok_and(|t| t < 32 && CURVE_DISTANCE_TYPES & (1 << t) != 0);
        if distance_like && geometry_kinds.is_some_and(|(g1, g2)| curve(g1) && curve(g2)) {
            data.flags |= flags::CURVE_DISTANCE;
        }
        if !crate::branch::jbe(-linear_resolution, value) {
            data.flags &= !flags::NOT_NEGATIVE;
        }
        data.just_constructed();
        data
    }

    /// Set the value flags of the type: `just_constructed` (0x384a60).
    ///
    /// The types 0, 1, 3, 10, 11, 35, and the types of the mask above 24 have a value. The types 0, 3, 10, 11,
    /// and 35 also get [`flags::MAGNITUDE`] when the dimension has no internal source.
    pub fn just_constructed(&mut self) {
        self.dword_108 = 0;
        let Ok(t) = u32::try_from(self.kind.0) else {
            return;
        };
        if t > 77 {
            return;
        }
        let with_magnitude = match t {
            0 | 3 | 10 | 11 | 35 => true,
            1 => false,
            25..=77 if VALUE_TYPES_ABOVE_24 & (1 << (t - 25)) != 0 => false,
            _ => return,
        };
        self.flags |= flags::HAS_VALUE;
        if with_magnitude && self.internal_source.is_none() {
            self.flags |= flags::MAGNITUDE;
        }
    }

    /// Return `true` if the type has a value.
    #[must_use]
    pub const fn has_value(&self) -> bool {
        self.flags & flags::HAS_VALUE != 0
    }

    /// Return the value for the solver: `value()` (0x384310).
    ///
    /// For a magnitude with a positive sign, `O + V`. For a negative sign, `|O − V|`. The original can call the
    /// frustum each time when manager globals byte +146 is set. The frustum adapter does that case.
    #[must_use]
    pub fn value(&self) -> f64 {
        if !self.has_value() {
            return 0.0;
        }
        if self.flags & flags::MAGNITUDE == 0 {
            return self.offset + self.value;
        }
        let (r, m) = if self.flags & flags::NOT_NEGATIVE != 0 {
            (self.offset + self.value, self.value)
        } else {
            (self.offset - self.value, -self.value)
        };
        if m < 0.0 { r.abs() } else { r }
    }

    /// Return the value with its sign: `signed_value(bool with_offset)` (0x3843c0).
    #[must_use]
    pub fn signed_value(&self, with_offset: bool) -> f64 {
        if !self.has_value() {
            return 0.0;
        }
        let r = if self.flags & flags::MAGNITUDE != 0 && self.flags & flags::NOT_NEGATIVE == 0 {
            -self.value
        } else {
            self.value
        };
        if with_offset { r + self.offset } else { r }
    }

    /// Return `true` if the sign of the value counts: `allowed_to_be_negative` (0x384970). The test is +56, +92,
    /// or +96 not 0: a dd alignment state or a half space.
    #[must_use]
    pub const fn allowed_to_be_negative(&self) -> bool {
        self.dd_alignment_state != 0 || self.half_spaces[0] != 0 || self.half_spaces[1] != 0
    }

    /// Store the sign of `v`: positive unless `v < 0` (thus NaN and −0.0 are positive, as the `cmovbe` of the
    /// original).
    fn store_sign(&mut self, negative: bool) {
        if negative {
            self.flags &= !flags::NOT_NEGATIVE;
        } else {
            self.flags |= flags::NOT_NEGATIVE;
        }
    }

    /// Set the value: `set_value(double)` (0x3849a0).
    pub fn set_value(&mut self, v: f64) {
        if let Some(source) = &mut self.internal_source {
            *source = v;
            self.value = v;
            return;
        }
        if self.flags & flags::MAGNITUDE != 0 {
            self.value = v.abs();
            let negative = self.allowed_to_be_negative() && v < 0.0;
            self.store_sign(negative);
        } else {
            self.value = v;
            self.store_sign(v < 0.0);
        }
    }

    /// Give the dimension an internal source: `make_internal()` (0x3848f0). A dimension with a source does not
    /// change. Else the new source has the value 0.0 (+136, its +16). For the types 0, 3, 10, and 11 (the bit test of
    /// −3082), the flag word loses [`flags::MAGNITUDE`] and gets [`flags::NOT_NEGATIVE`]. O(1).
    pub fn make_internal(&mut self) {
        if self.internal_source.is_some() {
            return;
        }
        self.internal_source = Some(0.0);
        if matches!(self.kind.0, 0 | 3 | 10 | 11) {
            self.flags = (self.flags & !flags::MAGNITUDE) | flags::NOT_NEGATIVE;
        }
    }

    /// Remove the internal source: `make_external()` (0x384830), the opposite of [`Self::make_internal`]. O(1).
    ///
    /// A dimension with no application pointer (+24) does not change. Else the source (+136) goes. A DISTANCE (the
    /// type 0) then takes its value as a magnitude: with [`flags::HAS_VALUE`], v is the value, negated if
    /// [`flags::MAGNITUDE`] is set and [`flags::NOT_NEGATIVE`] is clear. The value becomes |v|. With a dd alignment
    /// state (+56) or a half space (+92, +96) that is not 0, and v < 0.0, the flags get `MAGNITUDE` and lose
    /// `NOT_NEGATIVE`. Each other case gives the two flags. With no `HAS_VALUE`, the value becomes 0.0 and the flags
    /// get the two flags.
    pub fn make_external(&mut self) {
        if !self.has_app {
            return;
        }
        self.internal_source = None;
        if self.kind.0 != 0 {
            return;
        }
        let f = self.flags;
        if f & flags::HAS_VALUE == 0 {
            self.flags = f | flags::MAGNITUDE | flags::NOT_NEGATIVE;
            self.value = 0.0;
            return;
        }
        let mut v = self.value;
        if f & flags::MAGNITUDE != 0 && f & flags::NOT_NEGATIVE == 0 {
            v = -v;
        }
        let side = self.dd_alignment_state != 0 || self.half_spaces[0] != 0 || self.half_spaces[1] != 0;
        self.flags = if side && v < 0.0 {
            (f & !(flags::MAGNITUDE | flags::NOT_NEGATIVE)) | flags::MAGNITUDE
        } else {
            f | flags::MAGNITUDE | flags::NOT_NEGATIVE
        };
        self.value = v.abs();
    }

    /// Refresh the cached value: `update_cached_dimension_value(bool force)` (0x385310).
    ///
    /// `option_10430` is the option `FINCREMENTAL_RIGID_DIMENSION_UPDATE`. `fetch` calls the frustum function
    /// `DCM_dimension_value` with the [`flags::VALUE_ARGUMENT`] bit. The original calls it only in step 5.
    pub fn update_cached_value(&mut self, force: bool, option_10430: bool, fetch: impl FnOnce(bool) -> f64) {
        if !self.has_value() {
            return;
        }
        if let Some(source) = self.internal_source {
            self.value = source;
            return;
        }
        if !self.has_app {
            self.value = 0.0;
            self.store_sign(false);
            return;
        }
        if !force && self.rigidity == 1 && !option_10430 {
            return;
        }
        let v = fetch(self.flags & flags::VALUE_ARGUMENT != 0);
        if self.flags & flags::MAGNITUDE != 0 {
            self.value = v.abs();
            let negative = self.allowed_to_be_negative() && v < 0.0;
            self.store_sign(negative);
        } else {
            self.value = v;
            self.store_sign(v < 0.0);
        }
    }

    /// Return `true` if the roots are locked.
    #[must_use]
    pub const fn root_locked(&self) -> bool {
        self.flags & flags::ROOT_LOCK != 0
    }

    /// Return the root of a chirality: `root(DCM2_chirality)` (0x3842f0). Other chiralities give 0.
    #[must_use]
    pub const fn root(&self, chirality: i32) -> i32 {
        match chirality {
            0 => self.roots[0],
            1 => self.roots[1],
            _ => 0,
        }
    }

    /// Set a root: `set_root(int r, bool apply, DCM2_chirality ch)` (0x3842b0).
    ///
    /// Nothing changes with the lock or with `apply` false. Chirality 0 writes both roots, chirality 1 only the
    /// second one.
    pub fn set_root(&mut self, root: i32, apply: bool, chirality: i32) {
        if self.root_locked() || !apply {
            return;
        }
        match chirality {
            0 => self.roots = [root, root],
            1 => self.roots[1] = root,
            _ => {}
        }
    }

    /// Return the cached pp alignment: `pp_alignment()` (0x385d50) with manager globals byte +146 = 0, that is +72.
    #[must_use]
    pub const fn pp_alignment(&self) -> i32 {
        self.alignments[0]
    }

    /// Return the cached tangent alignment: `tan_alignment()` (0x385e60) with manager globals byte +146 = 0, that is
    /// +80.
    #[must_use]
    pub const fn tan_alignment(&self) -> i32 {
        self.alignments[2]
    }

    /// Write the alignment logicals of a `DCM_alignment`: `DCM2_d_node::set_logicals_from_pp_alignment(a)`
    /// (0x85b730).
    ///
    /// `NOT_SPECIFIED` (0) clears the specified bit. `CURRENT` (1) sets it and clears the lock. `ALIGN` (2) and
    /// `ANTICLOCKWISE` (5) set the side, the specified bit, and the lock. `ANTI_ALIGN` (3) and `CLOCKWISE` (4) clear
    /// the side and set the other two. The switch is unsigned (`ja` at 0x85b73f), thus other values change nothing.
    pub fn set_pp_alignment_logicals(&mut self, a: i32) {
        use flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
        match a {
            0 => self.flags &= !ALIGNMENT_SPECIFIED,
            1 => self.flags = (self.flags & !ALIGNMENT_LOCKED) | ALIGNMENT_SPECIFIED,
            2 | 5 => self.flags |= MEASURED_SIDE | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED,
            3 | 4 => self.flags = (self.flags & !MEASURED_SIDE) | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED,
            _ => {}
        }
    }

    /// Copy the pp alignment logicals of the flag word `other` (+120) of a second dimension data:
    /// `DCM2_dimension_data::copy_pp_alignment_from(other)` (0x384c30).
    ///
    /// With no specified bit in `other`, the specified bit clears. Else the specified bit is set and the lock is the
    /// lock of `other`. With the lock, the side is also the side of `other`. Other bits do not change.
    pub fn copy_pp_alignment_from(&mut self, other: u32) {
        use flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
        if other & ALIGNMENT_SPECIFIED == 0 {
            self.flags &= !ALIGNMENT_SPECIFIED;
        } else if other & ALIGNMENT_LOCKED == 0 {
            self.flags = (self.flags & !ALIGNMENT_LOCKED) | ALIGNMENT_SPECIFIED;
        } else {
            let side = other & MEASURED_SIDE;
            self.flags = (self.flags & !MEASURED_SIDE) | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED | side;
        }
    }

    /// Write the alignment logicals of a `DCM_tan_alignment`: the tangent part of `DCM2_d_node::set_alignment(null)`
    /// (0x3ff7db to 0x3ff847). The result is `true` if the tangent counter (global data +176) must increase.
    ///
    /// `EQUAL` (0) sets the side, the specified bit, and the lock. `OPPOSITE` (1) clears the side and sets the other
    /// two. `CURRENT` (2) sets the specified bit and clears the lock. These three count. `FREE` (3) clears the
    /// specified bit and does not count. The compares are unsigned, thus other values change nothing.
    pub fn set_tan_alignment_logicals(&mut self, a: i32) -> bool {
        use flags::{ALIGNMENT_LOCKED, ALIGNMENT_SPECIFIED, MEASURED_SIDE};
        match a {
            0 => self.flags |= MEASURED_SIDE | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED,
            1 => self.flags = (self.flags & !MEASURED_SIDE) | ALIGNMENT_SPECIFIED | ALIGNMENT_LOCKED,
            2 => self.flags = (self.flags & !ALIGNMENT_LOCKED) | ALIGNMENT_SPECIFIED,
            3 => {
                self.flags &= !ALIGNMENT_SPECIFIED;
                return false;
            }
            _ => return false,
        }
        true
    }

    /// Reset the roots and +108: the first steps of `initialise(bool reset_roots, bool)` (0x384ae0). The rest of
    /// the function (slot 17 and the dimension ends) comes with the node model.
    pub fn initialise_roots(&mut self, reset_roots: bool) {
        if reset_roots && !self.root_locked() {
            self.roots = [0, 0];
        }
        self.dword_108 = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn distance(value: f64) -> DimensionData {
        DimensionData::new(
            ConstraintKind::DISTANCE,
            true,
            value,
            0,
            None,
            Some((GeometryKind::POINT, GeometryKind::POINT)),
        )
    }

    /// `copy_pp_alignment_from` (0x384c30): the bits 0x40, 0x80, and 0x10 of the source in the low byte of +120, the
    /// other bits of the target unchanged.
    #[test]
    fn copy_pp_alignment_from_takes_the_specified_bit_the_lock_and_the_side() {
        let copied = |target: u32, source: u32| {
            let mut d = distance(1.0);
            d.flags = target;
            d.copy_pp_alignment_from(source);
            d.flags
        };
        // No specified bit in the source: only 0x40 of the target clears.
        assert_eq!(copied(0x1D1, 0x90), 0x191);
        // Specified, not locked: 0x40 set, 0x80 clear, the side of the target stays.
        assert_eq!(copied(0x191, 0x40), 0x151);
        assert_eq!(copied(0x101, 0x50), 0x141);
        // Specified and locked: the side of the source.
        assert_eq!(copied(0x111, 0xC0), 0x1C1);
        assert_eq!(copied(0x101, 0xD0), 0x1D1);
    }

    #[test]
    fn the_value_types() {
        let has = |k: i32, source: Option<f64>| {
            let d = DimensionData::new(ConstraintKind(k), true, 1.0, 0, source, None);
            (d.has_value(), d.flags & flags::MAGNITUDE != 0)
        };
        assert_eq!(has(0, None), (true, true));
        assert_eq!(has(0, Some(1.0)), (true, false));
        assert_eq!(has(1, None), (true, false));
        assert_eq!(has(2, None), (false, false));
        assert_eq!(has(35, None), (true, true));
        assert_eq!(has(25, None), (true, false));
        assert_eq!(has(26, None), (false, false));
        assert_eq!(has(46, None), (true, false));
        for k in 73..=77 {
            assert_eq!(has(k, None), (true, false), "type {k}");
        }
        assert_eq!(has(78, None), (false, false));
        assert_eq!(has(-1, None), (false, false));
    }

    /// `make_external` removes the source of `make_internal`. A DISTANCE takes its value as a magnitude again, and a
    /// negative signed value with a half space keeps the sign in the flags.
    #[test]
    fn make_external_is_the_opposite_of_make_internal_for_a_distance() {
        let mut d = distance(2.5);
        d.make_internal();
        assert_eq!(d.internal_source, Some(0.0));
        assert_eq!(d.flags & flags::MAGNITUDE, 0);
        d.value = 3.0;
        d.make_external();
        assert_eq!(d.internal_source, None);
        assert_eq!(
            (d.value, d.flags & (flags::MAGNITUDE | flags::NOT_NEGATIVE)),
            (3.0, 0x2000_0002)
        );
        // A magnitude with no NOT_NEGATIVE is negative: with a half space, the flags keep the sign.
        d.make_internal();
        d.flags |= flags::MAGNITUDE;
        d.flags &= !flags::NOT_NEGATIVE;
        d.half_spaces[0] = 1;
        d.make_external();
        assert_eq!(
            (d.value, d.flags & (flags::MAGNITUDE | flags::NOT_NEGATIVE)),
            (3.0, flags::MAGNITUDE)
        );
        // A dimension with no application pointer keeps its source.
        let mut internal = DimensionData::new(ConstraintKind::RADIUS, false, 1.0, 0, Some(1.0), None);
        internal.make_external();
        assert_eq!(internal.internal_source, Some(1.0));
    }

    #[test]
    fn the_curve_distance_flag_excludes_lines() {
        let curve = |g1, g2| {
            DimensionData::new(ConstraintKind::DISTANCE, true, 1.0, 0, None, Some((g1, g2))).flags
                & flags::CURVE_DISTANCE
                != 0
        };
        assert!(curve(GeometryKind::POINT, GeometryKind::CIRCLE));
        assert!(!curve(GeometryKind::LINE, GeometryKind::CIRCLE));
        assert!(curve(GeometryKind::FIXED_RADIUS_CIRCLE, GeometryKind::OFFSET_SPLINE));
    }

    #[test]
    fn the_constructor_writes_the_sign_bit() {
        let sign = |kind: ConstraintKind, value: f64, linear: f64| {
            DimensionData::new_with_resolution(kind, true, value, 0, None, None, linear).flags & flags::NOT_NEGATIVE
                != 0
        };
        // Measured by the state compare (task X.6): a new COINCIDENT (no value) has the flag word 0x20000000.
        assert_eq!(
            DimensionData::new(ConstraintKind::COINCIDENT, true, 0.0, 0, None, None).flags,
            0x2000_0000
        );
        assert!(sign(ConstraintKind::DISTANCE, 2.0, 1.0e-8));
        // The bit goes only for a value less than −linear resolution, and a NaN keeps it.
        assert!(sign(ConstraintKind::DISTANCE, -1.0e-8, 1.0e-8));
        assert!(!sign(ConstraintKind::DISTANCE, -2.0e-8, 1.0e-8));
        assert!(sign(ConstraintKind::DISTANCE, f64::NAN, 1.0e-8));
        assert!(!sign(ConstraintKind::DISTANCE, -1.0e-9, 0.0));
        // A positive sign gives the signed value V of a magnitude, not −V.
        let d = distance(3.0);
        assert_eq!((d.value(), d.signed_value(false)), (3.0, 3.0));
    }

    #[test]
    fn value_and_signed_value() {
        let mut d = distance(0.0);
        d.set_value(-3.0);
        // No direction and no half space: the sign does not count.
        assert_eq!((d.value(), d.signed_value(false)), (3.0, 3.0));
        d.dd_alignment_state = 1;
        d.set_value(-3.0);
        assert_eq!(d.signed_value(false), -3.0);
        d.offset = 1.0;
        // A negative sign gives |O − V|.
        assert_eq!(d.value(), 2.0);
        assert_eq!(d.signed_value(true), -2.0);
        d.set_value(3.0);
        assert_eq!(d.value(), 4.0);
    }

    #[test]
    fn nan_and_negative_zero_are_positive() {
        let mut d = distance(0.0);
        d.dd_alignment_state = 1;
        d.set_value(-0.0);
        assert!(d.flags & flags::NOT_NEGATIVE != 0);
        d.set_value(f64::NAN);
        assert!(d.flags & flags::NOT_NEGATIVE != 0);
    }

    #[test]
    fn the_cache_refresh() {
        let mut d = distance(0.0);
        d.update_cached_value(false, false, |_| -5.0);
        assert_eq!(d.value, 5.0);
        // A rigid dimension updates only with force or option 10430.
        d.rigidity = 1;
        d.update_cached_value(false, false, |_| 7.0);
        assert_eq!(d.value, 5.0);
        d.update_cached_value(false, true, |_| 7.0);
        assert_eq!(d.value, 7.0);
        // No application pointer: zero.
        d.has_app = false;
        d.update_cached_value(true, false, |_| 9.0);
        assert_eq!(d.value, 0.0);
    }

    #[test]
    fn the_pp_alignment_logicals_follow_the_switch_of_the_original() {
        let logicals = |start: u32, a: i32| {
            let mut d = distance(1.0);
            d.flags = start;
            d.set_pp_alignment_logicals(a);
            d.flags
        };
        let base = flags::HAS_VALUE;
        assert_eq!(logicals(base | 0xD0, 0), base | 0x90);
        assert_eq!(logicals(base | 0xD0, 1), base | 0x50);
        assert_eq!(logicals(base, 2), base | 0xD0);
        assert_eq!(logicals(base, 5), base | 0xD0);
        assert_eq!(logicals(base | 0x30, 3), base | 0xE0);
        assert_eq!(logicals(base | 0x10, 4), base | 0xC0);
        for a in [-1, 6, i32::MAX] {
            assert_eq!(logicals(base | 0x50, a), base | 0x50, "value {a}");
        }
    }

    #[test]
    fn the_tangent_logicals_count_only_a_fixed_alignment() {
        let logicals = |start: u32, a: i32| {
            let mut d = distance(1.0);
            d.flags = start;
            let counted = d.set_tan_alignment_logicals(a);
            (d.flags, counted)
        };
        assert_eq!(logicals(0, 0), (0xD0, true));
        assert_eq!(logicals(0x30, 1), (0xE0, true));
        assert_eq!(logicals(0x90, 2), (0x50, true));
        assert_eq!(logicals(0xD0, 3), (0x90, false));
        assert_eq!(logicals(0xD0, 4), (0xD0, false));
        assert_eq!(logicals(0xD0, -1), (0xD0, false));
    }

    #[test]
    fn the_roots_and_the_lock() {
        let mut d = distance(1.0);
        d.set_root(2, true, 0);
        assert_eq!(d.roots, [2, 2]);
        d.set_root(5, true, 1);
        assert_eq!((d.root(0), d.root(1), d.root(7)), (2, 5, 0));
        d.set_root(9, false, 0);
        assert_eq!(d.roots, [2, 5]);
        d.flags |= flags::ROOT_LOCK;
        d.set_root(9, true, 0);
        d.initialise_roots(true);
        assert_eq!(d.roots, [2, 5]);
        d.flags &= !flags::ROOT_LOCK;
        d.initialise_roots(true);
        assert_eq!(d.roots, [0, 0]);
    }
}
