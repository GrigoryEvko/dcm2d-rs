//! The geometry solver for one and two bonds: `DCM2_geometry_solver` (notes sections 54, 102, and 105).
//!
//! The solver keeps up to five bonds. For one bond, `root_from_one` and `compute_from_one` select a case by the
//! index `alias(partner) + 28 × alias(geometry that moves)`. For two bonds, `root_from_two_rigid` and
//! `compute_from_two_rigid` select a case by the index `13 × class(A) + class(B)`, with the classes of
//! [`BondData::classify_type`].
//!
//! The root table and the construction table of two bonds are different (notes section 102.6). This module keeps
//! them as two separate functions, as the original does.
//!
//! The cases that do not move points and lines panic with the task that ports them: the circle and curve cases
//! ("pa") with task G.7 (except the root of a line with a curve partner, [`super::line_curve`]), the offsets, the conics, and the ellipses with task B.3, and the midpoint, star, and
//! pattern cases with task B.4. The two-bond classes 2 to 12 (symmetries, patterns, relative transforms, and
//! minimum distances) also panic with task B.4.

use d3u::geom::Vec2;

use super::bond::BondData;
use super::geometry::BondGeometry;
use super::minimum::t_1d_1mind;
use super::points_lines::two_bonds::{r_1d_1a, r_2d, t_1d_1a, t_2d};
use super::points_lines::{r_l_l_a, r_l_l_d, r_l_p, r_p_l, r_p_p, t_l_l_a, t_l_p, t_p_l, t_p_p, t_p_p_dd};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The type bits of the offset geometries: `DCM2_bond_data::gm_an_offset` (0x2be6f0) tests them.
const OFFSET_TYPE_BITS: u32 = 0xF0000;

/// The geometry that the solver moves (+1672).
#[derive(Clone, PartialEq, Debug)]
pub enum SolverGeometry<'a> {
    /// A null pointer
    None,
    /// The geometry that moves in bond 0: the pointer at +1672 is equal to the pointer at bond 0 +0
    Moving,
    /// A different geometry
    Other(Box<BondGeometry<'a>>),
}

/// The geometry solver: `DCM2_geometry_solver`. Each field gives its offset.
///
/// The lifetime `'a` is the lifetime of the spline curves that the bonds borrow (refer to [`BondData`]).
#[derive(Clone, PartialEq, Debug)]
pub struct GeometrySolver<'a> {
    /// The bonds (+0, +328, +656, +984, +1312). The count of bonds (+1640) is the length.
    pub bonds: Vec<BondData<'a>>,
    /// The root of the node (+1644)
    pub root: i32,
    /// The flag that the caller can give (+1648, a `bool *`): `None` for a null pointer
    pub flag: Option<bool>,
    /// The byte +1656: apply the transform to the geometry. The constructor `(int, DCM2_geometry *)` writes 0.
    pub apply: bool,
    /// The byte +1657: the translation-only forms. The constructor `(int, DCM2_geometry *)` writes 1.
    pub translate_only: bool,
    /// The geometry that the solver moves (+1672)
    pub geometry: SolverGeometry<'a>,
    /// The preferred centre of rotation (+1680)
    pub preferred_centre: Option<Vec2>,
    /// The byte +1688: the nodes of the two bonds are in the same identity class (g node +144). The constructors
    /// write 0. `DCM2_g_node::calculate_s_index` (0x90fa80) writes it, and `s_index_from_two` reads it.
    pub same_identity_class: bool,
    /// The dword +1660: the internal freedoms of the geometry. The constructor `(int, DCM2_geometry *)` and
    /// [`Self::set_geometry`] (0x58aa70) write 3. The constructors with bonds and the constructor `(int, bool *)`
    /// (0x58a880) write 0. Only the ellipse functions and `single_axis_possible` (0x58f670) read it, and the port does
    /// not have them. Thus [`Self::new`] writes 3 also where it is the constructor `(int, bool *)`.
    pub internal_freedoms: i32,
    /// The support relationships of the bonds, in the order of their adds: the lists +304 and +312 of each
    /// `DCM2_bond_data` (`add_support_relationship`, 0x2bed50 and 0x2bee90). The constructors write an empty list.
    /// `DCM2_variable_circle_set_g_g_g_root` (0x9474c0) adds the entries. The root functions of the port do not read
    /// them ([`BondData::support_relationship`]). An error gives the reason that the port cannot know the list, for
    /// example the type classes of a make that stopped. A reader of the list must panic with that reason.
    pub support_relationships: Result<Vec<SupportRelationship>, String>,
    /// The answer of geometry slot 59 (`allow_zero_radius`, 0x5b16d0) of the circle that moves, which
    /// `DCM2_r_cp_pp_l` asks in one path. The answer comes from the frustum, thus the caller of the root must give it
    /// ([`ZeroRadius`]). The constructors write [`ZeroRadius::Stop`].
    pub zero_radius: ZeroRadius,
    /// The answers of the frustum for the questions of [`GeometrySolver::compute`]: geometry slot 59
    /// (`allow_zero_radius`) in `DCM2_g_misc::valid_radius` and `DCM2_t_cp_pp_l`, and geometry slot 60
    /// (`allow_circle_inversion`) in `circle_inverted` (0x590030). The constructors write an empty list that cannot
    /// ask ([`FrustumAnswers::default`]).
    pub answers: FrustumAnswers,
    /// The byte +1689: the argument of `DCM2_invert_circle` after a failed construction. `circle_inverted` writes
    /// it. The constructors write 0.
    pub invert_through_infinity: bool,
    /// The byte +1690: `circle_inverted` did its test. The second try of the loop in
    /// `DCM2_variable_circle_set_g_g_g_compute` does not do the test again. The constructors write 0.
    pub inversion_tested: bool,
    /// The byte +1691: geometry slot 60 gave 2 (`DCM_ALLOW_CIRCLE_INVERSION_OFF_STRICT`). After a failure, the
    /// caller sets the flag 0x100000 of the g node (+488). The constructors write 0.
    pub inversion_strict: bool,
    /// The inversion flag word +376 of the geometry of the solver (+1672): `DCM2_geometry::inverted` reads bit 2,
    /// and `inverted_through_infinity` reads bit 3. The caller copies it from the geometry. The constructors write 0.
    pub geometry_inversion: u32,
    /// The inversion flag words +376 of the geometry that moves and of the fixed geometry of bond 0, in this
    /// sequence, which `DCM2_c_circle_circle` (0x2ed6f0) reads, and whose first word it can change. The caller copies
    /// them from the two geometries and copies the first word back. `None` (the constructors): the caller did not
    /// copy them.
    pub circle_inversions: Option<[u32; 2]>,
}

/// A question of a construction of [`GeometrySolver`] to the frustum.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FrustumQuestion {
    /// Geometry slot 59 (`allow_zero_radius`, 0x5b16d0) of the geometry that moves in the bond of this index
    ZeroRadius(usize),
    /// Geometry slot 60 (`allow_circle_inversion`, 0x5bba70) of the geometry of the solver (+1672)
    CircleInversion,
    /// `DCM2_geometry::can_be_inverted` (0x5bbb40) of the geometry that moves in the bond of this index: the answer
    /// 1 or 0. The first question can write the cache of the answer (+372), thus the later questions of the same
    /// geometry do not call the frustum.
    CanBeInverted(usize),
}

/// The answers of the frustum for the questions of a construction, in the order of the questions.
///
/// The constructions do not have the frustum. Thus the caller runs the construction on a copy of the solver. If the
/// copy asks a question that has no answer in the list ([`Self::asked`]), the caller gets the answer from the frustum,
/// adds it to the list, and runs the construction again on a new copy. The constructions read only copies of the
/// data, thus a run that asks has no effect.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct FrustumAnswers {
    /// `true` if the caller can give the answers. With `false`, a question stops with a named panic.
    pub ask: bool,
    /// The answers: 1 or 0 for `allow_zero_radius` and `can_be_inverted`, and the `DCM_allow_circle_inversion` value
    /// (0, 1, or 2) for `allow_circle_inversion`
    pub answers: Vec<i32>,
    /// The number of answers that the construction used
    pub used: usize,
    /// The question with no answer, and the number of reads in the read log of the thread at the question
    /// (`construct::geometry::frustum_read_count`)
    pub asked: Option<(FrustumQuestion, usize)>,
}

impl FrustumAnswers {
    /// The answer of the next question `q`, or `None` if the list has no more answers. Then [`Self::asked`] gets the
    /// question, and the construction must stop: its result is not used. O(1).
    ///
    /// # Panics
    ///
    /// If the list has no more answers and the caller cannot give them ([`Self::ask`] is `false`).
    pub fn answer(&mut self, q: FrustumQuestion) -> Option<i32> {
        if self.asked.is_some() {
            return None;
        }
        if let Some(&a) = self.answers.get(self.used) {
            self.used += 1;
            return Some(a);
        }
        assert!(
            self.ask,
            "the construction asks the frustum ({q:?}), and the caller of the geometry solver cannot give the \
             answer: task G.7"
        );
        self.asked = Some((q, super::geometry::frustum_read_count()));
        None
    }

    /// The protocol of [`ZeroRadius`] for a root function that asks geometry slot 59 at most one time: the next
    /// answer, else [`ZeroRadius::Ask`] or [`ZeroRadius::Stop`]. Give the result of the root function to
    /// [`Self::after_zero_radius`]. O(1).
    #[must_use]
    pub fn zero_radius(&self) -> ZeroRadius {
        match self.answers.get(self.used) {
            Some(&a) => ZeroRadius::Answer(a != 0),
            None if self.ask => ZeroRadius::Ask,
            None => ZeroRadius::Stop,
        }
    }

    /// Count the answer that a root function used, or keep its question (refer to [`Self::zero_radius`]). The
    /// result is `None` for a question with no answer. O(1).
    pub fn after_zero_radius(&mut self, z: ZeroRadius) -> Option<()> {
        match z {
            ZeroRadius::Used(_) => self.used += 1,
            ZeroRadius::Asked(i, at) => {
                self.asked = Some((FrustumQuestion::ZeroRadius(i), at));
                return None;
            }
            ZeroRadius::Stop | ZeroRadius::Ask | ZeroRadius::Answer(_) => {}
        }
        Some(())
    }
}

/// The protocol of the frustum answer of `allow_zero_radius` for a root function of [`GeometrySolver`]. The root
/// functions do not have the frustum, and a call of the frustum before the path that needs it adds a callback that
/// the original does not make. Thus a caller that has the frustum runs the root on a copy of the solver with
/// [`Self::Ask`]. If the copy gives [`Self::Asked`], the caller asks the frustum for the geometry that moves in that
/// bond and runs the root again with [`Self::Answer`]. The root functions read only copies of the data, thus the
/// first run has no effect.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ZeroRadius {
    /// The caller cannot give the answer: the path stops with a named panic
    Stop,
    /// The caller can give the answer on request
    Ask,
    /// The root function needs the answer for the geometry that moves in the bond of the first index of the solver:
    /// the result of the root is not valid. The second value is the number of reads in the read log of the thread at
    /// the ask (`construct::geometry::frustum_read_count`): the reads of a part child before that point occur
    /// before the callback.
    Asked(usize, usize),
    /// The answer of the frustum: `true` if the circle can have the radius zero
    Answer(bool),
    /// The root function used the answer: a caller with [`FrustumAnswers`] counts the answer as used
    Used(bool),
}

/// One entry of the list of the support relationships of a bond: `DCM2_bond_data::add_support_relationship(other,
/// kind)` (0x2bed50), or `(other, kind, value)` (0x2bee90) for an ANGLE.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SupportRelationship {
    /// The index of the bond in the solver that gets the entry
    pub bond: usize,
    /// The index of the other bond of the entry
    pub other: usize,
    /// The constraint type of the relationship: COINCIDENT, TANGENT, PARALLEL, or ANGLE
    pub kind: ConstraintKind,
    /// The value of an ANGLE (the d node slot 95, `solved_value`), or `None` for the other types
    pub value: Option<f64>,
}

/// Panic for a construction or a root function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The midpoint case of the index 0 of `compute_from_two_rigid` (0x58eab2 thru 0x58f346): the point of the
/// `MIDSTAR_END` bond `e` (converted: its partner is the centre, and +248 is the other end) and the bond `o` of the
/// other end. `None` goes to `DCM2_t_2d`. O(1).
///
/// 1. The partner of `o` must be a line (`gm_type_f`), and L > |value of `o`| (`comisd` with `jbe`, thus a NaN gives
///    `None`), with L the linear resolution of `o`.
/// 2. p is the position of the other end (slot 169 of +248), and L > `DCM2_gm_distance_to_point(p, line)`.
/// 3. With u the direction of the line and c the position of the centre: s = (c − p) % u, and T gets the
///    translation p + (s + s)·u − the position of the point of `e` (`then_translate`).
/// 4. The status is 2 if Lg > |value of `o`| (`ucomisd` with `cmova`), else 1.
///
/// Thus the point of `e` is the mirror of the other end in the line through the centre, and the centre stays the
/// midpoint.
fn midpoint_end_on_line(e: &BondData<'_>, o: &BondData<'_>, t: &mut Transform2d) -> Option<TStatus> {
    let g = &o.globals;
    if o.gm_type_f() != GeometryKind::LINE || crate::branch::jbe(g.linear, o.value.abs()) {
        return None;
    }
    let view = e.view();
    let other = e
        .partner_before_midpoint
        .as_ref()
        .expect("a converted MIDSTAR_END bond has the other end at +248");
    let p = other.value(view);
    let distance = crate::measure::geometries::gm_distance_to_point(p, o.fixed(), view);
    if crate::branch::jbe(g.linear, distance) {
        return None;
    }
    let u = o.gm_direction_f();
    let c = e.gm_value_f();
    let s = (c - p).dot(u);
    let target = p + u * (s + s);
    t.then_translate(target - e.gm_value());
    Some(if g.accuracy > o.value.abs() {
        TStatus::Exact
    } else {
        TStatus::Resolution
    })
}

/// `DCM2_r_1gp_1d(a1, a2)` (0x7b5e70): the root of a pattern star bond `a1` (the class 5) and a distance. If the third
/// end of `a1` (+48) is a circular pattern (the type 17), 0 for a line that moves (+140 is 1), else −1. For each other
/// third end, −1. O(1).
fn r_1gp_1d(a1: &BondData<'_>) -> i32 {
    let circular = a1
        .third
        .as_ref()
        .is_some_and(|third| third.kind == GeometryKind::CIRCULAR_PATTERN);
    let line = a1.moving_kind == GeometryKind::LINE;
    -i32::from(!(circular && line))
}

/// `DCM2_r_1gp_1a` (0x7b5ea0), `DCM2_r_1np_1c` (0x7b78b0), and `DCM2_r_1rte_1a` (0x9492c0): the root 0, with no read
/// of the two bonds. O(1).
const ROOT_ZERO: i32 = 0;

/// Return two different bonds of the solver for mutable access.
///
/// # Panics
///
/// If `a` and `b` are equal, or if one is not a bond of the solver. The original reads one record twice for
/// equal indexes. The callers give 0 and 1.
fn pair<'b, 'a>(bonds: &'b mut [BondData<'a>], a: usize, b: usize) -> (&'b mut BondData<'a>, &'b mut BondData<'a>) {
    assert!(
        a != b,
        "the two bonds of a two-bond table must be different records: {a} and {b}"
    );
    if a < b {
        let (low, high) = bonds.split_at_mut(b);
        (&mut low[a], &mut high[0])
    } else {
        let (low, high) = bonds.split_at_mut(a);
        (&mut high[0], &mut low[b])
    }
}

/// The index of the two-bond tables: `classify_type(B) + 13·classify_type(A)` (`lea` at 0x58c4a7 and 0x58ea96).
///
/// Pitfall: the classes are 0 to 13, but the factor is 13. Thus (c, 13) gives the index of (c + 1, 0). The
/// tables test only the upper bound 117 (`cmp eax, 0x75` with `ja`).
fn two_bond_index(a: &BondData, b: &BondData) -> i32 {
    let class_a = a.classify_type();
    let class_b = b.classify_type();
    class_b.wrapping_add(class_a.wrapping_mul(13))
}

impl<'a> GeometrySolver<'a> {
    /// Make a solver for the bonds, with the values of the constructor `DCM2_geometry_solver(int, DCM2_geometry
    /// *)` (0x58a920) with a null geometry: the word 256 at +1656 (thus +1656 = 0 and +1657 = 1), no flag, and
    /// no preferred centre.
    #[must_use]
    pub const fn new(bonds: Vec<BondData<'a>>) -> Self {
        Self {
            bonds,
            root: 0,
            flag: None,
            apply: false,
            translate_only: true,
            geometry: SolverGeometry::None,
            preferred_centre: None,
            same_identity_class: false,
            internal_freedoms: 3,
            support_relationships: Ok(Vec::new()),
            zero_radius: ZeroRadius::Stop,
            answers: FrustumAnswers {
                ask: false,
                answers: Vec::new(),
                used: 0,
                asked: None,
            },
            invert_through_infinity: false,
            inversion_tested: false,
            inversion_strict: false,
            geometry_inversion: 0,
            circle_inversions: None,
        }
    }

    /// The same solver with no borrow of a spline curve: [`BondData::detached`] of each bond and
    /// [`BondGeometry::detached`] of the geometry (+1672). The other fields do not change. O(b) in the bonds.
    ///
    /// A caller that changes its system between two computes of one solver uses this form.
    ///
    /// # Panics
    ///
    /// If a geometry is a spline: `function` (at `address`) of a spline comes with task `task`.
    #[must_use]
    pub fn detached(self, function: &str, address: u32, task: &str) -> GeometrySolver<'static> {
        let geometry = match self.geometry {
            SolverGeometry::None => SolverGeometry::None,
            SolverGeometry::Moving => SolverGeometry::Moving,
            SolverGeometry::Other(g) => SolverGeometry::Other(Box::new(g.detached(function, address, task))),
        };
        GeometrySolver {
            bonds: self
                .bonds
                .into_iter()
                .map(|b| b.detached(function, address, task))
                .collect(),
            root: self.root,
            flag: self.flag,
            apply: self.apply,
            translate_only: self.translate_only,
            geometry,
            preferred_centre: self.preferred_centre,
            same_identity_class: self.same_identity_class,
            internal_freedoms: self.internal_freedoms,
            support_relationships: self.support_relationships,
            zero_radius: self.zero_radius,
            answers: self.answers,
            invert_through_infinity: self.invert_through_infinity,
            inversion_tested: self.inversion_tested,
            inversion_strict: self.inversion_strict,
            geometry_inversion: self.geometry_inversion,
            circle_inversions: self.circle_inversions,
        }
    }

    /// Make a solver for two bonds: the constructor `DCM2_geometry_solver(const DCM2_bond_data &, const
    /// DCM2_bond_data &, bool *)` (0x58a640) with a null flag.
    ///
    /// The word 257 goes to +1656, thus +1656 is 1. Then +1657 is 0 only if the two bonds are angles. The
    /// geometry (+1672) and the preferred centre (+1680) are null, and +1688 and +1660 are 0.
    #[must_use]
    pub fn from_two(a: BondData<'a>, b: BondData<'a>) -> Self {
        let translate_only = !(a.angle() && b.angle());
        Self {
            apply: true,
            translate_only,
            internal_freedoms: 0,
            ..Self::new(vec![a, b])
        }
    }

    /// Make a solver for three bonds: the constructor `DCM2_geometry_solver(const DCM2_bond_data &, const
    /// DCM2_bond_data &, const DCM2_bond_data &, bool *)` (0x58a750) with a null flag. O(1).
    ///
    /// The word 257 goes to +1656, then the code writes 0 to +1656 and 3 to +1640. Thus the solver does not apply a
    /// transform. +1657 is 0 only if the three bonds are angles. The geometry (+1672), the preferred centre (+1680),
    /// +1688, and +1660 are 0.
    #[must_use]
    pub fn from_three(a: BondData<'a>, b: BondData<'a>, c: BondData<'a>) -> Self {
        let translate_only = !(a.angle() && b.angle() && c.angle());
        Self {
            apply: false,
            translate_only,
            internal_freedoms: 0,
            ..Self::new(vec![a, b, c])
        }
    }

    /// Clear the flag that the caller gave (`*(+1648) = 0` if the pointer is not null).
    fn clear_flag(&mut self) {
        if let Some(flag) = self.flag.as_mut() {
            *flag = false;
        }
    }

    /// The index of the one-bond tables: `gm_alias_f + 28 × gm_dimensioned_to_alias` of bond 0. The original
    /// calls `gm_dimensioned_to_alias` first.
    fn one_bond_index(b: &BondData) -> i32 {
        let moving = b.gm_dimensioned_to_alias().0;
        b.gm_alias_f().0.wrapping_add(moving.wrapping_mul(28))
    }

    /// The root of one bond: `DCM2_geometry_solver::root_from_one()` (0x58c180).
    ///
    /// The cases of the index `alias(partner) + 28 × alias(geometry that moves)`:
    ///
    /// | Index | Root |
    /// |---|---|
    /// | 0 (P, P) | 0 if +124 > 1 or the effective type is not 0, else `DCM2_r_p_p` |
    /// | 1 (P, L) | `DCM2_r_p_l` with no flag |
    /// | 28 (L, P) | `DCM2_r_l_p` |
    /// | 29, 44 (L, L) | `DCM2_r_l_l_a` for an angle. Else `DCM2_r_l_l_d`, and the result −1 |
    /// | 449, 451, 473, 701, 703 | `DCM2_r_l_l_a` |
    /// | 3, 84 | 0 for CONIC_CONSTRAINT (78) and CONCENTRIC (2). Else the flag clears, then the curve root (task G.7) |
    /// | 31 | `DCM2_r_l_pa` ([`super::line_curve::r_l_pa`]) for a bond that is not an angle, else `DCM2_r_l_pa_a`, which gives 0 |
    /// | 85 | an angle: `DCM2_r_pa_l_a`, which gives 0. Else the flag clears, then [`super::line_curve::r_pa_l`] |
    /// | 87 | the curve roots (tasks G.7 and B.3). 87 gives 0 for a type that is not an angle and has an effective type other than 0 |
    /// | 464 (16, 16) | the root of two linear patterns (task B.4) |
    /// | other | −1 |
    ///
    /// Pitfall (measured, 0x58c353 thru 0x58c358): for a distance between two lines, the code calls
    /// `DCM2_r_l_l_d` and then returns −1 with `or eax, −1`. It ignores the result 1 of that function.
    ///
    /// # Panics
    ///
    /// If the solver has no bond, for the cases of other tasks in the table,
    /// and for the cases of other tasks in [`Self::root_from_one_three_ended`] for a bond with a third end.
    pub fn root_from_one(&mut self) -> i32 {
        let b = &mut self.bonds[0];
        b.convert_from_midpoint();
        if b.third.is_some() {
            return self.root_from_one_three_ended();
        }
        if b.offset_offset {
            return super::offset::r_offset_offset(b);
        }
        let index = Self::one_bond_index(b);
        let circle_centre = matches!(b.kind, ConstraintKind::CONIC_CONSTRAINT | ConstraintKind::CONCENTRIC);
        match index {
            0 => {
                if b.n_constraints > 1 || b.effective_type() != ConstraintKind::DISTANCE {
                    0
                } else {
                    r_p_p(b)
                }
            }
            1 => r_p_l(b, None),
            3 | 84 if circle_centre => 0,
            3 => {
                self.clear_flag();
                super::ellipse::r_p_pa(&mut self.bonds[0])
            }
            84 => {
                self.clear_flag();
                super::ellipse::r_pa_p(&mut self.bonds[0])
            }
            28 => r_l_p(b),
            29 | 44 => {
                if b.angle() {
                    r_l_l_a(b)
                } else {
                    r_l_l_d(b);
                    -1
                }
            }
            // `DCM2_r_l_pa_a` (0x78ab60) gives 0.
            31 if b.angle() => 0,
            31 => super::line_curve::r_l_pa(b),
            // `DCM2_r_pa_l_a` (0x78b490) gives 0.
            85 if b.angle() => 0,
            85 => {
                self.clear_flag();
                super::line_curve::r_pa_l(&mut self.bonds[0])
            }
            87 => {
                if b.angle() {
                    // `DCM2_r_pa_pa_a` (0x78b8b0) gives 0.
                    0
                } else if b.n_constraints == 5 {
                    not_ported("DCM2_r_ellipse_ellipse", 0x44_e630, "B.3")
                } else if b.kind == ConstraintKind::COINCIDENT {
                    not_ported("DCM2_r_parametric_parametric", 0x78_c4c0, "B.3")
                } else if b.effective_type() == ConstraintKind::DISTANCE {
                    self.clear_flag();
                    super::curve_pair::r_pa_pa(&mut self.bonds[0])
                } else {
                    0
                }
            }
            464 => not_ported("DCM2_dm_line_line_root of two linear patterns", 0x38_ca10, "B.4"),
            449 | 451 | 473 | 701 | 703 => r_l_l_a(b),
            _ => -1,
        }
    }

    /// The construction of one bond: `DCM2_geometry_solver::compute_from_one(DCM2_transform_2d *T)` (0x58e350).
    ///
    /// Before the table: `convert_from_midpoint`, the three-ended and offset cases, and +64 := +72 when +129 is
    /// clear. Thus a bond that does not go to a centre uses the value of `effective_value`.
    ///
    /// | Index | Construction |
    /// |---|---|
    /// | 0 (P, P) | +124 = 2 and COINCIDENT (6): `DCM2_t_p_p` into a new identity transform, then applied to the geometry or copied over T. +124 = 2 and other types: `DCM2_t_p_p_dd(T)`. +124 = 3: two circles (`DCM2_c_circle_circle`, which reads [`Self::circle_inversions`]) or a circular pattern (task B.4). Other counts: `DCM2_t_p_p(T)` |
    /// | 1 (P, L) | `DCM2_t_p_l(T)` |
    /// | 28 (L, P) | `DCM2_t_l_p(T)` |
    /// | 29, 44 (L, L) | `DCM2_t_l_l_a(T, +1680)` |
    /// | 3, 84 | CONCENTRIC (2): `DCM2_t_p_p(T)`. CONIC_CONSTRAINT (78): task B.3. Other types: 3 gives `DCM2_t_p_pa(T)` ([`super::ellipse::t_p_pa`]), and 84 gives `DCM2_t_pa_p(T)` ([`super::ellipse::t_pa_p`]) |
    /// | 31 | an angle: `DCM2_t_l_pa_a` (`DCM2_t_l_l_a(T, null)`). +1657: [`super::line_curve::t_l_pa_translate`]. Else [`super::line_curve::t_l_pa`] |
    /// | 85 | an angle: [`super::line_curve::t_pa_l_a`]. Else [`super::line_curve::t_pa_l`] with +1657 |
    /// | 449, 451 | `DCM2_t_l_pa_a` of a linear pattern and a line or a curve: `DCM2_t_l_l_a(T, null)` |
    /// | 87 | +124 = 2 and CONCENTRIC: `DCM2_t_p_p(T)`. +124 = 3 and COINCIDENT, or +124 = 5: task B.3. +124 = 1 and an angle: `DCM2_t_pa_pa_a` (`DCM2_t_l_l_a(T, null)`). Other counts from 1 to 3: [`super::curve_pair::t_pa_pa`] with +1657. +124 = 4, more than 5, or less than 1: 0 |
    /// | 464 | `DCM2_t_make_identical` of two linear patterns (task B.4) |
    /// | other, also 473, 701, and 703 | 0 |
    ///
    /// Pitfall: `root_from_one` gives `DCM2_r_l_l_a` for 473, 701, and 703, but this table gives 0 for them.
    ///
    /// # Panics
    ///
    /// If the solver has no bond, and for the cases of other tasks in the table.
    pub fn compute_from_one(&mut self, t: &mut Transform2d) -> TStatus {
        let apply = self.apply;
        let b = &mut self.bonds[0];
        b.convert_from_midpoint();
        if b.third.is_some() {
            return super::three_ended::compute_from_one_three_ended(b, t, apply);
        }
        if b.offset_offset {
            return super::offset::c_offset_offset(&mut self.bonds[0]);
        }
        let an_offset = b.moving.is_some_and(|g| g.type_bit() & OFFSET_TYPE_BITS != 0);
        if an_offset && !self.apply {
            return super::offset::c_offset_g(&mut self.bonds[0]);
        }
        if !b.to_centre {
            b.value = b.effective_value;
        }
        let b = &self.bonds[0];
        let angle = b.angle();
        match Self::one_bond_index(b) {
            0 => match b.n_constraints {
                3 if b.moving_kind == GeometryKind::CIRCULAR_PATTERN => {
                    not_ported("DCM2_t_make_identical of a circular pattern", 0xb2_1190, "B.4")
                }
                3 => self.c_circle_circle(),
                2 if b.kind == ConstraintKind::COINCIDENT => self.coincident_points(t),
                2 => t_p_p_dd(b, t),
                _ => t_p_p(b, t),
            },
            1 => t_p_l(b, t),
            3 | 84 if b.kind == ConstraintKind::CONCENTRIC => t_p_p(b, t),
            3 | 84 if b.kind == ConstraintKind::CONIC_CONSTRAINT => not_ported("DCM2_t_p_cc", 0x78_91b0, "B.3"),
            3 => super::ellipse::t_p_pa(&mut self.bonds[0], t),
            84 => super::ellipse::t_pa_p(&mut self.bonds[0], t),
            28 => t_l_p(b, t),
            29 | 44 => t_l_l_a(b, t, self.preferred_centre),
            // `DCM2_t_l_pa_a` (0x78ab30) calls `globals_seed`, then `DCM2_t_l_l_a(b, t, null)`.
            31 if angle => t_l_l_a(b, t, None),
            31 if self.translate_only => super::line_curve::t_l_pa_translate(&mut self.bonds[0], t),
            31 => super::line_curve::t_l_pa(&mut self.bonds[0], t),
            85 if angle => super::line_curve::t_pa_l_a(b, t),
            85 => super::line_curve::t_pa_l(&mut self.bonds[0], t, self.translate_only),
            87 => match b.n_constraints {
                2 if b.kind == ConstraintKind::CONCENTRIC => t_p_p(b, t),
                3 if b.kind == ConstraintKind::COINCIDENT => {
                    not_ported("DCM2_c_parametric_parametric", 0x78_c560, "B.3")
                }
                5 => not_ported("DCM2_c_ellipse_ellipse", 0x44_e430, "B.3"),
                // `DCM2_t_pa_pa_a` (0x78b880) calls `globals_seed`, then `DCM2_t_l_l_a(b, t, null)`.
                1 if angle => t_l_l_a(b, t, None),
                1..=3 => super::curve_pair::t_pa_pa(&mut self.bonds[0], t, self.translate_only),
                _ => TStatus::Failed,
            },
            // A linear pattern and a line or a curve: `DCM2_t_l_pa_a` (0x78ab30) calls `globals_seed`, then
            // `DCM2_t_l_l_a(b, t, null)`.
            449 | 451 => t_l_l_a(b, t, None),
            464 => not_ported("DCM2_t_make_identical of two linear patterns", 0xb2_1190, "B.4"),
            _ => TStatus::Failed,
        }
    }

    /// The case of two coincident points in `compute_from_one` (+124 = 2, COINCIDENT).
    ///
    /// `DCM2_t_p_p` writes into a new identity transform. If the geometry of the solver (+1672) is the geometry
    /// that moves, the code applies that transform to it (geometry slot 38 with `false`) and T does not change.
    /// Else T becomes a copy of it (`DCM2_transform_2d::operator=`).
    fn coincident_points(&mut self, t: &mut Transform2d) -> TStatus {
        let mut local = Transform2d::IDENTITY;
        let status = t_p_p(&self.bonds[0], &mut local);
        if self.geometry == SolverGeometry::Moving {
            let b = &mut self.bonds[0];
            let view = *b.view();
            b.moving
                .as_mut()
                .expect("the solver geometry is the geometry that moves, thus bond 0 has one")
                .apply_transform(&local, &view);
        } else {
            t.copy_from(&local);
        }
        status
    }

    /// `DCM2_c_circle_circle(bond)` (0x2ed6f0) for bond 0 (+124 = 3): the circle that moves becomes identical to the
    /// fixed circle. T does not change, and the result is `Exact`. O(1).
    ///
    /// 1. The slot of the present state of the circle that moves gets the translation `f − m`, with m and f the
    ///    centres of the two circles (`gm_value`, then `gm_value_f`). This is `DCM2_geometry::then_translate(v,
    ///    false)` (0x5ba830).
    /// 2. The same slot gets the offset 1 `r_f − r_m` (`DCM2_geometry::then_offset_1(delta, false)`, 0x5bad50), with
    ///    r_f and r_m the radii of the fixed circle and of the moved circle (slot 54 with `true`, in this sequence).
    /// 3. If the bits 2 (`inverted`) and 1 (`inter_inverted`) of the word +376 of the fixed circle are different, and
    ///    the circle that moves has a type bit of 0x404, its bit 2 becomes the opposite of its bit 1
    ///    (`set_current_inverted(!inter_inverted)`, 0x663880).
    ///
    /// The words +376 are [`Self::circle_inversions`]. Measured with `gdb` in the CAD models of the seeds 12334,
    /// 10848, 34228, 4162, 33378, 2882, 6615, and 9401 (size 30): 110 calls, each with two circles (the type bits
    /// 0x4) and the words +376 both 0. In the model 12334, the two calls come from `DCM2_g_g_compute`.
    ///
    /// # Panics
    ///
    /// Without [`Self::circle_inversions`] (a caller other than the identity path of `DCM2_g_g_compute`), and for an
    /// inverted fixed circle: `DCM2_geometry::can_be_inverted` (0x5bbb40) of the circle that moves can ask the frustum,
    /// and a `false` reads the options 1038100 and 1000300 (task G.7).
    fn c_circle_circle(&mut self) -> TStatus {
        let Some([moving_word, fixed_word]) = self.circle_inversions else {
            not_ported(
                "DCM2_c_circle_circle with no inversion words of its circles (a caller other than the identity path \
                 of DCM2_g_g_compute)",
                0x2e_d6f0,
                "G.7",
            )
        };
        let fixed_inverted = fixed_word & 4 != 0;
        if fixed_inverted {
            not_ported(
                "DCM2_c_circle_circle of an inverted fixed circle (DCM2_geometry::can_be_inverted, 0x5bbb40)",
                0x2e_d6f0,
                "G.7",
            );
        }
        let b = &mut self.bonds[0];
        let view = *b.view();
        let m = b.gm_value();
        let f = b.gm_value_f();
        let k = view.state.slot();
        let moving = b
            .moving
            .as_mut()
            .expect("DCM2_c_circle_circle moves the geometry of bond 0");
        moving.slots.slots[k].then_translate(f - m);
        let r_f = b
            .fixed
            .as_ref()
            .expect("DCM2_c_circle_circle reads the fixed circle of bond 0")
            .radius(&view);
        let moving = b.moving.as_mut().expect("the geometry of bond 0");
        let r_m = moving.radius(&view);
        super::circle_centre::then_offset_1(&mut moving.slots.slots[k], r_f - r_m);
        let fixed_inter = fixed_word & 2 != 0;
        let mut moving_word = moving_word;
        if fixed_inverted != fixed_inter && moving.type_bit() & 0x404 != 0 {
            let current = moving_word & 2 == 0;
            moving_word = if current { moving_word | 4 } else { moving_word & !4 };
        }
        self.circle_inversions = Some([moving_word, fixed_word]);
        TStatus::Exact
    }

    /// The root of two bonds: `DCM2_geometry_solver::root_from_two_rigid(int a, int b)` (0x58c450, notes section
    /// 102.4).
    ///
    /// The code calls `convert_from_midpoint` on A and on B, then selects a row by `13·class(A) + class(B)`:
    ///
    /// | Index | (A, B) | Root |
    /// |---|---|---|
    /// | 0, 117 | (0, 0), (9, 0) | `DCM2_r_2d(A, B, +1657, flag)` |
    /// | 9 | (0, 9) | the flag clears, then `DCM2_r_2d(A, B, +1657, flag)` |
    /// | 1, 13 | (0, 1), (1, 0) | `DCM2_r_1d_1a` with the distance first |
    /// | 15, 16, 27, 40 | (1, 2), (1, 3), (2, 1), (3, 1) | 0 if the class-2 or class-3 bond is not an angle and has +124 = 1 (`DCM2_r_1s_1a` and `DCM2_r_1x_1a` give 0), else −1 |
    /// | 3, 39 | (0, 3), (3, 0) | 0 if the class-3 bond is an angle (`DCM2_r_1ax_1d` gives 0), else −1 |
    /// | 28 | (2, 2) | the same angle flags: −1 if A +144 is not 0, else −1 (`DCM2_r_2ds`) or 0 (`DCM2_r_2as`). Different flags: 0 (`DCM2_r_1as_1ds`) |
    /// | 29, 41, 42 | the axis rows | −1 (`DCM2_r_1ax_1ds` and `DCM2_r_1ax_1dx` give −1) |
    /// | 70 | (5, 5) | −1 unless (A +122 and B +121) or (B +122 and A +121). Then 0 if the third ends are equal, else −1 |
    /// | 112 | (8, 8) | 0 |
    /// | 5, 65 | (0, 5), (5, 0) | −1 if the class-5 bond is not an angle, else `DCM2_r_1gp_1d(class 5, other)` |
    /// | 18, 66 | (1, 5), (5, 1) | −1 if the class-5 bond is an angle, else `DCM2_r_1gp_1a`, which gives 0 |
    /// | 20, 92, 58, 82 | (1, 7), (7, 1), (4, 6), (6, 4) | `DCM2_r_1rte_1a` and `DCM2_r_1np_1c`, which give 0 |
    /// | 2, 26 | (0, 2), (2, 0) | −1 for a midpoint star end. Else a class-2 bond that is not an angle with +121: [`super::symmetry_star::r_1ds_1d`] with the class-2 bond first (the row 26 with a null flag). Else [`super::symmetry_star::r_1as_1d`] with the class-2 bond first |
    /// | 6, 78, 19, 79, 84 | the other rows | the root functions of task B.4, after the guards of the notes |
    /// | other | | −1 |
    ///
    /// The root functions of the rows 28, 29, 41, and 42 are trivial. Thus this port gives their results.
    ///
    /// # Panics
    ///
    /// If `a` equals `b` or is not a bond of the solver, and for the root functions of task B.4.
    pub fn root_from_two_rigid(&mut self, a: usize, b: usize) -> i32 {
        let translate = self.translate_only;
        let flag = self.flag.as_mut();
        let (ba, bb) = pair(&mut self.bonds, a, b);
        ba.convert_from_midpoint();
        bb.convert_from_midpoint();
        let index = two_bond_index(ba, bb);
        let midstar_end = ConstraintKind::MIDSTAR_END;
        match index {
            0 | 117 => r_2d(ba, bb, translate, flag),
            9 => {
                let mut flag = flag;
                if let Some(f) = flag.as_deref_mut() {
                    *f = false;
                }
                r_2d(ba, bb, translate, flag)
            }
            1 => r_1d_1a(ba, bb, flag),
            13 => r_1d_1a(bb, ba, flag),
            2 if ba.kind_before_midpoint == midstar_end => -1,
            2 if !bb.angle() && bb.distance_part => super::symmetry_star::r_1ds_1d(bb, ba, flag),
            // `DCM2_r_1as_1d` gets a null flag (the decompiled lines 52 and 99).
            2 => super::symmetry_star::r_1as_1d(bb, ba),
            26 if bb.kind_before_midpoint == midstar_end => -1,
            // The row 26 gives a null flag (the decompiled line 94).
            26 if !ba.angle() && ba.distance_part => super::symmetry_star::r_1ds_1d(ba, bb, None),
            26 => super::symmetry_star::r_1as_1d(ba, bb),
            3 => {
                if bb.angle() {
                    0
                } else {
                    -1
                }
            }
            39 => {
                if ba.angle() {
                    0
                } else {
                    -1
                }
            }
            5 if bb.angle() => r_1gp_1d(bb),
            65 if ba.angle() => r_1gp_1d(ba),
            5 | 65 => -1,
            6 | 78 => not_ported("DCM2_r_1np_1d", 0x7b_b1a0, "B.4"),
            15 | 16 => {
                if bb.angle() || bb.n_constraints != 1 {
                    -1
                } else {
                    0
                }
            }
            27 | 40 => {
                if ba.angle() || ba.n_constraints != 1 {
                    -1
                } else {
                    0
                }
            }
            18 if !bb.angle() => ROOT_ZERO,
            66 if !ba.angle() => ROOT_ZERO,
            19 if !bb.angle() => not_ported("DCM2_r_1np_1a", 0x7b_7b20, "B.4"),
            79 if !ba.angle() => not_ported("DCM2_r_1np_1a", 0x7b_7b20, "B.4"),
            18 | 66 | 19 | 79 => -1,
            20 | 92 => ROOT_ZERO,
            28 => {
                if ba.angle() != bb.angle() {
                    // `DCM2_r_1as_1ds` (0xb2b910) gives 0.
                    0
                } else if ba.moving_alias.0 != 0 || ba.distance_part {
                    // `DCM2_r_2ds` (0xb2b6b0) gives −1.
                    -1
                } else {
                    // `DCM2_r_2as` (0xb2b6a0) gives 0.
                    0
                }
            }
            29 | 41 | 42 => -1,
            58 | 82 => ROOT_ZERO,
            70 => {
                let paired = (ba.angle_part && bb.distance_part) || (bb.angle_part && ba.distance_part);
                // The original compares the pointers at +48. This port compares the values.
                if paired && bb.third == ba.third { 0 } else { -1 }
            }
            84 if ba.moving_kind == GeometryKind::LINEAR_PATTERN => not_ported("DCM2_r_t_2np", 0x7b_61d0, "B.4"),
            84 => not_ported("DCM2_r_o_2np", 0x7b_a960, "B.4"),
            112 => 0,
            _ => -1,
        }
    }

    /// The construction of two bonds: `DCM2_geometry_solver::compute_from_two_rigid(T, int a, int b)` (0x58ea30,
    /// notes section 102.6).
    ///
    /// The index is the same as in [`Self::root_from_two_rigid`]. k is the root of the node (+1644).
    ///
    /// | Index | Construction |
    /// |---|---|
    /// | 0 | the midpoint case of two points (`midpoint_end_on_line`), else `DCM2_t_2d(A, B, k, T, +1657, false, 0.0)` |
    /// | 1, 13 | `DCM2_t_1d_1a(T, +1680)` with the distance first |
    /// | 29, 41 | `DCM2_t_1ax_1ds` gives 2 and does not change T, if the angle flags agree with the row. Else 0 |
    /// | 42 | `DCM2_t_1ax_1dx` gives 2 and does not change T, if one bond is an angle. Else 0 |
    /// | 28 | the same angle flags: 0 if A +144 is not 0, else 0 (`DCM2_t_2ds`) or `DCM2_t_2as` (task B.4). Different flags: `DCM2_t_1as_1ds` (task B.4) |
    /// | 3, 39 | 0 if the class-3 bond is not an angle, else [`super::symmetry_star::t_1ax_1d`] with the class-3 bond first |
    /// | 18, 66 | 0 if the class-5 bond is an angle, else `DCM2_t_1gp_1a` with the class-5 bond first ([`super::pattern_star::t_1gp_1a`]) |
    /// | 19, 79 | 0 if the class-6 bond is an angle, else `DCM2_t_1np_1a` (task B.4) |
    /// | 70 | 0 unless the angle and distance bytes pair, else `DCM2_t_1ap_1cp` (task B.4) |
    /// | 9, 117 | `DCM2_t_1d_1mind` (0xb245a0) with the distance first ([`t_1d_1mind`]) |
    /// | 2, 26 | a class-2 bond that is not an angle with +121: [`super::symmetry_star::t_1ds_1d`] with the class-2 bond first. Else [`super::symmetry_star::t_1as_1d`] with the class-2 bond first |
    /// | 15, 27 | [`super::symmetry_star::t_1s_1a`] with the class-2 bond first |
    /// | 16, 40 | [`super::symmetry_star::t_1x_1a`] with the class-3 bond first |
    /// | 5, 65, 6, 78, 7, 91, 20, 92, 58, 82, 84, 112 | the constructions of task B.4 |
    /// | other | 0 |
    ///
    /// Pitfall: the root table and this table are different. For example, the rows 9 and 117 construct with
    /// `DCM2_t_1d_1mind`, but the root uses `DCM2_r_2d`, and the rows 7 and 91 have a construction but the root −1.
    ///
    /// # Panics
    ///
    /// If `a` equals `b` or is not a bond of the solver, and for the constructions of task B.4.
    pub fn compute_from_two_rigid(&mut self, t: &mut Transform2d, a: usize, b: usize) -> TStatus {
        let (root, translate, centre) = (self.root, self.translate_only, self.preferred_centre);
        let (ba, bb) = pair(&mut self.bonds, a, b);
        ba.convert_from_midpoint();
        bb.convert_from_midpoint();
        match two_bond_index(ba, bb) {
            0 => {
                if ba.moving_kind == GeometryKind::POINT && bb.moving_kind == GeometryKind::POINT {
                    let (end, centre_kind) = (ConstraintKind::MIDSTAR_END, ConstraintKind::MIDSTAR_CEN);
                    let (ka, kb) = (ba.kind_before_midpoint, bb.kind_before_midpoint);
                    let pair = if ka == end && kb != centre_kind {
                        Some((&*ba, &*bb))
                    } else if kb == end && ka != centre_kind {
                        Some((&*bb, &*ba))
                    } else {
                        None
                    };
                    if let Some((e, o)) = pair
                        && let Some(status) = midpoint_end_on_line(e, o, t)
                    {
                        return status;
                    }
                }
                t_2d(ba, bb, root, t, translate, None)
            }
            1 => t_1d_1a(ba, bb, t, centre),
            13 => t_1d_1a(bb, ba, t, centre),
            2 if !bb.angle() && bb.distance_part => super::symmetry_star::t_1ds_1d(bb, ba, root, t),
            2 => super::symmetry_star::t_1as_1d(bb, ba, root, t),
            26 if !ba.angle() && ba.distance_part => super::symmetry_star::t_1ds_1d(ba, bb, root, t),
            26 => super::symmetry_star::t_1as_1d(ba, bb, root, t),
            3 if !bb.angle() => TStatus::Failed,
            39 if !ba.angle() => TStatus::Failed,
            3 => super::symmetry_star::t_1ax_1d(bb, ba, t),
            39 => super::symmetry_star::t_1ax_1d(ba, bb, t),
            5 | 65 => not_ported("DCM2_t_1gp_1d", 0x7b_c800, "B.4"),
            6 | 78 => not_ported("DCM2_t_1np_1d", 0x7b_d290, "B.4"),
            7 | 91 => not_ported("DCM2_t_1rte_1d", 0x94_9ac0, "B.4"),
            9 => t_1d_1mind(ba, bb, t),
            117 => t_1d_1mind(bb, ba, t),
            15 => super::symmetry_star::t_1s_1a(bb, ba, t),
            27 => super::symmetry_star::t_1s_1a(ba, bb, t),
            16 => super::symmetry_star::t_1x_1a(bb, ba, t),
            40 => super::symmetry_star::t_1x_1a(ba, bb, t),
            18 | 19 if bb.angle() => TStatus::Failed,
            66 | 79 if ba.angle() => TStatus::Failed,
            18 => super::pattern_star::t_1gp_1a(bb, ba, t),
            66 => super::pattern_star::t_1gp_1a(ba, bb, t),
            19 | 79 => not_ported("DCM2_t_1np_1a", 0x7b_d630, "B.4"),
            20 | 92 => not_ported("DCM2_t_1rte_1a", 0x94_9e30, "B.4"),
            28 => {
                if ba.angle() != bb.angle() {
                    not_ported("DCM2_t_1as_1ds", 0xb2_d250, "B.4")
                } else if ba.moving_alias.0 != 0 || ba.distance_part {
                    // `DCM2_t_2ds` (0xb2b6c0) gives 0.
                    TStatus::Failed
                } else {
                    not_ported("DCM2_t_2as", 0xb2_bb20, "B.4")
                }
            }
            // `DCM2_t_1ax_1ds` (0xb2b950) gives 2 and does not change T.
            29 if !ba.angle() && bb.angle() => TStatus::Exact,
            41 if ba.angle() && !bb.angle() => TStatus::Exact,
            // `DCM2_t_1ax_1dx` (0xb2b980) gives 2 and does not change T.
            42 if ba.angle() || bb.angle() => TStatus::Exact,
            58 | 82 => not_ported("DCM2_t_1np_1c", 0x7b_d0b0, "B.4"),
            70 if (ba.angle_part && bb.distance_part) || (bb.angle_part && ba.distance_part) => {
                not_ported("DCM2_t_1ap_1cp", 0x7b_ce30, "B.4")
            }
            84 if ba.moving_kind == GeometryKind::LINEAR_PATTERN => not_ported("DCM2_t_t_2np", 0x7b_6850, "B.4"),
            84 => not_ported("DCM2_t_o_2np with the byte +1656", 0x7b_b870, "B.4"),
            112 => not_ported("DCM2_t_rt_2ert", 0x94_9630, "B.4"),
            _ => TStatus::Failed,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};

    fn solver(
        moving: BondGeometry<'static>,
        fixed: BondGeometry<'static>,
        kind: ConstraintKind,
        v: f64,
    ) -> GeometrySolver<'static> {
        GeometrySolver::new(vec![BondData::new(
            Some(moving),
            Some(fixed),
            Some(data(kind, v)),
            true,
            v,
            None,
            globals(),
        )])
    }

    #[test]
    fn the_point_cases_of_one_bond() {
        let mut s = solver(point(3.0, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(s.root_from_one(), 0);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_one(&mut t), TStatus::Exact);
        assert_eq!(t.translation(), Vec2::new(-2.0, 0.0));
        // A count of 2 gives the root 0 with no root function.
        s.bonds[0].n_constraints = 2;
        assert_eq!(s.root_from_one(), 0);
    }

    #[test]
    fn coincident_points_replace_the_transform_or_move_the_geometry() {
        let mut s = solver(point(3.0, 0.0), point(1.0, 1.0), ConstraintKind::COINCIDENT, 0.0);
        s.bonds[0].n_constraints = 2;
        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(5.0, 5.0));
        assert_eq!(s.compute_from_one(&mut t), TStatus::Exact);
        // T is replaced, not composed: the translation is the one of t_p_p.
        assert_eq!(t.translation(), Vec2::new(-2.0, 1.0));
        // With the geometry that moves as the solver geometry, T does not change.
        s.geometry = SolverGeometry::Moving;
        let mut t = Transform2d::IDENTITY;
        s.compute_from_one(&mut t);
        assert_eq!(t, Transform2d::IDENTITY);
        assert_eq!(s.bonds[0].gm_value(), Vec2::new(1.0, 1.0));
    }

    #[test]
    fn the_line_cases_of_one_bond() {
        // The point is on the right of the line: c = (0, −1) × (1, 0) = 1.0, thus the root 1.
        let mut s = solver(
            point(0.0, 0.0),
            line((0.0, 2.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(s.root_from_one(), 0);
        assert_eq!(s.bonds[0].kept_root(), 1);
        let mut s = solver(
            line((0.0, 0.0), (1.0, 0.0)),
            point(0.0, -2.0),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(s.root_from_one(), 0);
        assert_eq!(s.bonds[0].kept_root(), 1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_one(&mut t), TStatus::Exact);
    }

    #[test]
    fn two_lines_with_a_distance_give_the_root_minus_1_and_store_a_side() {
        let mut s = solver(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 1.0), (1.0, 0.0)),
            ConstraintKind::DISTANCE,
            1.0,
        );
        assert_eq!(s.root_from_one(), -1);
        assert_eq!(s.bonds[0].kept_root(), 2);
        let mut s = solver(
            line((0.0, 0.0), (1.0, 0.0)),
            line((0.0, 1.0), (0.0, 1.0)),
            ConstraintKind::ANGLE,
            0.0,
        );
        assert_eq!(s.root_from_one(), 0);
        let mut t = Transform2d::IDENTITY;
        s.preferred_centre = Some(Vec2::new(0.0, 0.0));
        assert_eq!(s.compute_from_one(&mut t), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(1.0, 0.0)), Vec2::new(0.0, 1.0));
    }

    #[test]
    fn compute_from_one_uses_the_effective_value_off_the_centre() {
        let mut s = solver(point(3.0, 0.0), point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        s.bonds[0].effective_value = 2.0;
        s.bonds[0].to_centre = false;
        let mut t = Transform2d::IDENTITY;
        s.compute_from_one(&mut t);
        assert_eq!((s.bonds[0].value, t.translation()), (2.0, Vec2::new(-1.0, 0.0)));
    }

    #[test]
    fn other_indexes_fail() {
        let pattern = BondGeometry::new(GeometryKind::SET, point(0.0, 0.0).value);
        let mut s = solver(pattern, point(0.0, 0.0), ConstraintKind::DISTANCE, 1.0);
        assert_eq!(s.root_from_one(), -1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_one(&mut t), TStatus::Failed);
    }

    fn two(a: BondData<'static>, b: BondData<'static>) -> GeometrySolver<'static> {
        let mut s = GeometrySolver::new(vec![a, b]);
        s.translate_only = false;
        s
    }

    fn distance(moving: BondGeometry<'static>, fixed: BondGeometry<'static>, v: f64) -> BondData<'static> {
        BondData::new(
            Some(moving),
            Some(fixed),
            Some(data(ConstraintKind::DISTANCE, v)),
            true,
            v,
            None,
            globals(),
        )
    }

    #[test]
    fn a_point_with_two_distances_goes_through_the_two_tables() {
        let p = point(0.0, 1.0);
        let mut s = two(distance(p, point(-3.0, -3.0), 5.0), distance(p, point(3.0, -3.0), 5.0));
        let root = s.root_from_two_rigid(0, 1);
        assert_eq!(root, 1);
        s.root = root;
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_two_rigid(&mut t, 0, 1), TStatus::Exact);
        assert_eq!(t.apply(Vec2::new(0.0, 1.0)), Vec2::new(0.0, 1.0));
    }

    #[test]
    fn a_line_with_a_distance_and_an_angle_goes_through_the_two_tables() {
        let l = line((0.0, 1.0), (1.0, 0.0));
        let mut d = distance(l, point(0.0, 0.0), 1.0);
        r_l_p(&mut d);
        let a = BondData::new(
            Some(l),
            Some(line((5.0, 5.0), (0.0, 1.0))),
            Some(data(ConstraintKind::ANGLE, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        // (1, 0): the angle bond first gives the row 13, and the root function gives 0.
        let mut s = two(a, d);
        s.flag = Some(true);
        assert_eq!(s.root_from_two_rigid(0, 1), 0);
        assert_eq!(s.flag, Some(true));
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_two_rigid(&mut t, 0, 1), TStatus::Exact);
        let q0 = t.apply(Vec2::new(0.0, 1.0));
        let q1 = t.apply(Vec2::new(1.0, 1.0));
        assert!((q1.x - q0.x).abs() < 1.0e-15);
        // The other order of the records gives the row 1 and the same transform.
        let mut s2 = two(s.bonds[1], s.bonds[0]);
        let mut t2 = Transform2d::IDENTITY;
        assert_eq!(s2.compute_from_two_rigid(&mut t2, 0, 1), TStatus::Exact);
        assert_eq!(t2, t);
    }

    #[test]
    fn the_class_13_wraps_into_the_next_row() {
        let p = point(0.0, 1.0);
        let curve = BondGeometry::new(GeometryKind::ELLIPSE, point(0.0, 0.0).value);
        let radius = |b: &mut BondData| b.kind = ConstraintKind::RADIUS;
        // (0, 13) runs the row of (1, 0): DCM2_r_1d_1a(B, A, flag). The curve partner of A clears the flag.
        let a = distance(p, curve, 1.0);
        let mut b = distance(p, point(3.0, 0.0), 1.0);
        radius(&mut b);
        assert_eq!((a.classify_type(), b.classify_type()), (0, 13));
        let mut s = two(a, b);
        s.flag = Some(true);
        assert_eq!(s.root_from_two_rigid(0, 1), 0);
        assert_eq!(s.flag, Some(false));
        // (8, 13) runs the row of (9, 0): DCM2_r_2d, not −1.
        let mut a = distance(p, point(-3.0, -3.0), 5.0);
        a.kind = ConstraintKind::EQUAL_RELATIVE_TRANSFORM_CEN;
        let mut b = distance(p, point(3.0, -3.0), 5.0);
        radius(&mut b);
        assert_eq!((a.classify_type(), b.classify_type()), (8, 13));
        let mut s = two(a, b);
        assert_eq!(s.root_from_two_rigid(0, 1), 1);
        // (9, 13) is 130, more than 117: the default row.
        let mut a = distance(p, point(-3.0, -3.0), 5.0);
        a.minimum = true;
        let mut b = distance(p, point(3.0, -3.0), 5.0);
        radius(&mut b);
        let mut s = two(a, b);
        assert_eq!(s.root_from_two_rigid(0, 1), -1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_two_rigid(&mut t, 0, 1), TStatus::Failed);
    }

    #[test]
    fn the_trivial_rows_of_the_two_tables() {
        let p = point(0.0, 1.0);
        let make = |kind: i32, angle: bool| {
            let mut b = distance(p, point(1.0, 0.0), 1.0);
            b.kind = ConstraintKind(kind);
            b.distance_part = !angle;
            b
        };
        // (3, 3): the same angle flags give −1. (2, 2) with different flags gives 0.
        let mut s = two(make(41, true), make(41, false));
        assert_eq!(s.root_from_two_rigid(0, 1), -1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_two_rigid(&mut t, 0, 1), TStatus::Exact);
        assert_eq!(t, Transform2d::IDENTITY);
        let mut s = two(make(40, true), make(40, false));
        assert_eq!(s.root_from_two_rigid(0, 1), 0);
        // (8, 8): the root 0.
        let mut s = two(make(65, false), make(65, false));
        assert_eq!(s.root_from_two_rigid(0, 1), 0);
        // (1, 1): no row, −1 and a failure.
        let mut s = two(make(1, true), make(1, true));
        assert_eq!(s.root_from_two_rigid(0, 1), -1);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_two_rigid(&mut t, 0, 1), TStatus::Failed);
    }

    #[test]
    #[should_panic(expected = "must be different records")]
    fn the_two_bonds_must_be_different() {
        let p = point(0.0, 1.0);
        let mut s = two(distance(p, point(0.0, 0.0), 1.0), distance(p, point(1.0, 0.0), 1.0));
        s.root_from_two_rigid(1, 1);
    }

    #[test]
    fn a_line_with_an_ellipse_partner_and_no_help_parameter_takes_the_near_point() {
        // A line with an ellipse partner: the index 31 (`DCM2_r_l_pa`), then `dm_get_parameter` of the ellipse end.
        // The end has no help object, thus `dm_relax_parameter` takes `DCM2_ellipse_near_point` (case 1).
        let ellipse = BondGeometry::new(
            GeometryKind::ELLIPSE,
            crate::model::geometry::GeometryValue::Ellipse {
                centre: Vec2::new(0.0, 3.0),
                direction: Vec2::new(1.0, 0.0),
                major_radius: 2.0,
                minor_radius: 1.0,
            },
        );
        let mut s = solver(line((0.0, 0.0), (1.0, 0.0)), ellipse, ConstraintKind::DISTANCE, 1.0);
        s.flag = Some(true);
        let root = s.root_from_one();
        assert!((-1..=8).contains(&root), "{root}");
    }

    /// A circle with the centre `(x, y)` and the radius `r`.
    fn circle(x: f64, y: f64, r: f64) -> BondGeometry<'static> {
        BondGeometry::new(
            GeometryKind::CIRCLE,
            crate::model::geometry::GeometryValue::Circle {
                centre: Vec2::new(x, y),
                radius: r,
            },
        )
    }

    #[test]
    fn two_identical_circles_move_the_circle_and_its_inversion_bit() {
        let mut s = solver(
            circle(1.0, 2.0, 3.0),
            circle(-1.0, 4.0, 5.0),
            ConstraintKind::COINCIDENT,
            0.0,
        );
        s.bonds[0].n_constraints = 3;
        s.circle_inversions = Some([0, 2]);
        let mut t = Transform2d::IDENTITY;
        assert_eq!(s.compute_from_one(&mut t), TStatus::Exact);
        assert_eq!(t, Transform2d::IDENTITY);
        let slot = &s.bonds[0].moving().slots.slots[0];
        assert_eq!(slot.translation(), Vec2::new(-2.0, 2.0));
        assert_eq!(slot.offset_1, 2.0);
        // The fixed circle has the bit 1 (inter_inverted) and not the bit 2, thus the bit 2 of the circle that moves
        // becomes the opposite of its bit 1.
        assert_eq!(s.circle_inversions, Some([4, 2]));
    }

    #[test]
    #[should_panic(expected = "no inversion words")]
    fn two_identical_circles_need_the_inversion_words() {
        let mut s = solver(
            circle(1.0, 2.0, 3.0),
            circle(-1.0, 4.0, 5.0),
            ConstraintKind::COINCIDENT,
            0.0,
        );
        s.bonds[0].n_constraints = 3;
        let mut t = Transform2d::IDENTITY;
        s.compute_from_one(&mut t);
    }
}
