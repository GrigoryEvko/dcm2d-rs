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
//! ("pa") with task G.7, the offsets, the conics, and the ellipses with task B.3, and the midpoint, star, and
//! pattern cases with task B.4.

use d3u::geom::Vec2;

use super::bond::BondData;
use super::geometry::BondGeometry;
use super::points_lines::{r_l_l_a, r_l_l_d, r_l_p, r_p_l, r_p_p, t_l_l_a, t_l_p, t_p_l, t_p_p};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The type bits of the offset geometries: `DCM2_bond_data::gm_an_offset` (0x2be6f0) tests them.
const OFFSET_TYPE_BITS: u32 = 0xF0000;

/// The geometry that the solver moves (+1672).
#[derive(Clone, PartialEq, Debug)]
pub enum SolverGeometry {
    /// A null pointer
    None,
    /// The geometry that moves in bond 0: the pointer at +1672 is equal to the pointer at bond 0 +0
    Moving,
    /// A different geometry
    Other(Box<BondGeometry>),
}

/// The geometry solver: `DCM2_geometry_solver`. Each field gives its offset.
#[derive(Clone, PartialEq, Debug)]
pub struct GeometrySolver {
    /// The bonds (+0, +328, +656, +984, +1312). The count of bonds (+1640) is the length.
    pub bonds: Vec<BondData>,
    /// The root of the node (+1644)
    pub root: i32,
    /// The flag that the caller can give (+1648, a `bool *`): `None` for a null pointer
    pub flag: Option<bool>,
    /// The byte +1656: apply the transform to the geometry. The constructor `(int, DCM2_geometry *)` writes 0.
    pub apply: bool,
    /// The byte +1657: the translation-only forms. The constructor `(int, DCM2_geometry *)` writes 1.
    pub translate_only: bool,
    /// The geometry that the solver moves (+1672)
    pub geometry: SolverGeometry,
    /// The preferred centre of rotation (+1680)
    pub preferred_centre: Option<Vec2>,
}

/// Panic for a construction or a root function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl GeometrySolver {
    /// Make a solver for the bonds, with the values of the constructor `DCM2_geometry_solver(int, DCM2_geometry
    /// *)` (0x58a920) with a null geometry: the word 256 at +1656 (thus +1656 = 0 and +1657 = 1), no flag, and
    /// no preferred centre.
    #[must_use]
    pub const fn new(bonds: Vec<BondData>) -> Self {
        Self {
            bonds,
            root: 0,
            flag: None,
            apply: false,
            translate_only: true,
            geometry: SolverGeometry::None,
            preferred_centre: None,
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
    /// | 31, 85, 87 | the line and curve roots (tasks G.7 and B.3). 87 gives 0 for a type that is not an angle and has an effective type other than 0 |
    /// | 464 (16, 16) | the root of two linear patterns (task B.4) |
    /// | other | −1 |
    ///
    /// Pitfall (measured, 0x58c353 thru 0x58c358): for a distance between two lines, the code calls
    /// `DCM2_r_l_l_d` and then returns −1 with `or eax, −1`. It ignores the result 1 of that function.
    ///
    /// # Panics
    ///
    /// If the solver has no bond, for a bond with a third end (task B.4), for an offset–offset bond (task B.3),
    /// and for the cases of other tasks in the table.
    pub fn root_from_one(&mut self) -> i32 {
        let b = &mut self.bonds[0];
        b.convert_from_midpoint();
        if b.third.is_some() {
            not_ported("DCM2_geometry_solver::root_from_one_three_ended", 0x58_bf00, "B.4");
        }
        if b.offset_offset {
            not_ported("DCM2_r_offset_offset", 0x76_93d0, "B.3");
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
                not_ported("DCM2_r_p_pa", 0x78_92f0, "G.7")
            }
            84 => {
                self.clear_flag();
                not_ported("DCM2_r_pa_p", 0x78_9d00, "G.7")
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
            31 if b.angle() => not_ported("DCM2_r_l_pa_a", 0x78_ab60, "G.7"),
            31 => not_ported("DCM2_r_l_pa", 0x78_a6e0, "G.7"),
            85 if b.angle() => not_ported("DCM2_r_pa_l_a", 0x78_b490, "G.7"),
            85 => {
                self.clear_flag();
                not_ported("DCM2_r_pa_l", 0x78_b080, "G.7")
            }
            87 => {
                if b.angle() {
                    not_ported("DCM2_r_pa_pa_a", 0x78_b8b0, "G.7")
                } else if b.n_constraints == 5 {
                    not_ported("DCM2_r_ellipse_ellipse", 0x44_e630, "B.3")
                } else if b.kind == ConstraintKind::COINCIDENT {
                    not_ported("DCM2_r_parametric_parametric", 0x78_c4c0, "B.3")
                } else if b.effective_type() == ConstraintKind::DISTANCE {
                    self.clear_flag();
                    not_ported("DCM2_r_pa_pa", 0x79_14b0, "G.7")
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
    /// | 0 (P, P) | +124 = 2 and COINCIDENT (6): `DCM2_t_p_p` into a new identity transform, then applied to the geometry or copied over T. +124 = 2 and other types: `DCM2_t_p_p_dd` (task B.4). +124 = 3: two circles (task G.7) or a circular pattern (task B.4). Other counts: `DCM2_t_p_p(T)` |
    /// | 1 (P, L) | `DCM2_t_p_l(T)` |
    /// | 28 (L, P) | `DCM2_t_l_p(T)` |
    /// | 29, 44 (L, L) | `DCM2_t_l_l_a(T, +1680)` |
    /// | 3, 84 | CONCENTRIC (2): `DCM2_t_p_p(T)`. CONIC_CONSTRAINT (78): task B.3. Other types: task G.7 |
    /// | 31, 85, 449, 451 | the line and curve constructions (task G.7) |
    /// | 87 | +124 = 2 and CONCENTRIC: `DCM2_t_p_p(T)`. +124 = 3 and COINCIDENT, or +124 = 5: task B.3. Other counts from 1 to 3: task G.7. +124 = 4, more than 5, or less than 1: 0 |
    /// | 464 | `DCM2_t_make_identical` of two linear patterns (task B.4) |
    /// | other, also 473, 701, and 703 | 0 |
    ///
    /// Pitfall: `root_from_one` gives `DCM2_r_l_l_a` for 473, 701, and 703, but this table gives 0 for them.
    ///
    /// # Panics
    ///
    /// If the solver has no bond, and for the cases of other tasks in the table.
    pub fn compute_from_one(&mut self, t: &mut Transform2d) -> TStatus {
        let b = &mut self.bonds[0];
        b.convert_from_midpoint();
        if b.third.is_some() {
            not_ported("DCM2_geometry_solver::compute_from_one_three_ended", 0x58_df90, "B.4");
        }
        if b.offset_offset {
            not_ported("DCM2_c_offset_offset", 0x76_9450, "B.3");
        }
        let an_offset = b.moving.is_some_and(|g| g.type_bit() & OFFSET_TYPE_BITS != 0);
        if an_offset && !self.apply {
            not_ported("DCM2_c_offset_g", 0x76_9590, "B.3");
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
                3 => not_ported("DCM2_c_circle_circle", 0x2e_d6f0, "G.7"),
                2 if b.kind == ConstraintKind::COINCIDENT => self.coincident_points(t),
                2 => not_ported("DCM2_t_p_p_dd", 0xb2_1a00, "B.4"),
                _ => t_p_p(b, t),
            },
            1 => t_p_l(b, t),
            3 | 84 if b.kind == ConstraintKind::CONCENTRIC => t_p_p(b, t),
            3 | 84 if b.kind == ConstraintKind::CONIC_CONSTRAINT => not_ported("DCM2_t_p_cc", 0x78_91b0, "B.3"),
            3 => not_ported("DCM2_t_p_pa", 0x78_cc00, "G.7"),
            84 => not_ported("DCM2_t_pa_p", 0x78_9930, "G.7"),
            28 => t_l_p(b, t),
            29 | 44 => t_l_l_a(b, t, self.preferred_centre),
            31 if angle => not_ported("DCM2_t_l_pa_a", 0x78_ab30, "G.7"),
            31 if self.translate_only => not_ported("DCM2_t_l_pa_translate", 0x78_d5c0, "G.7"),
            31 => not_ported("DCM2_t_l_pa", 0x78_a1a0, "G.7"),
            85 if angle => not_ported("DCM2_t_pa_l_a", 0x78_b420, "G.7"),
            85 => not_ported("DCM2_t_pa_l", 0x78_ab70, "G.7"),
            87 => match b.n_constraints {
                2 if b.kind == ConstraintKind::CONCENTRIC => t_p_p(b, t),
                3 if b.kind == ConstraintKind::COINCIDENT => {
                    not_ported("DCM2_c_parametric_parametric", 0x78_c560, "B.3")
                }
                5 => not_ported("DCM2_c_ellipse_ellipse", 0x44_e430, "B.3"),
                1 if angle => not_ported("DCM2_t_pa_pa_a", 0x78_b880, "G.7"),
                1..=3 => not_ported("DCM2_t_pa_pa", 0x78_cc60, "G.7"),
                _ => TStatus::Failed,
            },
            449 | 451 => not_ported("DCM2_t_l_pa_a", 0x78_ab30, "G.7"),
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
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{data, globals, line, point};

    fn solver(moving: BondGeometry, fixed: BondGeometry, kind: ConstraintKind, v: f64) -> GeometrySolver {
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

    #[test]
    #[should_panic(expected = "task G.7")]
    fn a_curve_root_panics_with_its_task() {
        let ellipse = BondGeometry::new(GeometryKind::ELLIPSE, point(0.0, 0.0).value);
        let mut s = solver(point(0.0, 0.0), ellipse, ConstraintKind::DISTANCE, 1.0);
        s.flag = Some(true);
        s.root_from_one();
    }
}
