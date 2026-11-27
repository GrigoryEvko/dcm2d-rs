//! The s index of a circle that the solver moves with its radius (task G.7): `DCM2_geometry_solver::
//! s_index_from_two_non_rigid` (0x58b4b0) and `DCM2_singular_index_ud` (0x96dfc0).
//!
//! `s_index_from_two` (0x58b650) calls the non-rigid function when the byte +1656 is clear and the geometry of the
//! solver (+1672) has the type 2 (a circle). `calculate_s_index` (0x90fa80) gives such a solver for a variable circle.

use super::bond::BondData;
use super::dispatch::GeometrySolver;
use super::s_index::singular_index;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::resolve::s_index::{SIndex, SIndexCase};

/// Panic for a function of the non-rigid s index that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// An s index with a value and a case.
const fn index(value: f64, case: i32) -> SIndex {
    SIndex {
        value,
        case: SIndexCase(case),
    }
}

/// The star type 64 that `s_index_from_two_non_rigid` does not use.
const STAR_64: ConstraintKind = ConstraintKind(64);

/// The count of constraints of the two bonds that is equal to the freedoms of a circle (3).
const ALL_FREEDOMS: i32 = 3;

/// Return `true` if a bond holds the centre of the circle: the byte +129 (to the centre), or the type of the
/// geometry that moves (+140) is 0. The original calculates it for each bond at its start (0x58b4c2 thru 0x58b4ed).
fn to_centre(b: &BondData) -> bool {
    b.to_centre || b.moving_kind == GeometryKind::POINT
}

/// `DCM2_s_c_ll(a1, a2)` (0x2e1fc0): the value of two line partners of a circle is always 1.0.
const fn s_c_ll(_: &BondData, _: &BondData) -> f64 {
    1.0
}

/// The s index of two bonds of a variable circle: `DCM2_singular_index_ud(a1, a2)` (0x96dfc0). O(1).
///
/// The row is `4·p1 + p2`, with p1 and p2 the aliases of the partners (`gm_alias_f`). The original reads p1 first.
///
/// | Row | (p1, p2) | Result |
/// |---|---|---|
/// | 0 | (point, point) | `DCM2_s_c_pp(a1, a2)` |
/// | 1 | (point, line) | `DCM2_s_c_pl(a1, a2)` |
/// | 4 | (line, point) | `DCM2_s_c_pl(a2, a1)` |
/// | 5 | (line, line) | `DCM2_s_c_ll`, which gives 1.0 |
/// | 3, 7, 12, 13, 15 | a parametric partner (the bits of 0xB088) | [`singular_index`] |
/// | other, and a row more than 15 | | the case 3 with 0.0 |
///
/// The value v of the rows 0, 1, 4, and 5 gives the case 0 if 0 > v (`comisd` with `ja`), else 3 + (v > 1.5)
/// (`setnbe`). This is [`SIndex::define_from_single_double`], also for a NaN.
///
/// # Panics
///
/// For the rows 0, 1, and 4: `DCM2_s_c_pp` (0x2e3810) and `DCM2_s_c_pl` (0x2e2920) are not ported (task G.7). As
/// [`singular_index`] for a parametric partner (task B.3).
#[must_use]
pub fn singular_index_ud(a1: &BondData, a2: &BondData) -> SIndex {
    let p1 = a1.gm_alias_f().0;
    let p2 = a2.gm_alias_f().0;
    // `lea ecx, [rax+rbx*4]`, then the signed compares with 15 and 2.
    let row = p2.wrapping_add(p1.wrapping_mul(4));
    let value = match row {
        0 => not_ported("DCM2_s_c_pp of DCM2_singular_index_ud", 0x2e_3810, "G.7"),
        1 | 4 => not_ported("DCM2_s_c_pl of DCM2_singular_index_ud", 0x2e_2920, "G.7"),
        5 => s_c_ll(a1, a2),
        3 | 7 | 12 | 13 | 15 => return singular_index(a1, a2),
        _ => return index(0.0, 3),
    };
    let mut s = index(0.0, 3);
    s.define_from_single_double(value);
    s
}

impl GeometrySolver<'_> {
    /// The s index of two bonds of a variable circle: `DCM2_geometry_solver::s_index_from_two_non_rigid()`
    /// (0x58b4b0). O(1).
    ///
    /// With c0 and c1 the results of `to_centre` (the byte +129, or the type 0 at +140) for the bonds b0 and b1,
    /// f the freedoms of the geometry of the
    /// solver (`DCM2_gm_degrees_of_freedom`, 3 for a circle), and n the sum of the counts of constraints (+124):
    ///
    /// 1. The start value is the case 2 with 0.0.
    /// 2. If f < n (a signed compare), or a bond has the type 64, the result is the start value.
    /// 3. If n is not 3: two bonds with c0 = c1 go through `convert_from_midpoint` and [`singular_index_ud`].
    ///    Else the result is the case 3 with 1.0.
    /// 4. If n is 3 and c0 or c1 is set: `define_from_single_double(1.0)`, thus the case 3 with 1.0.
    /// 5. Else the row `28·alias(b0) + alias(b1)` of the partners gives the call of `DCM2_s_c_gtpa`. The rows 3 and 31 give
    ///    `DCM2_s_c_gtpa(b0, b1)`, and the rows 84 and 85 give `DCM2_s_c_gtpa(b1, b0)`. The other rows give the
    ///    start value.
    ///
    /// Measured in `c8_radius_drag` (two calls): b0 is the COINCIDENT to the point (1 row, c0 clear), b1 is the
    /// CONCENTRIC to the fixed centre (2 rows, c1 set), and the result is the case 3 with 1.0 (step 4).
    ///
    /// # Panics
    ///
    /// For a solver with no geometry (the original reads a null pointer). For a parametric partner:
    /// `DCM2_s_c_gtpa` (0x7940b0) is not ported (task B.3). As [`singular_index_ud`].
    pub fn s_index_from_two_non_rigid(&mut self) -> SIndex {
        let start = index(0.0, 2);
        let (c0, c1) = (to_centre(&self.bonds[0]), to_centre(&self.bonds[1]));
        let kind = self
            .geometry_kind()
            .expect("s_index_from_two_non_rigid (0x58b4b0) reads the type of the geometry at +1672");
        let freedoms = i32::try_from(kind.freedoms()).expect("the freedoms of a type are less than 6");
        let (b0, b1) = (&self.bonds[0], &self.bonds[1]);
        let rows = b0.n_constraints.wrapping_add(b1.n_constraints);
        if freedoms < rows || b0.kind == STAR_64 || b1.kind == STAR_64 {
            return start;
        }
        if rows != ALL_FREEDOMS {
            if c0 != c1 {
                return index(1.0, 3);
            }
            self.bonds[0].convert_from_midpoint();
            self.bonds[1].convert_from_midpoint();
            return singular_index_ud(&self.bonds[0], &self.bonds[1]);
        }
        if c0 || c1 {
            let mut s = start;
            s.define_from_single_double(1.0);
            return s;
        }
        let row = b0.gm_alias_f().0.wrapping_mul(28).wrapping_add(b1.gm_alias_f().0);
        match row {
            3 | 31 | 84 | 85 => not_ported("DCM2_s_c_gtpa of s_index_from_two_non_rigid", 0x79_40b0, "B.3"),
            _ => start,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::dispatch::SolverGeometry;
    use crate::construct::geometry::BondGeometry;

    /// A bond of the circle (1, 2) with the radius 1.5, the partner `fixed`, the type `kind`, and `rows` constraints.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind, rows: i32, centre: bool) -> BondData<'static> {
        let mut b = BondData::new(
            Some(circle(1.0, 2.0, 1.5)),
            Some(fixed),
            Some(data(kind, 0.0)),
            true,
            0.0,
            None,
            globals(),
        );
        b.n_constraints = rows;
        b.to_centre = centre;
        b
    }

    /// The solver of `calculate_s_index` for a variable circle: the geometry is the circle of bond 0.
    fn solver(b0: BondData<'static>, b1: BondData<'static>) -> GeometrySolver<'static> {
        let mut s = GeometrySolver::from_two(b0, b1);
        s.set_geometry(SolverGeometry::Moving);
        s
    }

    #[test]
    fn a_concentric_and_a_coincident_give_the_value_1() {
        // `c8_radius_drag`: the COINCIDENT to the point 3 first, and the CONCENTRIC to the fixed point 1.
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        let s = solver(b0, b1).s_index(true);
        assert_eq!(s.case, SIndexCase::VALUE);
        assert_eq!(s.value.to_bits(), 1.0_f64.to_bits());
    }

    #[test]
    fn too_many_rows_and_the_type_64_give_the_case_2() {
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 2, false);
        let b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let mut b1 = bond(point(0.0, 0.0), ConstraintKind::CONCENTRIC, 2, true);
        b1.kind = STAR_64;
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
    }

    #[test]
    fn two_bonds_of_one_row_go_to_the_partners() {
        // Not the same byte to the centre: the case 3 with 1.0.
        let l1 = line((0.0, 4.0), (1.0, 0.0));
        let l2 = line((4.0, 0.0), (0.0, 1.0));
        let b0 = bond(l1, ConstraintKind::TANGENT, 1, false);
        let b1 = bond(l2, ConstraintKind::TANGENT, 1, true);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(1.0, 3));
        // Two line partners: `DCM2_s_c_ll` gives 1.0.
        let b1 = bond(l2, ConstraintKind::TANGENT, 1, false);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(1.0, 3));
    }

    #[test]
    fn three_rows_with_no_bond_to_the_centre_give_the_start_value_for_two_points() {
        let b0 = bond(point(1.5, 2.1), ConstraintKind::COINCIDENT, 1, false);
        let b1 = bond(point(3.0, 0.0), ConstraintKind::DISTANCE, 2, false);
        assert_eq!(solver(b0, b1).s_index_from_two_non_rigid(), index(0.0, 2));
    }

    #[test]
    fn the_rows_of_singular_index_ud() {
        let p = point(1.5, 2.1);
        let l = line((0.0, 4.0), (1.0, 0.0));
        let a = bond(l, ConstraintKind::TANGENT, 1, false);
        assert_eq!(singular_index_ud(&a, &a), index(1.0, 3));
        // A partner with the alias 2 gives the row 6 or 9: the case 3 with 0.0.
        let mut c = bond(l, ConstraintKind::TANGENT, 1, false);
        c.fixed = None;
        c.fixed_alias = GeometryKind(2);
        assert_eq!(singular_index_ud(&c, &a), index(0.0, 3));
        assert_eq!(singular_index_ud(&a, &c), index(0.0, 3));
        // A circle partner has the alias 0, as a point.
        let q = bond(circle(5.0, 2.0, 1.0), ConstraintKind::TANGENT, 1, false);
        let text = |r: std::thread::Result<SIndex>| *r.expect_err("a panic").downcast::<String>().expect("a text");
        let pp = text(std::panic::catch_unwind(|| {
            singular_index_ud(&q, &bond(p, ConstraintKind::COINCIDENT, 1, false))
        }));
        assert!(pp.contains("DCM2_s_c_pp of DCM2_singular_index_ud (0x2e3810)"), "{pp}");
        let pl = text(std::panic::catch_unwind(|| singular_index_ud(&a, &q)));
        assert!(pl.contains("DCM2_s_c_pl of DCM2_singular_index_ud (0x2e2920)"), "{pl}");
    }
}
