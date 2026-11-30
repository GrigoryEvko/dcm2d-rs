//! The s indices of a variable circle with three bonds and no bond to its centre (task K.5): `DCM2_s_c_ppp`
//! (0x2efd60), `DCM2_s_c_ppl` (0x2f1340), `DCM2_s_c_pll` (0x2f2860), and `DCM2_s_c_lll` (0x2f36a0).
//!
//! The kind 6 of a bond (+92) is a COINCIDENT, and the kind 7 is a TANGENT. `D3U_vec2::operator%` is the dot product,
//! and `D3U_vec2::operator*` is the cross product. `D3U_vec2::normalised` (0xb5f7f0) and `D3U_vec2::normalise`
//! (0xb5f710) agree with [`Vec2::normalised`] for each length that is not a NaN.
//!
//! The support relationships of the bonds ([`BondData::support_relationship`]) are empty in the port, thus each test
//! of a relationship gives `false`. The functions keep the tests and their sequence.

use d3u::geom::Vec2;

use crate::construct::bond::BondData;
use crate::model::kinds::ConstraintKind;
use crate::resolve::s_index::{SIndex, SIndexCase};

/// The s index of `define_from_single_double(value)` (0x96e190).
fn defined(value: f64) -> SIndex {
    let mut s = SIndex::new(SIndexCase::NO_VALUE);
    s.define_from_single_double(value);
    s
}

/// Return `true` if the bond is a COINCIDENT (+92 is 6).
fn coincident(b: &BondData) -> bool {
    b.kind == ConstraintKind::COINCIDENT
}

/// Return `true` if the bond is a TANGENT (+92 is 7).
fn tangent(b: &BondData) -> bool {
    b.kind == ConstraintKind::TANGENT
}

/// The direction from the geometry that moves to its dimension point: `dimension_point(b) − gm_value(b)`. The
/// original reads `gm_value` first (0x2f017b and 0x2f0188).
fn to_dimension_point(b: &BondData) -> Vec2 {
    let value = b.gm_value();
    b.dimension_point() - value
}

/// The s index of a circle through or tangent to three points or circles: `DCM2_s_c_ppp(a1, a2, a3)` (0x2efd60).
/// O(1).
///
/// 1. n6 and n7 are the numbers of the COINCIDENT bonds and of the TANGENT bonds.
/// 2. With three COINCIDENT bonds and the g2 globals byte +8 (correct s indices): for the three sequences (f1, f2,
///    f3), (f2, f3, f1), and (f3, f1, f2) of the partners (fa, fb, fc), the value is
///    |normalised(fa − fb) × normalised(fc − fb)|. The result is the minimum of the three values and 1.0 (`minsd`
///    with the last minimum as its second operand, thus a NaN keeps the last minimum), with the case 4 and
///    `set_case_from_value`.
/// 3. Else the case 1, if n6 or n7 is 0.
/// 4. Else the code finds the first COINCIDENT bond p and TANGENT bond t with a support relationship of the type 6
///    from p to t, in the sequence (a1, a2), (a1, a3), (a2, a1), (a2, a3), (a3, a1), (a3, a2). With no such pair: the
///    case 1. The third bond is o.
/// 5. With u = normalised(fp − ft), v = normalised(dimension point − value) of o and w the same of p: the value is
///    |u × v| if v · w > 0 (`comisd` with `ja`), else 1.0 (`define_from_single_double`).
#[must_use]
pub fn s_c_ppp(a1: &BondData, a2: &BondData, a3: &BondData) -> SIndex {
    let bonds = [a1, a2, a3];
    let points = bonds.iter().filter(|b| coincident(b)).count();
    let tangents = bonds.iter().filter(|b| tangent(b)).count();
    if points == 3 && a1.globals.correct_s_indices {
        let mut minimum = 1.0;
        for i in 0..3 {
            let fa = bonds[i].gm_value_f();
            let fb = bonds[(i + 1) % 3].gm_value_f();
            let fc = bonds[(i + 2) % 3].gm_value_f();
            let u = (fc - fb).normalised();
            let v = (fa - fb).normalised();
            let value = v.cross(u).abs();
            minimum = if value < minimum { value } else { minimum };
        }
        let mut s = SIndex::new(SIndexCase::LARGE);
        s.value = minimum;
        s.set_case_from_value();
        return s;
    }
    if points == 0 || tangents == 0 {
        return SIndex::new(SIndexCase::NO_VALUE);
    }
    let pairs = [(0, 1, 2), (0, 2, 1), (1, 0, 2), (1, 2, 0), (2, 0, 1), (2, 1, 0)];
    let found = pairs.iter().find(|&&(p, t, _)| {
        let (p, t) = (bonds[p], bonds[t]);
        coincident(p) && tangent(t) && p.support_relationship(t, ConstraintKind::COINCIDENT)
    });
    let Some(&(p, t, o)) = found else {
        return SIndex::new(SIndexCase::NO_VALUE);
    };
    let (p, t, o) = (bonds[p], bonds[t], bonds[o]);
    let ft = t.gm_value_f();
    let fp = p.gm_value_f();
    let u = (fp - ft).normalised();
    let v = to_dimension_point(o).normalised();
    let w = to_dimension_point(p).normalised();
    let value = if v.dot(w) > 0.0 { u.cross(v).abs() } else { 1.0 };
    defined(value)
}

/// The s index of a circle through or tangent to two points or circles and tangent to a line:
/// `DCM2_s_c_ppl(a1, a2, a3)` (0x2f1340). O(1).
///
/// The result starts as the case 1, and the direction u as (0, 0).
///
/// 1. A COINCIDENT `a1` and a TANGENT `a2` with a support relationship (type 6) from `a1` to `a2`, or a TANGENT `a1`
///    and a COINCIDENT `a2` with one from `a1` to `a2`: u = normalised(f1 − f2), the pair (p, q) is the COINCIDENT
///    bond and `a3`. Step 3.
/// 2. Else, for a TANGENT `a3`: u = (d.y, −d.x), with d the direction of its partner. The pair is the first of
///    (`a1`, `a2`) for a COINCIDENT `a1` with a relationship (type 6) to `a3`, (`a2`, `a1`) for a COINCIDENT `a2`
///    (type 6), (`a1`, `a2`) for a TANGENT `a1` (type 7), and (`a2`, `a1`) for a TANGENT `a2` (type 7). With no pair:
///    step 4.
/// 3. With x = dimension point − value of q and y the same of p: the value is |u × x| if y · x < 0 (`comisd` with
///    `ja`), else 1.0 (`define_from_single_double`). Then step 5.
/// 4. With the g2 globals byte +8 (correct s indices), two COINCIDENT bonds `a1` and `a2`, and a TANGENT `a3`: with w
///    = f2 − f1, if |w| > L (`comisd` with `jbe`), the value is normalised(w) × d (`define_from_single_double`).
///    Two bonds `a1` and `a2` that are not two COINCIDENT bonds end the function here.
/// 5. If `a1` and `a2` are two COINCIDENT bonds, `a3` is a DISTANCE (the kind 0), and the two bonds have a
///    relationship (type 6) to `a3`: `define_from_single_double(1.0)`.
#[must_use]
pub fn s_c_ppl(a1: &BondData, a2: &BondData, a3: &BondData) -> SIndex {
    let mut result = SIndex::new(SIndexCase::NO_VALUE);
    let to_point = |p: &BondData, t: &BondData| -> Vec2 {
        let f2 = t.gm_value_f();
        let f1 = p.gm_value_f();
        (f1 - f2).normalised()
    };
    let mut pair: Option<(Vec2, &BondData, &BondData)> = None;
    if coincident(a1) && tangent(a2) && a1.support_relationship(a2, ConstraintKind::COINCIDENT) {
        pair = Some((to_point(a1, a2), a1, a3));
    } else if tangent(a1) && coincident(a2) && a1.support_relationship(a2, ConstraintKind::COINCIDENT) {
        pair = Some((to_point(a1, a2), a2, a3));
    }
    if pair.is_none() && tangent(a3) {
        let d = a3.gm_direction_f();
        let u = Vec2::new(d.y, -d.x);
        let (point, line) = (ConstraintKind::COINCIDENT, ConstraintKind::TANGENT);
        pair = if coincident(a1) && a1.support_relationship(a3, point) {
            Some((u, a1, a2))
        } else if coincident(a2) && a2.support_relationship(a3, point) {
            Some((u, a2, a1))
        } else if tangent(a1) && a1.support_relationship(a3, line) {
            Some((u, a1, a2))
        } else if tangent(a2) && a2.support_relationship(a3, line) {
            Some((u, a2, a1))
        } else {
            None
        };
    }
    if let Some((u, p, q)) = pair {
        let y = p.dimension_point();
        let y = y - p.gm_value();
        let x = q.dimension_point();
        let x = x - q.gm_value();
        let value = if 0.0 > y.dot(x) { u.cross(x).abs() } else { 1.0 };
        result = defined(value);
    } else if a1.globals.correct_s_indices && coincident(a1) && coincident(a2) && tangent(a3) {
        let f1 = a1.gm_value_f();
        let f2 = a2.gm_value_f();
        let d = a3.gm_direction_f();
        let w = f2 - f1;
        if w.length() > a1.globals.linear {
            result = defined(w.normalised().cross(d));
        }
    }
    // The original tests the two kinds at 0x2f158d and again at `LABEL_16`: the two tests give the same result.
    if !(coincident(a1) && coincident(a2)) {
        return result;
    }
    if a3.kind == ConstraintKind::DISTANCE
        && a1.support_relationship(a3, ConstraintKind::COINCIDENT)
        && a2.support_relationship(a3, ConstraintKind::COINCIDENT)
    {
        result = defined(1.0);
    }
    result
}

/// The s index of a circle through or tangent to a point or a circle and tangent to two lines:
/// `DCM2_s_c_pll(a1, a2, a3)` (0x2f2860). O(1).
///
/// The result starts as the case 1, and the direction u as (0, 0).
///
/// 1. A COINCIDENT `a1` with a TANGENT `a2` and a support relationship (type 6) from `a1` to `a2` selects the line
///    bond `a2` and the other bond `a3`. Else a TANGENT `a3` with a relationship (type 6) from `a1` to `a3` selects
///    the line bond `a3` and the other bond `a2`.
/// 2. A TANGENT `a1` does the same with the relationships of the type 7.
/// 3. Each other `a1`, or no selection: the case 1.
/// 4. u = (d.y, −d.x), with d the direction of the partner of the line bond. With x = dimension point − value of
///    `a1` and v = normalised(dimension point − value) of the other bond: the value is |u × v| if x · v > 0 (`comisd`
///    with `ja`), else 1.0 (`define_from_single_double`). The original reads the dimension point of a bond before
///    its value.
#[must_use]
pub fn s_c_pll(a1: &BondData, a2: &BondData, a3: &BondData) -> SIndex {
    let relationship = if coincident(a1) {
        ConstraintKind::COINCIDENT
    } else if tangent(a1) {
        ConstraintKind::TANGENT
    } else {
        return SIndex::new(SIndexCase::NO_VALUE);
    };
    let (line, other) = if tangent(a2) && a1.support_relationship(a2, relationship) {
        (a2, a3)
    } else if tangent(a3) && a1.support_relationship(a3, relationship) {
        (a3, a2)
    } else {
        return SIndex::new(SIndexCase::NO_VALUE);
    };
    let d = line.gm_direction_f();
    let u = Vec2::new(d.y, -d.x);
    let from_value = |b: &BondData| {
        let point = b.dimension_point();
        point - b.gm_value()
    };
    let x = from_value(a1);
    let v = from_value(other).normalised();
    let value = if x.dot(v) > 0.0 { u.cross(v).abs() } else { 1.0 };
    defined(value)
}

/// The s index of a circle tangent to three lines: `DCM2_s_c_lll(a1, a2, a3)` (0x2f36a0). O(1).
///
/// With d1, d2, and d3 the directions of the three partners (slot 52, `line_direction(true, true)`, in this
/// sequence): if d1 is parallel to d2 and to d3 (`DCM2_vec_2d::parallel`, `A > |a × b|`), the result is
/// `define_from_single_double(0.0)`. Else the case 1.
///
/// # Panics
///
/// If a bond has no partner, or if a partner is not a line.
#[must_use]
pub fn s_c_lll(a1: &BondData, a2: &BondData, a3: &BondData) -> SIndex {
    let direction = |b: &BondData| b.fixed().line_direction(b.view(), true, true);
    let (d1, d2, d3) = (direction(a1), direction(a2), direction(a3));
    let angular = a1.globals.angular;
    if angular > d1.cross(d2).abs() && angular > d1.cross(d3).abs() {
        defined(0.0)
    } else {
        SIndex::new(SIndexCase::NO_VALUE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construct::bond::BondGlobals;
    use crate::construct::bond::tests::{circle, data, globals, line, point};
    use crate::construct::geometry::BondGeometry;

    /// A bond of the circle (0, 0, 1) with the partner `fixed` and the constraint `kind`.
    fn bond(fixed: BondGeometry<'static>, kind: ConstraintKind, correct: bool) -> BondData<'static> {
        let globals = BondGlobals {
            correct_s_indices: correct,
            ..globals()
        };
        BondData::with_root(
            Some(circle(0.0, 0.0, 1.0)),
            Some(fixed),
            Some(data(kind, 0.0)),
            false,
            0,
            0.0,
            globals,
        )
    }

    #[test]
    fn three_points_give_the_least_sine_with_correct_s_indices() {
        let p = ConstraintKind::COINCIDENT;
        let [a1, a2, a3] = [(1.0, 0.0), (0.0, 1.0), (-1.0, 0.0)].map(|(x, y)| bond(point(x, y), p, true));
        // The angles of the triangle are 45, 45, and 90 degrees: the least sine is √½.
        let s = s_c_ppp(&a1, &a2, &a3);
        assert_eq!(s.case, SIndexCase::VALUE);
        assert!((s.value - std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-15, "{s:?}");
        // Without the byte, and with no TANGENT bond, the result is the case 1.
        let [b1, b2, b3] = [a1, a2, a3].map(|b| BondData {
            globals: globals(),
            ..b
        });
        assert_eq!(s_c_ppp(&b1, &b2, &b3), SIndex::new(SIndexCase::NO_VALUE));
        // A TANGENT bond with no support relationship gives the case 1.
        let t = bond(line((0.0, 2.0), (1.0, 0.0)), ConstraintKind::TANGENT, true);
        assert_eq!(s_c_ppp(&a1, &t, &a3), SIndex::new(SIndexCase::NO_VALUE));
    }

    #[test]
    fn two_points_and_a_line_give_the_sine_of_the_chord_with_correct_s_indices() {
        let p = ConstraintKind::COINCIDENT;
        let (a1, a2) = (bond(point(1.0, 0.0), p, true), bond(point(0.0, 1.0), p, true));
        let a3 = bond(line((0.0, 2.0), (1.0, 0.0)), ConstraintKind::TANGENT, true);
        // w = (−1, 1): normalised(w) × (1, 0) = −√½, thus `define_from_single_double` gives the case 0.
        let s = s_c_ppl(&a1, &a2, &a3);
        assert_eq!(s.case, SIndexCase::NOT_RESOLVABLE);
        assert!((s.value + std::f64::consts::FRAC_1_SQRT_2).abs() < 1.0e-15, "{s:?}");
        let s = s_c_ppl(&a2, &a1, &a3);
        assert_eq!(s.case, SIndexCase::VALUE);
        // Two points at one position, or no byte: the case 1.
        assert_eq!(s_c_ppl(&a1, &a1, &a3), SIndex::new(SIndexCase::NO_VALUE));
        let [b1, b2, b3] = [a1, a2, a3].map(|b| BondData {
            globals: globals(),
            ..b
        });
        assert_eq!(s_c_ppl(&b1, &b2, &b3), SIndex::new(SIndexCase::NO_VALUE));
        // A DISTANCE line with no support relationships: the case 1.
        let d = bond(line((0.0, 2.0), (1.0, 0.0)), ConstraintKind::DISTANCE, true);
        assert_eq!(s_c_ppl(&a1, &a2, &d), SIndex::new(SIndexCase::NO_VALUE));
    }

    #[test]
    fn three_parallel_lines_give_zero() {
        let t = ConstraintKind::TANGENT;
        let make = |y: f64, d: (f64, f64)| bond(line((0.0, y), d), t, false);
        let (a1, a2, a3) = (make(1.0, (1.0, 0.0)), make(-1.0, (-1.0, 0.0)), make(3.0, (1.0, 0.0)));
        assert_eq!(
            s_c_lll(&a1, &a2, &a3),
            SIndex {
                value: 0.0,
                case: SIndexCase::VALUE
            }
        );
        let a3 = make(3.0, (0.0, 1.0));
        assert_eq!(s_c_lll(&a1, &a2, &a3), SIndex::new(SIndexCase::NO_VALUE));
    }

    #[test]
    fn a_point_and_two_lines_with_no_support_relationship_give_the_case_1() {
        // The bonds have no support relationship in the port: each kind of `a1` gives the case 1.
        let t = ConstraintKind::TANGENT;
        let (l1, l2) = (
            bond(line((0.0, 1.0), (1.0, 0.0)), t, false),
            bond(line((1.0, 0.0), (0.0, 1.0)), t, false),
        );
        for kind in [ConstraintKind::COINCIDENT, t, ConstraintKind::DISTANCE] {
            let p = bond(point(0.0, 0.0), kind, false);
            assert_eq!(s_c_pll(&p, &l1, &l2), SIndex::new(SIndexCase::NO_VALUE));
        }
    }
}
