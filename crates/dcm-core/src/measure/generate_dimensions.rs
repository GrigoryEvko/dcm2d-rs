//! `DCM2_gm_generate_dimensions(G1, G2, h1, h2, n, alternative)` (0x5aca50): the pairs of help points of the
//! dimensions between two geometries.
//!
//! The deduce (`DCM2_deduce::deduce_constraint`, 0x34cdd0), the auto-constrain (`create_candidate_coin_or_tan`,
//! 0x29f270, and `create_candidate_normal`, 0x29b1e0), and the auto-dimension (`create_candidate_distances`, 0x2a4450
//! and the two other forms) call it. Each pair has one help point on each geometry. The callers keep the pairs whose
//! two points are near: a coincidence or a tangency at that pair.
//!
//! The types: 12 counts as 2 (a circle). If the type of G2 is less than the type of G1, the two geometries and their
//! arrays change places, thus the switch reads the smaller type first. The second type keeps its own number in the
//! switch, where 2 and 12 have the same case.

use d3u::geom::Vec2;

use super::dimension_points::{HelpVector, gm_near_point_with_globals, gm_projected_point};
use crate::construct::bond::BondGlobals;
use crate::construct::geometry::BondGeometry;
use crate::model::kinds::GeometryKind;

/// Stop the process for a pair of `DCM2_gm_generate_dimensions` that the port does not have.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str) -> ! {
    panic!("{what} of DCM2_gm_generate_dimensions (0x5aca50) comes with task C.1fe")
}

/// The type of a geometry for the switch of `DCM2_gm_generate_dimensions`: 12 (a circle with a fixed radius) counts
/// as 2. O(1).
const fn switch_type(kind: GeometryKind) -> i32 {
    if kind.0 == 12 { 2 } else { kind.0 }
}

/// `DCM2_gm_generate_dimensions(G1, G2, h1, h2, n, false)` (0x5aca50) for the points, the lines, and the circles. The
/// result has one pair for each dimension: the help point on G1 and the help point on G2. O(1).
///
/// With A the geometry of the smaller type, B the other geometry, and c the centre of a circle (slot 53):
///
/// - A point and a circle: P is the position of the point (slot 50), and Q its projection on the circle
///   (`DCM2_gm_projected_point`, 0x5c4bb0). The pairs are (P, Q) and (P, 2c − Q).
/// - A line and a circle: `DCM2_gm_near_point(&R, &Q, A, B)` (0x5ccef0) gives R on the circle and Q on the line. The
///   pairs are (Q, R) and (Q, 2c − R).
/// - Two circles (`generate_c_c`, 0x5abf30, with `false`): `DCM2_gm_near_point(&R, &Q, A, B)` gives R on B and Q on A.
///   The four pairs are (Q, R), (2cA − Q, R), (Q, 2cB − R), and (2cA − Q, 2cB − R).
/// - Each other pair of these types gives no dimension.
///
/// `2c` is `operator*(2.0, c)`. The help points are `DCM2_new_help_point(G, false)` (0x61c610) with the vector of
/// slot 7 (`new_vector`).
///
/// # Panics
///
/// For `alternative` (the argument `true` of the callers of the auto-dimension), for an ellipse, a parametric curve,
/// or an offset curve (task C.1fe), and for the panics of the near point.
#[must_use]
pub fn gm_generate_dimensions(
    g1: &BondGeometry<'_>,
    g2: &BondGeometry<'_>,
    alternative: bool,
    globals: &BondGlobals,
) -> Vec<(HelpVector, HelpVector)> {
    if alternative {
        not_ported("the argument true");
    }
    let (t1, t2) = (switch_type(g1.kind), switch_type(g2.kind));
    if t1 > 2 || t2 > 2 || t1 < 0 || t2 < 0 {
        not_ported(&format!("the pair of the types {} and {}", g1.kind, g2.kind));
    }
    let swapped = t2 < t1;
    let (a, b) = if swapped { (g2, g1) } else { (g1, g2) };
    let view = &globals.view;
    let twice = |c: Vec2| Vec2::new(2.0 * c.x, 2.0 * c.y);
    let pairs: Vec<(Vec2, Vec2)> = match (switch_type(a.kind), b.kind.0) {
        (0, 2 | 12) => {
            let p = a.value(view);
            let (q, _) = gm_projected_point(p, b, view);
            let other = twice(b.value(view)) - q;
            vec![(p, q), (p, other)]
        }
        (1, 2 | 12) => {
            let (r, q, _) = gm_near_point_with_globals(a, b, globals.linear, globals);
            let other = twice(b.value(view)) - r;
            vec![(q, r), (q, other)]
        }
        (2, 2 | 12) => {
            let (r, q, _) = gm_near_point_with_globals(a, b, globals.linear, globals);
            let q2 = twice(a.value(view)) - q;
            let r2 = twice(b.value(view)) - r;
            vec![(q, r), (q2, r), (q, r2), (q2, r2)]
        }
        _ => Vec::new(),
    };
    let help = |kind: GeometryKind, v: Vec2| {
        let mut h = HelpVector::new(kind).unwrap_or_else(|| not_ported("a geometry with no help vector"));
        h.new_vector(v);
        h
    };
    pairs
        .into_iter()
        .map(|(pa, pb)| {
            let (ha, hb) = (help(a.kind, pa), help(b.kind, pb));
            if swapped { (hb, ha) } else { (ha, hb) }
        })
        .collect()
}
