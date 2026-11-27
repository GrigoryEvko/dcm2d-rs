//! The last tie break of the level-1 order: `DCM2_g_node::relative_rank` (0x591450) and
//! `DCM2_gm_relative_rank` (0x5c2250).
//!
//! A rank is `1` if the first node is better, and `-1` if the second node is better. The geometry rank
//! compares a static rank of each type, then positions, radii, and directions with tolerances, and at last
//! the creation numbers. Thus the rank never gives 0 for two different geometries.

use d3u::geom::Vec2;

use crate::model::kinds::GeometryKind;

/// The rank of each geometry type: `DCM2_gm_relative_rank::t_ranks` at 0xb99840 (112 bytes). A lower value
/// is better.
const T_RANKS: [i32; 28] = [
    1, 3, 2, 7, 8, 9, 9, 4, 4, 4, 4, -1, 2, -1, -1, -1, 5, 6, 11, 10, 11, 11, -1, -1, -1, -1, 0, 0,
];

/// The type bits of the geometries that rank after all others in `relative_rank`: DISTANCE_SIZE, NUMBER,
/// VECTOR, STAR_NODE, CHAIN, NOT_GEOMETRY, PGM_LOOP_HUB_NODE, and T_NODE.
pub const NOT_RANKED_MASK: u32 = 0x0A70_3800;

/// The values of a geometry that the rank reads. Each value is in the present view of the geometry.
pub trait RankGeometry {
    /// The type (+24).
    fn kind(&self) -> GeometryKind;
    /// The creation number (+36): `DCM2_g_node::set_creation_number` (0x5e46c0) takes it from a counter of
    /// the manager (+36) when it adds the node.
    fn creation_number(&self) -> i32;
    /// A point of a line: `line_base_point(true)` (slot 51).
    fn line_base_point(&self) -> Vec2;
    /// The position, or the centre: `value(true)` (slot 169).
    fn position(&self) -> Vec2;
    /// The radius of a circle: `circle_radius(true)` (slot 54).
    fn radius(&self) -> f64;
    /// The major radius of an ellipse: slot 57.
    fn major_radius(&self) -> f64;
    /// The minor radius of an ellipse: slot 58.
    fn minor_radius(&self) -> f64;
    /// The direction: `direction(true, true)` (slot 172).
    fn direction(&self) -> Vec2;
}

/// Return the static rank of a type.
///
/// The original reads the table with no bounds check. A type outside 0 to 27 does not get to this function in
/// the original, thus this function gives `i32::MAX` for it.
fn t_rank(kind: GeometryKind) -> i32 {
    usize::try_from(kind.0)
        .ok()
        .and_then(|index| T_RANKS.get(index))
        .copied()
        .unwrap_or(i32::MAX)
}

/// Compare two values with a tolerance, in the order of the original: `x1 > tol + x2` gives 1, and
/// `x2 - tol > x1` gives -1. Otherwise `None`.
fn decided(x1: f64, x2: f64, tol: f64) -> Option<i32> {
    if x1 > tol + x2 {
        Some(1)
    } else if x2 - tol > x1 {
        Some(-1)
    } else {
        None
    }
}

/// Compare two geometries: `DCM2_gm_relative_rank` (0x5c2250).
///
/// `linear` and `angular` are the resolutions of the manager of the first geometry (+88 and +96).
///
/// 1. The lower static rank of the type is better.
/// 2. For a point, a line, a circle, an ellipse, and a fixed-radius circle: the larger x, then the larger y,
///    of the base point (a line) or the position (the others), with the linear resolution.
/// 3. For a circle: the larger radius. For an ellipse: the larger major radius, then the larger minor radius.
/// 4. For a line and an ellipse: the larger absolute x component of the direction, with the angular resolution.
/// 5. The smaller creation number is better.
#[must_use]
pub fn gm_relative_rank<G: RankGeometry + ?Sized>(a: &G, b: &G, linear: f64, angular: f64) -> i32 {
    let (ra, rb) = (t_rank(a.kind()), t_rank(b.kind()));
    if ra != rb {
        return if ra < rb { 1 } else { -1 };
    }
    let tie = if a.creation_number() < b.creation_number() {
        1
    } else {
        -1
    };
    let kind = a.kind();
    // The original tests `type <= 3 || type == 12` on a signed value.
    if !(kind.0 <= 3 || kind == GeometryKind::FIXED_RADIUS_CIRCLE) {
        return tie;
    }
    let (pa, pb) = if kind == GeometryKind::LINE {
        (a.line_base_point(), b.line_base_point())
    } else {
        (a.position(), b.position())
    };
    if let Some(rank) = decided(pa.x, pb.x, linear).or_else(|| decided(pa.y, pb.y, linear)) {
        return rank;
    }
    if kind == GeometryKind::CIRCLE || kind == GeometryKind::FIXED_RADIUS_CIRCLE {
        // The original returns the tie when `r2 - L <= r1`, thus it has no -1 case after the first test.
        let (r1, r2) = (a.radius(), b.radius());
        return if r1 > linear + r2 {
            1
        } else if r2 - linear <= r1 {
            tie
        } else {
            -1
        };
    }
    if kind == GeometryKind::ELLIPSE {
        let major = decided(a.major_radius(), b.major_radius(), linear);
        let minor = || decided(a.minor_radius(), b.minor_radius(), linear);
        if let Some(rank) = major.or_else(minor) {
            return rank;
        }
    } else if kind != GeometryKind::LINE {
        // Points and the types below 0.
        return tie;
    }
    let (da, db) = (a.direction().x.abs(), b.direction().x.abs());
    if da > angular + db {
        1
    } else if db - angular <= da {
        tie
    } else {
        -1
    }
}

/// The node values that `relative_rank` reads.
pub trait RankNode {
    /// The geometry of the node (+208).
    type Geometry: RankGeometry + ?Sized;
    /// `variable_g` (slot 310): `true` for a variable node.
    fn is_variable(&self) -> bool;
    /// `external_equal_dist` (slot 149).
    fn is_external_equal_distance(&self) -> bool;
    /// `t_node` (slot 279).
    fn is_t_node(&self) -> bool;
    /// The geometry of the node.
    fn geometry(&self) -> &Self::Geometry;
    /// The value of a variable node: slot 309, then `DCM2_variable::value(true)` (0xb7baa0) of the `DCM2_variable` at
    /// +208, in the present apply state. The rank calls it only for a node that [`Self::is_variable`] gives.
    fn variable_value(&self) -> f64;
}

/// Compare two nodes: slot 141 of `this` with `other`. For a variable node, slot 141 is
/// `DCM2_variable_g_node::relative_rank` (0xb7e2e0, the private `variable_relative_rank`). For the other nodes, it is
/// `DCM2_g_node::relative_rank(this, other)` (0x591450):
///
/// 1. If `other` is a variable node or an external equal distance, the result is the negated rank of
///    `other` against `this`.
/// 2. If `other` is a t node, the result is -1.
/// 3. A geometry with a type bit of [`NOT_RANKED_MASK`] ranks after the others: two of them give 0.
/// 4. Else [`gm_relative_rank`].
///
/// # Panics
///
/// If the two nodes are both external equal distances. The port does not have slot 141 of an external equal
/// distance, thus this function would call itself without an end in that case.
#[must_use]
pub fn relative_rank<N: RankNode + ?Sized>(this: &N, other: &N, linear: f64, angular: f64) -> i32 {
    if this.is_variable() {
        return variable_relative_rank(this, other);
    }
    let delegates = |n: &N| n.is_variable() || n.is_external_equal_distance();
    if delegates(other) {
        assert!(
            !delegates(this),
            "relative_rank (slot 141) of two external equal distances comes with task B.4"
        );
        return -relative_rank(other, this, linear, angular);
    }
    if other.is_t_node() {
        return -1;
    }
    let other_flag = other.geometry().kind().type_bit() & NOT_RANKED_MASK;
    if this.geometry().kind().type_bit() & NOT_RANKED_MASK != 0 {
        return if other_flag == 0 { -1 } else { 0 };
    }
    if other_flag != 0 {
        return 1;
    }
    gm_relative_rank(this.geometry(), other.geometry(), linear, angular)
}

/// Compare a variable node with an other node: `DCM2_variable_g_node::relative_rank(this, other)` (slot 141,
/// 0xb7e2e0). O(1).
///
/// 1. If `other` is a t node (slot 279), or if `other` is not a variable node (slot 310), the result is 1: the
///    variable is better.
/// 2. Else the variable with the smaller value is better: the result is -1 if the value of `this` is more than the
///    value of `other`, else 1. The test is `comisd` with `ja` (0xb7e34e), thus a NaN gives 1.
///
/// Measured with `gdb` in `x2_comsol_params` (step 130, the abort count 343): `level_1_sort_criterion` (0x62db50)
/// of the line 16 and of the variable 48, with the same keys 2.0, gives true. Thus the variable gets nearer the root.
fn variable_relative_rank<N: RankNode + ?Sized>(this: &N, other: &N) -> i32 {
    if other.is_t_node() || !other.is_variable() {
        return 1;
    }
    if this.variable_value() > other.variable_value() {
        -1
    } else {
        1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Clone, Copy)]
    struct G {
        kind: GeometryKind,
        creation: i32,
        point: Vec2,
        direction: Vec2,
        radius: f64,
        major: f64,
        minor: f64,
    }

    impl G {
        fn new(kind: GeometryKind, creation: i32) -> Self {
            Self {
                kind,
                creation,
                point: Vec2::ZERO,
                direction: Vec2::new(1.0, 0.0),
                radius: 1.0,
                major: 2.0,
                minor: 1.0,
            }
        }
    }

    impl RankGeometry for G {
        fn kind(&self) -> GeometryKind {
            self.kind
        }
        fn creation_number(&self) -> i32 {
            self.creation
        }
        fn line_base_point(&self) -> Vec2 {
            self.point
        }
        fn position(&self) -> Vec2 {
            self.point
        }
        fn radius(&self) -> f64 {
            self.radius
        }
        fn major_radius(&self) -> f64 {
            self.major
        }
        fn minor_radius(&self) -> f64 {
            self.minor
        }
        fn direction(&self) -> Vec2 {
            self.direction
        }
    }

    const L: f64 = 1.0e-8;
    const A: f64 = 1.0e-11;

    #[test]
    fn the_table_agrees_with_the_original_library() {
        let path =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../../dcu2d/linux-78.3.0/input/libdcu2d.so");
        let Ok(bytes) = std::fs::read(&path) else {
            eprintln!("skip: cannot read {}", path.display());
            return;
        };
        let table: Vec<i32> = bytes[0xb9_9840..0xb9_9840 + 112]
            .chunks_exact(4)
            .map(|b| i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .collect();
        assert_eq!(table, T_RANKS);
    }

    #[test]
    fn the_type_rank_comes_first() {
        let point = G::new(GeometryKind::POINT, 9);
        let line = G::new(GeometryKind::LINE, 1);
        let circle = G::new(GeometryKind::CIRCLE, 1);
        assert_eq!(gm_relative_rank(&point, &line, L, A), 1);
        assert_eq!(gm_relative_rank(&line, &circle, L, A), -1);
        assert_eq!(gm_relative_rank(&circle, &point, L, A), -1);
    }

    #[test]
    fn positions_then_the_creation_number() {
        let mut a = G::new(GeometryKind::POINT, 2);
        let mut b = G::new(GeometryKind::POINT, 1);
        a.point = Vec2::new(1.0, 0.0);
        assert_eq!(gm_relative_rank(&a, &b, L, A), 1);
        b.point = Vec2::new(1.0 + 0.5e-8, 5.0);
        // x is equal within L, thus y decides.
        assert_eq!(gm_relative_rank(&a, &b, L, A), -1);
        b.point = a.point;
        assert_eq!(gm_relative_rank(&a, &b, L, A), -1);
        assert_eq!(gm_relative_rank(&b, &a, L, A), 1);
        // The same creation number gives -1: the rank never gives 0.
        assert_eq!(gm_relative_rank(&a, &a, L, A), -1);
    }

    #[test]
    fn circles_compare_the_radius_with_no_minus_1_for_a_near_value() {
        let mut a = G::new(GeometryKind::CIRCLE, 1);
        let mut b = G::new(GeometryKind::CIRCLE, 2);
        a.radius = 2.0;
        assert_eq!(gm_relative_rank(&a, &b, L, A), 1);
        assert_eq!(gm_relative_rank(&b, &a, L, A), -1);
        b.radius = 2.0 + 0.5e-8;
        assert_eq!(gm_relative_rank(&a, &b, L, A), 1);
        assert_eq!(gm_relative_rank(&b, &a, L, A), -1);
    }

    #[test]
    fn lines_compare_the_absolute_x_of_the_direction() {
        let mut a = G::new(GeometryKind::LINE, 1);
        let mut b = G::new(GeometryKind::LINE, 2);
        a.direction = Vec2::new(-1.0, 0.0);
        b.direction = Vec2::new(0.0, 1.0);
        assert_eq!(gm_relative_rank(&a, &b, L, A), 1);
        b.direction = Vec2::new(1.0, 0.0);
        assert_eq!(gm_relative_rank(&a, &b, L, A), 1);
        assert_eq!(gm_relative_rank(&b, &a, L, A), -1);
    }

    #[test]
    fn other_types_use_only_the_creation_number() {
        let a = G::new(GeometryKind::SPLINE, 5);
        let mut b = G::new(GeometryKind::SPLINE, 4);
        b.point = Vec2::new(100.0, 100.0);
        assert_eq!(gm_relative_rank(&a, &b, L, A), -1);
    }

    struct N {
        geometry: G,
        variable: bool,
        t_node: bool,
        value: f64,
    }

    impl RankNode for N {
        type Geometry = G;
        fn is_variable(&self) -> bool {
            self.variable
        }
        fn is_external_equal_distance(&self) -> bool {
            false
        }
        fn is_t_node(&self) -> bool {
            self.t_node
        }
        fn geometry(&self) -> &G {
            &self.geometry
        }
        fn variable_value(&self) -> f64 {
            assert!(self.variable, "the value of a node that is not a variable");
            self.value
        }
    }

    fn node(kind: GeometryKind, creation: i32) -> N {
        N {
            geometry: G::new(kind, creation),
            variable: false,
            t_node: false,
            value: 0.0,
        }
    }

    fn variable(creation: i32, value: f64) -> N {
        N {
            variable: true,
            value,
            ..node(GeometryKind::NUMBER, creation)
        }
    }

    #[test]
    fn a_variable_ranks_before_a_geometry_and_the_smaller_value_ranks_first() {
        let line = node(GeometryKind::LINE, 1);
        let (v2, v5) = (variable(3, 2.0), variable(2, 5.0));
        // The case of `x2_comsol_params`: the variable is better in the two directions.
        assert_eq!(relative_rank(&v2, &line, L, A), 1);
        assert_eq!(relative_rank(&line, &v2, L, A), -1);
        let mut t = node(GeometryKind::T_NODE, 4);
        t.t_node = true;
        assert_eq!(relative_rank(&v2, &t, L, A), 1);
        assert_eq!(relative_rank(&v2, &v5, L, A), 1);
        assert_eq!(relative_rank(&v5, &v2, L, A), -1);
        // Equal values and a NaN give 1.
        assert_eq!(relative_rank(&v2, &variable(4, 2.0), L, A), 1);
        assert_eq!(relative_rank(&variable(5, f64::NAN), &v2, L, A), 1);
    }

    #[test]
    fn node_rank_rules() {
        let point = node(GeometryKind::POINT, 1);
        let number = node(GeometryKind::NUMBER, 2);
        let vector = node(GeometryKind::VECTOR, 3);
        assert_eq!(relative_rank(&point, &number, L, A), 1);
        assert_eq!(relative_rank(&number, &point, L, A), -1);
        assert_eq!(relative_rank(&number, &vector, L, A), 0);
        let mut t = node(GeometryKind::T_NODE, 4);
        t.t_node = true;
        assert_eq!(relative_rank(&point, &t, L, A), -1);
        // A variable other node: the negated rank of the other node against this node.
        let mut variable = node(GeometryKind::NUMBER, 5);
        variable.variable = true;
        assert_eq!(
            relative_rank(&point, &variable, L, A),
            -relative_rank(&variable, &point, L, A)
        );
    }
}
