//! The rigid set test of the failure statuses: `DCM2_rig` (unit `rig.cpp`).
//!
//! The test compares the supports of a failed node in the apply-transforms states 1 and 2. The state 1 reads slot 0 of
//! each geometry, and the state 2 reads slot 2. The supports are a rigid set when one rigid motion can move all of them
//! from the state 1 to the state 2.
//!
//! A rigid body (`DCM2_rigid_body`, 48 bytes) holds a point (+0), a direction (+16), and a kind (+32). A point and a
//! circle give the kind 2 with the zero direction. A line gives the kind 1 with its unit direction.
//!
//! The port has the paths of the points, the lines, the circles, the ellipses (the types 0 thru 3), and the
//! regenerated parametrics, whose body comes from their supports. The manager globals byte
//! +146 is 0, thus each read uses the cached value of the geometry and not the frustum.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use crate::branch;
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::compute::ln_projected_point;
use crate::system::no_cache::LineRead;
use crate::system::nodes::GNode;
use crate::system::prepare::maxsd;

/// `CSWTCH_325` (0xba4a30): 1 for the types that `rigid_set` compares in pairs. These are the types 0 thru 10, 12, and
/// 18 thru 21.
const PAIR_TYPES: [u8; 28] = [
    1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 0, 0, 0, 0, 0, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0,
];

/// `DCM2_transform_id` 0: the transform slot 0 (+56), which the state 1 reads.
const STATE_1_SLOT: usize = 0;
/// `DCM2_transform_id` 2: the transform slot 2 (+168), which the state 2 reads.
const STATE_2_SLOT: usize = 2;
/// The type bits for which `DCM2_g_node::rigid_body` (slot 85, 0x930b30) gives `false`: 0xA703800.
const NOT_RIGID_BODY_BITS: u32 = 0x0A70_3800;

/// The kind of a rigid body (+32).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum BodyKind {
    /// 0: the body of `form_nonsymmetric_body`, a point and a direction with no symmetry
    Nonsymmetric,
    /// 1: a line, with a point on it and its unit direction
    Line,
    /// 2: a point or the centre of a circle, with the zero direction
    Point,
}

/// `DCM2_rigid_body` (48 bytes): a point (+0), a direction (+16), and the kind (+32).
#[derive(Clone, Copy, PartialEq, Debug)]
struct RigidBody {
    /// The point (+0)
    point: Vec2,
    /// The direction (+16)
    direction: Vec2,
    /// The kind (+32)
    kind: BodyKind,
}

/// The result of `DCM2_rig::consistency_check` (0x92f4a0) and its two output bytes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Consistency {
    /// The result: `false` if the two geometries cannot be in one rigid set
    consistent: bool,
    /// The first output byte: the two geometries are identical (or concentric) in the two states
    identical: bool,
    /// The second output byte: in each state, the two geometries are parallel or identical, and they are not identical
    /// in the two states
    parallel: bool,
}

/// `DCM2_g_node::internal_symmetries` (0x591210): `true` for the types 0, 1, 2, 12, and 13. O(1).
fn internal_symmetries(kind: GeometryKind) -> bool {
    matches!(kind.0, 0..=2 | 12 | 13)
}

/// `CSWTCH_325[type]` with the bound test of `rigid_set` (`cmp 1Bh` with `ja`). A type that is not in the range 0 thru
/// 27 gives `false`. O(1).
fn pair_type(kind: GeometryKind) -> bool {
    usize::try_from(kind.0)
        .ok()
        .and_then(|t| PAIR_TYPES.get(t))
        .is_some_and(|&b| b != 0)
}

/// The task that owns a geometry type that this module does not port. The stops use it. O(1).
///
/// The type 26 (relative transform) goes with the patterns. This is an interpretation.
fn owner_task(kind: GeometryKind) -> &'static str {
    match kind.0 {
        7..=10 => "B.5",
        12 => "G.7",
        13 | 14 => "B.2",
        16 | 17 | 25 | 26 => "B.4",
        _ => "B.3",
    }
}

/// `DCM2_geometries_concentric(g1, g2, L, A)` (0x5c0580): L > |v1 − v2|, with v the value of each geometry in the view
/// (slot 169 with `true`). The original does not read A. `comisd` with `setnbe`: a NaN gives `false`. O(1).
pub(crate) fn geometries_concentric(g1: &BondGeometry, g2: &BondGeometry, linear: f64, ctx: &ViewContext) -> bool {
    let (v2, v1) = (g2.value(ctx), g1.value(ctx));
    !branch::jbe(linear, (v1 - v2).length())
}

/// `DCM2_geometries_parallel(g1, g2, L, A)` (0x5c00e0): A > |d1 × d2|, with d the direction of each geometry in the
/// view (slot 172 with `(true, true)`). The original does not read L. A NaN gives `false`. O(1).
pub(crate) fn geometries_parallel(g1: &BondGeometry, g2: &BondGeometry, angular: f64, ctx: &ViewContext) -> bool {
    let (d2, d1) = (g2.direction(ctx), g1.direction(ctx));
    !branch::jbe(angular, d1.cross(d2).abs())
}

/// `DCM2_geometries_perpendicular(g1, g2, L, A)` (0x5c0160): A > |d1 · d2|, with d the direction of each geometry in
/// the view (slot 172 with `(true, true)`, g2 first). The original does not read L. `comisd` with `setnbe`: a NaN
/// gives `false`. O(1).
pub(crate) fn geometries_perpendicular(g1: &BondGeometry, g2: &BondGeometry, angular: f64, ctx: &ViewContext) -> bool {
    let (d2, d1) = (g2.direction(ctx), g1.direction(ctx));
    !branch::jbe(angular, d1.dot(d2).abs())
}

/// `DCM2_geometry::identical(g1, g2, L, A, false)` (0x5c35e0), the form of `consistency_check` and of
/// `DCM2_geometries_symmetric`: [`crate::construct::identical::identical`] with the last argument `false`. O(1).
///
/// # Panics
///
/// Where [`crate::construct::identical::identical`] panics.
pub(crate) fn identical(g1: &BondGeometry, g2: &BondGeometry, linear: f64, angular: f64, ctx: &ViewContext) -> bool {
    crate::construct::identical::identical(g1, g2, linear, angular, false, ctx)
}

/// `DCM2_rig::rigidly_symmetric_connected(a1, a2, b1, b2, L)` (0x92e710): `true` if the relation of the bodies a and b
/// is the same in the two states. Index 1 is the state 1, and index 2 is the state 2. O(1).
///
/// - a1 and b1 are points: q = |b.p − a.p|.
/// - a1 is a line and b1 is a point: q = ((a.p − b.p) × a.d) / |a.d|.
/// - b1 is a point, and a1 is a nonsymmetric body. Or a1 is a point and b1 is not: q = ((b.p − a.p) × b.d) / |b.d|.
/// - Else (two lines): q is the scalar product a.d · b.d. The result is |q1 − q2| ≤ (L + L) · max(max(|q1|, |q2|), L).
///
/// The other cases give |q1 − q2| ≤ L. Each compare is `comisd` with `setbe`: a NaN gives `true`. The two `maxsd` keep
/// their NaN rule.
fn rigidly_symmetric_connected(a1: &RigidBody, a2: &RigidBody, b1: &RigidBody, b2: &RigidBody, tol: f64) -> bool {
    let offset = |v: Vec2, d: Vec2| v.cross(d) / d.length();
    let (q1, q2) = match (a1.kind, b1.kind) {
        (BodyKind::Point, BodyKind::Point) => ((b1.point - a1.point).length(), (b2.point - a2.point).length()),
        (BodyKind::Line, BodyKind::Point) => (
            offset(a1.point - b1.point, a1.direction),
            offset(a2.point - b2.point, a2.direction),
        ),
        (_, BodyKind::Point) | (BodyKind::Point, _) => (
            offset(b1.point - a1.point, b1.direction),
            offset(b2.point - a2.point, b2.direction),
        ),
        _ => {
            let (q1, q2) = (a1.direction.dot(b1.direction), a2.direction.dot(b2.direction));
            let larger = maxsd(maxsd(q1.abs(), q2.abs()), tol);
            return branch::jbe((q1 - q2).abs(), (tol + tol) * larger);
        }
    };
    branch::jbe((q1 - q2).abs(), tol)
}

/// `DCM2_rig::form_nonsymmetric_body(a, b, out, A)` (0x92ece0): one body from the two bodies of one state. The original
/// does not read A. The result has the kind 0. Its point and its direction stay zero, unless a step writes them. O(1).
///
/// - a is a line: the direction is a.d. If b is a line, the point is the intersection
///   a.p + (((b.p − a.p) × b.d) / (a.d × b.d))·a.d. If b is a point, the point is b.p.
/// - a is a point: the point is a.p. If b is a line, the direction is b.d. If b is a point, the direction is b.p − a.p.
fn form_nonsymmetric_body(a: &RigidBody, b: &RigidBody) -> RigidBody {
    let mut out = RigidBody {
        point: Vec2::ZERO,
        direction: Vec2::ZERO,
        kind: BodyKind::Nonsymmetric,
    };
    match (a.kind, b.kind) {
        (BodyKind::Line, BodyKind::Line) => {
            out.direction = a.direction;
            let c = a.direction.cross(b.direction);
            let t = (b.point - a.point).cross(b.direction) / c;
            out.point = a.point + a.direction * t;
        }
        (BodyKind::Line, BodyKind::Point) => {
            out.direction = a.direction;
            out.point = b.point;
        }
        (BodyKind::Line, BodyKind::Nonsymmetric) => out.direction = a.direction,
        (BodyKind::Point, BodyKind::Line) => {
            out.point = a.point;
            out.direction = b.direction;
        }
        (BodyKind::Point, BodyKind::Point) => {
            out.point = a.point;
            out.direction = b.point - a.point;
        }
        (BodyKind::Point, BodyKind::Nonsymmetric) => out.point = a.point,
        (BodyKind::Nonsymmetric, _) => {}
    }
    out
}

impl<F: Application> System<F> {
    /// `DCM2_rig::rigid_set(stack)` (0x92f6c0): `true` if the nodes are a rigid set. `nodes` is the stack from the
    /// top (index 0 is the last push), as `stack_computed_supports` gives it. O(n²) in the nodes, for the pairs.
    ///
    /// 1. An empty stack gives `true`. Slot 84 (`internally_rigid`, 0x930720) runs on each node from index 0, and a
    ///    `false` gives `false`. One node gives `true`.
    /// 2. A local stack S gets the nodes of a type other than 13 and 14, from index n − 1 thru 0. Thus S from the top
    ///    has the order of `nodes`. An empty S gives `true`.
    /// 3. The first node of S with no internal symmetries (0x591210) goes to `DCM2_rig::rigid_set(S, node)`
    ///    (0x92f300). The points, the lines, and the circles have internal symmetries.
    /// 4. Each pair (i, j) of S with i < j and two types of `CSWTCH_325` gets `consistency_check` (0x92f4a0). A `false`
    ///    gives `false`. Two identical geometries go to the next pair.
    /// 5. Else the parallel flag gets the parallel byte of the check. A pair that is not parallel gives
    ///    `rigid_symmetric_set(S, i, j)` (0x92f050).
    /// 6. After all pairs, a set parallel flag gives `rigid_parallel_set(S)` (0x92ee10). Else the result is `true`.
    ///
    /// # Panics
    ///
    /// For a node of a type other than a point, a line, a circle, an ellipse, or a regenerated parametric (the tasks
    /// B.2, B.3, B.4, B.5, and G.7). Also for a support with no cached value (option 10000 off).
    ///
    /// A regenerated spline uses slot 85 (`DCM2_g_node::rigid_body`, 0x930b30) with
    /// `DCM2_rig::rigid_body_parametric_supports` (0x92fdb0).
    /// Measured with `gdb` in the CAD model of the seed 22281 (size 30): the two calls (the ids 0 and 2, four
    /// supports) give `true` and the bodies (0x3ff63b0e7bbf32e6, 0xbfe5c4f78e115530) and (0x4000f395d39ddaef,
    /// 0xbfb12ce7d2c26e98), then (0x4000f3dae23aa835, 0xbfb0133fa640e090) for the direction, with the kind 0. The port
    /// gives the same bits.
    ///
    /// An ellipse uses `DCM2_ellipse::is_rigid`, `DCM2_ellipse::rigid_body`, and `rigid_set(S, node)`. In the CAD
    /// models of the seeds 11811, 7469, and 2287, the statuses after the results `true` and `false` agree with the
    /// original. `gdb` measured the results of 0x92f6c0 (`finish`, `al`) in the seeds 12361 (1, 1, 1), 7469 (0), and
    /// 11811 (1): the port gives the same results in the same sequence. The port sends the help-parameter update of entry 348 of seed 11811 after the write-back of the help
    /// parameters in `ellipse_set_g_g_compute`.
    pub fn rigid_set(&mut self, nodes: &[Id<GNode>]) -> bool {
        // The slot 84 loop stops at the first `false`: the nodes after it are not read.
        let first_false = nodes.iter().position(|&n| !self.internally_rigid(n));
        self.rigid_set_of_stack(nodes, first_false.is_none())
    }

    /// The result of `DCM2_rig::rigid_set(stack)` (0x92f6c0), with `internal` the result of the slot 84 loop of
    /// step 1. Refer to [`Self::rigid_set`].
    fn rigid_set_of_stack(&self, nodes: &[Id<GNode>], internal: bool) -> bool {
        if nodes.is_empty() {
            return true;
        }
        if !internal {
            return false;
        }
        if nodes.len() == 1 {
            return true;
        }
        let kind = |s: &Self, n: Id<GNode>| s.geometry(n).kind;
        let stack: Vec<Id<GNode>> = nodes
            .iter()
            .copied()
            .filter(|&n| !matches!(kind(self, n).0, 13 | 14))
            .collect();
        if let Some(&n) = stack.iter().find(|&&n| !internal_symmetries(kind(self, n))) {
            return self.rigid_set_of(&stack, n);
        }
        let mut parallel = false;
        for (i, &a) in stack.iter().enumerate() {
            if !pair_type(kind(self, a)) {
                continue;
            }
            for &b in stack.iter().skip(i + 1) {
                if !pair_type(kind(self, b)) {
                    continue;
                }
                let check = self.consistency_check(a, b);
                if !check.consistent {
                    return false;
                }
                if check.identical {
                    continue;
                }
                parallel = check.parallel;
                if !parallel {
                    return self.rigid_symmetric_set(&stack, a, b);
                }
            }
        }
        if parallel {
            self.rigid_parallel_set(&stack)
        } else {
            true
        }
    }

    /// `DCM2_g_node::internally_rigid` (slot 84, 0x930720). O(1).
    ///
    /// 1. A geometry with a type bit of 0xA703800 calls slot 309 (`variable_g`, 0x60e5f0). That slot gives null for a
    ///    plain g node, thus the result is `false`.
    /// 2. The types 4 thru 6 call `a_regenerated_parametric(false)` (0x7953c0) first. A regenerated parametric gives
    ///    [`Self::parametric_supports_rigid`] of its dependees.
    /// 3. Else the result is geometry slot 12. `DCM2_geometry_base::internal` (0x5b0400) gives `true` for a point and
    ///    a line. A circle uses `DCM2_circle::is_rigid` (0x5b1cb0), and an ellipse `DCM2_ellipse::is_rigid` (0x43da30).
    ///
    /// # Panics
    ///
    /// An equal size of an internal distance (`DCM2_equal_dist`) has its own slot 84 (0x930b10): refer to the code. The
    /// walk of `stack_computed_supports` pushes it after an internal equal distance.
    ///
    /// For the other types 13 and 14 (a `DCM2_variable_g_node` has its own slot 84, task B.2), the types 4 thru 6 that are
    /// not a regenerated parametric (geometry slot 12 of a spline or a conic, task B.3), and the other types that step
    /// 1 does not stop.
    fn internally_rigid(&self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        let kind = geometry.kind;
        if let Some(size) = self.g_nodes[g].equal_size.as_deref() {
            // `DCM2_equal_dist::internally_rigid` (slot 84, 0x930b10): `normal_and_jiggled_within_tolerance` (0x59a8f0)
            // of the scalar freedom with the linear resolution of the manager globals (+64, then +88). The values are
            // those of the apply states 1 and 2, and the compare is `a1 > fabs(v1 − v2)`: a NaN gives `false`.
            let (normal, jiggled) = (size.value_in(ApplyState(1)), size.value_in(ApplyState(2)));
            return self.globals.resolutions.linear > (normal - jiggled).abs();
        }
        if geometry.is_not_geometry() {
            assert!(
                !matches!(kind.0, 13 | 14),
                "DCM2_variable_g_node::internally_rigid (0xb7f050) comes with task B.2"
            );
            return false;
        }
        match kind {
            GeometryKind::POINT | GeometryKind::LINE => true,
            GeometryKind::CIRCLE => self.circle_is_rigid(g),
            GeometryKind::ELLIPSE => self.ellipse_is_rigid(g),
            _ if matches!(kind.0, 4..=6) => {
                assert!(
                    self.a_regenerated_parametric(g, false),
                    "the geometry slot 12 of the type {kind} that is not a regenerated parametric in \
                     DCM2_g_node::internally_rigid (0x930720) comes with task B.3"
                );
                self.parametric_supports_rigid(g)
            }
            _ => panic!(
                "the geometry slot 12 of the type {kind} in DCM2_g_node::internally_rigid (0x930720) comes with task {}",
                owner_task(kind)
            ),
        }
    }

    /// The regenerated parametric arm of `internally_rigid` (0x930720) for `g`, and `DCM2_rig::parametric_supports_rigid
    /// (stack, variables, g2)` (0x92fca0). O(b + n²) in the bonds of `g` and its dependees.
    ///
    /// 1. Each bond of `g` (the list +168, from the head) whose d node has the type 15 or 24 and has `g` as its
    ///    dependent (`DCM2_d_node::dependent`) gives the g node of its other bond. Slot 309 (`variable_g`) of that
    ///    node selects the stack of the variables, else the node goes onto the stack of the supports.
    /// 2. `DCM2_rig::rigid_set` of the supports ([`Self::rigid_set`]).
    /// 3. If the supports are a rigid set, each variable whose value (`DCM2_variable_g_node::value`) in the apply
    ///    state 1 differs from its value in the state 2 by more than its resolution (+88 for a distance variable, else
    ///    +96 of its globals) gives `false`.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 16821: the five calls for a spline (the type 5) find a
    /// regenerated parametric, call `parametric_supports_rigid`, and give 0.
    ///
    /// # Panics
    ///
    /// For a dependee that is a variable (the apply transforms of step 3, task B.2), and for the panics of
    /// [`Self::rigid_set`].
    fn parametric_supports_rigid(&self, g: Id<GNode>) -> bool {
        let (stack, variables) = self.parametric_dependees(g);
        assert!(
            variables.is_empty(),
            "the variable dependee of DCM2_rig::parametric_supports_rigid (0x92fca0) comes with task B.2"
        );
        let internal = stack.iter().all(|&n| self.internally_rigid(n));
        self.rigid_set_of_stack(&stack, internal)
    }

    /// The dependees of the regenerated parametric `g`, as `DCM2_g_node::rigid_body` (0x930b30) and
    /// `internally_rigid` (0x930720) push them: the g node of the other bond of each bond of `g` (the list +168, from
    /// the head) whose d node has the type 15 or 24 and has `g` as its dependent (`DCM2_d_node::dependent`). Slot 309
    /// (`variable_g`) sorts each dependee into the second or the first list. Each list is from its top: the last push
    /// first. O(b) in the bonds of `g`.
    fn parametric_dependees(&self, g: Id<GNode>) -> (Vec<Id<GNode>>, Vec<Id<GNode>>) {
        let (mut supports, mut variables) = (Vec::new(), Vec::new());
        for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if !matches!(self.d_nodes[d].kind.0, 15 | 24) || self.bonds[self.d_nodes[d].bonds[0]].g_node != g {
                continue;
            }
            let dependee = self.partner(h);
            if self.g_nodes[dependee].variable.is_some() || self.g_nodes[dependee].public_variable.is_some() {
                variables.push(dependee);
            } else {
                supports.push(dependee);
            }
        }
        supports.reverse();
        variables.reverse();
        (supports, variables)
    }

    /// `DCM2_g_node::rigid_body(body, id)` (slot 85, 0x930b30): the rigid body of `g` with the transform slot `id`,
    /// or `None` (the result `false`). O(1), plus O(b + n²) for a regenerated parametric.
    ///
    /// 1. A geometry with a type bit of 0xA703800 gives `None`.
    /// 2. A regenerated parametric (the types 4 thru 6, `a_regenerated_parametric(false)`, 0x7953c0) gives
    ///    [`Self::rigid_body_parametric_supports`] of its dependees that are not variables.
    /// 3. Else geometry slot 13 ([`Self::rigid_body`]), and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::rigid_body`] and of [`Self::rigid_body_parametric_supports`].
    fn g_rigid_body(&self, g: Id<GNode>, id: usize) -> Option<RigidBody> {
        let geometry = self.geometry(g);
        if geometry.type_bit & NOT_RIGID_BODY_BITS != 0 {
            return None;
        }
        if matches!(geometry.kind.0, 4..=6) && self.a_regenerated_parametric(g, false) {
            let (supports, _) = self.parametric_dependees(g);
            return self.rigid_body_parametric_supports(&supports, id);
        }
        Some(self.rigid_body(g, id))
    }

    /// `DCM2_rig::rigid_body_parametric_supports(stack, body, id)` (0x92fdb0): one rigid body for the supports of a
    /// regenerated parametric. L and A are the linear and the angular resolutions of the manager globals (+88 and
    /// +96). O(n) in the stack.
    ///
    /// 1. An empty stack gives `None`.
    /// 2. The first node of the stack (from its top) whose body (slot 85 with `id`) has the kind 0 gives that body.
    /// 3. Else, with z the last node of the stack: the first other node m from the top that is not the same as z
    ///    gives `form_nonsymmetric_body(body(z), body(m))`. Two geometries of the types 0, 2, or 12 are the same if
    ///    they are concentric (`DCM2_geometries_concentric`, 0x5c0580). Others are the same if they are identical
    ///    (`DCM2_geometry::identical(z, m, L, A, false)`, 0x5c35e0), or if they are two parallel lines
    ///    (`DCM2_geometries_parallel`, 0x5c00e0). The tests read the geometries in the present apply state.
    /// 4. If each other node is the same as z, the result is `None`.
    ///
    /// # Panics
    ///
    /// If slot 85 of a support gives `false`: the original then reads the kind that the last body left (task B.3).
    fn rigid_body_parametric_supports(&self, stack: &[Id<GNode>], id: usize) -> Option<RigidBody> {
        let body = |n: Id<GNode>| {
            self.g_rigid_body(n, id).unwrap_or_else(|| {
                panic!(
                    "a support with no rigid body (slot 85) in DCM2_rig::rigid_body_parametric_supports (0x92fdb0) \
                     comes with task B.3"
                )
            })
        };
        let &last = stack.last()?;
        for &n in stack {
            let b = body(n);
            if b.kind == BodyKind::Nonsymmetric {
                return Some(b);
            }
        }
        let r = &self.globals.resolutions;
        let view = self.bond_globals().view;
        let gz = self.rig_geometry(last);
        let concentric_type = |k: GeometryKind| matches!(k.0, 0 | 2 | 12);
        for &m in stack.iter().filter(|&&m| m != last) {
            let gm = self.rig_geometry(m);
            let same = if concentric_type(gz.kind) && concentric_type(gm.kind) {
                geometries_concentric(&gz, &gm, r.linear, &view)
            } else {
                identical(&gz, &gm, r.linear, r.angular, &view)
            };
            if same {
                continue;
            }
            let lines = gz.kind == GeometryKind::LINE && gm.kind == GeometryKind::LINE;
            if lines && geometries_parallel(&gz, &gm, r.angular, &view) {
                continue;
            }
            return Some(form_nonsymmetric_body(&body(last), &body(m)));
        }
        None
    }

    /// `DCM2_circle::is_rigid` (0x5b1cb0): L > |o1 − o2|, with o1 and o2 offset 1 (the radius change) of the slots 0
    /// and 2, and L the linear resolution. `comisd` with `setnbe`: a NaN gives `false`. O(1).
    fn circle_is_rigid(&self, g: Id<GNode>) -> bool {
        let slots = &self.geometry(g).slots.slots;
        let difference = slots[STATE_1_SLOT].offset_1 - slots[STATE_2_SLOT].offset_1;
        !branch::jbe(self.globals.resolutions.linear, difference.abs())
    }

    /// `DCM2_ellipse::is_rigid` (0x43da30): L > |a1 − a2| and L > |b1 − b2|, with a and b the offsets 1 and 2 (the
    /// changes of the major and the minor radius) of the transforms 0 and 2 (`DCM2_geometry::transform`, 0x5b4a30, at
    /// +56 and +168), and L the linear resolution. `comisd` with `seta` for each test: a NaN gives `false`. O(1).
    fn ellipse_is_rigid(&self, g: Id<GNode>) -> bool {
        let slots = &self.geometry(g).slots.slots;
        let (first, second) = (&slots[STATE_1_SLOT], &slots[STATE_2_SLOT]);
        let linear = self.globals.resolutions.linear;
        let major = !branch::jbe(linear, (first.offset_1 - second.offset_1).abs());
        let minor = !branch::jbe(linear, (first.offset_2 - second.offset_2).abs());
        major && minor
    }

    /// The geometry of a g node as a bond geometry: the bond geometry of the compute. O(k) in the copies.
    ///
    /// # Panics
    ///
    /// If the geometry has no cached value (option 10000 off).
    fn rig_geometry(&self, g: Id<GNode>) -> BondGeometry<'_> {
        self.bond_geometry(g)
    }

    /// The view of an apply-transforms state, with the resolutions of the manager globals. O(1).
    fn rig_view(&self, state: ApplyState) -> ViewContext {
        ViewContext {
            state,
            ..self.bond_globals().view
        }
    }

    /// `DCM2_rig::consistency_check(a, b, &identical, &parallel)` (0x92f4a0). O(1).
    ///
    /// `DCM2_apply_transforms` sets the state 1, then `set_value(2)` sets the state 2, and the destructor puts the
    /// old state back. The port reads the two views directly. With L and A the linear and the angular resolutions:
    ///
    /// - The test c of a state is `geometries_concentric(a, b, L, A)` if the two types are 0, 2, or 12. Else it is
    ///   `identical(a, b, L, A, false)`.
    /// - The parallel test p of a state is `geometries_parallel(a, b, L, A)` for two lines. Else it is `false`. In the
    ///   state 1, c1 gives p1 = `true`. In the state 2, the code tests p2 only if c2 is `false`.
    ///
    /// The result, from the bit operations at 0x92f5b4 thru 0x92f69c:
    ///
    /// - c1 and c2: `true`, with the identical byte.
    /// - c2, not c1: `true` with the parallel byte if p1. Else `false`.
    /// - Two lines, not c2: `true` with the parallel byte if p1 and p2. Else the result is NOT (c1 OR (p1 XOR p2)).
    /// - Else (not c2): NOT c1.
    fn consistency_check(&self, a: Id<GNode>, b: Id<GNode>) -> Consistency {
        let (ga, gb) = (self.rig_geometry(a), self.rig_geometry(b));
        let r = &self.globals.resolutions;
        let concentric_type = |k: GeometryKind| matches!(k.0, 0 | 2 | 12);
        let concentric = concentric_type(ga.kind) && concentric_type(gb.kind);
        let lines = ga.kind == GeometryKind::LINE && gb.kind == GeometryKind::LINE;
        let same = |ctx: &ViewContext| {
            if concentric {
                geometries_concentric(&ga, &gb, r.linear, ctx)
            } else {
                identical(&ga, &gb, r.linear, r.angular, ctx)
            }
        };
        let result = |consistent: bool, identical: bool, parallel: bool| Consistency {
            consistent,
            identical,
            parallel,
        };
        let state_1 = self.rig_view(ApplyState(1));
        let c1 = same(&state_1);
        let p1 = c1 || (lines && geometries_parallel(&ga, &gb, r.angular, &state_1));
        let state_2 = self.rig_view(ApplyState(2));
        let c2 = same(&state_2);
        if c2 {
            return match (c1, p1) {
                (true, _) => result(true, true, false),
                (false, true) => result(true, false, true),
                (false, false) => result(false, false, false),
            };
        }
        if lines {
            let p2 = geometries_parallel(&ga, &gb, r.angular, &state_2);
            if p1 && p2 {
                return result(true, false, true);
            }
            return result(!(c1 || (p1 ^ p2)), false, false);
        }
        result(!c1, false, false)
    }

    /// `DCM2_g_node::rigid_body(body, id)` (slot 85, 0x930b30) for a point, a line, or a circle: geometry slot 13 with
    /// the transform slot `id` (+56 + 56·id). E is the relative tolerance (manager globals +104). O(1).
    ///
    /// - A point (`DCM2_point::rigid_body`, 0x5b7e70) and a circle (`DCM2_circle::rigid_body`, 0x5b8180): the cached
    ///   point or centre, with `apply(p, E)`. The kind is 2, and the direction is zero.
    /// - A line (`DCM2_line::rigid_body`, 0x5ba570): the cached base point with `apply(p, E)`, and the rotation of the
    ///   normalised cached direction d: `((d.y·s) + (d.x·c), (d.y·c) + (d.x·(−s)))`. The kind is 1. A part child with
    ///   no cache uses `DCM2_geometry::rigid_body` (0x5b2aa0) with the same arithmetic: it reads the base point, then
    ///   the direction through the application (measured with `gdb` in the wide model of the seed 5876, size 30, from
    ///   `rigid_symmetric_set` of `set_not_consistent`).
    ///
    /// # Panics
    ///
    /// For the other types (their tasks), and if the cached value does not agree with the type.
    fn rigid_body(&self, g: Id<GNode>, id: usize) -> RigidBody {
        let geometry = self.geometry(g);
        let t = &geometry.slots.slots[id];
        let tol = self.globals.resolutions.relative;
        let point = |p: Vec2| RigidBody {
            point: t.apply_with_tolerance(p, tol),
            direction: Vec2::ZERO,
            kind: BodyKind::Point,
        };
        match (geometry.kind, self.rig_geometry(g).value) {
            (GeometryKind::POINT, GeometryValue::Point { position }) => point(position),
            (GeometryKind::CIRCLE, GeometryValue::Circle { centre, .. }) => point(centre),
            (GeometryKind::LINE, GeometryValue::Line { point, direction }) => {
                // A part child is a plain geometry: `DCM2_geometry::rigid_body` (0x5b2aa0) reads slot 408 (the base
                // point), then slot 416 (the direction, normalised), and each read calls the application.
                self.record_line_reads(g, &[LineRead::Point, LineRead::Direction]);
                let d = direction.normalised();
                RigidBody {
                    point: t.apply_with_tolerance(point, tol),
                    direction: Vec2::new((d.y * t.s) + (d.x * t.c), (d.y * t.c) + (d.x * (-t.s))),
                    kind: BodyKind::Line,
                }
            }
            (
                GeometryKind::ELLIPSE,
                GeometryValue::Ellipse {
                    centre,
                    direction: d,
                    major_radius: a,
                    minor_radius: b,
                },
            ) => {
                // The kind is 2 if L > |(a + o1) − (b + o2)| (`comisd` with `setnbe`), else 0.
                let round = !branch::jbe(
                    self.globals.resolutions.linear,
                    ((a + t.offset_1) - (b + t.offset_2)).abs(),
                );
                RigidBody {
                    point: t.apply_with_tolerance(centre, tol),
                    direction: Vec2::new((t.c * d.x) + (d.y * t.s), ((-t.s) * d.x) + (d.y * t.c)),
                    kind: if round { BodyKind::Point } else { BodyKind::Nonsymmetric },
                }
            }
            (kind, value) => panic!(
                "the geometry slot 13 (rigid_body) of the type {kind} with the value {value:?} comes with task {}",
                owner_task(kind)
            ),
        }
    }

    /// `DCM2_rig::rigid_set(stack, node)` (0x92f300) for a node with no internal symmetries: `true` if each other node
    /// of the stack has the same relation to the body of `node` in the states 1 and 2. O(n) in the stack.
    ///
    /// 1. a1 and a2 are the bodies of `node` (g node slot 85 with the ids 0 and 2).
    /// 2. Each other node of a type of `CSWTCH_325` gives its bodies b1 and b2. Slot 85 gives `false` for the type bits
    ///    0xA703800, thus such a node gives `false`. If `rigidly_connected(a1, a2, b1, b2)` gives `false`, the result is
    ///    `false`.
    ///
    /// Measured with `gdb` in the CAD model of the seed 11811 (size 30, step 28): the bodies of the ellipse are
    /// (0x3fd2048e485c0f18, 0x40053dad8dc415ce) and (0x3fefe49c58ce1cde, 0xbfb4ea9918bd6912) with the kind 0 in the
    /// state 1, (0x3fd214f380f875c8, 0x40053d75d2dbb193) and (0x3fefe45b9e186a64, 0xbfb50337344fea5f) in the state 2,
    /// and the result is `true`. The port gives the same bits.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::rigid_body`].
    fn rigid_set_of(&self, stack: &[Id<GNode>], node: Id<GNode>) -> bool {
        let Some(a1) = self.g_rigid_body(node, STATE_1_SLOT) else {
            return false;
        };
        let Some(a2) = self.g_rigid_body(node, STATE_2_SLOT) else {
            return false;
        };
        stack
            .iter()
            .filter(|&&n| n != node && pair_type(self.geometry(n).kind))
            .all(|&n| {
                let Some(b1) = self.g_rigid_body(n, STATE_1_SLOT) else {
                    return false;
                };
                let Some(b2) = self.g_rigid_body(n, STATE_2_SLOT) else {
                    return false;
                };
                self.rigidly_connected(&a1, &a2, &b1, &b2)
            })
    }

    /// `DCM2_rig::rigid_symmetric_set(stack, a, b)` (0x92f050). O(n) in the stack.
    ///
    /// 1. The bodies a1, a2, b1, and b2 of a and b in the states 1 and 2 (slot 85 with the ids 0 and 2).
    /// 2. `rigidly_symmetric_connected(a1, a2, b1, b2, L)` gives `false`: `false`.
    /// 3. n1 and n2 are `form_nonsymmetric_body` of (a1, b1) and of (a2, b2).
    /// 4. Each other node of the stack with no type bit of 0xA703800 gives its two bodies m1 and m2. If
    ///    `rigidly_connected(n1, n2, m1, m2)` gives `false`, the result is `false`.
    fn rigid_symmetric_set(&self, stack: &[Id<GNode>], a: Id<GNode>, b: Id<GNode>) -> bool {
        let (a1, a2) = (self.rigid_body(a, STATE_1_SLOT), self.rigid_body(a, STATE_2_SLOT));
        let (b1, b2) = (self.rigid_body(b, STATE_1_SLOT), self.rigid_body(b, STATE_2_SLOT));
        if !rigidly_symmetric_connected(&a1, &a2, &b1, &b2, self.globals.resolutions.linear) {
            return false;
        }
        let (n1, n2) = (form_nonsymmetric_body(&a1, &b1), form_nonsymmetric_body(&a2, &b2));
        stack
            .iter()
            .filter(|&&n| n != a && n != b && !self.geometry(n).is_not_geometry())
            .all(|&n| {
                let (m1, m2) = (self.rigid_body(n, STATE_1_SLOT), self.rigid_body(n, STATE_2_SLOT));
                self.rigidly_connected(&n1, &n2, &m1, &m2)
            })
    }

    /// `DCM2_rig::rigid_parallel_set(stack)` (0x92ee10). O(n) in the stack.
    ///
    /// f1 and f2 are the bodies of the top node in the states 1 and 2. A stack of one node gives `true`. Each other
    /// node of a type of `CSWTCH_325` gives its bodies m1 and m2, and q = ((f.p − m.p) × f.d) / |f.d| for each state.
    /// If |q1 − q2| > L (`comisd` with `ja`: a NaN does not stop), the result is `false`.
    fn rigid_parallel_set(&self, stack: &[Id<GNode>]) -> bool {
        let first = stack[0];
        let (f1, f2) = (
            self.rigid_body(first, STATE_1_SLOT),
            self.rigid_body(first, STATE_2_SLOT),
        );
        let linear = self.globals.resolutions.linear;
        stack
            .iter()
            .skip(1)
            .filter(|&&n| pair_type(self.geometry(n).kind))
            .all(|&n| {
                let (m1, m2) = (self.rigid_body(n, STATE_1_SLOT), self.rigid_body(n, STATE_2_SLOT));
                let q1 = (f1.point - m1.point).cross(f1.direction) / f1.direction.length();
                let q2 = (f2.point - m2.point).cross(f2.direction) / f2.direction.length();
                branch::jbe((q1 - q2).abs(), linear)
            })
    }

    /// `DCM2_rig::rigidly_connected(a1, a2, b1, b2, g2, manager)` (0x92e9b0): `true` if the body b has the same
    /// relation to the nonsymmetric body a in the states 1 and 2. L and A are the linear and the angular resolutions.
    /// O(1).
    ///
    /// 1. If b1 is not a point: the angle test. With ca = (a1.d · a2.d) / (|a2.d|·|a1.d|) and
    ///    cb = (b1.d · b2.d) / (|b1.d|·|b2.d|), |ca − cb| > A gives `false` (`ja`: a NaN does not stop).
    /// 2. The vectors v1 and v2: for a line b1, `sep_vec(b.p, b.d, a.p)` of each state. Else b.p − a.p.
    /// 3. ||v1| − |v2|| > L gives `false` (`jbe` continues, also for a NaN).
    /// 4. The result is |(v1 · a1.d) / |a1.d| − (v2 · a2.d) / |a2.d|| ≤ L (`setbe`: a NaN gives `true`).
    fn rigidly_connected(&self, a1: &RigidBody, a2: &RigidBody, b1: &RigidBody, b2: &RigidBody) -> bool {
        let r = &self.globals.resolutions;
        let points = |a1: &RigidBody, a2: &RigidBody| (b1.point - a1.point, b2.point - a2.point);
        let (v1, v2) = if b1.kind == BodyKind::Point {
            points(a1, a2)
        } else {
            let ca = a1.direction.dot(a2.direction) / (a2.direction.length() * a1.direction.length());
            let cb = b1.direction.dot(b2.direction) / (b1.direction.length() * b2.direction.length());
            if !branch::jbe((ca - cb).abs(), r.angular) {
                return false;
            }
            if b1.kind == BodyKind::Line {
                (
                    self.sep_vec(b1.point, b1.direction, a1.point),
                    self.sep_vec(b2.point, b2.direction, a2.point),
                )
            } else {
                points(a1, a2)
            }
        };
        if !branch::jbe((v1.length() - v2.length()).abs(), r.linear) {
            return false;
        }
        let p1 = v1.dot(a1.direction) / a1.direction.length();
        let p2 = v2.dot(a2.direction) / a2.direction.length();
        branch::jbe((p1 - p2).abs(), r.linear)
    }

    /// `DCM2_rig::sep_vec(p, d, q, g2, manager)` (0x92e430): the vector from q to its projection onto the line through
    /// p with the direction d. O(1).
    ///
    /// The original makes a temporary `DCM2_line(p, d)` (0x5c9c10) with identity transforms, and reads it in the
    /// present state with `DCM2_ln_projected_point` (0x5c2d40). The result is `projection − q`.
    fn sep_vec(&self, p: Vec2, d: Vec2, q: Vec2) -> Vec2 {
        let line = BondGeometry::new(GeometryKind::LINE, GeometryValue::Line { point: p, direction: d });
        ln_projected_point(q, &line, &self.bond_globals().view) - q
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::construct::identical::distance_to_line;
    use crate::system::nodes::FixedState;
    use crate::system::test_app::{Shape, TestApp};

    /// A system in the state 4 with the linear resolution 1e-8 and the size 1000.
    fn system() -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.globals.apply_state = ApplyState(4);
        s
    }

    /// Add a fixed node with a shape and its cached value. The transform slots are the identity.
    fn add(s: &mut System<TestApp>, app: usize, shape: Shape) -> Id<GNode> {
        let value = match shape {
            Shape::Point(p) => GeometryValue::Point { position: v(p) },
            Shape::Line(p, d) => GeometryValue::Line {
                point: v(p),
                direction: v(d),
            },
            Shape::Circle(c, radius) => GeometryValue::Circle { centre: v(c), radius },
            Shape::Ellipse(c, d, major_radius, minor_radius) => GeometryValue::Ellipse {
                centre: v(c),
                direction: v(d),
                major_radius,
                minor_radius,
            },
            Shape::Set(_) | Shape::Size(_) => unreachable!("the rig tests add no set and no size"),
        };
        s.app.shapes.insert(app, shape);
        let g = s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node");
        s.geometry_mut(g).cached = Some(value);
        s.g_nodes[g].fixed = FixedState::FIXED;
        g
    }

    /// Make a vector from an array of two coordinates.
    fn v(p: [f64; 2]) -> Vec2 {
        Vec2::new(p[0], p[1])
    }

    /// Move a node in the state 2: slot 2 gets a translation.
    fn move_in_state_2(s: &mut System<TestApp>, g: Id<GNode>, by: [f64; 2]) {
        s.geometry_mut(g).slots.slots[STATE_2_SLOT].set_translation(v(by));
    }

    /// The two fixed points of `k2_not_consistent`: (0, 0) and (3, 4).
    fn two_points() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
        let b = add(&mut s, 2, Shape::Point([3.0, 4.0]));
        (s, a, b)
    }

    #[test]
    fn the_two_fixed_points_of_k2_not_consistent_are_a_rigid_set() {
        let (mut s, a, b) = two_points();
        // The supports from the top: the last push first.
        assert!(s.rigid_set(&[b, a]));
        assert!(s.rigid_set(&[a, b]));
        // The original gives the final status 6 for this model.
        let check = s.consistency_check(b, a);
        assert_eq!(
            check,
            Consistency {
                consistent: true,
                identical: false,
                parallel: false
            }
        );
        assert!(s.rigid_symmetric_set(&[b, a], b, a));
    }

    #[test]
    fn an_empty_stack_and_one_node_are_a_rigid_set() {
        let (mut s, a, _) = two_points();
        assert!(s.rigid_set(&[]));
        assert!(s.rigid_set(&[a]));
    }

    #[test]
    fn two_points_that_move_apart_in_the_state_2_are_not_a_rigid_set() {
        let (mut s, a, b) = two_points();
        move_in_state_2(&mut s, b, [1.0, 0.0]);
        // The distance is 5 in the state 1 and the root of 32 in the state 2.
        assert!(s.consistency_check(b, a).consistent);
        assert!(!s.rigid_symmetric_set(&[b, a], b, a));
        assert!(!s.rigid_set(&[b, a]));
        // One translation of the two points keeps the set rigid.
        move_in_state_2(&mut s, a, [1.0, 0.0]);
        assert!(s.rigid_set(&[b, a]));
    }

    #[test]
    fn points_that_coincide_only_in_the_state_1_are_not_consistent() {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Point([1.0, 1.0]));
        let b = add(&mut s, 2, Shape::Point([1.0, 1.0]));
        let identical = s.consistency_check(a, b);
        assert!(identical.consistent && identical.identical && !identical.parallel);
        assert!(s.rigid_set(&[a, b]));
        move_in_state_2(&mut s, b, [0.5, 0.0]);
        assert!(!s.consistency_check(a, b).consistent);
        assert!(!s.rigid_set(&[a, b]));
    }

    #[test]
    fn a_circle_with_a_radius_change_is_not_internally_rigid() {
        let mut s = system();
        let c = add(&mut s, 1, Shape::Circle([0.0, 0.0], 2.0));
        let p = add(&mut s, 2, Shape::Point([5.0, 0.0]));
        assert!(s.circle_is_rigid(c));
        assert!(s.internally_rigid(c));
        assert!(s.rigid_set(&[c, p]));
        s.geometry_mut(c).slots.slots[STATE_2_SLOT].offset_1 = 0.5;
        assert!(!s.circle_is_rigid(c));
        assert!(!s.rigid_set(&[c, p]));
        // A NaN offset gives `false` (`setnbe`).
        s.geometry_mut(c).slots.slots[STATE_2_SLOT].offset_1 = f64::NAN;
        assert!(!s.circle_is_rigid(c));
    }

    #[test]
    fn a_node_that_is_not_a_geometry_is_not_internally_rigid() {
        let (mut s, a, b) = two_points();
        let star = s.geometry_mut(b);
        star.kind = GeometryKind::STAR_NODE;
        star.type_bit = GeometryKind::STAR_NODE.type_bit();
        assert!(!s.internally_rigid(b));
        assert!(!s.rigid_set(&[a, b]));
    }

    /// A point and an ellipse that move together are a rigid set. A translation of the point only is not, and a change
    /// of a radius of the ellipse makes the ellipse not internally rigid.
    #[test]
    fn a_point_and_an_ellipse_go_to_the_rigid_set_of_the_ellipse() {
        let mut s = system();
        let p = add(&mut s, 1, Shape::Point([4.0, 1.0]));
        let e = add(&mut s, 2, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 1.5));
        assert!(s.rigid_set(&[p, e]));
        move_in_state_2(&mut s, p, [1.0, 0.5]);
        move_in_state_2(&mut s, e, [1.0, 0.5]);
        assert!(s.rigid_set(&[p, e]));
        move_in_state_2(&mut s, p, [2.0, 0.5]);
        assert!(!s.rigid_set(&[p, e]));
        s.geometry_mut(e).slots.slots[STATE_2_SLOT].offset_1 = 0.5;
        assert!(!s.internally_rigid(e));
        assert!(!s.rigid_set(&[p, e]));
    }

    #[test]
    fn the_type_tables() {
        let symmetric: Vec<i32> = (0..28).filter(|&t| internal_symmetries(GeometryKind(t))).collect();
        assert_eq!(symmetric, [0, 1, 2, 12, 13]);
        let pairs: Vec<i32> = (-1..30).filter(|&t| pair_type(GeometryKind(t))).collect();
        assert_eq!(pairs, [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 18, 19, 20, 21]);
        assert_eq!(owner_task(GeometryKind::CONIC), "B.3");
        assert_eq!(owner_task(GeometryKind::SET), "B.5");
        assert_eq!(owner_task(GeometryKind::LINEAR_PATTERN), "B.4");
    }

    #[test]
    fn two_parallel_lines_at_one_distance_are_a_parallel_rigid_set() {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let b = add(&mut s, 2, Shape::Line([0.0, 2.0], [2.0, 0.0]));
        // A translation along the lines keeps the distance.
        move_in_state_2(&mut s, b, [7.0, 0.0]);
        let check = s.consistency_check(a, b);
        assert_eq!(
            check,
            Consistency {
                consistent: true,
                identical: false,
                parallel: true
            }
        );
        assert!(s.rigid_parallel_set(&[a, b]));
        assert!(s.rigid_set(&[a, b]));
        // A translation across the lines changes the distance.
        move_in_state_2(&mut s, b, [0.0, 1.0]);
        assert!(!s.rigid_parallel_set(&[a, b]));
        assert!(!s.rigid_set(&[a, b]));
    }

    #[test]
    fn identical_lines_go_to_the_next_pair() {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 1.0]));
        let b = add(&mut s, 2, Shape::Line([2.0, 2.0], [-3.0, -3.0]));
        let check = s.consistency_check(a, b);
        assert!(check.consistent && check.identical);
        assert!(s.rigid_set(&[a, b]));
        // Identical in the state 1, parallel but not identical in the state 2.
        move_in_state_2(&mut s, b, [1.0, -1.0]);
        let check = s.consistency_check(a, b);
        assert_eq!(
            check,
            Consistency {
                consistent: true,
                identical: false,
                parallel: true
            }
        );
        // Identical in the state 1, not parallel in the state 2.
        s.geometry_mut(b).slots.slots[STATE_2_SLOT].set_rotation(0.5);
        assert!(!s.consistency_check(a, b).consistent);
    }

    #[test]
    fn the_geometry_tests_of_one_view() {
        let mut s = system();
        let l1 = add(&mut s, 1, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let l2 = add(&mut s, 2, Shape::Line([5.0, 3.0], [-1.0, 0.0]));
        let p = add(&mut s, 3, Shape::Point([0.0, 0.0]));
        let c = add(&mut s, 4, Shape::Circle([0.0, 0.0], 1.0));
        let ctx = s.rig_view(ApplyState(1));
        let r = s.globals.resolutions;
        let g = |n| s.rig_geometry(n);
        assert!(geometries_parallel(&g(l1), &g(l2), r.angular, &ctx));
        assert!(!geometries_perpendicular(&g(l1), &g(l2), r.angular, &ctx));
        let l5 = add(&mut s, 5, Shape::Line([1.0, 1.0], [0.0, -1.0]));
        let (ctx, g) = (s.rig_view(ApplyState(1)), |n| s.rig_geometry(n));
        assert!(geometries_perpendicular(&g(l1), &g(l5), r.angular, &ctx));
        assert!(!geometries_parallel(&g(l5), &g(l2), r.angular, &ctx));
        assert_eq!(distance_to_line(Vec2::new(1.0, -4.0), &g(l1), &ctx), 4.0);
        assert!(!identical(&g(l1), &g(l2), r.linear, r.angular, &ctx));
        assert!(!identical(&g(l1), &g(p), r.linear, r.angular, &ctx));
        assert!(!identical(&g(p), &g(l1), r.linear, r.angular, &ctx));
        // Two copies of one line on different base points are identical.
        let l6 = add(&mut s, 6, Shape::Line([7.0, 0.0], [-2.0, 0.0]));
        let (ctx, g) = (s.rig_view(ApplyState(1)), |n| s.rig_geometry(n));
        assert!(identical(&g(l1), &g(l6), r.linear, r.angular, &ctx));
        assert!(geometries_concentric(&g(p), &g(c), r.linear, &ctx));
        assert!(!geometries_concentric(&g(p), &g(l2), r.linear, &ctx));
    }

    #[test]
    fn the_rigid_body_of_a_line_turns_its_unit_direction() {
        let mut s = system();
        let l = add(&mut s, 1, Shape::Line([1.0, 0.0], [0.0, 2.0]));
        let c = add(&mut s, 2, Shape::Circle([3.0, 4.0], 1.0));
        s.geometry_mut(l).slots.slots[STATE_2_SLOT].set_rotation(core::f64::consts::FRAC_PI_2);
        let body = s.rigid_body(l, STATE_1_SLOT);
        assert_eq!(body.kind, BodyKind::Line);
        assert_eq!((body.point, body.direction), (Vec2::new(1.0, 0.0), Vec2::new(0.0, 1.0)));
        let t = s.geometry(l).slots.slots[STATE_2_SLOT];
        let body = s.rigid_body(l, STATE_2_SLOT);
        assert_eq!(body.direction, Vec2::new(t.s, t.c));
        assert_eq!(
            body.point,
            t.apply_with_tolerance(Vec2::new(1.0, 0.0), s.globals.resolutions.relative)
        );
        let circle = s.rigid_body(c, STATE_2_SLOT);
        assert_eq!(
            (circle.kind, circle.point, circle.direction),
            (BodyKind::Point, Vec2::new(3.0, 4.0), Vec2::ZERO)
        );
    }

    #[test]
    fn the_symmetric_connection_of_each_pair_of_kinds() {
        let body = |p: [f64; 2], d: [f64; 2], kind| RigidBody {
            point: v(p),
            direction: v(d),
            kind,
        };
        let point = |p| body(p, [0.0, 0.0], BodyKind::Point);
        let line = |p, d| body(p, d, BodyKind::Line);
        let tol = 1.0e-8;
        // Two points: the distances 5 and 5.
        assert!(rigidly_symmetric_connected(
            &point([0.0, 0.0]),
            &point([1.0, 1.0]),
            &point([3.0, 4.0]),
            &point([4.0, 5.0]),
            tol
        ));
        // A line and a point: the signed distances 2 and −2.
        let (l1, l2) = (line([0.0, 0.0], [1.0, 0.0]), line([0.0, 0.0], [1.0, 0.0]));
        assert!(!rigidly_symmetric_connected(
            &l1,
            &l2,
            &point([0.0, 2.0]),
            &point([0.0, -2.0]),
            tol
        ));
        assert!(rigidly_symmetric_connected(
            &l1,
            &l2,
            &point([0.0, 2.0]),
            &point([9.0, 2.0]),
            tol
        ));
        assert!(!rigidly_symmetric_connected(
            &point([0.0, 2.0]),
            &point([0.0, -2.0]),
            &l1,
            &l2,
            tol
        ));
        // Two lines: the scalar products of the directions.
        let turned = line([0.0, 0.0], [0.0, 1.0]);
        assert!(rigidly_symmetric_connected(&l1, &turned, &turned, &l1, tol));
        assert!(!rigidly_symmetric_connected(&l1, &l1, &turned, &l1, tol));
        // A NaN gives `true` (`setbe`).
        assert!(rigidly_symmetric_connected(
            &point([f64::NAN, 0.0]),
            &point([0.0, 0.0]),
            &point([1.0, 0.0]),
            &point([1.0, 0.0]),
            tol
        ));
    }

    #[test]
    fn the_nonsymmetric_body_of_each_pair_of_kinds() {
        let body = |p: [f64; 2], d: [f64; 2], kind| RigidBody {
            point: v(p),
            direction: v(d),
            kind,
        };
        let point = |p| body(p, [0.0, 0.0], BodyKind::Point);
        let line = |p, d| body(p, d, BodyKind::Line);
        // Two lines: their intersection and the direction of the first line.
        let n = form_nonsymmetric_body(&line([0.0, 1.0], [1.0, 0.0]), &line([3.0, 5.0], [0.0, 1.0]));
        assert_eq!(
            (n.point, n.direction, n.kind),
            (Vec2::new(3.0, 1.0), Vec2::new(1.0, 0.0), BodyKind::Nonsymmetric)
        );
        let n = form_nonsymmetric_body(&point([1.0, 2.0]), &point([4.0, 6.0]));
        assert_eq!((n.point, n.direction), (Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0)));
        let n = form_nonsymmetric_body(&line([0.0, 0.0], [0.0, 1.0]), &point([4.0, 6.0]));
        assert_eq!((n.point, n.direction), (Vec2::new(4.0, 6.0), Vec2::new(0.0, 1.0)));
        let n = form_nonsymmetric_body(&point([1.0, 2.0]), &line([0.0, 0.0], [0.0, 1.0]));
        assert_eq!((n.point, n.direction), (Vec2::new(1.0, 2.0), Vec2::new(0.0, 1.0)));
    }

    #[test]
    fn the_body_of_the_supports_of_a_parametric_comes_from_the_last_and_the_first_different_support() {
        let mut s = system();
        assert_eq!(s.rigid_body_parametric_supports(&[], STATE_1_SLOT), None);
        let a = add(&mut s, 1, Shape::Point([1.0, 2.0]));
        let b = add(&mut s, 2, Shape::Point([1.0, 2.0]));
        let c = add(&mut s, 3, Shape::Point([4.0, 6.0]));
        // Two identical points give no body.
        assert_eq!(s.rigid_body_parametric_supports(&[a, b], STATE_1_SLOT), None);
        // The last support z is b. The first support from the top that is not the same as z is c.
        let body = s
            .rigid_body_parametric_supports(&[a, c, b], STATE_1_SLOT)
            .expect("c is different from b");
        assert_eq!(
            (body.point, body.direction, body.kind),
            (Vec2::new(1.0, 2.0), Vec2::new(3.0, 4.0), BodyKind::Nonsymmetric)
        );
        // Two parallel lines are the same. A point on one of them is different.
        let l = add(&mut s, 4, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        let m = add(&mut s, 5, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        assert_eq!(s.rigid_body_parametric_supports(&[l, m], STATE_1_SLOT), None);
        let body = s
            .rigid_body_parametric_supports(&[l, a, m], STATE_1_SLOT)
            .expect("the point is different from the line");
        assert_eq!((body.point, body.direction), (Vec2::new(1.0, 2.0), Vec2::new(1.0, 0.0)));
    }

    #[test]
    fn a_third_point_must_keep_its_place_in_the_rigid_set() {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
        let b = add(&mut s, 2, Shape::Point([4.0, 0.0]));
        let c = add(&mut s, 3, Shape::Point([1.0, 3.0]));
        assert!(s.rigid_set(&[a, b, c]));
        // A translation of c changes its distance from a.
        move_in_state_2(&mut s, c, [1.0, 0.0]);
        assert!(!s.rigid_set(&[a, b, c]));
        // The mirror image of c across the line a b keeps the distance and the projection. The test does not see the
        // side, thus the result is `true`.
        move_in_state_2(&mut s, c, [0.0, -6.0]);
        assert!(s.rigid_set(&[a, b, c]));
        // One rotation of the three points keeps the set rigid.
        for g in [a, b, c] {
            s.geometry_mut(g).slots.slots[STATE_2_SLOT].set_rotation(0.3);
        }
        assert!(s.rigid_set(&[a, b, c]));
    }

    #[test]
    fn a_line_must_keep_its_place_relative_to_two_points() {
        let mut s = system();
        let a = add(&mut s, 1, Shape::Point([0.0, 0.0]));
        let b = add(&mut s, 2, Shape::Point([4.0, 0.0]));
        let l = add(&mut s, 3, Shape::Line([0.0, 2.0], [1.0, 1.0]));
        let (a1, a2) = (s.rigid_body(a, STATE_1_SLOT), s.rigid_body(a, STATE_2_SLOT));
        let (b1, b2) = (s.rigid_body(b, STATE_1_SLOT), s.rigid_body(b, STATE_2_SLOT));
        let (n1, n2) = (form_nonsymmetric_body(&a1, &b1), form_nonsymmetric_body(&a2, &b2));
        let (m1, m2) = (s.rigid_body(l, STATE_1_SLOT), s.rigid_body(l, STATE_2_SLOT));
        assert!(s.rigidly_connected(&n1, &n2, &m1, &m2));
        assert!(s.rigid_set(&[a, b, l]));
        // A translation of the line along itself keeps the set rigid. A translation across it does not.
        move_in_state_2(&mut s, l, [3.0, 3.0]);
        assert!(s.rigid_set(&[a, b, l]));
        move_in_state_2(&mut s, l, [0.0, 1.0]);
        assert!(!s.rigid_set(&[a, b, l]));
        // A turn of the line fails the angle test.
        s.geometry_mut(l).slots.slots[STATE_2_SLOT].set_rotation(0.2);
        let m2 = s.rigid_body(l, STATE_2_SLOT);
        assert!(!s.rigidly_connected(&n1, &n2, &m1, &m2));
    }

    #[test]
    fn the_separation_vector_goes_from_the_point_to_the_line() {
        let s = system();
        let sep = s.sep_vec(Vec2::new(0.0, 1.0), Vec2::new(2.0, 0.0), Vec2::new(5.0, 4.0));
        assert_eq!(sep, Vec2::new(0.0, -3.0));
        let line = BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: Vec2::new(0.0, 1.0),
                direction: Vec2::new(2.0, 0.0),
            },
        );
        assert_eq!(
            ln_projected_point(Vec2::new(5.0, 4.0), &line, &s.bond_globals().view),
            Vec2::new(5.0, 1.0)
        );
    }
}
