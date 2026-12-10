//! The profile `pgm` of the generator (task C.1lp): dense sessions of the PGM interface of the original.
//!
//! A session has these parts:
//!
//! 1. Two to six loop islands, each at its own place: a polygon of three to six lines, a rounded rectangle of lines and
//!    arcs, a full circle, a full ellipse, a rigid spline with a line, or two rectangles that share an edge. Each
//!    island has the constraints of its connections (coincidences and tangents) and one constraint regime: free, one
//!    fixed edge, or one degree of freedom (a rectangle with a fixed base and height, or a circle on a fixed center).
//!    Some sessions also have an extra island: a free circle with a radius (an r node) and a distance with a p node.
//! 2. The step `pgm_setup` after the adds: an active PGM in about a third of the sessions. An inactive PGM has no
//!    partitioning, because the original crashes in a partitioned solve with an inactive PGM.
//! 3. The loop dimensions: for each loop one area or one length, with the target `measure × [0.6, 1.5]`, and an
//!    optional centroid point. A loop with one degree of freedom gets one value dimension only. The adds are the slots
//!    13, 14, and 15, and the slot 18 (`update_loop_d_gnodes`) gives the edges with random senses, the closed flag,
//!    and the two other flags. A session with a spline in a loop calls slot 51 (`cache_geometry_positions`) before the
//!    first solve.
//! 4. Twenty-five to forty-five actions: solves of `dimension_system` and solves of the PGM style (slots 41, 70, and
//!    43), new loop values with slot 116 and a solve, undos, a drag and a move of `dimension_system` and of the PGM,
//!    sweeps of the queries of d nodes and g nodes, bonds, help parameters on the splines of the loops, nodes through
//!    the slots 8 thru 38, erases and adds of loops again, the journal and the debug transmit of the interface, and the
//!    slots with no argument.
//!
//! The generator does not make the calls that crash the original (research task R.1): `get_d_of_g` on an edge
//! geometry of a loop or before the first solve, a help parameter on a line or an arc of a loop,
//! `remove_application_bond` on a loop d node, and two value dimensions on a loop with one degree of freedom. The
//! profile has its own stream of random numbers (the seed with a salt of its own), thus no other profile changes.

use std::f64::consts::{PI, TAU};

use super::*;
use crate::scenario::{Drag, EdgeSpec, LoopKind, LoopSpec};

/// The value that changes the seed into the seed of the session.
const SALT: u64 = 0x9a7e_10c0_5e55_0004;

/// The `DCM2_evaluate_type` values of the solves of the PGM style.
const EVALUATE_TYPES: [i32; 6] = [1, 2, 3, 4, 5, 6];

/// The `DCM2_evaluate_type` values of a solve of the PGM style with no drag and no move. The end of a solve of the
/// type 6 (`on_pgm_compute_end`, 0x817b80) cleans the cache of a move, which only a move makes.
const SOLVE_TYPES: [i32; 3] = [1, 2, 3];

/// The undo modes.
const UNDO_MODES: [&str; 2] = ["DCM_UNDO_TO_PREVIOUS", "DCM_UNDO_TO_INITIAL"];

/// The slots with no argument that a sweep can call.
const PLAIN_SLOTS: [usize; 48] = [
    3, 4, 5, 39, 40, 45, 49, 58, 59, 63, 64, 65, 67, 68, 69, 75, 76, 77, 81, 82, 83, 84, 85, 86, 87, 88, 89, 90, 100,
    101, 103, 105, 109, 110, 112, 114, 118, 151, 152, 197, 214, 215, 216, 217, 219, 220, 221, 224,
];

/// The slots with one `DCM2_evaluate_type` that a sweep can call.
const TYPE_SLOTS: [usize; 7] = [44, 46, 47, 48, 50, 52, 223];

/// The slots with one or two `bool` values that a sweep can call: the slot and the number of values.
const BOOL_SLOTS: [(usize, usize); 6] = [(42, 1), (66, 1), (78, 2), (79, 2), (96, 1), (120, 2)];

/// The kind of a loop island.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Shape2 {
    /// A polygon of three to six lines
    Polygon,
    /// A rectangle with rounded corners: four lines and four arcs
    Rounded,
    /// A full circle
    Circle,
    /// A full ellipse
    Ellipse,
    /// A rigid spline and a line between its ends
    Spline,
    /// Two rectangles that share an edge
    Shared,
}

/// One loop of the session, before its loop dimensions.
#[derive(Clone, Debug)]
struct Outline {
    /// The edges (curve, start, end, sense)
    edges: Vec<(u32, Option<u32>, Option<u32>, bool)>,
    /// The area of the loop with its senses as drawn
    area: f64,
    /// The length of the loop
    length: f64,
    /// A point inside the loop
    inside: Vec2,
    /// The loop has one degree of freedom
    one_dof: bool,
}

/// One loop dimension of the session.
#[derive(Clone, Debug)]
struct LoopDim {
    /// The id of the loop dimension
    id: u32,
    /// The kind
    kind: LoopKind,
    /// The value
    value: f64,
    /// The value of the measure of the drawn loop
    measure: f64,
}

/// The state of the generator of one session of the profile.
struct Pgm {
    /// The state of the API generator: the scenario, the nodes, and the random numbers
    api: Api,
    /// The loop dimensions
    loops: Vec<LoopDim>,
    /// The loop dimensions in the system
    live_loops: BTreeSet<u32>,
    /// The curves and the points of the edges of the loops: no `get_d_of_g` and no help parameter on them
    edges: BTreeSet<u32>,
    /// The points that a drag or a move can move
    free_points: Vec<u32>,
    /// The points of the centroids
    centroids: BTreeSet<u32>,
    /// The ordinary d nodes of the islands, for the bonds and the queries
    plain_d: Vec<u32>,
    /// The coincidences of a spline and a point, with the spline, for the help parameters
    spline_helps: Vec<(u32, u32)>,
    /// The g nodes of each type, for the queries: points, lines, circles, ellipses, and splines
    by_type: [Vec<u32>; 5],
    /// The session has a solve after the loops
    solved: bool,
    /// The PGM is active
    active: bool,
    /// The r node of the extra island
    r_node: Option<u32>,
    /// The p node of the extra island
    p_node: Option<u32>,
    /// The blends of the rounded rectangles: a line, its arc, and the next line
    blends: Vec<[u32; 3]>,
    /// The g nodes and d nodes that the slots 27 and 8 added
    itf_nodes: Vec<(u32, char)>,
}

/// Return the area (with sign) and the length of a closed polygon. O(n) in the points.
fn polygon(points: &[Vec2]) -> (f64, f64) {
    let n = points.len();
    let mut area = 0.0;
    let mut length = 0.0;
    for index in 0..n {
        let (a, b) = (points[index], points[(index + 1) % n]);
        area += cross(a, b);
        length += distance(a, b);
    }
    (area / 2.0, length)
}

/// Return the points of a cubic Bezier curve at `count + 1` parameters. O(n) in the count.
fn bezier(control: [Vec2; 4], count: usize) -> Vec<Vec2> {
    (0..=count)
        .map(|index| {
            let t = index as f64 / count as f64;
            let u = 1.0 - t;
            let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            let mut p = [0.0, 0.0];
            for (weight, c) in w.iter().zip(control) {
                p = add(p, scale(c, *weight));
            }
            p
        })
        .collect()
}

/// Return a step `pgm`.
fn slot(slot: usize, args: Vec<Arg>) -> Step {
    Step::Pgm { slot, args }
}

/// The argument of a C++ `bool`.
fn flag(value: bool) -> Arg {
    Arg::Int(i32::from(value))
}

/// Push a step `pgm` of the slot with the arguments. The arguments come first, because they can use the random
/// numbers of the generator.
macro_rules! pgm {
    ($generator:ident, $slot:expr, $args:expr $(,)?) => {{
        let args = $args;
        $generator.pgm($slot, args);
    }};
}

impl Pgm {
    /// Push a step `pgm`.
    fn pgm(&mut self, index: usize, args: Vec<Arg>) {
        self.api.push(slot(index, args));
    }

    /// Return a random `bool` with the probability `p` of `true`.
    fn chance(&mut self, p: f64) -> bool {
        self.api.rng.chance(p)
    }

    /// Add a point at the offset `p` of the island, with no step. Return its id.
    fn point(&mut self, p: Vec2) -> u32 {
        let at = self.api.at(p[0], p[1]);
        let id = self.api.geometry(Shape::Point([snap(at[0], 1e-3), snap(at[1], 1e-3)]));
        self.by_type[0].push(id);
        id
    }

    /// Add a line through the offset `p` with the direction of `d`, with no step. Return its id.
    fn line(&mut self, p: Vec2, d: Vec2) -> u32 {
        let at = self.api.at(p[0], p[1]);
        let length = norm(d);
        let id = self.api.geometry(Shape::Line {
            point: [snap(at[0], 1e-3), snap(at[1], 1e-3)],
            direction: [d[0] / length, d[1] / length],
        });
        self.by_type[1].push(id);
        id
    }

    /// Add a circle with the center at the offset `c`, with no step. Return its id.
    fn circle(&mut self, c: Vec2, radius: f64) -> u32 {
        let at = self.api.at(c[0], c[1]);
        let id = self.api.geometry(Shape::Circle {
            center: [snap(at[0], 1e-3), snap(at[1], 1e-3)],
            radius: snap(radius, 1e-3),
        });
        self.by_type[2].push(id);
        id
    }

    /// Add a dimension of the type `kind` to the scenario, with no step. Return its id.
    fn dim(&mut self, kind: &str, value: f64, geometry: Vec<u32>) -> u32 {
        let id = self.api.dimension(kind, value, geometry);
        self.plain_d.push(id);
        id
    }

    /// Add a polygon island of three to six lines. The line of each edge goes from its start to its end.
    fn polygon_island(&mut self, regime: usize) -> Vec<Outline> {
        let n = self.api.rng.between(3, 6);
        let radius = self.api.value(2.0, 5.0, 0.1);
        let turn = self.api.rng.range(0.0, TAU);
        let corners: Vec<Vec2> = (0..n)
            .map(|index| {
                let angle = turn + TAU * index as f64 / n as f64 + self.api.rng.range(-0.25, 0.25);
                let r = radius * self.api.rng.range(0.8, 1.15);
                [snap(r * maths::cos(angle), 1e-3), snap(r * maths::sin(angle), 1e-3)]
            })
            .collect();
        let points: Vec<u32> = corners.iter().map(|c| self.point(*c)).collect();
        let lines: Vec<u32> = (0..n)
            .map(|index| self.line(corners[index], sub(corners[(index + 1) % n], corners[index])))
            .collect();
        for index in 0..n {
            self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], points[index]]);
            self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], points[(index + 1) % n]]);
        }
        let mut ids = points.clone();
        ids.extend(&lines);
        self.add_island(&ids);
        if regime >= 1 {
            self.api.fix_all(&[points[0], lines[0]]);
        }
        self.free_points.extend(&points[1..]);
        let (area, length) = polygon(&corners);
        let edges = (0..n)
            .map(|index| (lines[index], Some(points[index]), Some(points[(index + 1) % n]), true))
            .collect();
        vec![Outline {
            edges,
            area,
            length,
            inside: [0.0, 0.0],
            one_dof: false,
        }]
    }

    /// Add a rectangle island with rounded corners, or a rectangle of lines with one degree of freedom for the regime
    /// 2: a fixed base, a fixed start point, three perpendiculars, and a fixed height.
    fn rounded_island(&mut self, regime: usize) -> Vec<Outline> {
        let a = self.api.value(2.0, 4.0, 0.1);
        let b = self.api.value(1.2, 3.0, 0.1);
        if regime == 2 {
            let corners = [[-a, -b], [a, -b], [a, b], [-a, b]];
            let points: Vec<u32> = corners.iter().map(|c| self.point(*c)).collect();
            let lines: Vec<u32> = (0..4)
                .map(|i| self.line(corners[i], sub(corners[(i + 1) % 4], corners[i])))
                .collect();
            for index in 0..4 {
                self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], points[index]]);
                self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], points[(index + 1) % 4]]);
            }
            for index in 0..3 {
                self.dim("DCM_PERPENDICULAR", 0.0, vec![lines[index], lines[index + 1]]);
            }
            self.dim("DCM_DISTANCE", 2.0 * b, vec![points[0], points[3]]);
            let mut ids = points.clone();
            ids.extend(&lines);
            self.add_island(&ids);
            self.api.fix_all(&[points[0], lines[0]]);
            self.free_points.extend(&points[1..]);
            let (area, length) = polygon(&corners);
            let edges = (0..4)
                .map(|i| (lines[i], Some(points[i]), Some(points[(i + 1) % 4]), true))
                .collect();
            return vec![Outline {
                edges,
                area,
                length,
                inside: [0.0, 0.0],
                one_dof: true,
            }];
        }
        let r = snap(self.api.rng.range(0.3, 0.45) * a.min(b), 1e-3);
        let corners = [
            [-a + r, -b],
            [a - r, -b],
            [a, -b + r],
            [a, b - r],
            [a - r, b],
            [-a + r, b],
            [-a, b - r],
            [-a, -b + r],
        ];
        let points: Vec<u32> = corners.iter().map(|c| self.point(*c)).collect();
        let centers = [[a - r, -b + r], [a - r, b - r], [-a + r, b - r], [-a + r, -b + r]];
        let mut curves = Vec::new();
        for side in 0..4 {
            let (start, end) = (corners[2 * side], corners[2 * side + 1]);
            curves.push(self.line(start, sub(end, start)));
            curves.push(self.circle(centers[side], r));
        }
        self.blends.push([curves[0], curves[1], curves[2]]);
        for index in 0..8 {
            let curve = curves[index];
            self.dim("DCM_COINCIDENT", 0.0, vec![curve, points[index]]);
            self.dim("DCM_COINCIDENT", 0.0, vec![curve, points[(index + 1) % 8]]);
            if index % 2 == 0 {
                self.dim("DCM_TANGENT", 0.0, vec![curve, curves[index + 1]]);
                let before = curves[(index + 7) % 8];
                self.dim("DCM_TANGENT", 0.0, vec![curve, before]);
            }
        }
        let mut ids = points.clone();
        ids.extend(&curves);
        self.add_island(&ids);
        if regime == 1 {
            self.api.fix_all(&[points[0], curves[0]]);
        }
        self.free_points.extend(&points[1..]);
        let area = 4.0 * a * b - (4.0 - PI) * r * r;
        let length = 4.0 * (a - r) + 4.0 * (b - r) + TAU * r;
        let edges = (0..8)
            .map(|index| (curves[index], Some(points[index]), Some(points[(index + 1) % 8]), true))
            .collect();
        vec![Outline {
            edges,
            area,
            length,
            inside: [0.0, 0.0],
            one_dof: false,
        }]
    }

    /// Add a full circle island: free, or on a fixed center point (one degree of freedom).
    fn circle_island(&mut self, regime: usize) -> Vec<Outline> {
        let radius = self.api.value(1.0, 3.0, 0.05);
        let circle = self.circle([0.0, 0.0], radius);
        let mut ids = vec![circle];
        let one_dof = regime >= 1;
        if one_dof {
            let center = self.point([0.0, 0.0]);
            self.dim("DCM_CONCENTRIC", 0.0, vec![circle, center]);
            ids.insert(0, center);
            self.add_island(&ids);
            self.api.fix_all(&[center]);
        } else {
            self.add_island(&ids);
        }
        let sense = self.chance(0.8);
        vec![Outline {
            edges: vec![(circle, None, None, sense)],
            area: PI * radius * radius,
            length: TAU * radius,
            inside: [0.0, 0.0],
            one_dof,
        }]
    }

    /// Add a full ellipse island: free, or on a fixed center point.
    fn ellipse_island(&mut self, regime: usize) -> Vec<Outline> {
        let major = self.api.value(1.5, 3.5, 0.05);
        let minor = snap(major * self.api.rng.range(0.4, 0.85), 1e-3);
        let u = unit_at(self.api.rng.range(0.0, 180.0));
        let at = self.api.at(0.0, 0.0);
        let ellipse = self.api.geometry(Shape::Ellipse {
            center: [snap(at[0], 1e-3), snap(at[1], 1e-3)],
            direction: u,
            major_radius: major,
            minor_radius: minor,
        });
        self.by_type[3].push(ellipse);
        let mut ids = vec![ellipse];
        if regime >= 1 {
            let center = self.point([0.0, 0.0]);
            self.dim("DCM_CONCENTRIC", 0.0, vec![ellipse, center]);
            ids.insert(0, center);
            self.add_island(&ids);
            self.api.fix_all(&[center]);
        } else {
            self.add_island(&ids);
        }
        let ratio = (major - minor) / (major + minor);
        let h = ratio * ratio;
        let length = PI * (major + minor) * (1.0 + 3.0 * h / (10.0 + maths::sqrt(4.0 - 3.0 * h)));
        let sense = self.chance(0.8);
        vec![Outline {
            edges: vec![(ellipse, None, None, sense)],
            area: PI * major * minor,
            length,
            inside: [0.0, 0.0],
            one_dof: false,
        }]
    }

    /// Add a loop of a line and a rigid spline between two points. The spline goes from the end of the line to its
    /// start. The rigid spline gives the loop one degree of freedom at most.
    fn spline_island(&mut self, regime: usize) -> Vec<Outline> {
        let w = self.api.value(2.0, 4.0, 0.1);
        let h = self.api.value(1.0, 2.5, 0.1);
        let a = [-w / 2.0, 0.0];
        let b = [w / 2.0, 0.0];
        let pa = self.point(a);
        let pb = self.point(b);
        let line = self.line(a, sub(b, a));
        let control = [b, [b[0] - 0.2 * w, h], [a[0] + 0.2 * w, h], a];
        let absolute: Vec<[f64; 2]> = control
            .iter()
            .map(|c| {
                let at = self.api.at(c[0], c[1]);
                [snap(at[0], 1e-3), snap(at[1], 1e-3)]
            })
            .collect();
        let spline = self.api.geometry(Shape::Spline(SplineSpec {
            rigidity: name("DCM_BS_RIGIDITY_RIGID"),
            periodic: false,
            dependence: None,
            parameterisation: None,
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            control_points: absolute,
            control_nodes: Vec::new(),
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        }));
        self.by_type[4].push(spline);
        self.dim("DCM_COINCIDENT", 0.0, vec![line, pa]);
        self.dim("DCM_COINCIDENT", 0.0, vec![line, pb]);
        let help_b = self.dim("DCM_COINCIDENT", 0.0, vec![spline, pb]);
        let help_a = self.dim("DCM_COINCIDENT", 0.0, vec![spline, pa]);
        self.api.dimension_mut(help_b).help_parameters.insert(spline, 0.0);
        self.api.dimension_mut(help_a).help_parameters.insert(spline, 1.0);
        self.spline_helps.push((help_b, spline));
        self.spline_helps.push((help_a, spline));
        self.add_island(&[pa, pb, line, spline]);
        if regime >= 1 {
            self.api.fix_all(&[pa, line]);
        }
        let mut outline = bezier(control, 48);
        outline.pop();
        let (area, length) = polygon(&[vec![a], outline].concat());
        vec![Outline {
            edges: vec![(line, Some(pa), Some(pb), true), (spline, Some(pb), Some(pa), true)],
            area,
            length,
            inside: [0.0, h / 3.0],
            one_dof: true,
        }]
    }

    /// Add two rectangles that share their middle edge: the left loop goes up the middle line, and the right loop goes
    /// down it with the opposite sense.
    fn shared_island(&mut self, regime: usize) -> Vec<Outline> {
        let w = self.api.value(1.5, 3.0, 0.1);
        let h = self.api.value(1.5, 3.0, 0.1);
        let grid = [[-w, 0.0], [0.0, 0.0], [w, 0.0], [w, h], [0.0, h], [-w, h]];
        let p: Vec<u32> = grid.iter().map(|c| self.point(*c)).collect();
        let segments = [(0, 1), (1, 2), (2, 3), (3, 4), (4, 5), (5, 0), (1, 4)];
        let lines: Vec<u32> = segments
            .iter()
            .map(|&(s, e)| self.line(grid[s], sub(grid[e], grid[s])))
            .collect();
        for (index, &(s, e)) in segments.iter().enumerate() {
            self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], p[s]]);
            self.dim("DCM_COINCIDENT", 0.0, vec![lines[index], p[e]]);
        }
        let mut ids = p.clone();
        ids.extend(&lines);
        self.add_island(&ids);
        if regime >= 1 {
            self.api.fix_all(&[p[0], lines[0]]);
        }
        self.free_points.extend(&p[1..]);
        let left = vec![
            (lines[0], Some(p[0]), Some(p[1]), true),
            (lines[6], Some(p[1]), Some(p[4]), true),
            (lines[4], Some(p[4]), Some(p[5]), true),
            (lines[5], Some(p[5]), Some(p[0]), true),
        ];
        let right = vec![
            (lines[1], Some(p[1]), Some(p[2]), true),
            (lines[2], Some(p[2]), Some(p[3]), true),
            (lines[3], Some(p[3]), Some(p[4]), true),
            (lines[6], Some(p[4]), Some(p[1]), false),
        ];
        let square = w * h;
        let perimeter = 2.0 * (w + h);
        vec![
            Outline {
                edges: left,
                area: square,
                length: perimeter,
                inside: [-w / 2.0, h / 2.0],
                one_dof: false,
            },
            Outline {
                edges: right,
                area: square,
                length: perimeter,
                inside: [w / 2.0, h / 2.0],
                one_dof: false,
            },
        ]
    }

    /// Add the steps that add the nodes of an island: the geometries, then the dimensions on them.
    fn add_island(&mut self, geometry: &[u32]) {
        self.api.add_all(geometry);
        let dims: Vec<u32> = self
            .api
            .scenario
            .dimensions
            .iter()
            .filter(|d| d.geometry.iter().all(|g| geometry.contains(g)) && !self.api.live.contains(&d.id))
            .map(|d| d.id)
            .collect();
        self.api.add_all(&dims);
    }

    /// The extra island: a free circle with a radius (an r node), and a point, a line, and their distance with a p node
    /// on the line.
    fn extra_island(&mut self) {
        self.api.next_island();
        let circle = self.circle([0.0, 0.0], 1.5);
        let radius = self.api.dimension("DCM_RADIUS", 1.5, vec![circle]);
        let at = self.api.at(5.0, 0.0);
        let ellipse = self.api.geometry(Shape::Ellipse {
            center: [snap(at[0], 1e-3), snap(at[1], 1e-3)],
            direction: [1.0, 0.0],
            major_radius: 3.0,
            minor_radius: 2.0,
        });
        let on = self.point([7.9, 0.6]);
        let coincident = self.dim("DCM_COINCIDENT", 0.0, vec![on, ellipse]);
        self.api.dimension_mut(coincident).help_parameters.insert(ellipse, 0.2);
        let point = self.point([9.5, 0.6]);
        let distance = self.dim("DCM_DISTANCE", 1.5, vec![point, on]);
        self.api
            .add_all(&[circle, ellipse, on, point, radius, coincident, distance]);
        self.api.fix_all(&[ellipse]);
        // The original makes a p node of a dimension with a help parameter on a fixed curve, as in the parameters
        // island of the API profile.
        let parameter = self.api.parameter(coincident, Some(ellipse), None);
        self.api.add_all(&[parameter]);
        self.free_points.push(point);
        self.r_node = Some(radius);
        self.p_node = Some(parameter);
    }

    /// Add the loop dimensions of the outlines to the scenario, with no step: one area or one length, and a centroid
    /// on a new point for some loops with more than one degree of freedom.
    fn loop_dims(&mut self, outline: &Outline) -> Vec<(u32, Option<u32>)> {
        let mut edges = Vec::with_capacity(outline.edges.len());
        let flip = self.chance(0.3);
        for &(curve, start, end, sense) in &outline.edges {
            let coedge = self.api.id();
            let mut sense = sense != flip;
            if self.chance(0.08) {
                sense = !sense;
            }
            edges.push(EdgeSpec {
                curve,
                start,
                end,
                sense,
                coedge,
            });
            self.edges.insert(curve);
            self.edges.extend(start);
            self.edges.extend(end);
        }
        let mut added = Vec::new();
        let area = self.chance(0.6);
        let (kind, measure) = if area {
            (LoopKind::Area, outline.area.abs())
        } else {
            (LoopKind::Length, outline.length)
        };
        let value = snap(measure * self.api.rng.range(0.6, 1.5), 1e-3);
        let id = self.new_loop(kind, value, measure, None, edges.clone());
        added.push((id, None));
        if !outline.one_dof && self.chance(0.4) {
            let point = self.point(outline.inside);
            self.api.add_all(&[point]);
            self.centroids.insert(point);
            let id = self.new_loop(LoopKind::Centroid, 0.0, 0.0, Some(point), edges);
            added.push((id, Some(point)));
        }
        added
    }

    /// Add one loop dimension to the scenario, with no step. Return its id.
    fn new_loop(
        &mut self,
        kind: LoopKind,
        value: f64,
        measure: f64,
        centroid: Option<u32>,
        edges: Vec<EdgeSpec>,
    ) -> u32 {
        let id = self.api.id();
        self.api.scenario.loops.push(LoopSpec {
            id,
            kind,
            value,
            centroid,
            edges,
        });
        self.loops.push(LoopDim {
            id,
            kind,
            value,
            measure,
        });
        id
    }

    /// The steps that add a loop dimension and give its edges: slot 13, 14, or 15, then slot 18.
    fn add_loop(&mut self, id: u32) {
        let Some(spec) = self.api.scenario.loops.iter().find(|spec| spec.id == id).cloned() else {
            return;
        };
        match (spec.kind, spec.centroid) {
            (LoopKind::Length, _) => pgm!(self, 13, vec![Arg::App(id)]),
            (LoopKind::Area, _) => pgm!(self, 14, vec![Arg::App(id)]),
            (LoopKind::Centroid, Some(point)) => pgm!(self, 15, vec![Arg::App(id), Arg::Node(point)]),
            (LoopKind::Centroid, None) => return,
        }
        // A loop that is not closed crashes the original in the next solve
        // (`DCM2_pgm_loop_hub_g_node::anisotropically_resolvable`), thus each loop is closed.
        let closed = true;
        let (b2, b3) = (self.chance(0.25), self.chance(0.25));
        // The id 0 is a null entry: an edge with no end points.
        let starts: Vec<u32> = spec.edges.iter().map(|e| e.start.unwrap_or(0)).collect();
        let ends: Vec<u32> = spec.edges.iter().map(|e| e.end.unwrap_or(0)).collect();
        let args = vec![
            Arg::Node(id),
            flag(closed),
            flag(b2),
            flag(b3),
            Arg::Bools(spec.edges.iter().map(|e| e.sense).collect()),
            Arg::Nodes(starts),
            Arg::Nodes(ends),
            Arg::Nodes(spec.edges.iter().map(|e| e.curve).collect()),
            Arg::Apps(spec.edges.iter().map(|e| e.coedge).collect()),
        ];
        pgm!(self, 18, args);
        self.live_loops.insert(id);
    }

    // The actions.

    /// Return the free points that a drag or a move can move: not a point of a loop edge, and not the point of a
    /// centroid. A drag or a move of such a point through the interface crashes the original (`form_nr_svd` corrupts
    /// the heap), and `DCM_dynamic_evaluateg` of it can loop with no end. O(n log n) in the points.
    fn movable(&self) -> Vec<u32> {
        self.free_points
            .iter()
            .copied()
            .filter(|id| !self.edges.contains(id) && !self.centroids.contains(id))
            .collect()
    }

    /// A solve of `dimension_system`: `DCM_evaluate` or `DCM_re_evaluate`.
    fn dcm_solve(&mut self) -> bool {
        self.api.solve();
        self.solved = true;
        true
    }

    /// A solve of the PGM style, in the sequence of the probe of research task R.1: the start (slot 41), the caches
    /// and the starting positions (46 thru 52, 61, 62), the bonds (69, 67, 68, 89), the roots and the temporary
    /// statuses (112, 114, 109), the internal evaluate (70), and the statuses, the transforms, and the regenerations
    /// before the end (43). The internal evaluate needs the caches before it: without the help point cache of slot 51
    /// the original crashes in `store_normal_help_point_positions`.
    fn pgm_solve(&mut self) -> bool {
        let kind = SOLVE_TYPES[self.api.rng.below(SOLVE_TYPES.len())];
        pgm!(self, 41, vec![Arg::Int(kind)]);
        pgm!(self, 106, vec![flag(true)]);
        for index in [46, 47, 48] {
            pgm!(self, index, vec![Arg::Int(kind)]);
        }
        pgm!(self, 49, Vec::new());
        pgm!(self, 50, vec![Arg::Int(kind)]);
        pgm!(self, 52, vec![Arg::Int(kind)]);
        pgm!(self, 51, vec![flag(true), flag(false)]);
        let undo = name(UNDO_MODES[self.api.rng.below(2)]);
        pgm!(self, 61, vec![Arg::Int(kind), Arg::Enum(undo), flag(false)]);
        pgm!(self, 62, vec![Arg::Int(kind), flag(false)]);
        for index in [69, 67, 68, 89, 112, 114, 109] {
            pgm!(self, index, Vec::new());
        }
        let nodes = if self.chance(0.15) {
            let points = self.movable();
            self.api.some(&points, 1, 1)
        } else {
            Vec::new()
        };
        let mode = Arg::Int(self.api.rng.below(2) as i32);
        let first = !self.chance(0.15);
        let args = vec![
            Arg::Nodes(nodes),
            mode,
            flag(first),
            flag(false),
            flag(false),
            flag(false),
            Arg::Int(0),
        ];
        pgm!(self, 70, args);
        pgm!(self, 110, Vec::new());
        pgm!(self, 73, vec![Arg::Int(0)]);
        pgm!(self, 74, vec![Arg::Int(0)]);
        for index in [75, 76, 77] {
            pgm!(self, index, Vec::new());
        }
        pgm!(self, 78, vec![flag(true), flag(false)]);
        pgm!(self, 79, vec![flag(true), flag(false)]);
        for index in [58, 59, 81, 82, 118] {
            pgm!(self, index, Vec::new());
        }
        pgm!(self, 120, vec![flag(false), flag(false)]);
        for index in [100, 85, 86, 87, 88, 63, 64, 65] {
            pgm!(self, index, Vec::new());
        }
        pgm!(self, 66, vec![flag(true)]);
        pgm!(self, 102, vec![Arg::Int(1)]);
        for index in [101, 83, 84] {
            pgm!(self, index, Vec::new());
        }
        if self.chance(0.5) {
            pgm!(self, 80, Vec::new());
        }
        pgm!(self, 42, vec![flag(true)]);
        pgm!(self, 90, Vec::new());
        pgm!(self, 103, Vec::new());
        pgm!(self, 106, vec![flag(false)]);
        pgm!(self, 43, vec![Arg::Int(kind)]);
        pgm!(self, 96, vec![flag(true)]);
        self.solved = true;
        true
    }

    /// A new value of a loop length or area, the value from the application (slot 116), and a solve.
    fn loop_value(&mut self) -> bool {
        let candidates: Vec<LoopDim> = self
            .loops
            .iter()
            .filter(|l| l.kind != LoopKind::Centroid && self.live_loops.contains(&l.id))
            .cloned()
            .collect();
        let Some(index) = (!candidates.is_empty()).then(|| self.api.rng.below(candidates.len())) else {
            return false;
        };
        let chosen = &candidates[index];
        let value = snap(chosen.measure * self.api.rng.range(0.6, 1.5), 1e-3);
        let id = chosen.id;
        self.api.push(Step::SetValue { id, value });
        if let Some(l) = self.loops.iter_mut().find(|l| l.id == id) {
            l.value = value;
        }
        pgm!(self, 116, vec![Arg::Node(id)]);
        if self.chance(0.5) {
            pgm!(
                self,
                117,
                vec![Arg::Node(id), Arg::Int(EVALUATE_TYPES[self.api.rng.below(6)])]
            );
        }
        self.api.push(Step::ReEvaluate { flag: 1 });
        pgm!(self, 16, vec![Arg::Node(id)]);
        pgm!(self, 17, vec![Arg::App(id)]);
        self.solved = true;
        true
    }

    /// An undo of `dimension_system`, or the undo slots of the interface.
    fn undo(&mut self) -> bool {
        let mode = name(UNDO_MODES[self.api.rng.below(2)]);
        if self.chance(0.5) {
            self.api.push(Step::UndoEvaluation { mode });
        } else {
            pgm!(self, 94, vec![Arg::Enum(mode.clone())]);
            if self.chance(0.5) {
                pgm!(self, 97, vec![Arg::Enum(mode.clone())]);
            }
            pgm!(self, 95, vec![Arg::Enum(mode)]);
        }
        true
    }

    /// A drag of a free point: `DCM_dynamic_evaluateg`, or the drag slots of the interface (57, 53 thru 56, 41, 71,
    /// and 43).
    fn drag(&mut self) -> bool {
        // A drag of a point of a loop edge crashes the original: the drag of the interface (slot 71) corrupts the heap
        // in `form_nr_svd`. Thus a drag moves a point that is not on an edge. With an inactive PGM,
        // `DCM_dynamic_evaluateg` of a session with loops loops with no end in the incremental solve
        // (`DCM2_pgm_loop_hub_g_node::rigidly_transform_edge_chain`, 0x83ec60), thus only an active PGM gets it.
        let points = self.movable();
        let Some(id) = self.api.pick(&points) else {
            return false;
        };
        let matrix = self.api.small_move();
        if self.active && self.chance(0.5) {
            let mode = self.api.mode();
            self.api.push(Step::DynamicEvaluate {
                drags: vec![Drag {
                    id,
                    transformation: name("DCM_DT_GENERAL"),
                    matrix,
                    value: 0.0,
                }],
                option: name("DCM_DRAG_POSSIBLE"),
                mode,
            });
            return true;
        }
        // The drag type 2 and the move type 4 of research task R.1: the end of the type 6 cleans a cache of a move that
        // these slots do not make.
        let kind = 2;
        if let Some(other) = self.api.pick(&points) {
            pgm!(self, 57, vec![Arg::Nodes(vec![id]), Arg::Nodes(vec![other])]);
        }
        let option = Arg::Enum(name("DCM_DRAG_POSSIBLE"));
        match self.api.rng.below(4) {
            0 => pgm!(
                self,
                53,
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrix(matrix),
                    Arg::Doubles(vec![0.0]),
                    option,
                    Arg::Int(kind)
                ]
            ),
            1 => pgm!(
                self,
                54,
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrices(vec![matrix]),
                    Arg::Doubles(vec![0.0]),
                    option,
                    Arg::Int(kind)
                ]
            ),
            2 => pgm!(
                self,
                55,
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrices(vec![matrix]),
                    Arg::Doubles(vec![0.0]),
                    Arg::Doubles(vec![0.0]),
                    option,
                    Arg::Int(kind),
                ],
            ),
            _ => pgm!(
                self,
                56,
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrices(vec![matrix]),
                    Arg::Doubles(vec![0.0]),
                    Arg::Enums(vec![name("DCM_DT_GENERAL")]),
                    option,
                    Arg::Int(kind),
                ],
            ),
        }
        pgm!(self, 41, vec![Arg::Int(kind)]);
        // The PGM solving modes 0 and 1: the mode 2 crashes the original in the drag, the move, and the evaluate of
        // the interface (measured on the generated sessions).
        let mode = Arg::Int(self.api.rng.below(2) as i32);
        pgm!(self, 71, vec![mode, flag(true), flag(false), Arg::Int(0)]);
        pgm!(self, 84, Vec::new());
        pgm!(self, 43, vec![Arg::Int(kind)]);
        if self.chance(0.5) {
            pgm!(
                self,
                222,
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrices(vec![matrix]),
                    Arg::Doubles(vec![0.0]),
                    Arg::Enums(vec![name("DCM_DT_GENERAL")]),
                ],
            );
        }
        pgm!(self, 224, Vec::new());
        true
    }

    /// A move of a free point: `DCM_move_and_evaluate`, or the move slots of the interface (91 thru 93, 41, 72, and
    /// 43).
    fn move_point(&mut self) -> bool {
        let points = self.movable();
        let Some(id) = self.api.pick(&points) else {
            return false;
        };
        let matrix = self.api.small_move();
        if self.chance(0.5) {
            let mode = self.api.mode();
            self.api.push(call(
                "DCM_move_and_evaluate",
                vec![
                    Arg::Nodes(vec![id]),
                    Arg::Matrices(vec![matrix]),
                    Arg::Doubles(vec![0.0]),
                    Arg::Doubles(vec![0.0]),
                    Arg::Enum(mode),
                ],
            ));
            return true;
        }
        let kind = 4;
        pgm!(self, 91, vec![Arg::Nodes(vec![id]), Arg::Matrices(vec![matrix])]);
        let values = || {
            vec![
                Arg::Nodes(vec![id]),
                Arg::Matrices(vec![matrix]),
                Arg::Doubles(vec![0.0]),
                Arg::Doubles(vec![0.0]),
            ]
        };
        pgm!(self, 92, values());
        let mut check = values();
        check.push(flag(self.chance(0.5)));
        pgm!(self, 93, check);
        pgm!(self, 41, vec![Arg::Int(kind)]);
        // The mode 0 or 1, and the second flag `false`: the flag `true` crashes the original (measured).
        let mode = Arg::Int(self.api.rng.below(2) as i32);
        pgm!(self, 72, vec![mode, flag(false), flag(true), flag(false), Arg::Int(0)]);
        pgm!(self, 43, vec![Arg::Int(kind)]);
        pgm!(self, 224, Vec::new());
        true
    }

    /// The queries of a d node: a loop d node or an ordinary d node.
    fn query_d(&mut self) -> bool {
        let loops: Vec<u32> = self.live_loops.iter().copied().collect();
        let plain: Vec<u32> = self
            .plain_d
            .iter()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let pool = if loops.is_empty() || (self.chance(0.4) && !plain.is_empty()) {
            plain
        } else {
            loops
        };
        let Some(d) = self.api.pick(&pool) else {
            return false;
        };
        for index in [131, 132, 133, 134, 135, 136, 137, 139] {
            if self.chance(0.75) {
                pgm!(self, index, vec![Arg::Node(d)]);
            }
        }
        if self.live_loops.contains(&d) {
            pgm!(self, 16, vec![Arg::Node(d)]);
        }
        if self.chance(0.6) {
            pgm!(self, 159, vec![Arg::Node(d), Arg::Int(16)]);
        }
        if self.chance(0.4) {
            pgm!(self, 160, vec![Arg::Node(d)]);
        }
        let tag = 199 + self.api.rng.below(5);
        pgm!(self, tag, vec![Arg::Node(d)]);
        if self.chance(0.3) {
            self.api.push(Step::Status { id: d });
        }
        true
    }

    /// The queries of a g node, with the queries of its type.
    fn query_g(&mut self) -> bool {
        let all: Vec<u32> = self
            .by_type
            .iter()
            .flatten()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let Some(g) = self.api.pick(&all) else {
            return false;
        };
        for index in [140, 141, 142, 143, 144, 145, 146, 147, 148, 149, 107, 194] {
            if self.chance(0.7) {
                pgm!(self, index, vec![Arg::Node(g)]);
            }
        }
        if let Some(other) = self.api.pick(&all) {
            pgm!(self, 150, vec![Arg::Node(g), Arg::Node(other)]);
        }
        if self.chance(0.5) {
            pgm!(self, 162, vec![Arg::Enum(name("DCM_COINCIDENT")), Arg::Node(g)]);
        }
        if self.chance(0.5) {
            pgm!(self, 158, vec![Arg::Node(g), Arg::Int(16)]);
        }
        if self.solved && !self.edges.contains(&g) && self.chance(0.6) {
            pgm!(self, 157, vec![Arg::Node(g), Arg::Int(16)]);
        }
        for index in [195, 196, 98] {
            if self.chance(0.5) {
                pgm!(self, index, vec![Arg::Node(g)]);
            }
        }
        let kind = (0..5).find(|k| self.by_type[*k].contains(&g)).unwrap_or(0);
        match kind {
            0 => pgm!(self, 172, vec![Arg::Node(g)]),
            1 => {
                pgm!(self, 173, vec![Arg::Node(g)]);
                pgm!(self, 174, vec![Arg::Node(g)]);
            }
            2 => {
                pgm!(self, 175, vec![Arg::Node(g)]);
                pgm!(self, 176, vec![Arg::Node(g)]);
            }
            3 => {
                for index in [177, 178, 179, 180] {
                    pgm!(self, index, vec![Arg::Node(g)]);
                }
            }
            _ => self.spline_queries(g),
        }
        true
    }

    /// The queries of a spline: the parametric slots 168 thru 191.
    fn spline_queries(&mut self, g: u32) {
        for index in [181, 182, 183, 184, 185, 186, 189, 191, 168] {
            if self.chance(0.8) {
                pgm!(self, index, vec![Arg::Node(g)]);
            }
        }
        let t = self.api.value(0.05, 0.95, 0.01);
        pgm!(self, 187, vec![Arg::Node(g), Arg::F64(t), flag(self.chance(0.5))]);
        pgm!(self, 188, vec![Arg::Node(g), Arg::F64(t)]);
        if self.chance(0.5) {
            let end = Arg::Enum(name(
                ["DCM_PARA_EXT_END_MIN", "DCM_PARA_EXT_END_MAX"][self.api.rng.below(2)],
            ));
            // The slot 171 (`parametric_extension_parameters`, 0x80ee30) reads the extension of the curve, which a
            // spline does not have: the original crashes.
            pgm!(self, 170, vec![Arg::Node(g), end]);
        }
    }

    /// The list of the g nodes (slot 156) and the d nodes, r nodes, and nodes of the g nodes that are not edges.
    fn lists(&mut self) -> bool {
        let n = [4, 8, 16][self.api.rng.below(3)];
        pgm!(self, 156, vec![Arg::Int(n)]);
        if let Some(r) = self.r_node.filter(|r| self.api.live.contains(r)) {
            pgm!(self, 155, vec![Arg::Node(r)]);
        }
        true
    }

    /// The bonds of an ordinary d node: remove and restore (24 thru 26), the chirality (111), the roots (112 thru 115),
    /// and the status (122).
    fn bonds(&mut self) -> bool {
        let plain: Vec<u32> = self
            .plain_d
            .iter()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let Some(d) = self.api.pick(&plain) else {
            return false;
        };
        if self.chance(0.5) {
            pgm!(self, 24, vec![Arg::Node(d)]);
            if self.chance(0.6) {
                pgm!(self, 25, vec![Arg::Node(d)]);
            } else {
                pgm!(self, 26, Vec::new());
            }
        }
        let geometry = self.api.geometry_of(d);
        if geometry.len() == 2 && self.chance(0.6) {
            pgm!(
                self,
                111,
                vec![Arg::Node(d), Arg::Node(geometry[0]), Arg::Node(geometry[1])]
            );
        }
        if self.chance(0.6) {
            pgm!(self, 113, vec![Arg::Node(d), flag(self.chance(0.5))]);
        }
        for (index, chance) in [(112, 0.4), (114, 0.4)] {
            if self.chance(chance) {
                pgm!(self, index, Vec::new());
            }
        }
        if self.chance(0.5) {
            pgm!(self, 115, vec![Arg::Node(d)]);
        }
        if self.chance(0.4) {
            pgm!(self, 129, vec![Arg::Node(d)]);
        }
        if self.chance(0.3) {
            pgm!(self, 12, vec![Arg::Node(d), flag(self.chance(0.5))]);
        }
        if self.chance(0.3) {
            pgm!(self, 20, vec![Arg::Node(d)]);
        }
        true
    }

    /// The help parameters of a coincidence of a spline and a point of a loop: slots 138, 165 thru 167, 127, 128, and
    /// 130.
    fn help(&mut self) -> bool {
        let helps: Vec<(u32, u32)> = self
            .spline_helps
            .iter()
            .copied()
            .filter(|(d, _)| self.api.live.contains(d))
            .collect();
        if helps.is_empty() {
            return false;
        }
        let (d, g) = helps[self.api.rng.below(helps.len())];
        pgm!(self, 138, vec![Arg::Node(g), Arg::Node(d)]);
        for index in [165, 166, 167] {
            pgm!(self, index, vec![Arg::Node(g), Arg::Node(d)]);
        }
        if self.chance(0.5) {
            // The help parameter of the end of the spline at the point: a different value (for example 0.45) moves the
            // help point away from the point, and the next solve corrupts the heap of the original (measured).
            let t = self
                .api
                .scenario
                .dimensions
                .iter()
                .find(|spec| spec.id == d)
                .and_then(|spec| spec.help_parameters.get(&g).copied())
                .unwrap_or(0.0);
            pgm!(self, 127, vec![Arg::Node(d), Arg::Node(g), Arg::F64(t)]);
            pgm!(self, 128, vec![Arg::Node(d), Arg::Int(0), Arg::F64(t)]);
            // `update_edge_help_points` (slot 130) asks the frustum `point_point` of its g node: give it the point of
            // the coincidence.
            if let Some(point) = self.api.geometry_of(d).into_iter().find(|id| *id != g) {
                pgm!(self, 130, vec![Arg::Node(point)]);
            }
        }
        true
    }

    /// The state of a g node through the interface: the solved cache, the undo of a drag, the fixed flag, and the
    /// changes (slots 99, 108, 119, 121, 125, 126, and 130).
    fn g_state(&mut self) -> bool {
        let all: Vec<u32> = self
            .by_type
            .iter()
            .flatten()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let Some(g) = self.api.pick(&all) else {
            return false;
        };
        let calls: [(usize, usize); 7] = [(99, 2), (108, 1), (119, 2), (121, 0), (125, 1), (126, 0), (130, 0)];
        let point = self.by_type[0].contains(&g);
        for (index, flags) in calls {
            // `update_edge_help_points` (slot 130) asks the frustum `point_point` of its g node.
            if index == 130 && !point {
                continue;
            }
            if self.chance(0.5) {
                let mut args = vec![Arg::Node(g)];
                for _ in 0..flags {
                    let value = self.chance(0.5);
                    args.push(flag(value));
                }
                pgm!(self, index, args);
            }
        }
        if self.chance(0.3) {
            pgm!(self, 120, vec![flag(self.chance(0.5)), flag(self.chance(0.5))]);
        }
        if let Some(p) = self.p_node.filter(|p| self.api.live.contains(p)) {
            pgm!(self, 153, vec![Arg::Node(p)]);
            if self.chance(0.5) {
                pgm!(self, 123, vec![Arg::Node(p), flag(self.chance(0.5))]);
            }
            let d = self
                .api
                .scenario
                .parameters
                .iter()
                .find(|s| s.id == p)
                .map(|s| s.dimension);
            let line = self
                .api
                .scenario
                .parameters
                .iter()
                .find(|s| s.id == p)
                .and_then(|s| s.geometry);
            if let (Some(d), Some(line)) = (d, line) {
                pgm!(self, 163, vec![Arg::Node(d), Arg::Node(line), flag(false), flag(false)]);
                pgm!(self, 164, vec![Arg::Node(d), Arg::Node(line), flag(false), flag(false)]);
                pgm!(self, 161, vec![Arg::Node(d), Arg::Node(line), flag(false)]);
            }
        }
        true
    }

    /// Nodes through the interface: a point with slot 27, its position (32), its pointer (30 and 31), and its fixed
    /// state, then a distance to a free point with slot 8, its rigidity, and in some sessions the erase of the two.
    fn itf_nodes(&mut self) -> bool {
        let free = self.free_points.clone();
        let Some(other) = self.api.pick(&free) else {
            return false;
        };
        self.api.next_island();
        let p = [self.api.value(-2.0, 2.0, 0.1), self.api.value(-2.0, 2.0, 0.1)];
        let point = self.api.geometry(Shape::Point(self.api.at(p[0], p[1])));
        pgm!(self, 27, vec![Arg::App(point), flag(self.chance(0.5))]);
        self.itf_nodes.push((point, 'g'));
        let at = self.api.at(p[0] + 0.5, p[1]);
        pgm!(
            self,
            32,
            vec![
                Arg::Node(point),
                Arg::Doubles(vec![at[0], at[1]]),
                flag(self.chance(0.5))
            ]
        );
        if self.chance(0.4) {
            pgm!(self, 31, vec![Arg::Node(point), Arg::App(point)]);
            pgm!(self, 30, vec![Arg::Node(point), Arg::App(point)]);
        }
        let distance = self.api.dimension("DCM_DISTANCE", 3.0, vec![point, other]);
        pgm!(self, 8, vec![Arg::App(distance), Arg::Node(point), Arg::Node(other)]);
        self.itf_nodes.push((distance, 'd'));
        if self.chance(0.5) {
            pgm!(self, 12, vec![Arg::Node(distance), flag(self.chance(0.5))]);
        }
        if self.chance(0.4) {
            pgm!(self, 38, vec![Arg::Node(point)]);
        }
        if self.chance(0.4) {
            pgm!(self, 19, vec![Arg::Node(distance)]);
            if self.chance(0.6) {
                // `frus_erased_node` (slot 29) erases the g node, as `erase` (slot 28) does.
                let erase = if self.chance(0.5) { 29 } else { 28 };
                let args = if erase == 29 {
                    vec![Arg::Node(point), Arg::App(point)]
                } else {
                    vec![Arg::Node(point)]
                };
                pgm!(self, erase, args);
            }
        }
        true
    }

    /// An equation through the interface: slot 21, a g node in it (22), and its erase (23).
    fn itf_equation(&mut self) -> bool {
        let all: Vec<u32> = self.by_type[0]
            .iter()
            .copied()
            .filter(|id| self.api.live.contains(id))
            .collect();
        let Some(g) = self.api.pick(&all) else {
            return false;
        };
        let (e, _) = self.api.equation(true, 0.0, &[]);
        pgm!(self, 21, vec![Arg::App(e)]);
        pgm!(self, 22, vec![Arg::Node(e), Arg::Node(g)]);
        if self.chance(0.5) {
            pgm!(self, 23, vec![Arg::Node(e)]);
        }
        true
    }

    /// The erase of a loop dimension (slot 19) and its add again.
    fn erase_loop(&mut self) -> bool {
        let loops: Vec<u32> = self.live_loops.iter().copied().collect();
        let Some(id) = self.api.pick(&loops) else {
            return false;
        };
        pgm!(self, 19, vec![Arg::Node(id)]);
        self.live_loops.remove(&id);
        if self.chance(0.85) {
            self.add_loop(id);
        }
        true
    }

    /// The journal and the debug transmit of the interface: slots 6, 204, 208, 44, 211 thru 213, and 7.
    fn files(&mut self) -> bool {
        let options = [1, 3, 5, 9, 17, 33, 65][self.api.rng.below(7)];
        pgm!(self, 6, vec![Arg::Int(options), Arg::Int(self.api.rng.below(3) as i32)]);
        if self.chance(0.5) {
            self.api.push(Step::ReEvaluate { flag: 1 });
        }
        let samples = [10, 3][self.api.rng.below(2)];
        let flags = [self.chance(0.5), self.chance(0.5), self.chance(0.5)];
        pgm!(
            self,
            204,
            vec![Arg::Int(samples), flag(flags[0]), flag(flags[1]), flag(flags[2])]
        );
        if self.chance(0.5) {
            pgm!(self, 208, vec![Arg::Int(self.api.rng.below(3) as i32)]);
            pgm!(self, 44, vec![Arg::Int(1)]);
        }
        if self.chance(0.4) {
            pgm!(self, 211, vec![Arg::Int(0)]);
            pgm!(self, 212, Vec::new());
            pgm!(self, 213, Vec::new());
        }
        if self.chance(0.5) {
            pgm!(self, 7, vec![Arg::Int(0), Arg::Int(0)]);
        }
        true
    }

    /// The slots of the rarer cases, one for each action: the positions of the curves of the loops (33 thru 36), the
    /// blend of a rounded rectangle (60), the extension, the discontinuities, and the curve of a spline (169, 190, 192),
    /// the offset distance (193), dimensions on three and four geometries and an offset dimension through the
    /// interface (9 thru 11), the status of a d node (122), and the reset of the partitions (198).
    fn extras(&mut self) -> bool {
        let live = |ids: &[u32], api: &Api| {
            ids.iter()
                .copied()
                .filter(|id| api.live.contains(id))
                .collect::<Vec<_>>()
        };
        let shape = |id: u32, api: &Api| {
            api.scenario
                .geometry
                .iter()
                .find(|g| g.id == id)
                .map(|g| g.shape.clone())
        };
        match self.api.rng.below(10) {
            0 => {
                let lines = live(&self.by_type[1], &self.api);
                let Some(id) = self.api.pick(&lines) else { return false };
                let Some(Shape::Line { point, direction }) = shape(id, &self.api) else {
                    return false;
                };
                pgm!(
                    self,
                    33,
                    vec![
                        Arg::Node(id),
                        Arg::Doubles(point.to_vec()),
                        Arg::Doubles(direction.to_vec()),
                        flag(false)
                    ]
                );
            }
            1 => {
                let circles = live(&self.by_type[2], &self.api);
                let Some(id) = self.api.pick(&circles) else {
                    return false;
                };
                let Some(Shape::Circle { center, radius }) = shape(id, &self.api) else {
                    return false;
                };
                pgm!(
                    self,
                    34,
                    vec![
                        Arg::Node(id),
                        Arg::Doubles(center.to_vec()),
                        Arg::F64(radius),
                        flag(false)
                    ]
                );
            }
            2 => {
                let ellipses = live(&self.by_type[3], &self.api);
                let Some(id) = self.api.pick(&ellipses) else {
                    return false;
                };
                let Some(Shape::Ellipse {
                    center,
                    direction,
                    major_radius,
                    minor_radius,
                }) = shape(id, &self.api)
                else {
                    return false;
                };
                let args = vec![
                    Arg::Node(id),
                    Arg::Doubles(center.to_vec()),
                    Arg::Doubles(direction.to_vec()),
                    Arg::F64(major_radius),
                    Arg::F64(minor_radius),
                    flag(false),
                ];
                pgm!(self, 35, args);
            }
            3 => {
                let blends: Vec<[u32; 3]> = self
                    .blends
                    .iter()
                    .copied()
                    .filter(|b| b.iter().all(|id| self.api.live.contains(id)))
                    .collect();
                if blends.is_empty() {
                    return false;
                }
                let [a, arc, b] = blends[self.api.rng.below(blends.len())];
                pgm!(
                    self,
                    60,
                    vec![flag(self.chance(0.5)), Arg::Node(a), Arg::Node(arc), Arg::Node(b)]
                );
            }
            4 => {
                let splines = live(&self.by_type[4], &self.api);
                let Some(g) = self.api.pick(&splines) else { return false };
                let end = Arg::Enum(name(
                    ["DCM_PARA_EXT_END_MIN", "DCM_PARA_EXT_END_MAX"][self.api.rng.below(2)],
                ));
                let t = self.api.value(0.0, 1.0, 0.05);
                let kind = Arg::Enum(name("DCM_PARA_EXT_TYPE_LINEAR"));
                pgm!(self, 169, vec![Arg::Node(g), Arg::F64(t), end, kind]);
                let side = Arg::Enum(name("DCM_DS_LOWER"));
                pgm!(self, 190, vec![Arg::Node(g), Arg::Int(0), side]);
                pgm!(self, 192, vec![Arg::Node(g)]);
                pgm!(self, 36, vec![Arg::Node(g), flag(false)]);
            }
            5 => {
                let all: Vec<u32> = live(&self.by_type.concat(), &self.api);
                let Some(g) = self.api.pick(&all) else { return false };
                pgm!(self, 193, vec![Arg::Node(g)]);
            }
            6 => {
                let points = live(&self.by_type[0], &self.api);
                let lines = live(&self.by_type[1], &self.api);
                let two = self.api.some(&points, 2, 2);
                let (&[a, b], Some(line)) = (two.as_slice(), self.api.pick(&lines)) else {
                    return false;
                };
                let symmetric = self.api.dimension("DCM_SYMMETRIC", 0.0, vec![a, b, line]);
                pgm!(
                    self,
                    9,
                    vec![Arg::App(symmetric), Arg::Node(a), Arg::Node(b), Arg::Node(line)]
                );
                let corners = live(&self.by_type[0], &self.api);
                let four = self.api.some(&corners, 4, 4);
                if four.len() == 4 {
                    let equal = self.api.dimension("DCM_EQUAL_DISTANCE", 0.0, four.clone());
                    pgm!(
                        self,
                        10,
                        vec![
                            Arg::App(equal),
                            Arg::Node(four[0]),
                            Arg::Node(four[1]),
                            Arg::Node(four[2]),
                            Arg::Node(four[3])
                        ]
                    );
                }
            }
            7 => {
                let points = live(&self.by_type[0], &self.api);
                let two = self.api.some(&points, 2, 2);
                if two.len() < 2 {
                    return false;
                }
                let offset = self.api.dimension("DCM_DISTANCE", 1.0, two);
                pgm!(self, 11, vec![Arg::App(offset), flag(self.chance(0.5))]);
            }
            8 => {
                let plain: Vec<u32> = live(&self.plain_d, &self.api);
                let Some(d) = self.api.pick(&plain) else { return false };
                pgm!(self, 122, vec![Arg::Node(d), Arg::Int(self.api.rng.below(12) as i32)]);
            }
            _ => pgm!(self, 198, Vec::new()),
        }
        true
    }

    /// A sweep of slots with no argument or with plain values.
    fn sweep(&mut self) -> bool {
        for _ in 0..self.api.rng.between(3, 8) {
            match self.api.rng.below(5) {
                0 | 1 => {
                    let index = PLAIN_SLOTS[self.api.rng.below(PLAIN_SLOTS.len())];
                    pgm!(self, index, Vec::new());
                }
                2 => {
                    let index = TYPE_SLOTS[self.api.rng.below(TYPE_SLOTS.len())];
                    pgm!(self, index, vec![Arg::Int(EVALUATE_TYPES[self.api.rng.below(6)])]);
                }
                3 => {
                    let (index, count) = BOOL_SLOTS[self.api.rng.below(BOOL_SLOTS.len())];
                    let args = (0..count).map(|_| flag(self.chance(0.5))).collect();
                    pgm!(self, index, args);
                }
                _ => match self.api.rng.below(8) {
                    0 => pgm!(self, 102, vec![Arg::Int(self.api.rng.below(3) as i32)]),
                    1 => pgm!(self, 104, vec![Arg::Int(self.api.rng.below(5) as i32)]),
                    2 => pgm!(self, 106, vec![flag(self.chance(0.5))]),
                    3 => pgm!(self, 209, vec![flag(self.chance(0.5))]),
                    4 => {
                        let version = [(78, 0, 0), (70, 1, 0), (80, 0, 0)][self.api.rng.below(3)];
                        pgm!(
                            self,
                            210,
                            vec![Arg::Int(version.0), Arg::Int(version.1), Arg::Int(version.2)]
                        );
                    }
                    5 => pgm!(self, 218, Vec::new()),
                    6 => pgm!(
                        self,
                        62,
                        vec![Arg::Int(EVALUATE_TYPES[self.api.rng.below(6)]), flag(self.chance(0.5))]
                    ),
                    _ => pgm!(self, 74, vec![Arg::Int(self.api.rng.below(2) as i32)]),
                },
            }
        }
        true
    }

    /// The statuses and the satisfied tests of the API generator, on the ordinary nodes.
    fn statuses(&mut self) -> bool {
        let loops: Vec<u32> = self.live_loops.iter().copied().collect();
        if let Some(id) = self.api.pick(&loops) {
            self.api.push(Step::Status { id });
        }
        self.api.status()
    }

    /// The actions of the session: 25 to 45 actions, with a solve after some of them. At the end, a solve, the
    /// journal and the debug transmit of `dimension_system`, and a snapshot.
    fn actions(&mut self) {
        type Action = fn(&mut Pgm) -> bool;
        let all: [(Action, f64); 20] = [
            (Self::extras, 0.8),
            (Self::dcm_solve, 1.2),
            (Self::pgm_solve, 1.2),
            (Self::loop_value, 2.0),
            (Self::undo, 0.7),
            (Self::drag, 1.0),
            (Self::move_point, 0.8),
            (Self::query_d, 2.0),
            (Self::query_g, 2.0),
            (Self::lists, 0.6),
            (Self::bonds, 1.0),
            (Self::help, 0.8),
            (Self::g_state, 0.8),
            (Self::itf_nodes, 0.5),
            (Self::itf_equation, 0.3),
            (Self::erase_loop, 0.5),
            (Self::files, 0.3),
            (Self::sweep, 1.5),
            (Self::statuses, 0.8),
            (|s| s.api.satisfied(), 0.4),
        ];
        let weights: Vec<f64> = all.iter().map(|(_, weight)| *weight).collect();
        for _ in 0..self.api.rng.between(25, 45) {
            let (action, _) = all[self.api.rng.weighted(&weights)];
            if action(self) && self.chance(0.2) {
                self.dcm_solve();
            }
        }
        self.dcm_solve();
        self.api.push(Step::Snapshot);
        if self.chance(0.5) {
            self.api.push(Step::Journal { options: 1, n: 0 });
            self.api.push(Step::ReEvaluate { flag: 1 });
        }
        if self.chance(0.6) {
            self.api.push(Step::DebugXmit { n: 10, flush: 1 });
        }
    }
}

/// Return a scenario with no node and no step.
fn empty(seed: u64) -> Scenario {
    Scenario {
        name: format!("pgm_{seed}"),
        description: String::new(),
        resolutions: None,
        profile: Profile::Oracle,
        callbacks: cad::CALLBACKS.iter().map(|c| (*c).to_owned()).collect(),
        geometry: Vec::new(),
        patterns: Vec::new(),
        dimensions: Vec::new(),
        variables: Vec::new(),
        parameters: Vec::new(),
        equations: Vec::new(),
        loops: Vec::new(),
        steps: Vec::new(),
        all_numerical: false,
        task_order: TaskOrder::Forward,
    }
}

/// Make the session of a seed of the profile `pgm`: the loop islands, the step `pgm_setup`, the loop dimensions, and
/// the actions. The size gives the most islands: 2 + size / 3, and not more than 6. O(n) in the steps.
pub(in crate::generate) fn make(seed: u64, size: usize) -> Scenario {
    let mut rng = Rng::new(seed ^ SALT);
    let active = rng.chance(1.0 / 3.0);
    let partitioning = active && rng.chance(0.5);
    let mut pgm = Pgm {
        api: Api::new(seed ^ SALT, empty(seed)),
        loops: Vec::new(),
        live_loops: BTreeSet::new(),
        edges: BTreeSet::new(),
        free_points: Vec::new(),
        centroids: BTreeSet::new(),
        plain_d: Vec::new(),
        spline_helps: Vec::new(),
        by_type: Default::default(),
        solved: false,
        active,
        r_node: None,
        p_node: None,
        blends: Vec::new(),
        itf_nodes: Vec::new(),
    };
    pgm.api.rng = rng;
    let islands = pgm.api.rng.between(2, (2 + size / 3).min(6));
    let mut outlines = Vec::new();
    let mut shapes = Vec::new();
    for _ in 0..islands {
        pgm.api.next_island();
        let shape = [
            Shape2::Polygon,
            Shape2::Rounded,
            Shape2::Circle,
            Shape2::Ellipse,
            Shape2::Spline,
            Shape2::Shared,
        ][pgm.api.rng.weighted(&[2.0, 1.5, 1.0, 1.0, 1.0, 0.8])];
        let regime = pgm.api.rng.below(3);
        shapes.push(shape);
        outlines.extend(match shape {
            Shape2::Polygon => pgm.polygon_island(regime),
            Shape2::Rounded => pgm.rounded_island(regime),
            Shape2::Circle => pgm.circle_island(regime),
            Shape2::Ellipse => pgm.ellipse_island(regime),
            Shape2::Spline => pgm.spline_island(regime),
            Shape2::Shared => pgm.shared_island(regime),
        });
    }
    pgm.extra_island();
    pgm.api.push(Step::PgmSetup { active, partitioning });
    let mut ids = Vec::new();
    for outline in &outlines {
        ids.extend(pgm.loop_dims(outline));
    }
    for (id, _) in &ids {
        pgm.add_loop(*id);
    }
    if shapes.contains(&Shape2::Spline) || pgm.chance(0.2) {
        pgm.pgm(51, vec![flag(true), flag(false)]);
    }
    pgm.api.push(Step::Evaluate);
    pgm.solved = true;
    pgm.actions();
    let mut scenario = pgm.api.scenario;
    scenario.name = format!("pgm_{seed}_{size}");
    scenario.description = format!(
        "A generated session of the profile pgm (dcm_oracle::generate::api::pgm, seed {seed}, size {size}): islands \
         {shapes:?}, {} loop dimensions, active PGM {active}, partitioning {partitioning}.",
        pgm.loops.len(),
    );
    scenario
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Model;

    /// The slots of the steps `pgm` of a scenario.
    fn slots(scenario: &Scenario) -> BTreeSet<usize> {
        scenario
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Pgm { slot, .. } => Some(*slot),
                _ => None,
            })
            .collect()
    }

    #[test]
    fn the_same_seed_gives_the_same_session() {
        let first = make(7, 12);
        assert_eq!(first, make(7, 12));
        assert_ne!(first, make(8, 12));
        assert!(first.name.starts_with("pgm_7_12"));
        assert_eq!(generate_with(GeneratorProfile::Pgm, 7, 12), first);
    }

    #[test]
    fn each_session_is_valid_and_the_sessions_reach_the_slots() {
        let mut reached = BTreeSet::new();
        for seed in 0..60 {
            let scenario = make(seed, 12);
            let model = Model::from_scenario(&scenario).unwrap_or_else(|error| panic!("seed {seed}: {error}"));
            crate::runner::validate_steps(&scenario, &model).unwrap_or_else(|error| panic!("seed {seed}: {error}"));
            let setup = scenario
                .steps
                .iter()
                .position(|step| matches!(step, Step::PgmSetup { .. }));
            let first = scenario.steps.iter().position(|step| matches!(step, Step::Pgm { .. }));
            assert!(setup.is_some() && setup < first, "seed {seed}");
            assert!(!scenario.loops.is_empty(), "seed {seed}");
            if let Some(Step::PgmSetup { active, partitioning }) = setup.map(|index| &scenario.steps[index]) {
                assert!(
                    *active || !*partitioning,
                    "seed {seed}: partitioning with an inactive PGM"
                );
            }
            reached.extend(slots(&scenario));
        }
        for slot in [13, 14, 15, 18, 41, 70, 43, 116, 19, 156, 157, 172, 195, 204, 6] {
            assert!(reached.contains(&slot), "no session calls the slot {slot}");
        }
        assert!(reached.len() > 150, "the sessions call {} slots", reached.len());
    }

    #[test]
    fn no_session_makes_a_call_that_crashes_the_original() {
        for seed in 0..60 {
            let scenario = make(seed, 12);
            let edges: BTreeSet<u32> = scenario
                .loops
                .iter()
                .flat_map(|l| l.edges.iter().flat_map(|e| [Some(e.curve), e.start, e.end]))
                .flatten()
                .collect();
            let loops: BTreeSet<u32> = scenario.loops.iter().map(|l| l.id).collect();
            for step in &scenario.steps {
                let Step::Pgm { slot, args } = step else {
                    continue;
                };
                let first = match args.first() {
                    Some(Arg::Node(id)) => Some(*id),
                    _ => None,
                };
                match slot {
                    157 => assert!(
                        !first.is_some_and(|g| edges.contains(&g)),
                        "seed {seed}: get_d_of_g on an edge"
                    ),
                    24 => assert!(
                        !first.is_some_and(|d| loops.contains(&d)),
                        "seed {seed}: bond of a loop"
                    ),
                    127 | 128 => {
                        let g = match args.get(1) {
                            Some(Arg::Node(g)) => Some(*g),
                            _ => None,
                        };
                        let spline = g.and_then(|g| scenario.geometry.iter().find(|spec| spec.id == g));
                        assert!(
                            *slot == 128 || spline.is_some_and(|spec| matches!(spec.shape, Shape::Spline(_))),
                            "seed {seed}: help parameter on a curve that is not a spline"
                        );
                    }
                    _ => {}
                }
            }
        }
    }

    #[test]
    fn the_measures_of_the_outlines_are_correct() {
        let (area, length) = polygon(&[[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]]);
        assert!((area - 2.0).abs() < 1e-12 && (length - 6.0).abs() < 1e-12);
        let curve = bezier([[0.0, 0.0], [0.0, 1.0], [1.0, 1.0], [1.0, 0.0]], 4);
        assert_eq!(curve.len(), 5);
        assert!((curve[2][0] - 0.5).abs() < 1e-12 && (curve[2][1] - 0.75).abs() < 1e-12);
    }
}
