//! The anisotropic compute of a loop hub: `DCM2_pgm_loop_hub_g_node::anisotropic_compute` (0x8409b0), with
//! `anisotropic_compute_for_length` (0x83d7f0) and `anisotropic_compute_for_area` (0x83d1c0).
//!
//! # The original
//!
//! The resolve ([`super::hub_aniso`]) found edge chains that can scale along one direction (+616) and, for an open
//! loop, the chains at the two ends (+624). The compute first moves each chain of +616 so that its two ends are on
//! their new positions (`transform_propagate_onto_anisotropic_edge_chain`), and each end chain with the transform of
//! its fixed end. Then it tries three times: the dependee solver +672 puts the end points onto their curves, and the
//! function of the loop kind scales the chains along the line between their ends (a ray, `D3U_ray2`) until the loop
//! has its value. The scale of a chain moves each point along the ray direction by the factor, and each curve so that
//! it goes through its new end points.
//!
//! # The port
//!
//! A ray is a pair (origin, unit direction). The flags of the original (`DCM2_auto_reset_flag`) are sets of g nodes.
//! The scale of an edge keeps the old positions and the value of the edge (+80, +96, and +112 of `DCM2_pgm_edge`) in
//! a local vector. The paths with no port stop with their addresses: the jiggles of a singular chain, the edges of
//! the ellipses, the parametric curves, the splines, and the conics, and the circle solves that need a Newton solver
//! (`solve_for_crescent_moon_length`, `solve_for_gibbous_moon_length`) or that solve for an area
//! (`solve_circle_for_required_area`).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::hub_aniso::EdgeChain;
use super::loops::Edge;
use super::not_ported;
use crate::branch::{jbe, minsd};
use crate::model::arena::Id;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::GNode;

/// A `D3U_ray2`: an origin and a unit direction.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Ray {
    /// The origin (+0)
    origin: Vec2,
    /// The direction (+16)
    direction: Vec2,
}

impl Ray {
    /// `D3U_ray2::closest_vec(p)` (0xb5cd80): `o + ((p − o) % d)·d`. O(1).
    fn closest(&self, p: Vec2) -> Vec2 {
        let s = (p - self.origin).dot(self.direction);
        self.origin + Vec2::new(s * self.direction.x, s * self.direction.y)
    }

    /// `D3U_ray2::distance_to_vec(p)` (0xb5cde0): `|(p − o) × d|`. O(1).
    fn distance(&self, p: Vec2) -> f64 {
        (p - self.origin).cross(self.direction).abs()
    }
}

/// `D3U_dir2::operator!` (0xb5b870): the direction turned by −90 degrees, `(d.y, −d.x)`.
fn perpendicular(d: Vec2) -> Vec2 {
    Vec2::new(d.y, -d.x)
}

/// `operator*(double, D3U_vec2)` (0xb5f240): `(s·v.x, s·v.y)`.
fn times(s: f64, v: Vec2) -> Vec2 {
    Vec2::new(s * v.x, s * v.y)
}

/// The midpoint of `operator*(0.5, a + b)`.
fn midpoint(a: Vec2, b: Vec2) -> Vec2 {
    times(0.5, a + b)
}

/// The g node `g` of an edge that the original reads with no null test.
///
/// # Panics
///
/// For `None`: the original reads a null g node.
fn need(g: Option<Id<GNode>>, function: &str, address: u32) -> Id<GNode> {
    g.unwrap_or_else(|| {
        not_ported(
            &format!("{function} of an edge with no start or end point (the original reads a null g node)"),
            address,
        )
    })
}

/// The factor of an iteration of `anisotropic_compute_for_area` (0x83d1c0): x = 1 − d / s, then ±0.1 if
/// |x| < 0.1, and ±10 if |x| > 10, with the sign − for x ≤ 0 (`cmpnltsd 0.0, x`). A NaN stays. O(1).
fn area_factor(d: f64, s: f64) -> f64 {
    let x = 1.0 - d / s;
    if 0.1 > x.abs() {
        if 0.0 >= x { -0.1 } else { 0.1 }
    } else if x.abs() > 10.0 {
        if 0.0 >= x { -10.0 } else { 10.0 }
    } else {
        x
    }
}

/// The factor of an iteration of `anisotropic_compute_for_length` (0x83d7f0): with |s| > L, x = 1 − d / s, then 0.1
/// if 0.1 > x, else `minsd(10, x)`. With |s| ≤ L, 10. O(1).
fn length_factor(d: f64, s: f64, linear: f64) -> f64 {
    if s.abs() > linear {
        let x = 1.0 - d / s;
        if 0.1 > x { 0.1 } else { minsd(10.0, x) }
    } else {
        10.0
    }
}

/// `compute_line_anisotropic_scaling_length_derivative(line, a, b, ray, &v)` (0x67fb10): with d = a − b and
/// |d| ≥ Lg, `(d % (d − (d % u)·u)) / |d|` for the ray direction u, else 0. O(1).
fn line_length_derivative(a: Vec2, b: Vec2, u: Vec2, lg: f64) -> f64 {
    let d = a - b;
    let len = d.length();
    if lg <= len {
        let s = d.dot(u);
        let p = d - times(s, u);
        d.dot(p) / len
    } else {
        0.0
    }
}

/// `compute_arc_anisotropic_scaling_length_derivative(circle, a, b, ray, &v)` (0x67fbd0) and its `_vsn2`
/// (0x67fcf0), with the arc length `arc` from `a` to `b` and the chord c = |b − a|: 0 if Lg > arc or Lg > c. Else
/// the `_vsn2` form gives `arc − c`, and the other form `(arc / c)·((d % (d − (d % u)·u)) / c) + (arc − c)` with
/// d = b − a. O(1).
fn arc_length_derivative(arc: f64, a: Vec2, b: Vec2, u: Vec2, lg: f64, vsn2: bool) -> f64 {
    if lg > arc {
        return 0.0;
    }
    let d = b - a;
    let chord = d.length();
    if lg > chord {
        return 0.0;
    }
    if vsn2 {
        return arc - chord;
    }
    let s = d.dot(u);
    let p = d - times(s, u);
    (arc / chord) * (d.dot(p) / chord) + (arc - chord)
}

impl<F: Application> System<F> {
    /// `DCM2_pgm_loop_hub_g_node::anisotropic_compute(1, &value)` (0x8409b0) of the hub `hub`: the present value of
    /// the loop after the scale, or `None`. O(k·e·b) for the k iterations.
    ///
    /// 1. The chains of +616 get [`Self::transform_propagate_onto_anisotropic_edge_chain`], and each end chain of
    ///    +624 the transform of its fixed end: the end of its last edge if it starts at the first edge, else the start
    ///    of its first edge. A singular chain stops.
    /// 2. Three tries: `compute_dependees` and `update_originals_from_copies` of the solver +672; w is
    ///    `calculate_current_value`, S the sum of the values of the edges of the chains of +616 and +624 (each chain
    ///    from 0.0, the chains from 0.0). With the value v of the loop, the length function or the area function gets
    ///    S and v − (w − S); its result is not read. w' is `calculate_current_value` again. If L > |w' − v| and each d
    ///    node of +664 (from the top) is satisfied, the result is w'.
    /// 3. After the third try, an area with L > |√|w'| − √|v||, each d node of the last test satisfied, and each d
    ///    node of +664 satisfied gives w'. Else `None`.
    ///
    /// # Panics
    ///
    /// For a singular chain (the jiggles 0x82d900 and 0x82d120), with no solver +672, and for the stops of the called
    /// functions.
    pub(super) fn anisotropic_compute(&mut self, hub: Id<GNode>) -> Option<f64> {
        self.anisotropic_propagate(hub);
        let solver = self
            .hub_data(hub)
            .solver
            .unwrap_or_else(|| not_ported("anisotropic_compute with no dependee solver (+672)", 0x84_09b0));
        let area = self.hub_is_area(hub);
        let l = self.globals.resolutions.linear;
        let mut level = 1;
        let (after, target, satisfied) = loop {
            self.compute_dependees(solver);
            self.update_originals_from_copies(solver);
            let current = self.calculate_current_value(hub);
            let scale_chains = self.hub_data(hub).scale_chains.clone();
            let end_chains = self.hub_data(hub).end_chains.clone();
            let scale_sum = self.chains_value(hub, &scale_chains);
            let end_sum = self.chains_value(hub, &end_chains);
            let sum = scale_sum + end_sum;
            let target = self.loop_target(hub);
            let required = target - (current - sum);
            if area {
                self.anisotropic_compute_for_area(hub, sum, required);
            } else {
                self.anisotropic_compute_for_length(hub, sum, required);
            }
            let after = self.calculate_current_value(hub);
            let mut satisfied = true;
            if l > (after - target).abs() {
                satisfied = self.computing_d_satisfied(hub);
                if satisfied {
                    return Some(after);
                }
            }
            if level > 2 {
                break (after, target, satisfied);
            }
            level += 1;
        };
        if !area {
            return None;
        }
        let a = d3u::maths::sqrt(after.abs());
        let b = d3u::maths::sqrt(target.abs());
        (satisfied && l > (a - b).abs() && self.computing_d_satisfied(hub)).then_some(after)
    }

    /// The start of `anisotropic_compute` (0x8409b0, `LABEL_25`): the propagations onto the chains of +616 and +624,
    /// then the tests of the singular chains. O(c·e).
    ///
    /// # Panics
    ///
    /// For a singular chain: `jiggle_from_singular_anisotropic_edge_chain` (0x82d900) and
    /// `jiggle_from_singular_isotropic_edge_chain` (0x82d120) have no port.
    fn anisotropic_propagate(&mut self, hub: Id<GNode>) {
        let scale_chains = self.hub_data(hub).scale_chains.clone();
        let end_chains = self.hub_data(hub).end_chains.clone();
        for &chain in &scale_chains {
            self.transform_propagate_onto_anisotropic_edge_chain(hub, chain);
        }
        let centre = |s: &Self, chain: EdgeChain| {
            let edges = &s.hub_data(hub).internal_edges;
            if chain.0 == 0 {
                edges[chain.1].end
            } else {
                edges[chain.0].start
            }
        };
        for &chain in &end_chains {
            let c = centre(self, chain);
            self.transform_propagate_onto_isotropic_edge_chain(hub, chain, c);
        }
        for &chain in &scale_chains {
            if self.is_singular_anisotropic_edge_chain(hub, chain) {
                not_ported(
                    "DCM2_pgm_loop_hub_g_node::jiggle_from_singular_anisotropic_edge_chain",
                    0x82_d900,
                );
            }
        }
        for &chain in &end_chains {
            if self.is_singular_isotropic_edge_chain(hub, chain) {
                not_ported(
                    "DCM2_pgm_loop_hub_g_node::jiggle_from_singular_isotropic_edge_chain of an end chain",
                    0x82_d120,
                );
            }
        }
    }

    /// The sum of the values of the edges of `chains` (`calculate_current_value_for_edge`): each chain from 0.0, then
    /// `chain + total` from 0.0. O(e).
    fn chains_value(&self, hub: Id<GNode>, chains: &[EdgeChain]) -> f64 {
        let average = self.hub_data(hub).average;
        let edges = self.hub_data(hub).internal_edges.clone();
        let mut total = 0.0;
        for &chain in chains {
            let mut sum = 0.0;
            for i in self.chain_edges(hub, chain) {
                sum += self.calculate_current_value_for_edge(hub, &edges[i], average);
            }
            // The original adds the total to the sum of the chain: the addition commutes.
            total += sum;
        }
        total
    }

    /// The position of the point `g` in the present view: slot 50 (`point_value(true)`). O(1).
    fn point_position(&self, g: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        self.bond_geometry(g).value(&view)
    }

    /// The position of the point `g` with no transform: slot 50 (`point_value(false)`), the cached value. O(1).
    ///
    /// # Panics
    ///
    /// If the cached value is not a point.
    fn point_position_untransformed(&self, g: Id<GNode>) -> Vec2 {
        match self.cached_value(g) {
            Some(crate::model::geometry::GeometryValue::Point { position }) => position,
            other => not_ported(
                &format!("point_value(false) of a value {other:?} in transform_propagate_onto_anisotropic_edge_chain"),
                0x84_0200,
            ),
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::transform_propagate_onto_anisotropic_edge_chain(chain)` (0x840200). O(e).
    ///
    /// s and e are the start of the first edge and the end of the last edge, s0 and e0 their positions with no
    /// transform, s1 and e1 in the present view. d0 = `D3U_dir2(e0 − s0)` and d1 = `D3U_dir2(e1 − s1)`. T is the
    /// translation s1 − s0, then the turn about s1 by (d1 × d0, d1 % d0) with L, A, and E (`then_rotate`). With a flag
    /// on s and e, the chain moves rigidly by T ([`Self::rigidly_transform_edge_chain`]).
    ///
    /// If |e0 − s0| > Lg, f = |e1 − s1| / |e0 − s0| (0.001 if 0.001 > f, else `minsd(1000, f)`). If |f − 1| > Lg, the
    /// chain scales by f along d1 (the ray (s1, !d1)), and if |1/f − 1| > Lg, by 1/f across it (the ray (s1, d1)),
    /// each with a new flag on s and e ([`Self::anisotropically_scale_edge_chain_along`]).
    ///
    /// # Panics
    ///
    /// For an edge with no start or end point, and for the stops of the called functions.
    fn transform_propagate_onto_anisotropic_edge_chain(&mut self, hub: Id<GNode>, chain: EdgeChain) {
        const NAME: &str = "transform_propagate_onto_anisotropic_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let s = need(edges[chain.0].start, NAME, 0x84_0200);
        let e = need(edges[chain.1].end, NAME, 0x84_0200);
        let s0 = self.point_position_untransformed(s);
        let s1 = self.point_position(s);
        let e0 = self.point_position_untransformed(e);
        let e1 = self.point_position(e);
        let old = (e0 - s0).length();
        let new = (e1 - s1).length();
        let d0 = (e0 - s0).normalised();
        let d1 = (e1 - s1).normalised();
        let mut t = Transform2d::IDENTITY;
        t.set_identity();
        t.set_translation(s1 - s0);
        let dot = d1.dot(d0);
        let cross = d1.cross(d0);
        let r = self.globals.resolutions;
        t.then_rotate_composed(s1, cross, dot, r.linear, r.angular, r.relative);
        let ends: HashSet<Id<GNode>> = [s, e].into_iter().collect();
        let mut flag = ends.clone();
        self.rigidly_transform_edge_chain(hub, chain, &t, &mut flag);
        let lg = self.globals.linear_accuracy;
        if old > lg {
            let ratio = new / old;
            let f = if 0.001 > ratio { 0.001 } else { minsd(1000.0, ratio) };
            let inverse = 1.0 / f;
            if (f - 1.0).abs() > lg {
                let ray = Ray {
                    origin: s1,
                    direction: perpendicular(d1),
                };
                let mut flag = ends.clone();
                let _ = self.anisotropically_scale_edge_chain_along(hub, chain, ray, f, &mut flag);
            }
            if (inverse - 1.0).abs() > lg {
                let ray = Ray {
                    origin: s1,
                    direction: d1,
                };
                let mut flag = ends;
                let _ = self.anisotropically_scale_edge_chain_along(hub, chain, ray, inverse, &mut flag);
            }
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::is_singular_anisotropic_edge_chain(chain)` (0x82d730): `false` for a chain of one
    /// edge or with no start. Else `true` if each start and end of the chain is within 10·Lg of the ray from the start
    /// p of the first edge towards the end q of the last edge (`D3U_dir2(q − p)`). O(e).
    fn is_singular_anisotropic_edge_chain(&self, hub: Id<GNode>, chain: EdgeChain) -> bool {
        const NAME: &str = "is_singular_anisotropic_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let Some(start) = edges[chain.0].start else {
            return false;
        };
        if chain.0 == chain.1 {
            return false;
        }
        let p = self.point_position(start);
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x82_d730));
        let ray = Ray {
            origin: p,
            direction: (q - p).normalised(),
        };
        let tol = self.globals.linear_accuracy * 10.0;
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            for g in [e.start, e.end] {
                if ray.distance(self.point_position(need(g, NAME, 0x82_d730))) > tol {
                    return false;
                }
            }
        }
        true
    }

    /// `calculate_anisotropic_scaling_centre_for_edge_chain(chain)` (0x82bbc0): the ray of the scale of a chain. The
    /// origin is the midpoint of the start p of the first edge and the end q of the last edge. The direction is
    /// `D3U_dir2(q − p)` if Lg ≤ |q − p|. O(1).
    ///
    /// # Panics
    ///
    /// For |q − p| < Lg: the direction from the tangents of the curves (slots 172 and 173) has no port.
    fn anisotropic_scaling_centre(&self, hub: Id<GNode>, chain: EdgeChain) -> Ray {
        const NAME: &str = "calculate_anisotropic_scaling_centre_for_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let p = self.point_position(need(edges[chain.0].start, NAME, 0x82_bbc0));
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x82_bbc0));
        let v = q - p;
        if self.globals.linear_accuracy > v.length() {
            not_ported(
                "calculate_anisotropic_scaling_centre_for_edge_chain of a chain with equal ends (the tangents of the \
                 curves)",
                0x82_bbc0,
            );
        }
        Ray {
            origin: midpoint(p, q),
            direction: v.normalised(),
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropically_scale_edge_chain(chain, factor)` (0x83d030): the ray of
    /// [`Self::anisotropic_scaling_centre`], and a new flag on the start of the first edge and the end of the last
    /// edge. O(e).
    fn anisotropically_scale_edge_chain(&mut self, hub: Id<GNode>, chain: EdgeChain, factor: f64) -> bool {
        const NAME: &str = "anisotropically_scale_edge_chain";
        let ray = self.anisotropic_scaling_centre(hub, chain);
        let edges = &self.hub_data(hub).internal_edges;
        let s = need(edges[chain.0].start, NAME, 0x83_d030);
        let e = need(edges[chain.1].end, NAME, 0x83_d030);
        let mut flag: HashSet<Id<GNode>> = [s, e].into_iter().collect();
        self.anisotropically_scale_edge_chain_along(hub, chain, ray, factor, &mut flag)
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropically_scale_edge_chain(chain, ray, factor, F)` (0x83c6b0). The result is
    /// `false` if one scale fails. O(e).
    ///
    /// A chain of one edge with a circle (the types 2 and 12) scales the arc ([`Self::scale_arc_edge`]). Else each
    /// edge keeps the positions of its start and end and its value: for a circle or an ellipse
    /// (`calculate_current_value_for_edge`, for an area with +536 at the midpoint of the two ends during the call),
    /// else 0. Then for each edge: the start and the end with no flag F scale along the ray
    /// ([`Self::anisotropically_scale_point`]) and get F, and the curve with no F gets
    /// [`Self::anisotropically_scale_gnode`] and F.
    ///
    /// # Panics
    ///
    /// For a chain of one ellipse edge, and for the stops of the called functions.
    fn anisotropically_scale_edge_chain_along(
        &mut self,
        hub: Id<GNode>,
        chain: EdgeChain,
        ray: Ray,
        factor: f64,
        flag: &mut HashSet<Id<GNode>>,
    ) -> bool {
        const NAME: &str = "anisotropically_scale_edge_chain";
        const ADDRESS: u32 = 0x83_c6b0;
        let edges = self.hub_data(hub).internal_edges.clone();
        if chain.0 == chain.1 {
            let edge = edges[chain.0];
            let curve = need(edge.curve, NAME, ADDRESS);
            match self.geometry(curve).kind.0 {
                2 | 12 => return self.scale_arc_edge(hub, &edge, factor),
                3 => not_ported("anisotropically_scale_ellipse_edge_for_length or _for_area", 0x83_b8f0),
                _ => {}
            }
        }
        let area = self.hub_is_area(hub);
        let indices = self.chain_edges(hub, chain);
        let mut kept: Vec<(Vec2, Vec2, f64)> = Vec::with_capacity(indices.len());
        for &i in &indices {
            let e = edges[i];
            let p = self.point_position(need(e.start, NAME, ADDRESS));
            let q = self.point_position(need(e.end, NAME, ADDRESS));
            let curve = need(e.curve, NAME, ADDRESS);
            let value = if matches!(self.geometry(curve).kind.0, 2 | 3 | 12) {
                let centre = if area {
                    midpoint(p, q)
                } else {
                    self.hub_data(hub).average
                };
                self.calculate_current_value_for_edge(hub, &e, centre)
            } else {
                0.0
            };
            kept.push((p, q, value));
        }
        let mut ok = true;
        for (k, &i) in indices.iter().enumerate() {
            let e = edges[i];
            let start = need(e.start, NAME, ADDRESS);
            let end = need(e.end, NAME, ADDRESS);
            for g in [start, end] {
                if flag.insert(g) {
                    self.anisotropically_scale_point(g, ray, factor);
                }
            }
            let curve = need(e.curve, NAME, ADDRESS);
            if !flag.contains(&curve) {
                let new_start = self.point_position(start);
                let new_end = self.point_position(end);
                let (old_start, old_end, value) = kept[k];
                ok &= self.anisotropically_scale_gnode(
                    hub,
                    &e,
                    curve,
                    ray,
                    factor,
                    value,
                    [old_start, old_end, new_start, new_end],
                    flag,
                );
            }
        }
        ok
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropically_scale_point_geometry(geometry, ray, factor)` (0x830310): with p the
    /// position and c the nearest point of the ray line, the point moves to c + factor·(p − c)
    /// (`transform_current_point_to(q, false)`, slot 219). O(1).
    fn anisotropically_scale_point(&mut self, g: Id<GNode>, ray: Ray, factor: f64) {
        let p = self.point_position(g);
        let c = ray.closest(p);
        let q = c + times(factor, p - c);
        self.ds_translate(g, q - p);
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropically_scale_gnode(edge, g, ray, factor, value, old start, old end, new
    /// start, new end, F)` (0x83c4c0): `g` gets the flag F, then a point scales as a point, a line through its base
    /// point (`anisotropically_scale_line_geometry`, 0x8303e0), and a circle through the new ends
    /// ([`Self::anisotropically_scale_circle`]). Each other type gives `false`. O(1).
    ///
    /// The line: with the base point b, the direction d (`D3U_dir2` of slot 52 with `(true, true)`), and c the nearest
    /// point of the ray line, the new base point is c + factor·(b − c). The new direction is `D3U_dir2` of
    /// factor·d + (1 − factor)·((d % u)·u) for the ray direction u, or d if that vector is not longer than Lg. Then
    /// `transform_line_to` (slot 220).
    ///
    /// # Panics
    ///
    /// For an ellipse (0x83c0d0), a parametric curve (0x831150), a spline (0x830c90), and a conic (0x830f10).
    #[allow(clippy::too_many_arguments)]
    fn anisotropically_scale_gnode(
        &mut self,
        hub: Id<GNode>,
        edge: &Edge,
        g: Id<GNode>,
        ray: Ray,
        factor: f64,
        value: f64,
        [old_start, old_end, new_start, new_end]: [Vec2; 4],
        flag: &mut HashSet<Id<GNode>>,
    ) -> bool {
        flag.insert(g);
        match self.geometry(g).kind.0 {
            0 => {
                self.anisotropically_scale_point(g, ray, factor);
                true
            }
            1 => {
                let view = self.bond_globals().view;
                let geometry = self.bond_geometry(g);
                let b = geometry.line_base_point(&view);
                let d = geometry.line_direction(&view, true, true).normalised();
                let c = ray.closest(b);
                let base = c + times(factor, b - c);
                let s = d.dot(ray.direction);
                let v = times(factor, d) + times(1.0 - factor, times(s, ray.direction));
                let direction = if v.length() <= self.globals.linear_accuracy {
                    d
                } else {
                    v.normalised()
                };
                self.ds_transform_line_to(g, base, direction);
                true
            }
            2 | 12 => {
                self.anisotropically_scale_circle(hub, edge, g, [old_start, old_end, new_start, new_end], value, factor)
            }
            3 => not_ported("anisotropically_scale_ellipse_geometry", 0x83_c0d0),
            4 => not_ported("anisotropically_scale_parametric_gnode", 0x83_1150),
            5 => not_ported("anisotropically_scale_spline_gnode", 0x83_0c90),
            6 => not_ported("anisotropically_scale_conic_gnode", 0x83_0f10),
            _ => false,
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropically_scale_circle_geometry(edge, circle, old start, old end, new start,
    /// new end, value, factor)` (0x82f2b0). O(1).
    ///
    /// With c0 = |old end − old start| and c1 = |new end − new start|: if c0 < Lg and c1 ≥ Lg, `false`. If c0 and c1
    /// are less than Lg, the factor is 1. A length solves the circle for c1·((value / c0 − 1)·factor + 1)
    /// ([`Self::solve_circle_for_required_length`]).
    ///
    /// # Panics
    ///
    /// For an area: `solve_circle_for_required_area` (0x82ee50) has no port.
    fn anisotropically_scale_circle(
        &mut self,
        hub: Id<GNode>,
        edge: &Edge,
        circle: Id<GNode>,
        [old_start, old_end, new_start, new_end]: [Vec2; 4],
        value: f64,
        factor: f64,
    ) -> bool {
        let old = (old_end - old_start).length();
        let new = (new_end - new_start).length();
        let lg = self.globals.linear_accuracy;
        let mut factor = factor;
        if lg > old {
            if lg <= new {
                return false;
            }
            factor = 1.0;
        }
        if self.hub_is_area(hub) {
            not_ported(
                "solve_circle_for_required_area of anisotropically_scale_circle_geometry",
                0x82_ee50,
            );
        }
        let required = new * ((value / old - 1.0) * factor + 1.0);
        self.solve_circle_for_required_length(required, new_start, new_end, circle, edge)
    }

    /// The scale of a chain of one circle edge in `anisotropically_scale_edge_chain` (0x83c6b0):
    /// `anisotropically_scale_arc_edge_for_length(edge, factor)` (0x837880): with the value v of the edge and the
    /// chord c between its start and end, the circle solves for factor·(v − c) + c
    /// ([`Self::solve_circle_for_required_length`]). O(1).
    ///
    /// # Panics
    ///
    /// For an area: `anisotropically_scale_arc_edge_for_area` (0x837960) solves with `solve_circle_for_required_area`
    /// (0x82ee50), which has no port.
    fn scale_arc_edge(&mut self, hub: Id<GNode>, edge: &Edge, factor: f64) -> bool {
        const NAME: &str = "anisotropically_scale_arc_edge_for_length";
        if !self.hub_is_length(hub) {
            not_ported(
                "anisotropically_scale_arc_edge_for_area (solve_circle_for_required_area)",
                0x83_7960,
            );
        }
        let average = self.hub_data(hub).average;
        let value = self.calculate_current_value_for_edge(hub, edge, average);
        let circle = need(edge.curve, NAME, 0x83_7880);
        let p = self.point_position(need(edge.start, NAME, 0x83_7880));
        let q = self.point_position(need(edge.end, NAME, 0x83_7880));
        let chord = (q - p).length();
        self.solve_circle_for_required_length(factor * (value - chord) + chord, p, q, circle, edge)
    }

    /// `DCM2_pgm_loop_hub_g_node::solve_circle_for_required_length(length, p, q, circle, edge)` (0x82eb90): the
    /// circle through `p` and `q` (in the sense of the edge: without the sense, the two change places) with the arc
    /// length `length`. The result is `false` if no circle exists. O(1).
    ///
    /// With m the midpoint, the chord c = |q − p|, and Lg:
    ///
    /// - Lg > c: the circle with the radius length / 2π and the centre m + r·`D3U_dir2(centre − m)`.
    /// - Lg > |length − c| or c > length: `false`.
    /// - Lg > |length − π·(0.5·c)|: the half circle with the centre m and the radius 0.5·c.
    ///
    /// Then `transform_circle_to(centre, r, false)` (slot 221).
    ///
    /// # Panics
    ///
    /// For the other arcs: `solve_for_gibbous_moon_length` (0x82e740) and `solve_for_crescent_moon_length` (0x82e540)
    /// use `DCM2_simple_NR1_solver`, which has no port.
    fn solve_circle_for_required_length(
        &mut self,
        length: f64,
        p: Vec2,
        q: Vec2,
        circle: Id<GNode>,
        edge: &Edge,
    ) -> bool {
        let (p, q) = if edge.sense { (p, q) } else { (q, p) };
        let m = midpoint(p, q);
        let chord = (q - p).length();
        let lg = self.globals.linear_accuracy;
        if lg > chord {
            let view = self.bond_globals().view;
            let centre = self.bond_geometry(circle).value(&view);
            let n = (centre - m).normalised();
            let r = length / std::f64::consts::TAU;
            let c = m + times(r, n);
            self.ds_transform_circle_to(circle, c, r);
            return true;
        }
        if lg > (length - chord).abs() || chord > length {
            return false;
        }
        let half = 0.5 * chord;
        let semi = std::f64::consts::PI * half;
        if lg <= (length - semi).abs() {
            if semi <= length {
                not_ported("solve_for_gibbous_moon_length (DCM2_simple_NR1_solver)", 0x82_e740);
            }
            not_ported("solve_for_crescent_moon_length (DCM2_simple_NR1_solver)", 0x82_e540);
        }
        self.ds_transform_circle_to(circle, m, half);
        true
    }

    /// `DCM2_pgm_loop_hub_g_node::isotropically_scale_open_rim_end_edge_chain(chain, factor)` (0x832060): the centre
    /// of the scale is the end of the last edge of the chain if the chain starts at the first edge, else the start of
    /// its first edge if it ends at the last edge (each excluded from the scale), else (0, 0). T is the identity
    /// scaled by `factor` about the centre (`then_scale`), and the chain scales by T
    /// ([`Self::isotropically_scale_edges`]). O(e).
    fn isotropically_scale_open_rim_end_edge_chain(&mut self, hub: Id<GNode>, chain: EdgeChain, factor: f64) -> bool {
        const NAME: &str = "isotropically_scale_open_rim_end_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let n = edges.len();
        let mut exclude = Vec::new();
        let mut centre = Vec2::ZERO;
        if chain.0 == 0 {
            let g = need(edges[chain.1].end, NAME, 0x83_2060);
            centre = self.point_position(g);
            exclude.push(g);
        } else if chain.1 + 1 == n {
            let g = need(edges[chain.0].start, NAME, 0x83_2060);
            centre = self.point_position(g);
            exclude.push(g);
        }
        let mut t = Transform2d::IDENTITY;
        t.then_scale_about(centre, factor);
        let indices = self.chain_edges(hub, chain);
        self.isotropically_scale_edges(hub, &indices, &exclude, &t);
        true
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropic_compute_for_length(current, required)` (0x83d7f0). The result is not
    /// read by the caller. O(k·e) for the k iterations.
    ///
    /// The tolerance t is Lg·max(current, required) (the larger of the two values, `comisd` with `jbe`), then
    /// `minsd(L, t)` if Lg ≤ t, else Lg. The straight lengths z of the chains of +616 (from 0.0): if t > |z −
    /// required|, each chain of +616 scales by 0.0 and each end chain of +624 by 0.0, and the result is `true` if each
    /// scale is `true`. With no chain of +616, z = 0.0. Else z > required gives `false`, and t > |current − required|
    /// gives `true`.
    ///
    /// Then nine iterations: the derivative D of the chains of +616 (one edge: the `_vsn2` form, more edges: the sum
    /// of the other form), plus the values of the end chains. The factor comes from [`length_factor`] of
    /// current − required and D. Each chain of +616 scales by it, then each end chain of +624 (a failed scale gives
    /// `false` after all the scales of its vector). With the new value w of the chains of +616 plus the end chains,
    /// t > |w − required| gives `true`.
    fn anisotropic_compute_for_length(&mut self, hub: Id<GNode>, current: f64, required: f64) -> bool {
        let lg = self.globals.linear_accuracy;
        let l = self.globals.resolutions.linear;
        let product = if jbe(current, required) {
            lg * required
        } else {
            current * lg
        };
        let tol = if lg > product { lg } else { minsd(l, product) };
        let scale_chains = self.hub_data(hub).scale_chains.clone();
        let end_chains = self.hub_data(hub).end_chains.clone();
        let mut straight = 0.0;
        for &chain in &scale_chains {
            straight += self.straight_line_length(hub, chain);
        }
        if tol > (straight - required).abs() {
            let mut ok = true;
            for &chain in &scale_chains {
                ok &= self.anisotropically_scale_edge_chain(hub, chain, 0.0);
            }
            if !ok {
                return false;
            }
            let mut ok = true;
            for &chain in &end_chains {
                ok &= self.isotropically_scale_open_rim_end_edge_chain(hub, chain, 0.0);
            }
            return ok;
        }
        if straight > required {
            return false;
        }
        let mut diff = current - required;
        if tol > diff.abs() {
            return true;
        }
        let lg_edge = lg;
        for _ in 0..9 {
            let mut derivative = 0.0;
            for &chain in &scale_chains {
                let ray = self.anisotropic_scaling_centre(hub, chain);
                let edges = self.hub_data(hub).internal_edges.clone();
                let chain_derivative = if chain.0 == chain.1 {
                    self.length_derivative_for_edge(&edges[chain.0], ray, true, lg_edge)
                } else {
                    let mut sum = 0.0;
                    for i in self.chain_edges(hub, chain) {
                        sum += self.length_derivative_for_edge(&edges[i], ray, false, lg_edge);
                    }
                    sum
                };
                derivative += chain_derivative;
            }
            let end_value = self.chains_value(hub, &end_chains);
            let s = end_value + derivative;
            let factor = length_factor(diff, s, l);
            let mut ok = true;
            for &chain in &scale_chains {
                ok &= self.anisotropically_scale_edge_chain(hub, chain, factor);
            }
            if !ok {
                return false;
            }
            let mut ok = true;
            for &chain in &end_chains {
                ok &= self.isotropically_scale_open_rim_end_edge_chain(hub, chain, factor);
            }
            if !ok {
                return false;
            }
            let value = self.chains_value(hub, &scale_chains) + self.chains_value(hub, &end_chains);
            diff = value - required;
            if tol > diff.abs() {
                return true;
            }
        }
        false
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_straight_line_length_for_edge_chain(chain)` (0x832630): |p − q| for the
    /// start p of the first edge and the end q of the last edge. O(1).
    fn straight_line_length(&self, hub: Id<GNode>, chain: EdgeChain) -> f64 {
        const NAME: &str = "calculate_straight_line_length_for_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let p = self.point_position(need(edges[chain.0].start, NAME, 0x83_2630));
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x83_2630));
        (p - q).length()
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_anisotropic_scaling_length_derivative_for_edge(edge, ray, vsn2)`
    /// (0x832c40): a line gives [`line_length_derivative`] from the start to the end, and a circle (the type 2)
    /// [`arc_length_derivative`] of the arc from the start to the end (from the end to the start without the sense).
    /// Each other type gives 0. O(1).
    ///
    /// # Panics
    ///
    /// For an ellipse (0x67fda0) and for the parametric curves (0x680080).
    fn length_derivative_for_edge(&self, edge: &Edge, ray: Ray, vsn2: bool, lg: f64) -> f64 {
        const NAME: &str = "calculate_anisotropic_scaling_length_derivative_for_edge";
        const ADDRESS: u32 = 0x83_2c40;
        let curve = need(edge.curve, NAME, ADDRESS);
        match self.geometry(curve).kind.0 {
            1 => {
                let a = self.point_position(need(edge.start, NAME, ADDRESS));
                let b = self.point_position(need(edge.end, NAME, ADDRESS));
                line_length_derivative(a, b, ray.direction, lg)
            }
            2 => {
                let (first, second) = if edge.sense {
                    (edge.start, edge.end)
                } else {
                    (edge.end, edge.start)
                };
                let a = self.point_position(need(first, NAME, ADDRESS));
                let b = self.point_position(need(second, NAME, ADDRESS));
                let view = self.bond_globals().view;
                let circle = self.bond_geometry(curve);
                let arc = super::integrals::arc_length(circle.value(&view), circle.radius(&view), a, b);
                arc_length_derivative(arc, a, b, ray.direction, lg, vsn2)
            }
            3 => not_ported("compute_ellipse_anisotropic_scaling_length_derivative", 0x67_fda0),
            4..=6 | 18..=21 => not_ported("compute_parametric_anisotropic_scaling_length_derivative", 0x68_0080),
            _ => 0.0,
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::anisotropic_compute_for_area(current, required)` (0x83d1c0). The result is not read
    /// by the caller. O(k·e) for the k iterations.
    ///
    /// 1. The triangle areas of the chains of +616 ([`Self::area_triangle`], summed from 0.0) go from the two values.
    /// 2. With a = |current|, b = |required|, and Lg: if Lg·max(√a, √b) > b (the larger root, `comisd` with `jbe`),
    ///    each chain scales by 0.0, and the result is `true` if each scale is `true`.
    /// 3. L > a gives `false`. L > |current − required| gives `true`.
    /// 4. 19 iterations: S is the sum of the areas of the scale ([`Self::scaling_area`]) plus the deviant derivatives
    ///    of the chains. The factor is [`area_factor`] of current − required and S. Each chain scales by it (a failed
    ///    scale gives `false` after all the scales), and the sum w of the local areas
    ///    ([`Self::local_area`]) gives the new difference w − required. L > |w − required| gives `true`.
    ///
    /// # Panics
    ///
    /// For the stops of the called functions.
    fn anisotropic_compute_for_area(&mut self, hub: Id<GNode>, current: f64, required: f64) -> bool {
        let chains = self.hub_data(hub).scale_chains.clone();
        let (mut current, mut required) = (current, required);
        if !chains.is_empty() {
            let mut triangles = 0.0;
            for &chain in &chains {
                triangles += self.area_triangle(hub, chain);
            }
            current -= triangles;
            required -= triangles;
        }
        let a = current.abs();
        let root_a = d3u::maths::sqrt(a);
        let b = required.abs();
        let root_b = d3u::maths::sqrt(b);
        let lg = self.globals.linear_accuracy;
        let larger = if jbe(root_a, root_b) { root_b } else { root_a };
        if lg * larger > b {
            let mut ok = true;
            for &chain in &chains {
                ok &= self.anisotropically_scale_edge_chain(hub, chain, 0.0);
            }
            return ok;
        }
        let l = self.globals.resolutions.linear;
        if l > a {
            return false;
        }
        let mut diff = current - required;
        if l > diff.abs() {
            return true;
        }
        for _ in 0..19 {
            let mut scaling = 0.0;
            for &chain in &chains {
                scaling += self.scaling_area(hub, chain);
            }
            let mut deviant = 0.0;
            for &chain in &chains {
                deviant += self.deviant_derivative(hub, chain);
            }
            let factor = area_factor(diff, scaling + deviant);
            let mut ok = true;
            for &chain in &chains {
                ok &= self.anisotropically_scale_edge_chain(hub, chain, factor);
            }
            if !ok {
                return false;
            }
            let mut local = 0.0;
            for &chain in &chains {
                local += self.local_area(hub, chain);
            }
            diff = local - required;
            if l > diff.abs() {
                return true;
            }
        }
        false
    }

    /// The sign of an area of the hub: negative if the byte +393 of the loop node is 0. O(1).
    fn area_sign(&self, hub: Id<GNode>, v: f64) -> f64 {
        if self.pgm.nodes[self.hub_data(hub).loop_node].flag_393 {
            v
        } else {
            -v
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_area_triangle_for_edge_chain(chain)` (0x8324d0): `((p − A) × (q − A))·0.5`
    /// for the start p of the first edge, the end q of the last edge, and the average position A (+536), negative if
    /// the byte +393 of the loop node is 0. O(1).
    fn area_triangle(&self, hub: Id<GNode>, chain: EdgeChain) -> f64 {
        const NAME: &str = "calculate_area_triangle_for_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let p = self.point_position(need(edges[chain.0].start, NAME, 0x83_24d0));
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x83_24d0));
        let a = self.hub_data(hub).average;
        self.area_sign(hub, (p - a).cross(q - a) * 0.5)
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_anisotropically_scaling_area_for_edge_chain(chain)` (0x837e00): +536
    /// becomes the midpoint of the start of the first edge and the end of the last edge (the function does not write
    /// the old value back). Then the sum (from 0.0) over the edges: a line, an ellipse, a parametric curve, a spline,
    /// and the offsets (the types 1, 3 thru 5, and 18 thru 21) give `calculate_current_value_for_edge`; a circle (the
    /// type 2) gives the area of its chord ([`super::integrals::line_area`] from the start to the end about +536),
    /// negative for an area with the byte +393 at 0; each other type gives 0. O(e).
    fn scaling_area(&mut self, hub: Id<GNode>, chain: EdgeChain) -> f64 {
        const NAME: &str = "calculate_anisotropically_scaling_area_for_edge_chain";
        let edges = self.hub_data(hub).internal_edges.clone();
        let p = self.point_position(need(edges[chain.0].start, NAME, 0x83_7e00));
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x83_7e00));
        let centre = midpoint(p, q);
        self.hub_data_mut(hub).average = centre;
        let mut sum = 0.0;
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            let curve = need(e.curve, NAME, 0x83_7e00);
            let v = match self.geometry(curve).kind.0 {
                1 | 3..=5 | 18..=21 => self.calculate_current_value_for_edge(hub, &e, centre),
                2 => {
                    let a = self.point_position(need(e.start, NAME, 0x83_7e00));
                    let b = self.point_position(need(e.end, NAME, 0x83_7e00));
                    let v = super::integrals::line_area(a, b, centre);
                    if self.hub_is_area(hub) {
                        self.area_sign(hub, v)
                    } else {
                        v
                    }
                }
                _ => 0.0,
            };
            sum += v;
        }
        sum
    }

    /// The deviant derivative of a chain in `anisotropic_compute_for_area` (0x83d1c0): one edge gives
    /// `calculate_deviant_anisotropic_scaling_area_derivative_for_edge(edge, ray, true)` (0x832740), more edges the
    /// sum (from 0.0) of the same values with the other form of the arc function. Both forms are the same:
    /// `compute_arc_deviant_anisotropic_scaling_area_derivative` (0x6806c0, `_vsn2` 0x680750) is the arc area from the
    /// start to the end about their midpoint ([`super::integrals::arc_area`]; from the end to the start, negated,
    /// without the sense). Each other type gives 0. Each value is negative if the byte +393 is 0. O(e).
    fn deviant_derivative(&self, hub: Id<GNode>, chain: EdgeChain) -> f64 {
        const NAME: &str = "calculate_deviant_anisotropic_scaling_area_derivative_for_edge";
        let edges = &self.hub_data(hub).internal_edges;
        let mut sum = 0.0;
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            let curve = need(e.curve, NAME, 0x83_2740);
            let mut v = 0.0;
            if self.geometry(curve).kind.0 == 2 {
                let (first, second) = if e.sense { (e.start, e.end) } else { (e.end, e.start) };
                let a = self.point_position(need(first, NAME, 0x83_2740));
                let b = self.point_position(need(second, NAME, 0x83_2740));
                let view = self.bond_globals().view;
                let circle = self.bond_geometry(curve);
                let l = self.globals.resolutions.linear;
                v = super::integrals::arc_area(circle.value(&view), circle.radius(&view), a, b, midpoint(a, b), l);
                if !e.sense {
                    v = -v;
                }
            }
            sum += self.area_sign(hub, v);
        }
        sum
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_local_area_for_edge_chain(chain)` (0x837a80): the sum (from 0.0) of
    /// `calculate_current_value_for_edge` over the chain with +536 at the midpoint of the start of the first edge and
    /// the end of the last edge, which gets its old value back after the sum. O(e).
    fn local_area(&self, hub: Id<GNode>, chain: EdgeChain) -> f64 {
        const NAME: &str = "calculate_local_area_for_edge_chain";
        let edges = &self.hub_data(hub).internal_edges;
        let q = self.point_position(need(edges[chain.1].end, NAME, 0x83_7a80));
        let p = self.point_position(need(edges[chain.0].start, NAME, 0x83_7a80));
        let centre = midpoint(p, q);
        let mut sum = 0.0;
        for i in self.chain_edges(hub, chain) {
            sum += self.calculate_current_value_for_edge(hub, &edges[i], centre);
        }
        sum
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_factors_keep_their_limits() {
        assert_eq!(area_factor(0.95, 1.0), 0.1);
        assert_eq!(area_factor(1.0, 1.0), -0.1);
        assert_eq!(area_factor(1.05, 1.0), -0.1);
        assert_eq!(area_factor(-20.0, 1.0), 10.0);
        assert_eq!(area_factor(30.0, 1.0), -10.0);
        assert_eq!(area_factor(0.5, 1.0), 0.5);
        assert_eq!(length_factor(0.5, 1.0, 1e-8), 0.5);
        assert_eq!(length_factor(2.0, 1.0, 1e-8), 0.1);
        assert_eq!(length_factor(-20.0, 1.0, 1e-8), 10.0);
        assert_eq!(length_factor(1.0, 0.0, 1e-8), 10.0);
    }

    #[test]
    fn a_ray_gives_its_nearest_point_and_the_distance() {
        let ray = Ray {
            origin: Vec2::new(1.0, 1.0),
            direction: Vec2::new(1.0, 0.0),
        };
        assert_eq!(ray.closest(Vec2::new(3.0, 4.0)), Vec2::new(3.0, 1.0));
        assert_eq!(ray.distance(Vec2::new(3.0, 4.0)), 3.0);
        assert_eq!(perpendicular(Vec2::new(0.0, 1.0)), Vec2::new(1.0, -0.0));
    }

    #[test]
    fn the_derivatives_of_a_line_and_an_arc() {
        // A line across the ray direction keeps its length under the scale: the derivative is the length.
        let u = Vec2::new(1.0, 0.0);
        let d = line_length_derivative(Vec2::new(0.0, 0.0), Vec2::new(0.0, 2.0), u, 1e-9);
        assert_eq!(d, 2.0);
        // A line along the ray direction gives 0.
        assert_eq!(line_length_derivative(Vec2::ZERO, Vec2::new(2.0, 0.0), u, 1e-9), 0.0);
        assert_eq!(
            arc_length_derivative(3.0, Vec2::ZERO, Vec2::new(2.0, 0.0), u, 1e-9, true),
            1.0
        );
        assert_eq!(
            arc_length_derivative(3.0, Vec2::ZERO, Vec2::new(2.0, 0.0), u, 1e-9, false),
            1.0
        );
    }
}
