//! The compute of a loop hub: slot 185 (`DCM2_pgm_loop_hub_g_node::compute`, 0x840fb0), the isotropic compute
//! (`isotropic_compute`, 0x83e800), and the value of the loop (`calculate_current_value`, 0x838a20).
//!
//! # The original
//!
//! The isotropic compute scales the rim about the centre that `isotropically_resolvable` (0x834000) found, by the
//! factor that gives the loop its value: the ratio of the value and the present value for a length, and its square
//! root for an area. First it moves the rim with the transform of the centre point (if that point moved), and the
//! dependee solver of the computing g nodes (+672) puts the end points onto their curves. It tries three times,
//! and the satisfied tests of the d nodes between the computing g nodes (+664) decide.
//!
//! # The port
//!
//! The edges are the internal edges of the hub (+560). A chain is a pair of edge indices, as in
//! [`super::hub_aniso`]. The paths with no port stop with their addresses: the jiggle of a singular rim, the centre
//! of a rim with no centre point and less than two centre lines (`get_point_gnode_to_move_least`, 0x834ac0), the
//! translation compute, the variable of a loop, and the edges of the ellipses, the parametric curves, and the offset
//! curves. The anisotropic compute is in [`super::hub_aniso_compute`]. The centroid of a centroid hub comes from the
//! line integrals of the internal edges ([`super::integrals`]).

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::hub_aniso::EdgeChain;
use super::loops::{Edge, LoopKind};
use super::not_ported;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::GNode;

/// The internal status 13 (`UNDER_DEF`) of slot 29.
const UNDER_DEF: i32 = 13;

/// The integrand of a line integral of an area or a centroid on a spline: the kind (+12) of the computer.
#[derive(Clone, Copy, Debug)]
enum SplineIntegrand {
    /// The kind 2: the area about the centre (+40)
    Area(Vec2),
    /// The kinds 4 (the coordinate 0) and 5 (the coordinate 1): the moment of the area about the centre
    Centroid(Vec2, i32),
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

impl<F: Application> System<F> {
    /// Slot 185 (`compute`) of a hub: `DCM2_pgm_loop_hub_g_node::compute(args)` (0x840fb0). O(e·b).
    ///
    /// - The case 1 gives the status 13 (slot 29) and `true`, and the case 4 gives `true`.
    /// - The cases 2 and 3: [`Self::isotropic_compute`] and [`Self::anisotropic_compute`] (0x8409b0). A `false` result
    ///   gives the worst t status 0 to the hub and to the computed rim nodes ([`Self::computed_rim_gnodes`]), and
    ///   `false`. Else, with the value v of the loop (+336),
    ///   the present value w, d = |v − w|, and Lg (g2 globals +88): for a length, t = |v|·Lg and s = 0; for an area,
    ///   t = √|v|·Lg and s = |√|v| − √|w||. t > d gives the worst t status 2. Else L > d, or an area with L > s,
    ///   gives 1, and each other result the t status 0 and `false`. Then slot 186 (`restore_graph`) of the hub and of
    ///   each computed rim node, and `true`.
    /// - Each other case gives the worst t status 0 to the hub and to the computed rim nodes, and `false`.
    ///
    /// # Panics
    ///
    /// For the case 5 (`translation_compute` 0x83eed0), for the variable of a loop, and for the stops of
    /// [`Self::isotropic_compute`] and [`Self::anisotropic_compute`].
    pub(crate) fn hub_compute(&mut self, hub: Id<GNode>) -> bool {
        let value = match self.hub_data(hub).case {
            1 => {
                self.set_g_status(hub, UNDER_DEF);
                return true;
            }
            4 => return true,
            2 => self.isotropic_compute(hub, 1),
            3 => self.anisotropic_compute(hub),
            5 => not_ported("DCM2_pgm_centroid_hub_g_node::translation_compute", 0x83_eed0),
            _ => None,
        };
        let Some(current) = value else {
            self.set_worst_t_status_on_hub(hub, TStatus::Failed);
            return false;
        };
        let target = self.loop_target(hub);
        let diff = (target - current).abs();
        let magnitude = target.abs();
        let lg = self.globals.linear_accuracy;
        let area = self.hub_is_area(hub);
        let (threshold, root_diff) = if area {
            let root = d3u::maths::sqrt(magnitude);
            let other = d3u::maths::sqrt(current.abs());
            ((d3u::maths::sqrt(magnitude) * lg), (root - other).abs())
        } else {
            (magnitude * lg, 0.0)
        };
        let status = if threshold > diff {
            TStatus::Exact
        } else {
            let l = self.globals.resolutions.linear;
            if l <= diff && (!area || l <= root_diff) {
                self.set_worst_t_status_on_hub(hub, TStatus::Failed);
                return false;
            }
            TStatus::Resolution
        };
        self.set_worst_t_status_on_hub(hub, status);
        self.restore_graph(hub);
        for g in self.computed_rim_gnodes(hub) {
            self.restore_graph(g);
        }
        true
    }

    /// The CENTROID path (the d node type 81) of `DCM2_rigid_set_g_compute(h, root, prop, b4, T, null)` (0x2fa020,
    /// `LABEL_28`). O(1) plus the value of the centroid.
    ///
    /// The partner g node of the bond `h` must be a centroid hub (slot 148, `cast_pgm_centroid_hub_g_node`), and the
    /// geometry of the g node of `h` must be a point. Then `calculate_current_value(1, k, &ok)` of the hub
    /// ([`Self::centroid_current_value`]) gives x (k = 0) and y (k = 1). With the two values, T gets
    /// `then_translate((x, y))` and the t status is 2. Each other case gives the t status 0.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::centroid_current_value`].
    pub(crate) fn centroid_rigid_set_g_compute(
        &mut self,
        h: Id<crate::system::nodes::Bond>,
        t: &mut Transform2d,
    ) -> TStatus {
        let partner = self.other_node(h);
        let centroid = self.g_nodes[partner].pgm_hub.as_deref().is_some_and(|d| d.centroid);
        let point = self.geometry(self.bonds[h].g_node).kind == GeometryKind::POINT;
        if !(centroid && point) {
            return TStatus::Failed;
        }
        let Some(x) = self.centroid_current_value(partner, 0) else {
            return TStatus::Failed;
        };
        let Some(y) = self.centroid_current_value(partner, 1) else {
            return TStatus::Failed;
        };
        t.then_translate(Vec2::new(x, y));
        TStatus::Exact
    }

    /// `DCM2_pgm_centroid_hub_g_node::calculate_current_value(1, k, &ok)` (0x8393d0) of the centroid hub `hub`: the
    /// coordinate k of the centroid, or `None` for `ok` = 0. O(1).
    ///
    /// With the byte +394 of the loop node (the third flag of slot 18), the value is the double result of slot 96 of
    /// the profile manager (`calculate_current_value(frustum, k)`), after `compute_dependees` of the dependee solver
    /// of the hub. Else the centroid comes from the line integrals of the internal edges (0x838c00).
    ///
    /// The conditions of the compute of the dependee solver (the field +2864 of the partition and the byte +373 of the
    /// manager globals) are clear in a compute, as for the value of a loop (0x8381c0).
    ///
    /// # Panics
    ///
    /// Without the byte +394: the integrals of the centroid (0x838c00) have no port. Also for the stops of the
    /// dependee solver.
    fn centroid_current_value(&mut self, hub: Id<GNode>, k: i32) -> Option<f64> {
        let node = self.hub_data(hub).loop_node;
        if self.pgm.nodes[node].flag_394 {
            let solver = self.g_nodes[hub].dependee_solver;
            if let Some(id) = solver {
                let _ = self.compute_dependees(id);
            }
            let value = self.trimmed_loop_value(hub, k);
            if let Some(id) = solver {
                self.ds_reset(id);
            }
            return Some(value);
        }
        self.centroid_of_edges(hub, k)
    }

    /// `DCM2_pgm_centroid_hub_g_node::calculate_current_value(1, k, &ok)` (0x838c00, the part of 0x8393d0 without
    /// the byte +394) of the centroid hub `hub`: the coordinate k of the centroid of the internal edges (+560)
    /// relative to the centroid point, or `None` for `ok` = 0. O(e).
    ///
    /// A is the average position of the rim ([`Self::calculate_average_position`], not written into +536). For each
    /// edge from the first, the area a and the moment m (the coordinate k of the centroid times the area) about A:
    ///
    /// - A line: [`super::integrals::line_area`] and [`super::integrals::line_centroid_times_area`] from the start
    ///   to the end (slot 400 of the two points).
    /// - A circle with a start point: [`super::integrals::arc_area`] and
    ///   [`super::integrals::arc_centroid_times_area`] from the start to the end with the sense (+8), else from the
    ///   end to the start with the negated values.
    /// - A circle with no start point: a = 0.0 + π·r·r, and m = π·r·r·(c − A)ₖ + 0.0, with the centre c.
    /// - An ellipse: the parameters s and e of `ellipse_start_and_end_parameters`, then
    ///   `compute_elliptical_arc_area` (0x67fb00, which calls `compute_parametric_area` 0x67f5a0) and
    ///   `compute_parametric_centroid_times_area` (0x67ee30): the order 6 with the recursive halves to the tolerance
    ///   Lg (g2 globals +88), the area integrand and the integrand of the kind 4 or 5
    ///   ([`super::integrals::centroid_integrand`]). A failure of one of the two makes `ok` 0. The two values become
    ///   negative without the sense (+8).
    /// - A spline: the same with s and e of [`Self::parametric_start_and_end_parameters`] and
    ///   [`Self::spline_integral`].
    /// - Each other type that is not a parametric curve gives 0 and 0.
    ///
    /// The sums S of a and M of m start at 0.0. P is the centroid point: the g node of the other bond of the first
    /// spoke of the type 81 from the head of the bond list of the hub (`get_centroid_point`). If L·L > |S|, with the
    /// linear resolution L (manager globals +88), `ok` is 0 (the original returns 1.0). Else the value is
    /// `M / S + Aₖ − Pₖ`.
    ///
    /// # Panics
    ///
    /// For a parametric curve of the application, a conic, or an offset curve (`compute_parametric_area` and
    /// `compute_parametric_centroid_times_area` 0x67ee30), for the stops of the spline functions, for
    /// a line or an arc with no start or end point (the original reads a null g node), and for a hub with no spoke of
    /// the type 81.
    fn centroid_of_edges(&self, hub: Id<GNode>, k: i32) -> Option<f64> {
        const NAME: &str = "DCM2_pgm_centroid_hub_g_node::calculate_current_value";
        const ADDRESS: u32 = 0x83_8c00;
        let average = self.calculate_average_position(hub);
        let view = self.bond_globals().view;
        let pick = |v: Vec2| if k == 1 { v.y } else { v.x };
        let mut area = 0.0;
        let mut moment = 0.0;
        let mut ok = true;
        for e in &self.hub_data(hub).internal_edges {
            let curve = need(e.curve, NAME, ADDRESS);
            let (a, m) = match self.geometry(curve).kind.0 {
                1 => {
                    let p = self.bond_geometry(need(e.start, NAME, ADDRESS)).value(&view);
                    let q = self.bond_geometry(need(e.end, NAME, ADDRESS)).value(&view);
                    (
                        super::integrals::line_area(p, q, average),
                        super::integrals::line_centroid_times_area(p, q, average, k),
                    )
                }
                2 => {
                    let circle = self.bond_geometry(curve);
                    let (c, r) = (circle.value(&view), circle.radius(&view));
                    if let Some(start) = e.start {
                        let p = self.bond_geometry(start).value(&view);
                        let q = self.bond_geometry(need(e.end, NAME, ADDRESS)).value(&view);
                        let linear = self.globals.resolutions.linear;
                        if e.sense {
                            (
                                super::integrals::arc_area(c, r, p, q, average, linear),
                                super::integrals::arc_centroid_times_area(c, r, p, q, average, k),
                            )
                        } else {
                            (
                                -super::integrals::arc_area(c, r, q, p, average, linear),
                                -super::integrals::arc_centroid_times_area(c, r, q, p, average, k),
                            )
                        }
                    } else {
                        let v = pick(c - average);
                        let full = std::f64::consts::PI * r * r;
                        (0.0 + full, full * v + 0.0)
                    }
                }
                3 => {
                    let (s, end) = self.ellipse_start_and_end_parameters(e, curve);
                    let lg = self.globals.linear_accuracy;
                    let ellipse = self.bond_geometry(curve);
                    let mut computer = super::integrals::LineIntegral::new(super::integrals::gl_table(), 6, lg);
                    let (ok_area, a) = computer.pieces(
                        &mut |t: f64, _: bool| {
                            let d = ellipse.slot_61_ellipse(&view, t, true, lg);
                            super::integrals::area_integrand(d.point, d.first, average)
                        },
                        s,
                        end,
                        &[],
                        true,
                    );
                    let (ok_moment, m) = computer.pieces(
                        &mut |t: f64, _: bool| {
                            let d = ellipse.slot_61_ellipse(&view, t, true, lg);
                            super::integrals::centroid_integrand(d.point, d.first, average, k)
                        },
                        s,
                        end,
                        &[],
                        true,
                    );
                    ok &= ok_area && ok_moment;
                    if e.sense { (a, m) } else { (-a, -m) }
                }
                5 => {
                    let (s, end) = self.parametric_start_and_end_parameters(e, curve);
                    let (ok_area, a) = self.spline_integral(curve, s, end, SplineIntegrand::Area(average));
                    let (ok_moment, m) = self.spline_integral(curve, s, end, SplineIntegrand::Centroid(average, k));
                    ok &= ok_area && ok_moment;
                    if e.sense { (a, m) } else { (-a, -m) }
                }
                4 | 6 | 18..=21 => not_ported(
                    "the centroid of a parametric curve of the application, a conic, or an offset curve \
                     (compute_parametric_area and compute_parametric_centroid_times_area)",
                    0x67_ee30,
                ),
                _ => (0.0, 0.0),
            };
            area += a;
            moment += m;
        }
        let point = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[hub].bonds)
            .into_iter()
            .find(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 81)
            .map(|h| self.other_node(h))
            .unwrap_or_else(|| not_ported(&format!("{NAME} of a hub with no centroid spoke"), ADDRESS));
        let p = self.bond_geometry(point).value(&view);
        let l = self.globals.resolutions.linear;
        if !ok || l * l > area.abs() {
            return None;
        }
        Some(moment / area + pick(average) - pick(p))
    }

    /// `set_worst_t_status(t)` of the hub and `set_worst_t_status_on_computed_nodes(t)` (0x838640). O(e).
    fn set_worst_t_status_on_hub(&mut self, hub: Id<GNode>, t: TStatus) {
        self.set_worst_t_status(hub, t);
        for g in self.computed_rim_gnodes(hub) {
            self.set_worst_t_status(g, t);
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::stack_computed_rim_gnodes(stack)` (0x838980) and the pops of its two callers: the
    /// unique rim g nodes ([`Self::unique_rim_gnodes`]) in the sequence of their pushes, with each node whose
    /// computing object (+304, else the node) is the computing object H of the hub (else the hub), or has a plan
    /// sequence number (+320) not more than the one of H. A node with a numeric record (+296) also goes; no node has
    /// one in the compute. Empty if the sequence number of H is 0 or less. O(e).
    pub(crate) fn computed_rim_gnodes(&self, hub: Id<GNode>) -> Vec<Id<GNode>> {
        let h = self.g_nodes[hub].computing_object.unwrap_or(hub);
        let sequence = self.g_nodes[h].sequence;
        if sequence <= 0 {
            return Vec::new();
        }
        self.unique_rim_gnodes(hub)
            .into_iter()
            .filter(|&g| {
                let o = self.g_nodes[g].computing_object.unwrap_or(g);
                o == h || sequence >= self.g_nodes[o].sequence
            })
            .collect()
    }

    /// The value of the loop of the hub: the variable (`DCM2_variable_g_node::value` of the r node at the head of
    /// +176, if it is active), else +336 of the loop node. O(1).
    ///
    /// # Panics
    ///
    /// For an active r bond: the variable of a loop dimension has no port.
    pub(super) fn loop_target(&self, hub: Id<GNode>) -> f64 {
        let active = self.g_nodes[hub]
            .radius_bonds
            .and_then(|list| self.radius_bond_lists[list].head())
            .is_some_and(|h| !self.radius_bonds[h].passive);
        if active {
            not_ported(
                "the value of the variable of a loop dimension in DCM2_pgm_loop_hub_g_node::compute",
                0x84_0fb0,
            );
        }
        self.pgm.nodes[self.hub_data(hub).loop_node].value
    }

    /// Slot 336 of the loop node (`a_pgm_loop_area_d_node`): `true` for an area. O(1).
    pub(super) fn hub_is_area(&self, hub: Id<GNode>) -> bool {
        matches!(self.pgm.nodes[self.hub_data(hub).loop_node].kind, LoopKind::Area)
    }

    /// Slot 335 of the loop node (`a_pgm_loop_length_d_node`): `true` for a length. O(1).
    pub(super) fn hub_is_length(&self, hub: Id<GNode>) -> bool {
        matches!(self.pgm.nodes[self.hub_data(hub).loop_node].kind, LoopKind::Length)
    }

    /// `DCM2_pgm_loop_hub_g_node::isotropic_compute(level, &value)` (0x83e800) of the hub `hub`: the present value of
    /// the loop after the scale, or `None`. O(e·b) for each level.
    ///
    /// 1. The level 1 only: the chain of all internal edges gets the transform of the centre point
    ///    ([`Self::transform_propagate_onto_isotropic_edge_chain`]). A singular chain stops.
    /// 2. `compute_dependees` and `update_originals_from_copies` of the solver +672.
    /// 3. w = `calculate_current_value(1, 0, 0)`. Lg > w gives `None`. A negative value v of the loop gives `None` if
    ///    −Lg > v, else v becomes −v. The factor is v / w for a length, and √(v / w) for an area.
    /// 4. The rim scales about the centre ([`Self::isotropic_scaling_centre`], [`Self::isotropically_scale_rim`]).
    /// 5. w' = `calculate_current_value(1, 0, 0)`. If L > |w' − v| and each d node of +664 (from the top) is satisfied
    ///    (slot 107), the result is w'. Else the levels 1 and 2 try the next level. At the level 3, an area with L >
    ///    |√|w'| − √|v||, and each d node satisfied, gives w'. Else `None`.
    ///
    /// # Panics
    ///
    /// For a singular chain (`jiggle_from_singular_isotropic_edge_chain`, 0x82d120), with no solver +672, and for the
    /// stops of the called functions.
    fn isotropic_compute(&mut self, hub: Id<GNode>, level: i32) -> Option<f64> {
        if level == 1 {
            let n = self.hub_data(hub).internal_edges.len();
            let chain = (0, n.saturating_sub(1));
            let centre = self.hub_data(hub).centre_point;
            self.transform_propagate_onto_isotropic_edge_chain(hub, chain, centre);
            if self.is_singular_isotropic_edge_chain(hub, chain) {
                not_ported(
                    "DCM2_pgm_loop_hub_g_node::jiggle_from_singular_isotropic_edge_chain",
                    0x82_d120,
                );
            }
        }
        let solver = self
            .hub_data(hub)
            .solver
            .unwrap_or_else(|| not_ported("isotropic_compute with no dependee solver (+672)", 0x83_e800));
        self.compute_dependees(solver);
        self.update_originals_from_copies(solver);
        let current = self.calculate_current_value(hub);
        let mut target = self.loop_target(hub);
        let lg = self.globals.linear_accuracy;
        if lg > current {
            return None;
        }
        if target < 0.0 {
            if -lg > target {
                return None;
            }
            target = -target;
        }
        let mut factor = target / current;
        if !self.hub_is_length(hub) {
            factor = d3u::maths::sqrt(factor);
        }
        let centre = self.isotropic_scaling_centre(hub);
        self.isotropically_scale_rim(hub, centre, factor);
        let after = self.calculate_current_value(hub);
        let l = self.globals.resolutions.linear;
        if l > (after - target).abs() && self.computing_d_satisfied(hub) {
            return Some(after);
        }
        if level <= 2 {
            return self.isotropic_compute(hub, level + 1);
        }
        if self.hub_is_area(hub) {
            let a = d3u::maths::sqrt(after.abs());
            let b = d3u::maths::sqrt(target.abs());
            if l > (a - b).abs() && self.computing_d_satisfied(hub) {
                return Some(after);
            }
        }
        None
    }

    /// Slot 107 (`satisfied(0, 0, 0)`) of each d node of the stack +664, from the top: `true` if each one is
    /// satisfied. O(d).
    pub(super) fn computing_d_satisfied(&self, hub: Id<GNode>) -> bool {
        self.hub_data(hub)
            .computing_d
            .iter()
            .rev()
            .all(|&d| self.d_node_satisfied(d))
    }

    /// `DCM2_pgm_loop_hub_g_node::transform_propagate_onto_isotropic_edge_chain(chain, centre)` (0x83e5d0): with a
    /// centre point, its transform T in the present state (`DCM2_geometry::transform`) moves the chain rigidly
    /// ([`Self::rigidly_transform_edge_chain`]), and the centre point has the flag first. O(e).
    pub(super) fn transform_propagate_onto_isotropic_edge_chain(
        &mut self,
        hub: Id<GNode>,
        chain: EdgeChain,
        centre: Option<Id<GNode>>,
    ) {
        let Some(centre) = centre else {
            return;
        };
        let t = self.geometry_transform(centre);
        let mut flag: HashSet<Id<GNode>> = HashSet::new();
        flag.insert(centre);
        self.rigidly_transform_edge_chain(hub, chain, &t, &mut flag);
    }

    /// `DCM2_pgm_loop_hub_g_node::rigidly_transform_edge_chain(chain, T, F)` (0x83ec60): the supporting g nodes
    /// (+656) get a second flag S. Then for each edge of the chain: the start, the curve, and the end that do not
    /// have F get it. Each one with no S moves by T (slot 38 of its geometry, `apply_transform(T, false)`; for the
    /// curve `rigidly_transform_gnode`, 0x8312f0). O(e).
    ///
    /// # Panics
    ///
    /// For an edge with no start or end point, and for a regenerated parametric curve with no S
    /// (`stack_all_dependees` and `regenerate_during_compute`).
    pub(super) fn rigidly_transform_edge_chain(
        &mut self,
        hub: Id<GNode>,
        chain: EdgeChain,
        t: &Transform2d,
        flag: &mut HashSet<Id<GNode>>,
    ) {
        const NAME: &str = "rigidly_transform_edge_chain";
        let supporting: HashSet<Id<GNode>> = self.hub_data(hub).supporting.iter().copied().collect();
        let edges = self.hub_data(hub).internal_edges.clone();
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            let start = need(e.start, NAME, 0x83_ec60);
            let curve = need(e.curve, NAME, 0x83_ec60);
            let end = need(e.end, NAME, 0x83_ec60);
            for (g, is_curve) in [(start, false), (curve, true), (end, false)] {
                if !flag.insert(g) || supporting.contains(&g) {
                    continue;
                }
                if is_curve && self.a_regenerated_parametric(g, false) {
                    not_ported(
                        "rigidly_transform_gnode of a regenerated parametric curve (stack_all_dependees)",
                        0x83_12f0,
                    );
                }
                self.gm_transform(g, t);
            }
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::is_singular_isotropic_edge_chain(chain)` (0x82cfb0): `true` if each start and end
    /// of the chain is within 10·Lg of the start p of the first edge (`length` of the difference, slot 50 of each
    /// geometry). `false` with no start of the first edge. O(e).
    pub(super) fn is_singular_isotropic_edge_chain(&self, hub: Id<GNode>, chain: EdgeChain) -> bool {
        let edges = &self.hub_data(hub).internal_edges;
        let Some(first) = edges[chain.0].start else {
            return false;
        };
        let view = self.bond_globals().view;
        let tol = self.globals.linear_accuracy * 10.0;
        let p = self.bond_geometry(first).value(&view);
        for i in self.chain_edges(hub, chain) {
            let e = edges[i];
            for g in [e.start, e.end] {
                let g = need(g, "is_singular_isotropic_edge_chain", 0x82_cfb0);
                if (self.bond_geometry(g).value(&view) - p).length() > tol {
                    return false;
                }
            }
        }
        true
    }

    /// `DCM2_pgm_loop_hub_g_node::get_isotropic_scaling_centre_position()` (0x839500). O(e).
    ///
    /// The position of the centre point (+584). Else with a first centre line (+592): the intersection of the two
    /// centre lines (`DCM2_lines_intersect`), else the projection (`DCM2_gm_projected_point`) onto the first line of
    /// the point that moves least ([`Self::point_gnode_to_move_least`]). With no centre line: the position of the
    /// point that moves least, else the average position of the rim ([`Self::calculate_average_position`]). Only a
    /// second centre line gives (0, 0).
    ///
    /// # Panics
    ///
    /// For one centre line and no point that moves least: the original reads a null g node.
    fn isotropic_scaling_centre(&self, hub: Id<GNode>) -> Vec2 {
        let data = self.hub_data(hub);
        let globals = self.bond_globals();
        let view = globals.view;
        if let Some(p) = data.centre_point {
            return self.bond_geometry(p).value(&view);
        }
        match data.centre_lines {
            [Some(a), second] => {
                let ga = self.bond_geometry(a);
                if let Some(b) = second
                    && let Some(x) = crate::construct::midstar::lines_intersect(&ga, &self.bond_geometry(b), &view)
                {
                    return x;
                }
                let Some(p) = self.point_gnode_to_move_least(hub) else {
                    not_ported(
                        "get_isotropic_scaling_centre_position of one centre line and no point that moves least (the \
                         original reads a null g node)",
                        0x83_9500,
                    );
                };
                let q = self.bond_geometry(p).value(&view);
                crate::measure::dimension_points::gm_projected_point(q, &ga, &globals).0
            }
            [None, Some(_)] => Vec2::ZERO,
            [None, None] => match self.point_gnode_to_move_least(hub) {
                Some(p) => self.bond_geometry(p).value(&view),
                None => self.calculate_average_position(hub),
            },
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::get_point_gnode_to_move_least()` (0x834ac0): the rim point that the resolving
    /// biases prefer to keep, or `None`. O(e).
    ///
    /// The walk keeps the best node B, its edge, and its bias (the start is the kind 0 with the weight 9e99). For
    /// each internal edge, the start, the curve, and the end that are not null and not done get the compare
    /// (`resolving_bias_compare(B, node, L)`, [`crate::resolve::bias::ResolveBias::compare`]) of their bias
    /// (`resolving_bias`, the record +520, else the kind 1 and the weight 0). The result 1 takes the node. A tie takes
    /// the start or the end unless B is a point, and the curve only with no B.
    ///
    /// Then a B that is not a point becomes the start of its edge, unless the next edge (a different edge with a
    /// curve and a start) exists: then the start of the next edge if the compare of the bias of its curve with the
    /// bias of B is a tie, else the start of the edge of B. The result is B only if it is a point.
    fn point_gnode_to_move_least(&self, hub: Id<GNode>) -> Option<Id<GNode>> {
        let edges = &self.hub_data(hub).internal_edges;
        let l = self.globals.resolutions.linear;
        let bias = |g: Id<GNode>| {
            let (kind, weight) = self.g_nodes[g].active_bias.unwrap_or((1, 0.0));
            crate::resolve::bias::ResolveBias {
                kind: crate::resolve::bias::BiasKind(kind),
                weight,
            }
        };
        let is_point = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::POINT;
        let mut done: HashSet<Id<GNode>> = HashSet::new();
        let mut best: Option<(Id<GNode>, usize)> = None;
        let mut best_bias = crate::resolve::bias::ResolveBias {
            kind: crate::resolve::bias::BiasKind(0),
            weight: 9.0e99,
        };
        for (i, e) in edges.iter().enumerate() {
            for (g, curve) in [(e.start, false), (e.curve, true), (e.end, false)] {
                let Some(g) = g else {
                    continue;
                };
                if !done.insert(g) {
                    continue;
                }
                let b = bias(g);
                let take = match best_bias.compare(&b, l) {
                    1 => true,
                    0 if curve => best.is_none(),
                    0 => best.is_none_or(|(x, _)| !is_point(x)),
                    _ => false,
                };
                if take {
                    best = Some((g, i));
                    best_bias = b;
                }
            }
        }
        let (mut node, i) = best?;
        if !is_point(node) {
            let next = self.hub_edge_next(hub, i).filter(|&j| j != i);
            match next.map(|j| edges[j]) {
                Some(n) if n.curve.is_some() && n.start.is_some() => {
                    let curve = n.curve.expect("the test above");
                    node = if bias(curve).compare(&bias(node), l) != 0 {
                        edges[i].start?
                    } else {
                        n.start.expect("the test above")
                    };
                }
                _ => {
                    if let Some(s) = edges[i].start {
                        node = s;
                    }
                }
            }
        }
        is_point(node).then_some(node)
    }

    /// `DCM2_pgm_loop_hub_g_node::isotropically_scale_rim_geometries(centre, factor)` (0x831df0) with
    /// `isotropically_scale_edge_chain` (0x8314a0): T is the identity scaled by `factor` about `centre`
    /// (`then_scale`). The centre point and the centre lines are excluded. Then for each internal edge: the start
    /// (if not null), the curve, and the end (if not null) that are not excluded or done get
    /// `DCM2_geometry::apply_scale_transform(T, false)`. O(e).
    ///
    /// # Panics
    ///
    /// For a regenerated parametric curve: `stack_all_dependees` and `regenerate_during_compute`.
    fn isotropically_scale_rim(&mut self, hub: Id<GNode>, centre: Vec2, factor: f64) {
        let mut t = Transform2d::IDENTITY;
        t.then_scale_about(centre, factor);
        let data = self.hub_data(hub);
        let exclude: Vec<Id<GNode>> = [data.centre_point, data.centre_lines[0], data.centre_lines[1]]
            .into_iter()
            .flatten()
            .collect();
        let all: Vec<usize> = (0..data.internal_edges.len()).collect();
        self.isotropically_scale_edges(hub, &all, &exclude, &t);
    }

    /// `DCM2_pgm_loop_hub_g_node::isotropically_scale_edge_chain(chain, T, stack)` (0x8314a0) on the internal edges
    /// `indices`: the nodes of `exclude` get the flag first. Then for each edge: the start (if not null), the curve,
    /// and the end (if not null) with no flag get `DCM2_geometry::apply_scale_transform(T, false)` and the flag.
    /// O(e).
    ///
    /// # Panics
    ///
    /// For a regenerated parametric curve: `stack_all_dependees` and `regenerate_during_compute`.
    pub(super) fn isotropically_scale_edges(
        &mut self,
        hub: Id<GNode>,
        indices: &[usize],
        exclude: &[Id<GNode>],
        t: &Transform2d,
    ) {
        let mut done: HashSet<Id<GNode>> = exclude.iter().copied().collect();
        let all = &self.hub_data(hub).internal_edges;
        let edges: Vec<Edge> = indices.iter().map(|&i| all[i]).collect();
        for e in edges {
            let curve = need(e.curve, "isotropically_scale_edge_chain", 0x83_14a0);
            for (g, is_curve) in [(e.start, false), (Some(curve), true), (e.end, false)] {
                let Some(g) = g else {
                    continue;
                };
                if !done.insert(g) {
                    continue;
                }
                if is_curve && self.a_regenerated_parametric(g, false) {
                    not_ported(
                        "isotropically_scale_edge_chain of a regenerated parametric curve (stack_all_dependees)",
                        0x83_14a0,
                    );
                }
                self.scale_transform_geometry(g, t);
            }
        }
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_current_value(1, 0, null)` (slot 368, 0x838a20) of the hub `hub`: the sum
    /// of [`Self::calculate_current_value_for_edge`] over the internal edges, from the first. An area first writes
    /// the average position of the rim (+536, [`Self::calculate_average_position`]). O(e).
    pub(crate) fn calculate_current_value(&mut self, hub: Id<GNode>) -> f64 {
        let (value, average) = self.current_value_of_edges(hub, false);
        if let Some(average) = average {
            self.hub_data_mut(hub).average = average;
        }
        value
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_current_value(0, 0, null)` (slot 368, 0x838a20) of the hub `hub`: the sum
    /// of [`Self::calculate_current_value_for_edge`] over the edges of the loop node (+352 of the loop node at +528),
    /// from the first. An area (slot 336 of the loop node) first writes the average position of the rim (+536). O(e).
    pub(crate) fn calculate_current_value_of_loop(&mut self, hub: Id<GNode>) -> f64 {
        if self.hub_is_area(hub) {
            let average = self.calculate_average_position(hub);
            self.hub_data_mut(hub).average = average;
        }
        let loop_node = self.hub_data(hub).loop_node;
        let edges = self.pgm.nodes[loop_node].edges.clone();
        let average = self.hub_data(hub).average;
        let mut sum = 0.0;
        for e in &edges {
            sum += self.calculate_current_value_for_edge(hub, e, average);
        }
        sum
    }

    /// The sum of `calculate_current_value(k, 0, null)` (slot 368, 0x838a20) of the hub `hub` for the internal edges
    /// (+560, k = 1) or the external edges (+568, k = 2, `external`), and the average position of the rim that an
    /// area writes into +536 first (`None` for a length). The sum starts at 0.0 and adds the value of each edge from
    /// the first. O(e).
    pub(crate) fn current_value_of_edges(&self, hub: Id<GNode>, external: bool) -> (f64, Option<Vec2>) {
        let average = self.hub_is_area(hub).then(|| self.calculate_average_position(hub));
        let data = self.hub_data(hub);
        let edges = if external {
            &data.external_edges
        } else {
            &data.internal_edges
        };
        let centre = average.unwrap_or(data.average);
        let mut sum = 0.0;
        for e in edges {
            sum += self.calculate_current_value_for_edge(hub, e, centre);
        }
        (sum, average)
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_average_position()` (0x838890): the mean of the positions (slot 169,
    /// `value(true)`) of the rim points: the other g node of each bond of the hub, from the head, whose d node is a
    /// spoke (slot 79) of a type other than 81, and whose geometry is a point. With no point, the mean of each such
    /// geometry. (0, 0) with none. O(b).
    fn calculate_average_position(&self, hub: Id<GNode>) -> Vec2 {
        let view = self.bond_globals().view;
        let rims: Vec<Id<GNode>> = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[hub].bonds)
            .into_iter()
            .filter(|&h| {
                let d = self.bonds[h].d_node;
                self.is_pgm_spoke(d) && self.d_nodes[d].kind.0 != 81
            })
            .map(|h| self.other_node(h))
            .filter(|&g| !self.geometry(g).is_not_geometry())
            .collect();
        for points_only in [true, false] {
            let mut sum = Vec2::ZERO;
            let mut n = 0_i32;
            for &g in &rims {
                if points_only && self.geometry(g).kind != GeometryKind::POINT {
                    continue;
                }
                n += 1;
                let v = self.bond_geometry(g).value(&view);
                sum = Vec2::new(sum.x + v.x, sum.y + v.y);
            }
            if n > 0 {
                let k = f64::from(n);
                return Vec2::new(sum.x / k, sum.y / k);
            }
        }
        Vec2::ZERO
    }

    /// `ellipse_start_and_end_parameters(edge, &s, &e)` (0x836c10) of the ellipse `curve` of `edge`. O(k) in the
    /// iterations of the projections.
    ///
    /// s is the help parameter of the start coincidence (+40) on the ellipse, else the projected parameter of the
    /// start point (`DCM2_ellipse_projected_parameter`), else 0. e is the same for the end (+48), else 2π. With the
    /// parametric accuracy P (slot 187): with the sense (+8), e gets 2π more if s > P + e. Else s gets 2π more if
    /// e − P > s, and then the two change places.
    ///
    /// # Panics
    ///
    /// For a help vector of a coincidence on the ellipse.
    fn ellipse_start_and_end_parameters(&self, edge: &Edge, curve: Id<GNode>) -> (f64, f64) {
        let globals = self.bond_globals();
        let ellipse = self.bond_geometry(curve);
        let projected = |p: Id<GNode>| {
            let q = self.bond_geometry(p).value(&globals.view);
            let v = q - ellipse.ellipse_centre(&globals.view, true);
            let t0 = crate::construct::ellipse::ellipse_parameter(&ellipse, v, &globals);
            crate::construct::ellipse::ellipse_projected_point(q, t0, &ellipse, false, &globals).0
        };
        let s = match edge.start_coincidence.and_then(|d| self.help_parameter_on(d, curve)) {
            Some(t) => t,
            None => edge.start.map_or(0.0, projected),
        };
        let e = match edge.end_coincidence.and_then(|d| self.help_parameter_on(d, curve)) {
            Some(t) => t,
            None => edge.end.map_or(std::f64::consts::TAU, projected),
        };
        let accuracy = crate::construct::turning_bounds::parametric_accuracy(&ellipse, &globals);
        if edge.sense {
            let e = if s > accuracy + e { e + std::f64::consts::TAU } else { e };
            (s, e)
        } else {
            let s = if e - accuracy > s { s + std::f64::consts::TAU } else { s };
            (e, s)
        }
    }

    /// `parametric_start_and_end_parameters(edge, &s, &e)` (0x836a30) of the spline `curve` of `edge`. O(1).
    ///
    /// With the limits hi and lo of slot 66: s is the help parameter of the start coincidence (+40) on the curve,
    /// else lo with the sense (+8) and hi without it. e is the help parameter of the end coincidence (+48), else hi
    /// with the sense and lo without it. A curve with limits (slot 70) keeps s and e with the sense, and the two
    /// change places without it.
    ///
    /// # Panics
    ///
    /// For a spline with no limits (a periodic spline: the period of slot 71 and the parametric accuracy of slot 187
    /// move s or e), and for a coincidence with no help parameter on the curve (the original calls slot 32 of a null
    /// help object) or with a help vector.
    fn parametric_start_and_end_parameters(&self, edge: &Edge, curve: Id<GNode>) -> (f64, f64) {
        const NAME: &str = "parametric_start_and_end_parameters";
        const ADDRESS: u32 = 0x83_6a30;
        let limits = self.bond_geometry(curve).spline_limits();
        if !limits.limited {
            not_ported(
                &format!("{NAME} of a spline with no limits (slot 71, the period)"),
                ADDRESS,
            );
        }
        let help = |d: Option<Id<crate::system::nodes::DNode>>, otherwise: f64| match d {
            None => otherwise,
            Some(d) => self.help_parameter_on(d, curve).unwrap_or_else(|| {
                not_ported(
                    &format!("{NAME} of a coincidence with no help parameter on the curve (a null help object)"),
                    ADDRESS,
                )
            }),
        };
        let (first, last) = if edge.sense {
            (limits.lo, limits.hi)
        } else {
            (limits.hi, limits.lo)
        };
        let s = help(edge.start_coincidence, first);
        let e = help(edge.end_coincidence, last);
        if edge.sense { (s, e) } else { (e, s) }
    }

    /// `compute_parametric_length(spline, s, e, &value, Lg, E)` (0x67e4f0) of the spline `curve`, with Lg (g2 globals
    /// +88) and E (manager globals +104). O(p·2^d) in the pieces p and the depth d of the halves.
    ///
    /// The value is 0 if E + s > e. A spline of the degree 1 gives the sum, from 0.0, of the distances between each
    /// two control points (slot 142, `spline_control_point(i, false, true)`: the weighted point divided by its
    /// weight, else (0, 0), with the transform of the state), and s and e have no effect. Else the order of the rule
    /// is the degree, two times the degree for a rational spline, and not more than 40, with the recursive halves
    /// (refer to [`Self::spline_integral`]).
    ///
    /// # Panics
    ///
    /// As [`Self::spline_integral`].
    fn spline_length(&self, curve: Id<GNode>, s: f64, e: f64) -> f64 {
        if self.globals.resolutions.relative + s > e {
            return 0.0;
        }
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(curve);
        let spline = geometry.spline_curve().curve;
        if spline.degree == 1 {
            let point = |cp: &[f64; 3]| {
                let p = if cp[2] > 0.0 {
                    Vec2::new(cp[0] / cp[2], cp[1] / cp[2])
                } else {
                    Vec2::ZERO
                };
                if view.state.0 != 0 {
                    geometry.apply_transform_to(p, &view)
                } else {
                    p
                }
            };
            return spline
                .points
                .windows(2)
                .fold(0.0, |sum, pair| sum + (point(&pair[1]) - point(&pair[0])).length());
        }
        let order = if spline.rational {
            2 * spline.degree
        } else {
            spline.degree
        };
        self.spline_pieces(
            curve,
            s,
            e,
            order.min(super::integrals::MAX_ORDER),
            true,
            &mut |_, d| super::integrals::length_integrand(d),
        )
        .1
    }

    /// `compute_parametric_area` (0x67f5a0) or `compute_parametric_centroid_times_area` (0x67ee30) of the spline
    /// `curve` from s to e, with the tolerance Lg: the pair (success, value). O(p·2^d) in the pieces p and the depth d.
    ///
    /// The order of the rule is two times the degree. The byte +112 of the computer is 1 for a spline that is not
    /// rational, and then the pieces have no recursive halves (the integrand is a polynomial of the order). An order of
    /// more than 40 becomes 40, with the byte 0.
    ///
    /// # Panics
    ///
    /// As [`Self::spline_pieces`].
    fn spline_integral(&self, curve: Id<GNode>, s: f64, e: f64, integrand: SplineIntegrand) -> (bool, f64) {
        let spline = self.bond_geometry(curve).spline_curve().curve;
        let order = 2 * spline.degree;
        let (order, recursive) = if order <= super::integrals::MAX_ORDER {
            (order, spline.rational)
        } else {
            (super::integrals::MAX_ORDER, true)
        };
        self.spline_pieces(curve, s, e, order, recursive, &mut |p, d| match integrand {
            SplineIntegrand::Area(centre) => super::integrals::area_integrand(p, d, centre),
            SplineIntegrand::Centroid(centre, k) => super::integrals::centroid_integrand(p, d, centre, k),
        })
    }

    /// The pieces of a line integral on the spline `curve` from s to e ([`super::integrals::LineIntegral::pieces`])
    /// with the rule of the order `order`, the tolerance Lg (g2 globals +88), and the knots of
    /// [`super::integrals::spline_discons_in_range`] with the parametric accuracy (slot 187). `integrand(P, P′)`
    /// gives the integrand at the point and the first derivative of slot 61 (`parametric_evaluator(t, …, true, side,
    /// false)`). O(p·2^d) in the pieces p and the depth d.
    ///
    /// The side of the evaluator is `DCM_PN_LOWER` or `DCM_PN_UPPER`, thus `DCM2_parametric::discon_evaluator`
    /// (0x775960). With no extension and no discontinuity (`is_discon`, 0x774ae0), it calls the smooth evaluator, as
    /// the side `DCM_PN_DEFAULT` does.
    ///
    /// # Panics
    ///
    /// For a spline with a discontinuity ([`super::integrals::spline_has_discons`]): the discontinuity evaluator has
    /// no port. Also for the panics of [`crate::construct::geometry::BondGeometry::spline_evaluator`].
    fn spline_pieces(
        &self,
        curve: Id<GNode>,
        s: f64,
        e: f64,
        order: usize,
        recursive: bool,
        integrand: &mut dyn FnMut(Vec2, Vec2) -> f64,
    ) -> (bool, f64) {
        let globals = self.bond_globals();
        let geometry = self.bond_geometry(curve);
        let spline = geometry.spline_curve().curve;
        if super::integrals::spline_has_discons(&spline.knots, spline.degree) {
            not_ported(
                "the line integral of a spline with a discontinuity (DCM2_parametric::discon_evaluator)",
                0x77_5960,
            );
        }
        let accuracy = crate::construct::turning_bounds::parametric_accuracy(&geometry, &globals);
        let discons = super::integrals::spline_discons_in_range(&spline.knots, s, e, accuracy);
        let mut computer =
            super::integrals::LineIntegral::new(super::integrals::gl_table(), order, self.globals.linear_accuracy);
        let mut f = |t: f64, _: bool| {
            let d = geometry.spline_evaluator(&globals.view, t, true, crate::construct::spline_root::PN_DEFAULT);
            integrand(d.point, d.first)
        };
        computer.pieces(&mut f, s, e, &discons, recursive)
    }

    /// `enquire_help_point(g)` (slot 16 of the dimension data) of the d node `d` and `parameter(true)` (slot 4) of the
    /// help parameter of the end on `g`, or `None` with no help object. O(1).
    ///
    /// # Panics
    ///
    /// For a help vector on `g`.
    fn help_parameter_on(&self, d: Id<crate::system::nodes::DNode>, g: Id<GNode>) -> Option<f64> {
        let node = &self.d_nodes[d];
        let end = node.bonds.iter().position(|&b| self.bonds[b].g_node == g)?;
        if node.data.vectors[end].is_some() {
            not_ported(
                "the help vector of a coincidence on an ellipse in ellipse_start_and_end_parameters",
                0x83_6c10,
            );
        }
        let state = self.globals.apply_state;
        node.data.parameters[end].map(|p| p.help.parameter(state, true))
    }

    /// `DCM2_pgm_loop_hub_g_node::calculate_current_value_for_edge(edge)` (0x8373e0). `average` is the average
    /// position of the rim (+536). O(1).
    ///
    /// - A line: the length or the area (about +536) from the start to the end.
    /// - A circle with a start point: the arc from the end to the start (from the start to the end with the sense
    ///   +8); an area becomes negative without the sense. With no start point: 2π·r, or π·r·r for an area.
    ///
    /// - An ellipse: the line integral of the length (the order 3) or of the area (the order 6) from s to e of
    ///   `ellipse_start_and_end_parameters`. An area becomes negative without the sense.
    /// - A spline: [`Self::spline_length`], or the area of [`Self::spline_integral`], from s to e of
    ///   [`Self::parametric_start_and_end_parameters`]. An area becomes negative without the sense.
    ///
    /// Then an area becomes negative if the byte +393 of the loop node is 0.
    ///
    /// # Panics
    ///
    /// For the parametric curves of the application, the conics, and the offset curves, for a line edge with no start
    /// or end, and for the stops of the spline functions.
    pub(super) fn calculate_current_value_for_edge(&self, hub: Id<GNode>, edge: &Edge, average: Vec2) -> f64 {
        const NAME: &str = "calculate_current_value_for_edge";
        let view = self.bond_globals().view;
        let curve = need(edge.curve, NAME, 0x83_73e0);
        let length = self.hub_is_length(hub);
        let area = self.hub_is_area(hub);
        let value = match self.geometry(curve).kind.0 {
            1 => {
                let a = self.bond_geometry(need(edge.start, NAME, 0x83_73e0)).value(&view);
                let b = self.bond_geometry(need(edge.end, NAME, 0x83_73e0)).value(&view);
                if length {
                    super::integrals::line_length(a, b)
                } else {
                    super::integrals::line_area(a, b, average)
                }
            }
            2 => {
                let circle = self.bond_geometry(curve);
                let (c, r) = (circle.value(&view), circle.radius(&view));
                match edge.start {
                    Some(start) => {
                        let end = need(edge.end, NAME, 0x83_73e0);
                        let (first, second) = if edge.sense { (start, end) } else { (end, start) };
                        let a = self.bond_geometry(first).value(&view);
                        let b = self.bond_geometry(second).value(&view);
                        let v = if length {
                            super::integrals::arc_length(c, r, a, b)
                        } else {
                            super::integrals::arc_area(c, r, a, b, average, self.globals.resolutions.linear)
                        };
                        if area && !edge.sense { -v } else { v }
                    }
                    None => {
                        if length {
                            r * std::f64::consts::TAU
                        } else {
                            std::f64::consts::PI * r * r
                        }
                    }
                }
            }
            3 => {
                let (s, e) = self.ellipse_start_and_end_parameters(edge, curve);
                let lg = self.globals.linear_accuracy;
                let ellipse = self.bond_geometry(curve);
                let table = super::integrals::gl_table();
                if length {
                    // `compute_parametric_length` (0x67e4f0): 0 if E + s > e, else the order 3 and the tolerance Lg.
                    if self.globals.resolutions.relative + s > e {
                        0.0
                    } else {
                        let mut computer = super::integrals::LineIntegral::new(table, 3, lg);
                        let mut f = |t: f64, _: bool| {
                            super::integrals::length_integrand(ellipse.slot_61_ellipse(&view, t, true, lg).first)
                        };
                        computer.pieces(&mut f, s, e, &[], true).1
                    }
                } else {
                    // `compute_parametric_area` (0x67f5a0): the order 6 and the tolerance Lg about +536.
                    let mut computer = super::integrals::LineIntegral::new(table, 6, lg);
                    let mut f = |t: f64, _: bool| {
                        let d = ellipse.slot_61_ellipse(&view, t, true, lg);
                        super::integrals::area_integrand(d.point, d.first, average)
                    };
                    let v = computer.pieces(&mut f, s, e, &[], true).1;
                    if edge.sense { v } else { -v }
                }
            }
            5 => {
                let (s, e) = self.parametric_start_and_end_parameters(edge, curve);
                if length {
                    self.spline_length(curve, s, e)
                } else {
                    let v = self.spline_integral(curve, s, e, SplineIntegrand::Area(average)).1;
                    if edge.sense { v } else { -v }
                }
            }
            4 | 6 => not_ported(
                "calculate_current_value_for_edge of a parametric curve of the application or a conic \
                 (compute_parametric_length or _area)",
                0x83_73e0,
            ),
            _ => not_ported(
                "calculate_current_value_for_edge of an offset curve (slot 97 of the profile manager)",
                0x83_73e0,
            ),
        };
        if area && !self.pgm.nodes[self.hub_data(hub).loop_node].flag_393 {
            -value
        } else {
            value
        }
    }
}
