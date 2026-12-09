//! The compute of a dependee solver: `DCM2_dependee_solver::compute_dependees` (0x3566a0), `ds_compute` (0x356560),
//! `DCM2_g_node::ds_compute(hub)` (0x357310) of each copy, and `update_originals_from_copies` (0x352a30).
//!
//! # The original
//!
//! The copies of a solver (its g node list, +16) moved to the solver in the sequence of the resolved list of the ds
//! system. The compute first makes each copy identical to its original (`ds_update`), then moves each copy onto its
//! partners (the other g nodes of its active bonds that are not dependence d nodes): a line or a circle through one
//! point or two points, and a point onto a point, a line, a circle, or the intersection of two lines. Then
//! `update_originals_from_copies` makes each original identical to its copy.
//!
//! # The port
//!
//! The geometry moves of the copies use the transform slot of the apply-transforms state (the functions with the
//! argument `false`). The paths of the ellipses, the parametric curves, the help points, the offset curves, and of
//! a solver of a node that is not a hub stop with their addresses.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::System;
use super::dependee_solver::DependeeSolver;
use super::nodes::{DNode, GNode};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::nodes_of;

/// The task of the open paths of the module.
const TASK: &str = "C.1mc";

/// Stop at a path of the compute of the dependee solver with no port.
///
/// # Panics
///
/// Always.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) of the dependee solver has no port (task {TASK})")
}

/// `D3U_dir2(v, 0)` (0xb5b430): `v` divided by its length (`D3U_root_of_sum_squares`), or (1, 0) for a length of
/// 1e-20 or less and for a NaN (`comisd` with `jbe`): the same steps as [`Vec2::normalised`]. O(1).
fn dir2(v: Vec2) -> Vec2 {
    v.normalised()
}

impl<F: Application> System<F> {
    /// `DCM2_dependee_solver::compute_dependees()` (0x3566a0) of the solver `id`, with `ds_compute` (0x356560). The
    /// result is `true` if each copy computes. O(n·b) in the copies and their bonds.
    ///
    /// 1. The partition of the owner and the ds system get the solver at +2864. The port has no reader of that field
    ///    on its paths: `calculate_current_value_with_dependee_solve` (0x8381c0) reads it in a subdiagram row.
    /// 2. Each copy with an original gets the substitute of the original in the partition of the owner
    ///    (`DCM2_idimension_system::find_substitute`, 0x63bfb0) as its new original (`set_master_gnode`, slot 192).
    /// 3. Each d node of the solver whose original has a help point on the geometry of the original of its first
    ///    g node copies that help point ([`Self::ds_copy_help_value`]).
    /// 4. The apply-transforms state of the g2 globals of the ds system becomes the state of the owner
    ///    (`DCM2_g2_globals::set_apply_transforms`).
    /// 5. `ds_compute`: each copy with an original that is a geometry gets `ds_update` (a copy is not a rigid copy
    ///    base, slot 304, thus the second loop of the original does nothing). Then each copy gets slot 193
    ///    ([`Self::ds_compute_copy`]) with `true` for a hub owner, from the head of the list.
    ///
    /// The geometries of the copies read the g2 globals of the ds system (geometry +8), thus the port makes them the
    /// active g2 globals for step 5 ([`Self::use_g2`]). Their linear accuracy Lg (+88) is the value of the partition
    /// constructor, `((E·L)·0.2)/A`, because the ds system is not in the partition list, and no solve scales it.
    /// Measured with `gdb` in the `pgm` seed 30: `DCM2_para_point_data::NR1_solved` (0x74cac0) of the projection of a
    /// point copy onto a spline copy in `ds_compute` reads Lg of the ds system, and the residual −4.5e−13 at the
    /// start is not solved there. The Lg of the owner (2.2e−12) gives "solved" with no step, and the help parameter
    /// and the value of the loop differ by 1e−13.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::ds_update`] and [`Self::ds_compute_copy`].
    pub(crate) fn compute_dependees(&mut self, id: Id<DependeeSolver>) -> bool {
        let owner = self.dependee_solvers[id].owner;
        let p = self.partition_of(owner);
        let copies = nodes_of(&self.g_nodes, &self.g_lists, self.dependee_solvers[id].nodes);
        for &c in &copies {
            if let Some(master) = self.g_nodes[c].ds_master {
                self.g_nodes[c].ds_master = Some(self.find_substitute(p, master));
            }
        }
        let d_nodes = nodes_of(&self.d_nodes, &self.d_lists, self.dependee_solvers[id].d_nodes);
        for d in d_nodes {
            let Some(&master_d) = self.dependee_solvers[id].d_masters.get(&d) else {
                continue;
            };
            let first = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            if let Some(master) = self.g_nodes[first].ds_master
                && self.d_help_point_on(master_d, master)
            {
                self.ds_copy_help_value(d, first, master_d, master);
            }
        }
        let ds = self.ds_system(id);
        let previous = self.g2_owner;
        let state = self.globals.apply_state;
        self.set_partition_apply_state(ds, state);
        self.use_g2(ds);
        for &c in &copies {
            if self.g_nodes[c].ds_master.is_some() && !self.geometry(c).is_not_geometry() {
                self.ds_update(c);
            }
        }
        let hub = self.geometry(owner).kind == GeometryKind::PGM_LOOP_HUB_NODE;
        let mut ok = true;
        for c in copies {
            ok &= self.ds_compute_copy(c, hub);
        }
        self.use_g2(previous);
        ok
    }

    /// `DCM2_dependee_solver::update_originals_from_copies()` (0x352a30) of the solver `id`: each original that is
    /// not a regenerated parametric becomes identical to its copy (`DCM2_gm_make_identical(original, copy, true,
    /// false)`), from the head of the list. Then each regenerated parametric original gets
    /// `regenerate_during_compute(false, false)` ([`Self::regenerate_during_compute`]). O(n).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::regenerate_during_compute`].
    pub(crate) fn update_originals_from_copies(&mut self, id: Id<DependeeSolver>) {
        let copies = nodes_of(&self.g_nodes, &self.g_lists, self.dependee_solvers[id].nodes);
        for &c in &copies {
            if let Some(master) = self.g_nodes[c].ds_master
                && !self.a_regenerated_parametric(master, false)
            {
                self.ds_make_identical(master, c);
            }
        }
        for &c in &copies {
            if let Some(master) = self.g_nodes[c].ds_master
                && self.a_regenerated_parametric(master, false)
            {
                let _ = self.regenerate_during_compute(master, false, false);
            }
        }
    }

    /// The copy of a help point in `compute_dependees` (0x3566a0): the help point of the original d node `master_d` on
    /// the geometry of `master` (the original of the first g node `first` of the copy `d`), and the help point of `d`
    /// on the geometry of `first`. If `d` has one, it gets the g2 globals of the owner (the port has one state) and
    /// `set_value` of the help point of the original (slot 28: a help parameter gets `set_value(parameter(true))`, a
    /// help vector `set_value(vector(true))`). O(1).
    fn ds_copy_help_value(&mut self, d: Id<DNode>, first: Id<GNode>, master_d: Id<DNode>, master: Id<GNode>) {
        let state = self.globals.apply_state;
        let node = &self.d_nodes[master_d];
        let Some(end) = node.bonds.iter().position(|&b| self.bonds[b].g_node == master) else {
            return;
        };
        let parameter = node.data.parameters[end].map(|e| e.help.parameter(state, true));
        let vector = node.data.vectors[end].as_ref().map(|e| e.vector(state, true));
        let Some(own) = self.d_nodes[d]
            .bonds
            .iter()
            .position(|&b| self.bonds[b].g_node == first)
        else {
            return;
        };
        let data = &mut self.d_nodes[d].data;
        if let Some(e) = data.parameters[own].as_mut() {
            if let Some(t) = parameter {
                e.help.set_value(state, t);
            }
        } else if let Some(e) = data.vectors[own].as_mut()
            && let Some(v) = vector
        {
            e.set_value(state, v);
        }
    }

    /// `DCM2_gm_make_identical(a, b, 1, false)` (0x5c75b0), the form of `update_originals_from_copies` (0x352a30) and
    /// of `ds_update` (0x350e30). O(1).
    ///
    /// For a line, `DCM2_gm_make_parallel(a, b, 1)` moves `a` first, and then `a` reads its base point and moves onto
    /// the projection on `b` ([`Self::gm_make_identical_aligned`]). Measured with `gdb` and a hardware watchpoint in
    /// the PGM session of the seed 2156: the translation of the line app#105 comes from `then_translate` after
    /// `DCM2_gm_make_parallel` in `update_originals_from_copies`. The form of the two arguments (0x5c6c10) reads the
    /// base point before the turn, and gives a translation two ULP different. The other types have the same steps in
    /// the two forms.
    pub(crate) fn ds_make_identical(&mut self, a: Id<GNode>, b: Id<GNode>) {
        if self.geometry(a).kind == GeometryKind::LINE {
            self.gm_make_identical_aligned(a, b, 1);
        } else {
            self.gm_make_identical(a, b);
        }
    }

    /// `DCM2_dependee_solver::reset(true)` (0x3531c0) of the solver `id`: the field +2864 of the partition of the
    /// owner becomes null (the port has no such field: refer to [`Self::compute_dependees`]). Then each copy of the
    /// list from the head that is not a spline or a conic (the types 5 and 6) and that is a regenerated parametric
    /// takes the regenerated parametric of its original back to its transform. O(n).
    ///
    /// # Panics
    ///
    /// For a regenerated parametric copy that is not a spline or a conic.
    pub(crate) fn ds_reset(&mut self, id: Id<DependeeSolver>) {
        let copies = nodes_of(&self.g_nodes, &self.g_lists, self.dependee_solvers[id].nodes);
        for c in copies {
            if matches!(self.geometry(c).kind.0, 5 | 6) {
                continue;
            }
            if self.a_regenerated_parametric(c, false) {
                not_ported(
                    "DCM2_dependee_solver::reset(true) of a regenerated parametric copy",
                    0x35_31c0,
                );
            }
        }
    }

    /// `DCM2_g_node::ds_compute(hub)` (slot 193, 0x357310) of the copy `g`. The result is `true` if the copy moves
    /// onto its partners. O(b) in the bonds.
    ///
    /// A root number of −1 gives `true`. The active bonds that are not dependence d nodes (the types 15 and 24) are
    /// the partner bonds. With none, `true`. With one partner P:
    ///
    /// - A line moves by ((p − b) × d)·(d.y, −d.x), with p the position of P, b the base point, and d the direction.
    /// - A circle with the centre c and the radius r moves by p − (c + r·n), with n = `D3U_normalise(p − c)`.
    /// - A point moves onto a point, onto the projection on a line, or onto the nearest point of a circle.
    ///
    /// With two partners (the positions p1 and p2 of the points, for a hub):
    ///
    /// - A line turns and moves through the midpoint (p1 + p2)·0.5 along `D3U_dir2(p2 − p1)` (the sense of the line
    ///   stays: a scalar product less than −A inverts the direction), `transform_line_to` (slot 220).
    /// - A circle gets the centre on the bisector nearest to its centre and the radius to p1 (`transform_circle_to`,
    ///   slot 221).
    /// - A point on two lines moves to their intersection, or onto the first line if the lines are parallel and the
    ///   distance is less than Lg. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For the paths of the ellipses, the parametric curves, the offset curves, the help points, the point on two
    /// curves that are not two lines, a solver that is not of a hub, and a copy of another type.
    pub(crate) fn ds_compute_copy(&mut self, g: Id<GNode>, hub: bool) -> bool {
        const ADDRESS: u32 = 0x35_7310;
        if self.g_nodes[g].root_number == -1 {
            return true;
        }
        let partner_bonds: Vec<Id<crate::system::nodes::Bond>> = self
            .active_bonds(g)
            .into_iter()
            .filter(|&h| !matches!(self.d_nodes[self.bonds[h].d_node].kind.0, 15 | 24))
            .collect();
        let partners: Vec<Id<GNode>> = partner_bonds.iter().map(|&h| self.other_node(h)).collect();
        let view = self.bond_globals().view;
        let kind = self.geometry(g).kind;
        let position = |s: &Self, x: Id<GNode>| s.bond_geometry(x).value(&view);
        match partners[..] {
            [] => {
                if self.a_regenerated_parametric(g, false) {
                    let _ = self.regenerate_during_compute(g, true, false);
                }
                true
            }
            [partner] => {
                let pk = self.geometry(partner).kind;
                let shift = match kind.0 {
                    1 => {
                        let p = position(self, partner);
                        let geometry = self.bond_geometry(g);
                        let b = geometry.line_base_point(&view);
                        let d = geometry.line_direction(&view, true, true);
                        let s = (p - b).cross(d);
                        Vec2::new(d.y, -d.x) * s
                    }
                    2 | 12 => {
                        let p = position(self, partner);
                        let geometry = self.bond_geometry(g);
                        let c = geometry.value(&view);
                        let r = geometry.radius(&view);
                        let nearest = c + (p - c).normalised() * r;
                        p - nearest
                    }
                    0 => {
                        if self.g_nodes[g].offset_parent.is_some() {
                            not_ported("DCM2_g_node::ds_compute of an offset point", ADDRESS);
                        }
                        let p = position(self, g);
                        match pk.0 {
                            0 => position(self, partner) - p,
                            1 => {
                                let geometry = self.bond_geometry(partner);
                                let b = geometry.line_base_point(&view);
                                let d = geometry.line_direction(&view, true, true).normalised();
                                let s = (-(p - b)).cross(d);
                                Vec2::new(d.y, -d.x) * s
                            }
                            2 => {
                                let geometry = self.bond_geometry(partner);
                                let c = geometry.value(&view);
                                let r = geometry.radius(&view);
                                (c + (p - c).normalised() * r) - p
                            }
                            3 => not_ported("DCM2_g_node::ds_compute of a point on an ellipse", ADDRESS),
                            4..=6 | 18..=21 => {
                                let h = partner_bonds[0];
                                let d = self.bonds[h].d_node;
                                return self.ds_project_onto_curve(d, g, partner, false);
                            }
                            _ => return false,
                        }
                    }
                    4..=6 => {
                        let d = self.bonds[partner_bonds[0]].d_node;
                        return self.ds_project_onto_curve(d, partner, g, true);
                    }
                    _ => not_ported(
                        "DCM2_g_node::ds_compute of a copy that is not a point, a line, a circle, or a parametric \
                         curve",
                        ADDRESS,
                    ),
                };
                self.ds_translate(g, shift);
                true
            }
            // The original reads the first two partner bonds of three or more.
            [first, second, ..] => {
                if matches!(kind.0, 1 | 2 | 12) && !hub {
                    not_ported(
                        "DCM2_g_node::ds_compute of a line or a circle with two partners for a solver that is not of a \
                         hub (DCM2_t_make_identical)",
                        ADDRESS,
                    );
                }
                match kind.0 {
                    1 => {
                        let p2 = position(self, second);
                        let p1 = position(self, first);
                        let mut v = p2 - p1;
                        let d = self.bond_geometry(g).line_direction(&view, true, true);
                        if -self.globals.resolutions.angular > v.dot(d) {
                            v = -v;
                        }
                        let mid = (p1 + p2) * 0.5;
                        self.ds_transform_line_to(g, mid, dir2(v));
                        true
                    }
                    2 | 12 => {
                        let p2 = position(self, second);
                        let p1 = position(self, first);
                        let mid = (p1 + p2) * 0.5;
                        let d = dir2(p1 - p2);
                        let c = self.bond_geometry(g).value(&view);
                        let along = (c - mid).dot(d);
                        let centre = c - d * along;
                        let r = (p1 - centre).length();
                        self.ds_transform_circle_to(g, centre, r);
                        true
                    }
                    0 => self.ds_point_on_two(g, first, second),
                    _ => not_ported(
                        "DCM2_g_node::ds_compute of a copy that is not a point, a line, or a circle",
                        ADDRESS,
                    ),
                }
            }
        }
    }

    /// A point and a parametric curve with one COINCIDENT `d` in `DCM2_g_node::ds_compute` (0x357310): the point copy
    /// on a curve (the label 80 of the decompiled function, the cases 4 thru 21), or the curve copy through a point
    /// (`move_curve`, the label 46). The result is `false` if `d` has no help parameter on the curve. O(k) in the
    /// iterations of the projection.
    ///
    /// With p the position of the point (slot 50) and t the help parameter (`parameter(true)`),
    /// `DCM2_parametric_projected_point(p, t, curve, &P, &t′, nr_info)` gives P and t′. A failure gives t′ = lo if
    /// `hit_minimum`, hi if `hit_maximum` (the limits of slot 66), else t, and P from slot 61 at t′ (the side 2). The
    /// help parameter gets `set_value(t′)` (slot 30). Then the point moves by P − p, or the curve by p − P
    /// (`then_translate(v, false)`).
    fn ds_project_onto_curve(
        &mut self,
        d: Id<crate::system::nodes::DNode>,
        point: Id<GNode>,
        curve: Id<GNode>,
        move_curve: bool,
    ) -> bool {
        let state = self.globals.apply_state;
        let Some(end) = self.d_nodes[d]
            .bonds
            .iter()
            .position(|&b| self.bonds[b].g_node == curve)
        else {
            return false;
        };
        let Some(e) = self.d_nodes[d].data.parameters[end] else {
            return false;
        };
        let globals = self.bond_globals();
        let p = self.bond_geometry(point).value(&globals.view);
        let t0 = e.help.parameter(state, true);
        let limits = self.curve_limits(curve);
        let (q, t) = {
            let geometry = self.bond_geometry(curve);
            let (ok, q, t, info) =
                crate::construct::spline_root::parametric_projected_point_with_info(p, t0, &geometry, &globals);
            if ok {
                (q, t)
            } else {
                let accuracy = crate::construct::turning_bounds::parametric_accuracy(&geometry, &globals);
                let nr = crate::numeric::fixed_hp::NrInfo::of_solve(info);
                let t = if nr.hit_minimum(limits, accuracy) {
                    limits.lo
                } else if nr.hit_maximum(limits, accuracy) {
                    limits.hi
                } else {
                    t0
                };
                let q = crate::construct::spline_root::parametric_point_only(&geometry, &globals.view, t, 2);
                (q, t)
            }
        };
        if let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() {
            e.help.set_value(state, t);
        }
        if move_curve {
            self.ds_translate(curve, p - q);
        } else {
            self.ds_translate(point, q - p);
        }
        true
    }

    /// The point `g` on the two partners `first` and `second` in `DCM2_g_node::ds_compute` (0x357310, decompiled lines
    /// 517 thru 611). O(1).
    ///
    /// Two lines with the directions d1, d2 and the base points b1, b2: with |d1 × d2| more than A, the point moves
    /// to b1 + ((b2 − b1) × (d2 / (d1 × d2)))·d1 (`transform_current_point_to`, slot 219). Else, if Lg is more than
    /// (b1 − b2) × d1, the point moves onto the first line: q − ((q − b1) · m)·m with m = (d1.y, −d1.x). Else
    /// `false`.
    ///
    /// # Panics
    ///
    /// For a help point of a d node, and for two partners that are not two lines (`ds_p_l_c`, `ds_p_l_pa`,
    /// `DCM2_gm_intersection_point`).
    fn ds_point_on_two(&mut self, g: Id<GNode>, first: Id<GNode>, second: Id<GNode>) -> bool {
        let (k1, k2) = (self.geometry(first).kind, self.geometry(second).kind);
        if k1 != GeometryKind::LINE || k2 != GeometryKind::LINE {
            not_ported(
                "DCM2_g_node::ds_compute of a point on two curves that are not two lines (ds_p_l_c, ds_p_l_pa, \
                 DCM2_gm_intersection_point)",
                0x35_7310,
            );
        }
        let view = self.bond_globals().view;
        let (a, b) = (self.bond_geometry(first), self.bond_geometry(second));
        let d1 = a.line_direction(&view, true, true);
        let d2 = b.line_direction(&view, true, true);
        let b1 = a.line_base_point(&view);
        let b2 = b.line_base_point(&view);
        let cross = d1.cross(d2);
        let target = if cross.abs() > self.globals.resolutions.angular {
            let scaled = Vec2::new(d2.x / cross, d2.y / cross);
            let s = (b2 - b1).cross(scaled);
            b1 + d1 * s
        } else if self.globals.linear_accuracy > (b1 - b2).cross(d1) {
            let q = self.bond_geometry(g).value(&view);
            let m = Vec2::new(d1.y, -d1.x);
            let s = (q - b1).dot(m);
            q - m * s
        } else {
            return false;
        };
        let p = self.bond_geometry(g).value(&view);
        // `DCM2_point::transform_current_point_to(q, false)`: the translation by q minus the present position.
        self.ds_translate(g, target - p);
        true
    }

    /// `DCM2_geometry::then_translate(v, false)` (0x5ba830): the transform slot of the apply-transforms state of `g`
    /// moves by `v`. O(1).
    pub(crate) fn ds_translate(&mut self, g: Id<GNode>, v: Vec2) {
        let state = self.globals.apply_state;
        self.geometry_mut(g).slots.slots[state.slot()].then_translate(v);
    }

    /// `DCM2_line::transform_line_to(p, d, false)` (slot 220, 0x825c80) of the line `g`: the slot of the state turns
    /// about the base point b by (d × e, d · e) with the direction e (slot 52, `DCM2_geometry::then_rotate`, 0x5ba9b0,
    /// with L, A, and E), and then moves by p − b. O(1).
    pub(crate) fn ds_transform_line_to(&mut self, g: Id<GNode>, p: Vec2, d: Vec2) {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let e = geometry.line_direction(&view, true, true);
        let b = geometry.line_base_point(&view);
        let (dot, cross) = (d.dot(e), d.cross(e));
        let r = self.globals.resolutions;
        let state = self.globals.apply_state;
        self.geometry_mut(g).slots.slots[state.slot()]
            .then_rotate_composed(b, cross, dot, r.linear, r.angular, r.relative);
        self.ds_translate(g, p - b);
    }

    /// `DCM2_circle::transform_circle_to(c, r, false)` (slot 221, 0x825d80) of the circle `g`: the slot of the state
    /// moves by c minus the centre (slot 53), then `then_offset_1(r − radius, false)`. O(1).
    pub(crate) fn ds_transform_circle_to(&mut self, g: Id<GNode>, c: Vec2, r: f64) {
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let centre = geometry.value(&view);
        let radius = geometry.radius(&view);
        self.ds_translate(g, c - centre);
        self.then_offset_1(g, r - radius);
    }
}
