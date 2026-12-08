//! The tangent of a parametric curve at the help parameter of a bond: `DCM2_parameter_data(h, at, &position,
//! &direction, &t)` (0x428bf0). Its users in the search of a support that agrees with the jiggle are
//! `DCM2_match_parametric_directions` (0x41f150) and the search of `DCM2_find_matching_inst_dir` (0x41e5f0). The
//! other users are `DCM2_known_dof_point` (0x41c0b0) and `line_rotates_about_para` (0x41c9e0).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::matching::{normalised, parallel_or_perp, perpendicular};
use crate::branch::jbe;
use crate::construct::geometry::ViewContext;
use crate::construct::spline_root::PN_DEFAULT;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{Bond, FixedState, GNode};

/// The option `FCACHEING`.
const CACHEING: i32 = 10000;

/// The internal status 12 of a p node in `DCM2_match_parametric_directions`.
const P_NODE_STATUS_12: i32 = 12;

/// The result of [`System::parameter_data`]: the outputs of `DCM2_parameter_data`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(super) struct ParameterData {
    /// The snapped parameter of the help point (`*a5`)
    pub parameter: f64,
    /// The position P(t) of the tangent ray (`*a3`)
    pub position: Vec2,
    /// The unit direction of the tangent ray, normalised again (`*a4`)
    pub direction: Vec2,
}

/// The state of the help parameter and of the transformed tangent in `DCM2_parameter_data`: the state 6 for the
/// states 2, 5, and 6, else the state 0. O(1).
const fn parameter_state(at: ApplyState) -> ApplyState {
    ApplyState(if matches!(at.0, 2 | 5 | 6) { 6 } else { 0 })
}

impl<F: Application> System<F> {
    /// `DCM2_parameter_data(h, at, &position, &direction, &t)` (0x428bf0) of the bond `h`: the tangent ray of the
    /// curve of the g node of `h` at the help parameter of the end of `h`. `None` is the result 0 (the end has no help
    /// object, the dimension end +24 is null). O(p²) in the degree of a spline.
    ///
    /// 1. The state becomes `at` (`DCM2_apply_transforms`). The state s is 6 for the states 2, 5, and 6 of `at`, else
    ///    0 ([`parameter_state`]).
    /// 2. In the state s: t is `snapped_parameter` (slot 227, the identity for the curves of the port) of
    ///    `DCM2_dim_end::parameter_value` (0x389830, slot 4 of the help object with `true`).
    /// 3. With the option 10000 on (the manager globals +344 is null in the port), the flag v13 is `true` unless
    ///    slot 123 (`a_copy_parametric`) gives `true`. The port makes no `DCM2_copy_parametric`, thus v13 is the
    ///    option. With v13, the state becomes s, else it stays `at`.
    /// 4. `DCM2_geometry::tangent_ray(DCM2_parameter(2, t))` (0x5c9180): slot 61 with `transformed`, the side 2, and P
    ///    and P′ only. The ray holds P and `D3U_vec2::normalised(P′)`. The output direction is `normalised` of that
    ///    direction again.
    ///
    /// # Panics
    ///
    /// For a help vector on the end (`parameter_value` of a help vector), and for a curve other than an ellipse, a
    /// spline, or a conic (slot 227 and slot 61 of the other parametric types, task B.3).
    pub(super) fn parameter_data(&self, h: Id<Bond>, at: ApplyState) -> Option<ParameterData> {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let node = &self.d_nodes[d];
        let end = usize::from(node.bonds[0] != h);
        assert!(
            node.data.vectors[end].is_none(),
            "DCM2_dim_end::parameter_value (0x389830) of a help vector in DCM2_parameter_data (0x428bf0) comes with \
             task B.3"
        );
        let help = node.data.parameters[end]?.help;
        let s = parameter_state(at);
        let parameter = help.parameter(s, true);
        let tangent_state = if self.globals.options.flag(CACHEING) { s } else { at };
        let mut view = self.bond_globals().view;
        view.state = tangent_state;
        let (position, first) = self.point_and_tangent(g, &view, parameter);
        Some(ParameterData {
            parameter,
            position,
            direction: normalised(normalised(first)),
        })
    }

    /// P and P′ of slot 61 of the curve of `g` at `t` in the view `view`, with `transformed` and the side 2 (the
    /// side has no effect for the curves of the port). O(p²) in the degree of a spline.
    ///
    /// # Panics
    ///
    /// For a curve other than an ellipse (or a copy of an ellipse), a spline, or a conic (slot 227 and slot 61 of the
    /// other parametric types of `DCM2_parameter_data`, task B.3).
    fn point_and_tangent(&self, g: Id<GNode>, view: &ViewContext, t: f64) -> (Vec2, Vec2) {
        let geometry = self.bond_geometry(g);
        match geometry.kind {
            GeometryKind::ELLIPSE => {
                let e = geometry.slot_61_ellipse(view, t, true, self.globals.linear_accuracy);
                (e.point, e.first)
            }
            GeometryKind::SPLINE => {
                let e = geometry.spline_evaluator(view, t, true, PN_DEFAULT);
                (e.point, e.first)
            }
            GeometryKind::CONIC => {
                let e = geometry.conic_evaluator(view, t, true);
                (e.point, e.first)
            }
            other => panic!(
                "slot 227 and slot 61 of DCM2_parameter_data (0x428bf0) of the parametric type {} come with task B.3",
                other.0
            ),
        }
    }

    /// The search of `DCM2_find_matching_inst_dir(g, singles, &dir)` (0x41e5f0) after the type test of `g` and the
    /// two reads of its position: the instant direction of `g` on a parametric support. O(s·b) for s supports and b
    /// bonds of each support.
    ///
    /// For each support S of `singles` from the head that is an alias parametric (`DCM2_geom_is_parametric_curve`):
    ///
    /// 1. The positions of `g` (slot 169) in the normal state (p0, also the first read of the function) and in the
    ///    jiggled state (p1).
    /// 2. `store_all_bonds(S, stack, null)`, read from the top. A bond whose dimension data gives 1 for slot 6
    ///    (`single_geometry`) is skipped. `DCM2_parameter_data(h, normal)` gives q0, the direction u0, and t, and
    ///    `DCM2_parameter_data(h, jiggled)` gives q1 and u1. A bond with no help parameter is skipped.
    /// 3. The bond matches if L > |(|p0 − q0|) − (|p1 − q1|)| and L > |(|(p0 − q0) × u0|) − (|(p1 − q1) × u1|)|, with L
    ///    the linear resolution of the manager globals (+88), `comisd` with `jbe` (a NaN does not match).
    ///
    /// For the first match: P and P′ of slot 61 of S at t in the present state ([`Self::point_and_tangent`]). If the
    /// value 10·Lg is more than |p0 − P| (`comisd` with `jbe`, Lg the linear accuracy of the g2 globals +88), the
    /// result is P′. Else (also for a NaN) it is r = `D3U_vec2::operator!(p0 − P)`, and −r if r·P′ < 0. Then
    /// `D3U_vec2::normalise`. With no match, the result is `None`.
    pub(super) fn matching_inst_dir_on_parametric(&self, g: Id<GNode>, singles: &[Id<GNode>]) -> Option<Vec2> {
        let r = &self.globals.resolutions;
        let linear = r.linear;
        for &s in singles {
            if !self.an_alias_parametric(s) {
                continue;
            }
            let (normal, jiggled) = (self.at_normal_dof(), self.at_jiggled_dof());
            let p0 = self.dof_value(g, normal);
            let p1 = self.dof_value(g, jiggled);
            let mut stack = Vec::new();
            self.store_all_bonds_of_node(s, None, &mut stack);
            let found = stack.into_iter().rev().find_map(|h| {
                if self.d_nodes[self.bonds[h].d_node].data.single_geometry {
                    return None;
                }
                let a = self.parameter_data(h, normal)?;
                let b = self.parameter_data(h, jiggled)?;
                let (e0, e1) = (p0 - a.position, p1 - b.position);
                let lengths = (e0.length() - e1.length()).abs();
                let crosses = (e0.cross(a.direction).abs() - e1.cross(b.direction).abs()).abs();
                (linear > lengths && linear > crosses).then_some(a.parameter)
            });
            let Some(t) = found else {
                continue;
            };
            let view = self.bond_globals().view;
            let (point, first) = self.point_and_tangent(s, &view, t);
            let out = if jbe(10.0 * self.globals.linear_accuracy, (p0 - point).length().abs()) {
                let out = perpendicular(p0 - point);
                if out.dot(first) < 0.0 { -out } else { out }
            } else {
                first
            };
            return Some(normalised(out));
        }
        None
    }

    /// `DCM2_match_parametric_directions(dir, g, out)` (0x41f150): a tangent of the parametric curve `g` at the help
    /// parameter of one of its bonds that agrees with the jiggle `dir`. A geometry that is not an alias parametric
    /// (`DCM2_geom_is_parametric_curve`) gives `None`. O(b) in the bonds of `g`, and O(n) in its p nodes for each bond.
    ///
    /// `DCM2_g_node::store_all_bonds(stack, null)` (0x5ecab0) gives the bonds, and the walk reads the stack from the
    /// top (the index 0 of the stack). For each bond h, the p node of its d node on `g` (`DCM2_g_node::parameter_node(d)`, 0x854dc0) must
    /// exist and be fixed (+248 is 0), or have the internal status 12. Then `DCM2_parameter_data(h, at_normal_dof)`
    /// gives the direction, and the first [`parallel_or_perp`] with the angular resolution (+96) and the tolerance
    /// (+104) of the manager globals, and no positions, gives the result.
    pub(super) fn match_parametric_directions(&self, dir: Vec2, g: Id<GNode>) -> Option<Vec2> {
        if !self.an_alias_parametric(g) {
            return None;
        }
        let r = &self.globals.resolutions;
        let mut stack = Vec::new();
        self.store_all_bonds_of_node(g, None, &mut stack);
        for h in stack.into_iter().rev() {
            let Some(p) = self.existing_p_node(g, self.bonds[h].d_node) else {
                continue;
            };
            let fixed = self.p_nodes.nodes[p].fixed == FixedState::FIXED;
            if !fixed && self.p_s_status(p) != P_NODE_STATUS_12 {
                continue;
            }
            let Some(data) = self.parameter_data(h, self.at_normal_dof()) else {
                continue;
            };
            if let Some(out) = parallel_or_perp(dir, data.direction, r.angular, r.relative, None) {
                return Some(out);
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_parameter_state_is_6_only_for_the_states_2_5_and_6() {
        let states: Vec<i32> = (0..10).filter(|&s| parameter_state(ApplyState(s)).0 == 6).collect();
        assert_eq!(states, [2, 5, 6]);
        assert_eq!(parameter_state(ApplyState(4)).0, 0);
    }
}
