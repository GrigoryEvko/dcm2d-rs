//! `DCM2_normal_d_node` (0x148 bytes, vtable 0xdf9000, constructor 0x73ea00): the NORMAL (18) of `add_d`.
//!
//! The partition `add_d` (0x6506a0) makes this class for the type 18. The class has two fields more than a plain d
//! node: the array of the support d nodes (+312), which slot 89 (`prepare_for_resolve`, 0x743750) makes, and the
//! normal d node at +320. The constructor writes null into +312 and the node itself into +320.
//!
//! The class overrides these slots of the base vtable 0xdb7590 (measured with `gdb` in the vtables of the library):
//! 21 (`erase`, 0x7403f0), 37 (`clean_up`, 0x7403c0), 42 (`compute_output_status`, 0x73edd0), 43
//! (`set_output_status`, 0x7421c0), 89 (`prepare_for_resolve`, 0x743750), 92 (`measured_value`, 0x7405a0), 107
//! (`satisfied`, 0x741280), 133 (`construct_and_store`, 0x53e950), 153 (`calculate_enquired_help_point`, 0x740700),
//! 189 (`reset_for_compute`, 0x7422a0), 194 (`update_help_points`, 0x740450), 195 (`update_help_data`, 0x7404e0),
//! 198 (`enquire_computed_help_parameter`, 0x73ee40), 207 (`normal_constraint`, 0x743ea0, the result 1), and 208
//! (`normal_d_node`, 0x743eb0, the node itself). [`super::derived::OVERRIDES`] has the slots that have no port, and
//! the ported functions of the base class stop at them.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, GNode};
use super::normal_help::{EndHelp, is_curve};
use crate::branch::jbe;
use crate::construct::ellipse::{point_ellipse_correct_dimension_points, point_ellipse_dimension_points};
use crate::construct::spline_root::PN_DEFAULT;
use crate::construct::spline_root::{spline_line_correct_dimension_points, spline_line_dimension_points};
use crate::measure::correct_points::{PointTolerances, correct_dimension_points};
use crate::measure::dimension_points::{HelpVector, get_dimension_points_with_tolerances};
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::help_parameter::HelpParameter;
use crate::model::kinds::GeometryKind;
use crate::numeric::parametric_row::end_discon_side;

/// The normal alignment `DCM_NORM_ALIGN_FREE` (3): with it, the support d nodes are not tested.
const NORM_ALIGN_FREE: i32 = 3;

/// The fields of a `DCM2_normal_d_node` after the fields of the base class.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct NormalClass {
    /// The support d nodes (+312): the array of 8 that slot 89 (`prepare_for_resolve`, 0x743750) makes, or `None`
    /// (a null pointer). The constructor and slot 37 (`clean_up`, 0x7403c0) write null.
    pub supports: Option<[Option<Id<DNode>>; 8]>,
    /// The normal d node at +320, or `None` for the node itself. The constructor and slot 37 write the node itself.
    pub real: Option<Id<DNode>>,
}

/// The object at +336 (0x18 bytes) of a point (`DCM2_ig_normal_point`, vtable 0xd96b10) or of a line
/// (`DCM2_ig_normal_line`, vtable 0xd96ad8) of the construction of a normal d node (`construct_half`, 0x7426a0).
/// Slot 4 (`ig_normal_line`) gives the object only for the line (0x663560).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NormalIg {
    /// The normal d node (+8)
    pub d_node: Id<DNode>,
    /// The byte +16: the argument `a4` of `construct_half`, `true` for the first end
    pub first: bool,
    /// `true` for a `DCM2_ig_normal_line`, `false` for a `DCM2_ig_normal_point`
    pub line: bool,
}

/// The part of a d node in a NORMAL constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NormalPart {
    /// A `DCM2_normal_d_node` with its fields
    Normal(NormalClass),
    /// A `DCM2_normal_support_d_node` (0x140 bytes, vtable 0xdba9c0, constructor 0x40dcd0) of the construction of
    /// slot 89 of a normal d node
    Support {
        /// The normal d node (+312, slot 212 `my_normal_d_node`, 0x416e00)
        normal: Id<DNode>,
    },
}

/// The slots that `DCM2_normal_support_d_node` (vtable 0xdba9c0) replaces in the vtable of `DCM2_d_node` (0xdb7590),
/// read with `gdb`: (slot, name, address). The destructors and the export functions are not in the table. Slot 261
/// (`classify_help_point_type`, 0x3fe3b0, the function of `DCM2_directed_support_d_node`) writes 0 into +280: the port
/// has it in `activate`.
pub const NORMAL_SUPPORT_D_OVERRIDES: [(u16, &str, u32); 6] = [
    (72, "DCM2_normal_support_d_node::originating", 0x40_2440),
    (159, "DCM2_normal_support_d_node::originating_d", 0x40_1350),
    (
        201,
        "DCM2_normal_support_d_node::update_parametric_help_data",
        0x40_2320,
    ),
    (212, "DCM2_normal_support_d_node::my_normal_d_node", 0x41_6e00),
    (213, "DCM2_normal_support_d_node::normal_support_d_node", 0x41_6e10),
    (260, "DCM2_normal_support_d_node::support_help_point", 0x41_6420),
];

/// Return `true` for the types of the parametric cases of `DCM2_normal_d_node::satisfied` (0x741280): 3 thru 6 and
/// 18 thru 21.
fn is_parametric(kind: GeometryKind) -> bool {
    matches!(kind.0, 3..=6 | 18..=21)
}

impl<F: Application> System<F> {
    /// Return the fields of the normal class of `d`, or `None` for a d node of a different class. O(1).
    #[must_use]
    pub fn normal_class(&self, d: Id<DNode>) -> Option<&NormalClass> {
        match &self.d_nodes[d].normal {
            Some(NormalPart::Normal(class)) => Some(class),
            _ => None,
        }
    }

    /// Return `true` if `d` is a `DCM2_normal_d_node`: slot 207 (`normal_constraint`) gives 1. O(1).
    #[must_use]
    pub fn is_normal_d(&self, d: Id<DNode>) -> bool {
        self.normal_class(d).is_some()
    }

    /// Return the normal d node of a support d node (slot 212, `my_normal_d_node`), or `None` for a d node of a
    /// different class. O(1).
    #[must_use]
    pub fn normal_of_support(&self, d: Id<DNode>) -> Option<Id<DNode>> {
        match self.d_nodes[d].normal {
            Some(NormalPart::Support { normal }) => Some(normal),
            _ => None,
        }
    }

    /// The stop of `stop_at_override` for a `DCM2_normal_support_d_node`. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If the class replaces `slot` ([`NORMAL_SUPPORT_D_OVERRIDES`]): task B.4.
    pub(crate) fn stop_at_normal_support_override(&self, d: Id<DNode>, slot: u16) {
        if self.normal_of_support(d).is_none() {
            return;
        }
        if let Some(&(_, name, address)) = NORMAL_SUPPORT_D_OVERRIDES.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of a normal support d node) comes with task B.4");
        }
    }

    /// The support array of `d` through +320, as `DCM2_normal_d_node::support` (0x73ecf0) reads it. O(1).
    ///
    /// # Panics
    ///
    /// For a node whose +320 is a different d node: the walk with `swapped_supports` comes with the copy of a normal d
    /// node (task B.4).
    pub(super) fn normal_supports(&self, d: Id<DNode>) -> [Option<Id<DNode>>; 8] {
        let class = self.normal_class(d).expect("a normal d node");
        assert!(
            class.real.is_none_or(|r| r == d),
            "DCM2_normal_d_node::support (0x73ecf0) with a different d node at +320 comes with task B.4"
        );
        class.supports.unwrap_or_default()
    }

    /// `DCM2_normal_d_node::set_output_status(s, flagged)` (slot 43, 0x7421c0) with its slot 42
    /// (`compute_output_status`, 0x73edd0). O(1).
    ///
    /// The node of the walk is the normal d node, then each support d node (`support(0)` thru `support(7)`) whose
    /// internal status (`DCM2_s_node::status`) is less than the status of the node before it. The public status
    /// (+216) becomes the public status (`dcm_status`) of that node: the argument `s` and the old +216 have no
    /// effect. If the internal status of that node is 3 or less, the two g nodes of the ends (g1 first) get it
    /// (slot 29, `DCM2_g_node::set_status(status, false)`).
    pub(crate) fn normal_set_output_status(&mut self, d: Id<DNode>) {
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let (mut node, mut status) = (d, self.d_nodes[d].s_status[k]);
        for x in self.normal_supports(d).into_iter().flatten() {
            if self.d_nodes[x].s_status[k] < status {
                (node, status) = (x, self.d_nodes[x].s_status[k]);
            }
        }
        self.d_nodes[d].status = self.d_dcm_status(node);
        if status <= 3 {
            for h in self.d_nodes[d].bonds {
                self.set_g_status(self.bonds[h].g_node, status);
            }
        }
    }

    /// `DCM2_normal_support_d_node::support_help_point(&hp)` (slot 260, 0x416420) of the support d node `s`: the
    /// help point of its first end, or `None` if the data has not one help object (`n_help_points` is not 1). O(1).
    ///
    /// With g1 and g2 the g nodes of the bond +120 and of its pair, and the root +244: if the public status (+496) of
    /// g1 is not 3 (`G_OVER_DEFINED`), the d status (`dcm_status`) is 11, and the status of g2 is not 3,
    /// `DCM2_correct_dimension_points(g1, g2, data, root, value)` with the value of slot 95 gives the help points. Else
    /// `DCM2_get_dimension_points(g1, g2, data, root)` gives them. The result is a new help point of g1 with the help
    /// point of g1 (slot 6).
    ///
    /// A curve g1 (the TANGENT support of a curve end, with the line T as g2) goes to
    /// [`Self::curve_support_help_point`].
    ///
    /// # Panics
    ///
    /// For a support d node with an equal distance handler (+288, `value_for_help_points`, task B.4), and for the panics
    /// of the two functions of the dimension points.
    pub(super) fn support_help_point(&self, s: Id<DNode>) -> Option<EndHelp> {
        let data = &self.d_nodes[s].data;
        let count = data.vectors.iter().flatten().count() + data.parameters.iter().flatten().count();
        if count != 1 {
            return None;
        }
        assert!(
            self.d_nodes[s].equal.is_none(),
            "DCM2_equal_distance_handler::value_for_help_points in support_help_point (0x416420) comes with task B.4"
        );
        let [g1, g2] = self.d_nodes[s].bonds.map(|h| self.bonds[h].g_node);
        let root = self.d_nodes[s].circle_roots[1];
        let correct = self.g_nodes[g1].status != 3 && self.d_dcm_status(s) == 11 && self.g_nodes[g2].status != 3;
        if is_curve(self.geometry(g1).kind) {
            return Some(EndHelp::Parameter(self.curve_support_help_point(s, correct)));
        }
        let globals = self.bond_globals();
        let view = globals.view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let new = |b: &crate::construct::geometry::BondGeometry| {
            HelpVector::new(b.kind).unwrap_or_else(|| {
                panic!(
                    "support_help_point (0x416420) of the geometry type {} with no help vector comes with task B.4",
                    b.kind.0
                )
            })
        };
        let (mut h1, mut h2) = (new(&b1), new(&b2));
        let tol = PointTolerances {
            linear: self.globals.resolutions.linear,
            accuracy: globals.accuracy,
            prepare_undone: self.globals.prepare_undone,
            circle_help_points: globals.circle_help_points,
        };
        if correct {
            let value = self.solved_value(s);
            let _ = correct_dimension_points(&b1, &b2, data, root, value, &mut h1, &mut h2, &view, tol);
        } else {
            let _ = get_dimension_points_with_tolerances(&b1, &b2, data, root, &mut h1, &mut h2, &view, tol);
        }
        Some(EndHelp::Vector(h1.vector(view.state, true)))
    }

    /// The help parameter of [`Self::support_help_point`] (0x416420) for the support d node `s` of a curve g1 (an
    /// ellipse or a spline) and the line T g2, with the help parameter at end 0. O(k) in the iterations of the solve.
    ///
    /// The local help point h1 is a new help point of the curve (`DCM2_help_point(g1, unmapped)`). With `correct`,
    /// `DCM2_correct_dimension_points` (0x38f3c0) gives h1 the help parameter of the dimension points (slot 6) for the
    /// result 1 or −1, and else keeps the new help point. Else `DCM2_get_dimension_points` (0x38dea0) writes h1. The
    /// result is `DCM2_new_help_point(g1, unmapped(g2))` with `new_value(h1)` (slot 6): the base is
    /// `h1.parameter(true)`. The original reads `unmapped` of the end of g2 (the line) there, not of g1.
    ///
    /// # Panics
    ///
    /// For a curve that is not an ellipse or a spline (task B.3), and for the panics of the functions of the dimension
    /// points ([`point_ellipse_dimension_points`], [`point_ellipse_correct_dimension_points`],
    /// [`spline_line_dimension_points`], and [`spline_line_correct_dimension_points`]).
    fn curve_support_help_point(&self, s: Id<DNode>, correct: bool) -> HelpParameter {
        let data = &self.d_nodes[s].data;
        let [g1, g2] = self.d_nodes[s].bonds.map(|h| self.bonds[h].g_node);
        let globals = self.bond_globals();
        let ctx = &globals.view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let h1 = match b1.kind {
            GeometryKind::ELLIPSE if correct => {
                let value = self.solved_value(s);
                point_ellipse_correct_dimension_points(&b1, &b2, data, value, &globals).1
            }
            GeometryKind::ELLIPSE => point_ellipse_dimension_points(&b1, &b2, data, ctx, Some(&globals)).3,
            GeometryKind::SPLINE if correct => {
                let value = self.solved_value(s);
                spline_line_correct_dimension_points(&b1, &b2, data, value, &globals).1
            }
            GeometryKind::SPLINE => spline_line_dimension_points(&b1, &b2, data, &globals).1,
            other => panic!(
                "support_help_point (0x416420) of the curve type {} comes with task B.3",
                other.0
            ),
        };
        let unmapped_g2 = data.parameters[1].is_some_and(|e| e.help.unmapped);
        let mut out = HelpParameter::new(unmapped_g2);
        out.new_value(&h1, ctx.state);
        out
    }

    /// `DCM2_normal_d_node::relax_help_points(true, h1, h2)` (0x740240) of `update_help_points` (slot 194, 0x740450)
    /// and `update_help_data` (slot 195, 0x7404e0): the help points of the normal d node `d` from its supports. O(1).
    ///
    /// For the first end, then the second end, with a help object (`help_point_available`): `unlock_for_compute` (+32
    /// of the help object becomes 0), then the support 2 (the first end) or 3 (the second end). A support whose
    /// `support_help_point` (slot 260) gives a help point writes it into the end (`DCM2_dim_end::set_help_point`,
    /// 0x389850: slot 28, `set_value(help_point)`, if +28 and +32 of the help object are not 1). A help vector gets the
    /// vector, and a help parameter gets `parameter(true)` of the help point. The first end with a help object and no
    /// such support calls `get_help_points(h1, h2, null, false)` (0x73fa20, [`Self::normal_get_help_points`] with
    /// no relax) one time, and each end with no support help point gets its help point of that call in the same way.
    ///
    /// # Panics
    ///
    /// For a help point of a different kind than the end (task B.4). Also for the panics of
    /// [`Self::support_help_point`] and of [`Self::normal_get_help_points`].
    pub(crate) fn normal_update_help_points(&mut self, d: Id<DNode>) {
        let supports = self.normal_supports(d);
        let state = self.globals.apply_state;
        let mut computed: Option<[super::normal_help::EndHelp; 2]> = None;
        for i in 0..2 {
            let data = &mut self.d_nodes[d].data;
            if !data.help_points[i] {
                continue;
            }
            if let Some(end) = data.vectors[i].as_mut() {
                end.dword_32 = 0;
            } else if let Some(end) = data.parameters[i].as_mut() {
                end.help.dword_32 = 0;
            }
            let point = match supports[2 + i].and_then(|s| self.support_help_point(s)) {
                Some(point) => point,
                None => {
                    // The first end with no support help point calls `get_help_points(h1, h2, null, false)`
                    // (0x73fa20) one time, and each such end gets its local help point.
                    if computed.is_none() {
                        computed = Some(self.normal_get_help_points(d, false));
                    }
                    computed.as_ref().expect("the help points of get_help_points")[i]
                }
            };
            let data = &mut self.d_nodes[d].data;
            match (point, data.vectors[i].as_mut(), data.parameters[i].as_mut()) {
                (EndHelp::Vector(v), Some(end), _) => {
                    if end.dword_28 != 1 && end.dword_32 != 1 {
                        end.set_value(state, v);
                    }
                }
                (EndHelp::Parameter(h), None, Some(end)) => {
                    if !end.help.locked() {
                        end.help.set_value(state, h.parameter(state, true));
                    }
                }
                _ => panic!("relax_help_points (0x740240) with a help point of a different kind comes with task B.4"),
            }
        }
    }

    /// The part of `DCM2_normal_d_node::reset_for_compute(a1)` (slot 189, 0x7422a0) after the base function
    /// (`DCM2_d_node::reset_for_compute`), which the caller runs first. O(1).
    ///
    /// With a dimension data (slot 40), the function walks the support d nodes 2 and 3 (the TANGENT supports of the
    /// first and of the second end). For a support that is not null, the p node of the normal d node at the end
    /// (`DCM2_g_node::parameter_node(g, normal)`) is read first: with no p node, the step does nothing. A p node with
    /// the count +248 of 0, and a p node of the support at the same end with the count 0, give the support the
    /// parameter of the p node of the normal d node (slot 16 of the data, slot 21 of the internal source) and slot 189
    /// with `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a p node of the normal d node at the end of a support: the p nodes of the supports come with task B.4.
    pub(crate) fn normal_reset_for_compute(&self, d: Id<DNode>) {
        let supports = self.normal_supports(d);
        for (i, h) in self.d_nodes[d].bonds.into_iter().enumerate() {
            if supports[2 + i].is_none() {
                continue;
            }
            let g = self.bonds[h].g_node;
            assert!(
                self.parameter_node_of_bond(g, h).is_none(),
                "the p nodes of the support d nodes of DCM2_normal_d_node::reset_for_compute (0x7422a0) come with \
                 task B.4"
            );
        }
    }

    /// `DCM2_normal_d_node::satisfied(a1, a2, false)` (slot 107, 0x741280) of the normal d node `d`. O(1) without
    /// support d nodes.
    ///
    /// 1. `relax_help_points(false, h1, h2)` (0x740240) gives the help points of the two ends. With `false`, it writes
    ///    nothing into the dimension data, and the two help points are local. A line and a circle do not read them,
    ///    thus the port computes them only for a line and a parametric curve, and for two circles
    ///    ([`Self::normal_local_help_points`]).
    /// 2. The geometric test of the two ends g1 (the bond +120) and g2 (its pair):
    ///    - A line and a circle (2 or 12): the distance of the centre of the circle (slot 53) from the line
    ///      (`DCM2_gm_distance_to_point`). With `comisd L, m` and `jbe` (0x7414b5), L ≤ m (or a NaN) gives `false`.
    ///    - A line and a parametric curve (the types 3 thru 6 and 18 thru 21), in each sequence:
    ///      `l_pa_normal_satisfied` ([`Self::l_pa_normal_satisfied`]) with the help point of the curve end and the
    ///      discontinuity side of the curve end (slot 10 of the data, `pn_discon_side(g)`).
    ///    - Two circles: the intersection and the normal turning point of the two circles
    ///      ([`Self::circle_circle_normal_satisfied`]).
    ///    - Other pairs of a line or a circle with a type that has no case go to step 3.
    /// 3. With the normal alignment `DCM_NORM_ALIGN_FREE` (data +84 is 3), or with no support array (+312, also
    ///    through +320), the result is `true`. Else each support d node that is not null must be satisfied (slot
    ///    107 with `a1`, `a2`, and `false`).
    ///
    /// # Panics
    ///
    /// For the pairs of a circle and a curve, and of two curves (task S.3), and for a
    /// support array (the support d nodes of `prepare_for_resolve` come with task B.4).
    pub(crate) fn normal_satisfied(&self, d: Id<DNode>, option: i32) -> bool {
        self.assert_no_satisfied_reads(d);
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let linear = self.globals.resolutions.linear;
        let view = self.bond_globals().view;
        let line_and_circle = |line: Id<GNode>, circle: Id<GNode>| {
            let centre = self.quiet_geometry(circle).value(&view);
            let m = gm_distance_to_point(centre, &self.quiet_geometry(line), &view);
            !jbe(linear, m)
        };
        let circle = |k: GeometryKind| matches!(k.0, 2 | 12);
        let help_points = |case: &str| -> bool {
            panic!(
                "DCM2_normal_d_node::satisfied (0x741280) of {case} (the types {} and {}) needs the help points of \
                 relax_help_points (0x740240): task S.3",
                k1.0, k2.0
            )
        };
        // Slot 10 of the dimension data (`pn_discon_side(g)`, 0x382930): the side of the end of `g`, 2 with no end.
        let side = |i: usize| self.d_nodes[d].data.parameters[i].map_or(PN_DEFAULT, |e| end_discon_side(e.mask));
        let geometric = match k1.0 {
            1 if circle(k2) => line_and_circle(g1, g2),
            1 if is_parametric(k2) => {
                let [_, h2] = self.normal_local_help_points(d);
                self.l_pa_normal_satisfied(g1, g2, h2, side(1))
            }
            2 | 12 if k2 == GeometryKind::LINE => line_and_circle(g2, g1),
            2 | 12 if circle(k2) => self.circle_circle_normal_satisfied(d),
            2 | 12 if is_parametric(k2) => help_points("c_pa_normal_satisfied (0x740810)"),
            _ if is_parametric(k1) && k2 == GeometryKind::LINE => {
                let [h1, _] = self.normal_local_help_points(d);
                self.l_pa_normal_satisfied(g2, g1, h1, side(0))
            }
            _ if is_parametric(k1) && (matches!(k2.0, 2 | 12) || is_parametric(k2)) => {
                help_points("a parametric first end")
            }
            _ => true,
        };
        if !geometric {
            return false;
        }
        if self.d_nodes[d].data.alignments[3] == NORM_ALIGN_FREE {
            return true;
        }
        let class = self.normal_class(d).expect("a normal d node");
        let real = class.real.map_or(class.supports, |r| {
            self.normal_class(r)
                .expect("+320 of a normal d node is a normal d node")
                .supports
        });
        assert!(
            real.is_none(),
            "the support d nodes of DCM2_normal_d_node::satisfied (0x741280, option {option}) come with task B.4"
        );
        true
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the line 1 and the circle 2 (the centre (0, 0), the radius 1), the help point (1, 0) of the
    /// NORMAL 9 on the circle, and the NORMAL 9 of the line and the circle.
    fn line_and_circle(line: Shape) -> (System<TestApp>, Id<DNode>) {
        let mut app = TestApp::default();
        app.shapes.extend([(1, line), (2, Shape::Circle([0.0, 0.0], 1.0))]);
        app.dimensions.insert(9, (DType::Normal, 0.0));
        app.dimension_points.borrow_mut().insert((9, 2), [1.0, 0.0]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a line");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a circle");
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a NORMAL");
        (s, d)
    }

    #[test]
    fn a_normal_of_a_line_and_a_circle_asks_its_help_point_and_its_alignment() {
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        // Measured in the recorded wide session of the seed 6056: the type, three help points of the circle, then
        // the normal alignment with the two geometries.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "dimension_point(9, 2)",
                "dimension_point(9, 2)",
                "dimension_point(9, 2)",
                "normal_alignment(9, 1, 2)"
            ]
        );
        assert_eq!(s.normal_class(d), Some(&NormalClass::default()));
        assert_eq!(s.d_nodes[d].data.alignments[3], NORM_ALIGN_FREE);
        assert_eq!(s.partitions[s.main].global_data.normals, 1);
    }

    #[test]
    fn a_line_through_the_centre_satisfies_the_normal() {
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        assert!(s.d_node_satisfied(d));
        let (s, d) = line_and_circle(Shape::Line([0.0, 0.5], [1.0, 0.0]));
        assert!(!s.d_node_satisfied(d));
    }

    #[test]
    fn the_output_status_of_a_normal_is_its_own_status() {
        let (mut s, d) = line_and_circle(Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.d_nodes[d].status = 9;
        s.d_nodes[d].s_status[0] = 12;
        s.set_d_output_status(d, 8);
        // The internal status 12 gives the public status 11. The old status and the argument have no effect.
        assert_eq!(s.d_nodes[d].status, 11);
        s.d_nodes[d].s_status[0] = 2;
        s.set_d_output_status(d, 11);
        let ends = s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        // The internal status 2 (3 or less) goes to the two ends.
        assert!(ends.iter().all(|&g| s.g_nodes[g].s_status[0] == 2));
    }

    #[test]
    fn process_normal_constraints_prunes_an_active_normal() {
        let (mut s, d) = line_and_circle(Shape::Line([0.0, 0.5], [1.0, 0.0]));
        let p = s.main;
        s.process_normal_constraints(p);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        // With the preset option 10290 (the normal rotation), the point P of the construction is the intersection of
        // the line and the circle on the side of the help point (1, 0).
        let unknown = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        let point = unknown[1];
        assert_eq!(
            s.geometry(point).cached,
            Some(crate::model::geometry::GeometryValue::Point {
                position: d3u::geom::Vec2::new(d3u::maths::sqrt(1.0 - 0.25), 0.5)
            })
        );
    }

    #[test]
    fn without_the_normal_rotation_the_foot_points_are_the_normal_turning_points() {
        let (mut s, d) = line_and_circle(Shape::Line([0.0, 0.5], [1.0, 0.0]));
        let _ = s.globals.options.set_key(10_290, 0, || false);
        let p = s.main;
        s.process_normal_constraints(p);
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
        // `DCM2_gm_normal_tp` gives the point of the circle along the direction of the line nearest the help point.
        let unknown = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown);
        assert_eq!(
            s.geometry(unknown[1]).cached,
            Some(crate::model::geometry::GeometryValue::Point {
                position: d3u::geom::Vec2::new(1.0, 0.0)
            })
        );
    }
}
