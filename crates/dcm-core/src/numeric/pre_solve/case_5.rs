//! The pre-solve case 5 of `DCM2_subdiagram_pre_solve` (0x870350): an arc length equation whose circle, centre,
//! lines, and two end points are in a known configuration (task B.3).

use dcm_frustum::app::Application;

use super::super::node::contains_member;
use super::super::subdiagram::Subdiagram;
use crate::measure::residual::d_node_angle;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::e_node::{ENode, EType};
use crate::system::nodes::{DNode, GNode, RNode, VNode};

/// The result of `DCM2_e_node_util::arc_length_equation(e, &value, &v1, &v2)` (0x45c200) for an arc length equation.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ArcLengthEquation {
    /// The value of the arc length (`value`): the value of the dimension data of the arc length d node
    pub value: f64,
    /// The variable of the winding angle (`v1`): the variable of the term whose `DCM2_variable` has the byte +131
    pub angle: Id<GNode>,
    /// The variable of the radius (`v2`): the variable of the other term
    pub radius: Id<GNode>,
}

/// The eight nodes of `find_case_5_configuration` (0x86f2d0), in the order of its arguments.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Case5Configuration {
    /// The circle member (a1): a circle (the type 2 or 12) with one active radius
    pub circle: Id<GNode>,
    /// The centre (a2): the active concentric point of the circle
    pub centre: Id<GNode>,
    /// The first line (a3): the original (slot 62) of the first node of the angle d node
    pub line_1: Id<GNode>,
    /// The second line (a4): the original (slot 62) of the second node of the angle d node
    pub line_2: Id<GNode>,
    /// The first end point (a5): a fixed point on the circle and on the first line
    pub point_1: Id<GNode>,
    /// The second end point (a6): a fixed point on the circle and on the second line
    pub point_2: Id<GNode>,
    /// The angle d node (a7) whose variable is the winding angle variable
    pub angle: Id<DNode>,
    /// The r node (a8) of the active radius of the circle, whose variable is the radius variable
    pub radius: Id<RNode>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_pre_solve::pre_solve_case_5()` (0x870350): more than 5 members, more than 9 v records, and
    /// more than 1 fixed neighbour, with an arc length equation. Else the result is `false`. O(e·(n + v·f)).
    ///
    /// The loop of a large subdiagram reads only the v records that are e nodes (slot 4, `an_e_node`). The v array
    /// of the original (+64) holds the d, r, and e records. The port keeps the e records in
    /// [`Subdiagram::equations`]. Thus a large subdiagram with no e record gives `false` (measured in `c8_polygon`).
    ///
    /// An e record continues only if [`Self::arc_length_equation`] gives a result and
    /// [`Self::find_case_5_configuration`] finds the configuration. Else the loop goes to the next record.
    ///
    /// # Panics
    ///
    /// For a configuration: the steps after `find_case_5_configuration` come with task B.3.
    pub fn pre_solve_case_5(&mut self, s: &Subdiagram) -> bool {
        let large = s.g.len() > 5 && s.v.len() + s.equations.len() > 9 && s.fixed.len() > 1;
        if !large {
            return false;
        }
        for &e in &s.equations {
            let Some(arc) = self.arc_length_equation(e) else {
                continue;
            };
            if self.find_case_5_configuration(s, arc.angle, arc.radius).is_some() {
                panic!("the steps of pre_solve_case_5 (0x870350) after find_case_5_configuration come with task B.3");
            }
        }
        false
    }

    /// `DCM2_e_node_util::arc_length_equation(e, &value, &v1, &v2)` (0x45c200): the value and the two variables of
    /// `e` if `e` is the equation of an arc length, else `None`. O(1).
    ///
    /// The steps of the original:
    ///
    /// 1. Slot 154 of the e node (`DCM2_e_node::linear_equation`, 0x458160) is slot 6 of the equation object:
    ///    `DCM2_linear_equation::linear_equation` (0x45d870) gives 1, and the base `DCM2_equation` (0x45d760) gives
    ///    0. Thus each equation that is not `DCM_NON_LINEAR_EQUATION` gives `None`.
    /// 2. The number of cf nodes of the stack (+240, the count at +1040) must be 2.
    /// 3. Slot 309 (`variable_g_node`) of the node of each of the two cf nodes must give a variable.
    /// 4. The byte +131 of the `DCM2_variable` (+208) of one variable, and only one, must be set: that variable is
    ///    the winding angle variable `v1`, and the other is the radius variable `v2`.
    /// 5. With an associated d node (`DCM2_e_node::associated_d_node`, 0x45ad40: slot 65 of the v node at +280), the
    ///    type (+236) must be 31 (ARC_LENGTH). The value is `DCM2_dimension_data::value` of its dimension data (slot
    ///    40), and the result is 1.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 14052: the e node has the vtable 0xdbea40, slot 154 is
    /// 0x458160, the equation object has the vtable 0xd8f580, the type 0, the flags 2, and one cf node. The result
    /// is 0.
    ///
    /// # Panics
    ///
    /// For an equation with no associated d node that passes step 4: the path of `DCM2_rand` and
    /// `matching_derivative_and_sign` comes with task B.3.
    #[must_use]
    pub fn arc_length_equation(&self, e: Id<ENode>) -> Option<ArcLengthEquation> {
        let node = &self.e_nodes[e];
        if node.equation.kind != EType::NON_LINEAR || node.terms.len() != 2 {
            return None;
        }
        let [first, second] = [node.terms[0], node.terms[1]].map(|t| (t.component.is_none()).then_some(t.variable));
        let (first, second) = (
            first.filter(|&v| self.is_variable_g(v))?,
            second.filter(|&v| self.is_variable_g(v))?,
        );
        let (angle, radius) = match (self.variable_angle_flag(first), self.variable_angle_flag(second)) {
            (true, false) => (first, second),
            (false, true) => (second, first),
            _ => return None,
        };
        let Some(d) = self.arc_length_of_e(e) else {
            panic!(
                "the DCM2_rand path of arc_length_equation (0x45c200) for an equation with no associated d node comes \
                 with task B.3"
            );
        };
        (self.d_nodes[d].kind == ConstraintKind::ARC_LENGTH).then(|| ArcLengthEquation {
            value: self.d_nodes[d].data.value(),
            angle,
            radius,
        })
    }

    /// The byte +131 of the `DCM2_variable` (+208) of the variable g node `v`. The constructor (0xb7db30) and
    /// `set_angle` (0xb7dd20) set it together with the kind 1 (+556), for a variable of an angle (slot 105 of its v
    /// node) or of an arc length winding angle. O(1).
    fn variable_angle_flag(&self, v: Id<GNode>) -> bool {
        let node = &self.g_nodes[v];
        if let Some(public) = node.public_variable.as_deref() {
            return public.kind == 1;
        }
        node.variable
            .as_deref()
            .is_some_and(|chain| d_node_angle(self.d_nodes[chain.d_node].kind, false))
    }

    /// `DCM2_subdiagram_pre_solve::find_case_5_configuration(...)` (0x86f2d0) with the winding angle variable `angle`
    /// (a9) and the radius variable `radius` (a10). The result is the configuration, or `None` (the original writes
    /// null into each output). O(n·v·f) in the members, the v records, and the fixed neighbours.
    ///
    /// For each member from the start that is a circle (the type 2 or 12):
    ///
    /// 1. `store_all_active_radii` must give one radius bond. Its r node must have a variable, the variable must be
    ///    `radius`, and the subdiagram must contain it (`contains(g, false, true)`). The concentric point of the
    ///    circle (`concentric_point(true)`) must not be null: it is the centre.
    /// 2. For each v record from the start with a d node (slot 80, `a_d_node`) that is an angle (slot 105) and whose
    ///    variable is `angle`: the originals (slot 62) of its two nodes must be lines that are coincident to the
    ///    centre (`all_coincident_to`). Then each fixed neighbour from the start that is a point and that is
    ///    coincident to the circle becomes the first end point if it is coincident to the first line, and the second
    ///    end point if it is coincident to the second line. When the two end points are set, the result is the
    ///    configuration.
    ///
    /// The two end points stay from one v record and one member to the next: the original writes them only at the
    /// start and at the end of a search with no result.
    #[must_use]
    pub fn find_case_5_configuration(
        &self,
        s: &Subdiagram,
        angle: Id<GNode>,
        radius: Id<GNode>,
    ) -> Option<Case5Configuration> {
        let mut point_1 = None;
        let mut point_2 = None;
        for record in &s.g {
            let circle = record.node;
            if !matches!(
                self.geometry(circle).kind,
                GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE
            ) {
                continue;
            }
            let radii = self.store_all_active_radii(circle);
            let &[hr] = radii.as_slice() else {
                continue;
            };
            let r = self.radius_bonds[hr].r_node;
            if self.r_nodes[r].variable != Some(radius) || !contains_member(s, radius) {
                continue;
            }
            let Some(centre) = self.concentric_point(circle, true) else {
                continue;
            };
            for v in &s.v {
                let VNode::D(d) = v.node else {
                    continue;
                };
                if !d_node_angle(self.d_nodes[d].kind, false) || self.dimension_variables.get(&d) != Some(&angle) {
                    continue;
                }
                let [line_1, line_2] = self.d_nodes[d].bonds.map(|h| self.split_original(self.bonds[h].g_node));
                let lines = self.geometry(line_1).kind == GeometryKind::LINE
                    && self.geometry(line_2).kind == GeometryKind::LINE;
                if !lines || !self.all_coincident_to(line_1, centre) || !self.all_coincident_to(line_2, centre) {
                    continue;
                }
                for f in &s.fixed {
                    let point = f.node;
                    if self.geometry(point).kind != GeometryKind::POINT || !self.all_coincident_to(circle, point) {
                        continue;
                    }
                    if self.all_coincident_to(self.split_original(line_1), point) {
                        point_1 = Some(point);
                    }
                    if self.all_coincident_to(self.split_original(line_2), point) {
                        point_2 = Some(point);
                    }
                    if let (Some(point_1), Some(point_2)) = (point_1, point_2) {
                        return Some(Case5Configuration {
                            circle,
                            centre,
                            line_1,
                            line_2,
                            point_1,
                            point_2,
                            angle: d,
                            radius: r,
                        });
                    }
                }
            }
        }
        None
    }
}
