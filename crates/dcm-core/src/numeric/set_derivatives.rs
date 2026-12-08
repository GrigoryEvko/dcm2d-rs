//! The derivatives of a set member in a numerical set: `DCM2_matrix_row::in_numerical_set` (0x6dbc20) and
//! `convert_to_set_derivatives` (0x709870, 0x708ab0).
//!
//! A member of a set has no unknowns of its own in a subdiagram that has the set as a record. Its record
//! ([`Subdiagram::set_members`], index 0) holds the reference point and the angle scale of the member. A row first
//! gets the derivatives of the member, as for each other geometry. Then the conversion changes them into the
//! derivatives of the components of the set (the translation, the rotation, and the scales), and the row writes them
//! with the columns of the set record (`write_derivative_terms` with `use_numericg` of the member).
//!
//! The conversion of the set types:
//!
//! - 7, a scalable set: `DCM2_derivatives::dm_scalable_set_derivatives` (0x3ee270)
//! - 8 and 9, a uni- and a bi-scalable set: `dm_ani_scalable_set_derivatives(ng, set, bi)` (0x3efd10)
//! - 10, a rigid set: `dm_set_derivatives` (0x3ed630).
//!
//! Each conversion starts with `zero_derivatives` (0x74f260) of the numeric geometry of the set
//! ([`System::set_zero_derivatives`]). In the formulas, d is the derivative vector of the member, C the reference
//! point of the set record (+8), L the angle scale of the set record (+40), and S its scale (+80). `a % b` is the
//! scalar product ([`Vec2::dot`]), `a * b` of two vectors the cross product ([`Vec2::cross`]), and `!a` is
//! (a.y, −a.x).

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use super::subdiagram::{NumericG, Subdiagram};
use crate::branch;
use crate::measure::derivative::{COMPONENTS, GeometryDerivatives};
use crate::model::geometry::GeometryValue;
use crate::system::System;

/// π/8 (the double 0.3926990816987241 of `zero_derivatives`): the step limit of a turn, in units of the angle scale.
const TURN_LIMIT: f64 = core::f64::consts::FRAC_PI_8;

/// `D3U_vec2::operator!` (0xb5f1e0): (y, −x).
const fn perpendicular(v: Vec2) -> Vec2 {
    Vec2::new(v.y, -v.x)
}

/// The scalar `k` times the vector `v`: `operator*(double, const D3U_vec2 &)` (0xb5f240) and
/// `D3U_vec2::operator*(double)`. O(1).
fn scaled(v: Vec2, k: f64) -> Vec2 {
    Vec2::new(v.x * k, v.y * k)
}

impl<F: Application> System<F> {
    /// `DCM2_matrix_row::in_numerical_set(g)` (0x6dbc20) for the record `r` of an end: the record of the set of a
    /// member (`use_numericg` of a record with the index 0) if that record has a set type 7 thru 10, else `None`.
    /// O(n) in the records.
    pub(super) fn numerical_set_record<'s>(&self, s: &'s Subdiagram, r: &NumericG) -> Option<&'s NumericG> {
        if r.index != 0 || self.my_set(r.node).is_none() {
            return None;
        }
        let set = s.record(self.use_numericg(s, r.node));
        (7..=10).contains(&self.geometry(set.node).kind.0).then_some(set)
    }

    /// `DCM2_numeric_geometry::zero_derivatives(L, A)` (0x74f260) of the numeric geometry of a set record. O(1).
    ///
    /// Each derivative is 0.0 and each step limit l = L/A, with the linear resolution L and the angular resolution A.
    /// Then the component 2 gets π/8·L_s, with the angle scale L_s of the record (+40), and for the type 7 also the
    /// component 3. For the types 8 and 9, λ1 is `scale_transform1` (0x5b45f0) of the set geometry: if 1.0 > λ1
    /// (`comisd` with `jbe`), the component 3 gets l / `maxsd(E, λ1)`, with E the relative resolution (+104). The type 9
    /// does the same for the component 4 with λ2 (`scale_transform2`).
    pub(crate) fn set_zero_derivatives(&self, set: &NumericG) -> GeometryDerivatives {
        let res = self.globals.resolutions;
        let limit = res.linear / res.angular;
        let mut d = GeometryDerivatives {
            values: [0.0; COMPONENTS],
            step_limits: [limit; COMPONENTS],
        };
        let kind = self.geometry(set.node).kind.0;
        d.step_limits[2] = TURN_LIMIT * set.angle_scale;
        if kind == 7 {
            d.step_limits[3] = TURN_LIMIT * set.angle_scale;
        }
        let slots = &self.geometry(set.node).slots;
        let state = self.globals.apply_state;
        if matches!(kind, 8 | 9) {
            let lambda = slots.scale_transform1(state, res.angular);
            if 1.0 > lambda {
                d.step_limits[3] = limit / branch::maxsd(res.relative, lambda);
            }
        }
        if kind == 9 {
            let lambda = slots.scale_transform2(state, res.angular);
            if 1.0 > lambda {
                d.step_limits[4] = limit / branch::maxsd(res.relative, lambda);
            }
        }
        d
    }

    /// `DCM2_matrix_row::convert_to_set_derivatives(g, ng, &set_ng)` (0x708ab0): the derivatives `d` of the member
    /// record `member` as the derivatives of the record `set` of its set. O(1).
    ///
    /// The member gives the values of its numeric geometry (refer to [`Self::numeric_geometry`]): the position P of
    /// a point (slot 169), the base point B (slot 51) and the direction u (slot 52) of a line, the centre P (slot 53)
    /// and the radius r (slot 54) of a circle, and its reference point R and angle scale L_m.
    ///
    /// The type 7 (0x3ee270, a switch on the type of the member):
    ///
    /// - A point (0) and a fixed-radius circle (12, with its centre): (d0, d1), (d % !(P − C)) / L, (d % (P − C)) / L.
    /// - A line (1): −d0·!u, (((C − R) % u)·d0 + (−d1·L_m)) / L, (((C − B) * u)·d0) / L.
    /// - A circle (2): (d0, d1), (d % !(P − C)) / L, ((r·d2) + d % (P − C)) / L.
    ///
    /// The types 8 and 9 (0x3efd10), with the scale directions e1 (`get_set_e1(true)`, slot 77 or 78 of the set
    /// geometry) and e2 = !e1 (`get_set_e2`):
    ///
    /// - A point (0) and a fixed-radius circle (12): (d0, d1), (d % !(P − C)) / L, (d % (((P − C) % e1)·e1)) / S,
    ///   and for the type 9 the same with e2 for the component 4.
    /// - A line (1): (−d0·u.y, u.x·d0), (((C − R) % u)·d0 + (−d1·L_m)) / L. With σ = sin((φu − φe1) + φu − φe1)·−0.5
    ///   (φ is `D3U_vec2::argument`): the component 3 is (((L_m·d1)·σ) + (((B − R)·σ) * !u − (((B − C) % e1)·e1) * u)·d0)
    ///   / S, and for the type 9 the same with e2 for the component 4.
    /// - A circle and an ellipse (2 and 3): no derivative (the function returns after `zero_derivatives`).
    ///
    /// The type 10 (0x3ed630, a switch on `alias`, which gives 0 for a circle):
    ///
    /// - A point and a circle: (d0, d1), (d % !(P − C)) / L, with the centre of a circle.
    /// - A line: (−d0·u.y, d0·u.x), (((C − R) % u)·d0 + (−d1·L_m)) / L.
    /// - A spline and the other parametrics (the types 4 thru 6 and 18 thru 21): (d0, d1), (d2·L_m) / L.
    ///
    /// # Panics
    ///
    /// For the other member types: an ellipse in the types 7 and 10, and the parametrics of the types 7 thru 9 (task
    /// C.1jn).
    pub(super) fn convert_to_set_derivatives(
        &self,
        member: &NumericG,
        set: &NumericG,
        d: &GeometryDerivatives,
    ) -> GeometryDerivatives {
        let mut out = self.set_zero_derivatives(set);
        let ng = self.numeric_geometry(member);
        let kind = self.geometry(set.node).kind.0;
        let c = set.reference;
        let l = set.angle_scale;
        let dv = Vec2::new(d.values[0], d.values[1]);
        let v = &mut out.values;
        match (kind, ng.value) {
            (_, GeometryValue::Point { position: p }) => {
                v[0] = d.values[0];
                v[1] = d.values[1];
                let r = p - c;
                v[2] = dv.dot(perpendicular(r)) / l;
                match kind {
                    7 => v[3] = dv.dot(r) / l,
                    8 | 9 => self.ani_point_scales(set, p, dv, v),
                    _ => {}
                }
            }
            (_, GeometryValue::Circle { centre, .. }) if ng.fixed_radius || kind == 10 => {
                v[0] = d.values[0];
                v[1] = d.values[1];
                let r = centre - c;
                v[2] = dv.dot(perpendicular(r)) / l;
                match kind {
                    7 => v[3] = dv.dot(r) / l,
                    8 | 9 => self.ani_point_scales(set, centre, dv, v),
                    _ => {}
                }
            }
            (7, GeometryValue::Circle { centre, radius }) => {
                v[0] = d.values[0];
                v[1] = d.values[1];
                let r = centre - c;
                v[2] = dv.dot(perpendicular(r)) / l;
                let dot = dv.dot(r);
                v[3] = (radius * d.values[2] + dot) / l;
            }
            (8 | 9, GeometryValue::Circle { .. } | GeometryValue::Ellipse { .. }) => {}
            (_, GeometryValue::Line { point: b, direction: u }) => {
                let (d0, d1) = (d.values[0], d.values[1]);
                let reference = ng.reference;
                v[0] = -d0 * u.y;
                v[1] = if kind == 7 { -u.x * -d0 } else { u.x * d0 };
                v[2] = ((c - reference).dot(u) * d0 + (-d1 * ng.angle_scale)) / l;
                match kind {
                    7 => v[3] = ((c - b).cross(u) * d0) / l,
                    8 | 9 => {
                        let e1 = self.aniso_set_direction_turned(set.node);
                        let line_scale = |e: Vec2| {
                            let sigma = {
                                let (pu, pe) = (u.argument(), e.argument());
                                maths::sin(pu - pe + pu - pe) * -0.5
                            };
                            let projected = scaled(e, (b - c).dot(e));
                            let k = scaled(b - reference, sigma).cross(perpendicular(u)) - projected.cross(u);
                            (ng.angle_scale * d1 * sigma + k * d0) / set.scale_scale
                        };
                        v[3] = line_scale(e1);
                        if kind == 9 {
                            v[4] = line_scale(perpendicular(e1));
                        }
                    }
                    _ => {}
                }
            }
            // The aliases 4 thru 6 and 18 thru 21 of `dm_set_derivatives` (LABEL_12): the translation, and the
            // rotation (d2·L_m)/L. A spline has the alias 3 (refer to `alias_kind`), which goes to LABEL_12 with the
            // byte +121 of the numeric geometry clear. Only the concentric derivatives of `dm_derivatives` (the d node
            // types 2 and 78) set that byte, and a spline has no concentric constraint.
            (10, _) if matches!(self.geometry(member.node).kind.0, 4..=6 | 18..=21) => {
                v[0] = d.values[0];
                v[1] = d.values[1];
                v[2] = d.values[2] * ng.angle_scale / l;
            }
            (_, value) => panic!(
                "convert_to_set_derivatives (0x708ab0) of a member {value:?} of a set of the type {kind} comes with \
                 task C.1jn"
            ),
        }
        out
    }

    /// The scale components of `dm_ani_scalable_set_derivatives` (0x3efd10) for a point P with the derivative d: the
    /// component 3 is (d % (((P − C) % e1)·e1)) / S, and for a bi-scalable set (the type 9) the component 4 is the
    /// same with e2 = !e1. O(1).
    fn ani_point_scales(&self, set: &NumericG, p: Vec2, d: Vec2, v: &mut [f64; COMPONENTS]) {
        let e1 = self.aniso_set_direction_turned(set.node);
        let scale = |e: Vec2| d.dot(scaled(e, (p - set.reference).dot(e))) / set.scale_scale;
        v[3] = scale(e1);
        if self.geometry(set.node).kind.0 == 9 {
            v[4] = scale(perpendicular(e1));
        }
    }
}
