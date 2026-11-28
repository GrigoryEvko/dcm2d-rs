//! The parametric curves of the test application (`DCM_PARAMETRIC`, 4), and the offset curves (`DCM_add_offset_g`).
//!
//! The library evaluates a parametric curve only through the callbacks of the application (fields 62 to 73 of
//! `DCM_frustum_functions`). Thus the test application needs a real curve: [`ParametricSpec`] gives one, and
//! [`ParametricSpec::evaluate`] evaluates it. The callbacks of `frustum/parametric.rs` and the port runner use the same
//! functions, with `d3u::maths` for the trigonometric terms. Thus the original and the port get the same bits.
//!
//! # The curve
//!
//! The curve has a frame: an origin `o` and a unit direction `d` of its x axis, with the normal `n = (-d.y, d.x)`. In
//! the frame, the local point is
//!
//! `L(t) = (X(t) + c.x cos t + s.x sin t, Y(t) + c.y cos t + s.y sin t)`
//!
//! with the polynomials `X` and `Y` of the coefficients `x` and `y`. The point is `o + L.x d + L.y n`. A polynomial
//! curve is open, and the trigonometric terms with no polynomial give a closed curve of the period 2π. The callback
//! `transform` moves the frame: refer to [`ParametricSpec::transform`].

use serde::{Deserialize, Serialize};

use crate::scenario::EnumValue;

/// The data of a parametric curve. Refer to the module documentation for the formula.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ParametricSpec {
    /// The origin of the frame
    #[serde(default)]
    pub origin: [f64; 2],
    /// The unit direction of the x axis of the frame. `parametric_direction` gives it
    #[serde(default = "x_axis")]
    pub direction: [f64; 2],
    /// The coefficients of the polynomial `X` of the local x coordinate, from the constant term
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub x: Vec<f64>,
    /// The coefficients of the polynomial `Y` of the local y coordinate, from the constant term
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub y: Vec<f64>,
    /// The coefficients of `cos t` in the local coordinates (x, y)
    #[serde(default)]
    pub cos: [f64; 2],
    /// The coefficients of `sin t` in the local coordinates (x, y)
    #[serde(default)]
    pub sin: [f64; 2],
    /// The limits of the parameter. With limits, `parametric_limits` writes them and gives `DCM_TRUE`. Without
    /// limits, it writes nothing and gives `DCM_FALSE`
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub limits: Option<[f64; 2]>,
    /// The period of a closed curve, which `parametric_period` gives. 0 is an open curve
    #[serde(default)]
    pub period: f64,
    /// The parameters of the discontinuities, in increasing sequence. `parametric_n_discons` gives their number, and
    /// `parametric_discon_data` gives the parameter and the values on each side of the discontinuity with its index
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub discontinuities: Vec<f64>,
    /// The extension of the curve at the minimum end of the parameter. Without it, `parametric_extension_data` gives
    /// `DCM_PARA_EXT_NONE` for that end
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub extension_min: Option<ExtensionSpec>,
    /// The extension of the curve at the maximum end of the parameter
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub extension_max: Option<ExtensionSpec>,
    /// The id of a point that the origin follows. At `parametric_regenerate`, the origin becomes the position of that
    /// point, and `parametric_undo_regenerate` gives the origin of before the last regenerate. A `DCM_DEPENDENCE` of the
    /// curve on the point makes the library regenerate the curve when the point moves
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub follow: Option<u32>,
    /// The origins of before each regenerate that has no undo, the last at the end
    #[serde(skip)]
    pub history: Vec<[f64; 2]>,
}

/// The extension of a parametric curve at one end: the answers of `parametric_extension_data` and
/// `parametric_extension_parameters`.
///
/// `parametric_extension_evaluator` gives the line that touches the curve at the limit of that end:
/// `P(t) = P(e) + (t - e) P'(e)`, with the first derivative `P'(e)` and the second derivative 0.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ExtensionSpec {
    /// The `DCM_para_ext_type` of the extension
    #[serde(rename = "type", default = "linear_extension")]
    pub ext_type: EnumValue,
    /// The `DCM_para_ext_start_type` of the extension
    #[serde(default = "end_start")]
    pub start_type: EnumValue,
    /// The `DCM_para_ext_end_type` of the extension
    #[serde(default = "fixed_end")]
    pub end_type: EnumValue,
    /// The two parameters that `parametric_extension_parameters` writes
    #[serde(default)]
    pub parameters: [f64; 2],
}

/// An offset curve (`DCM_add_offset_g`) of a different curve of the scenario: the answers of `offset_distance` and
/// `offset_orientation`. `update_offset_data` writes the new side and distance into it.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct OffsetSpec {
    /// The id of the curve of the offset: an ellipse, a spline, or a parametric curve that comes before the offset
    pub parent: u32,
    /// The distance of the offset from its curve
    pub distance: f64,
    /// The `DCM_offset_side` of the offset
    #[serde(default = "left_side")]
    pub side: EnumValue,
}

/// The default of [`OffsetSpec::side`].
fn left_side() -> EnumValue {
    EnumValue::Name("DCM_OFFSET_LEFT".to_owned())
}

/// The point and the first two derivatives of a curve at one parameter.
pub type CurveValues = [[f64; 2]; 3];

/// The default of [`ParametricSpec::direction`].
const fn x_axis() -> [f64; 2] {
    [1.0, 0.0]
}

/// The default of [`ExtensionSpec::ext_type`].
fn linear_extension() -> EnumValue {
    EnumValue::Name("DCM_PARA_EXT_TYPE_LINEAR".to_owned())
}

/// The default of [`ExtensionSpec::start_type`].
fn end_start() -> EnumValue {
    EnumValue::Name("DCM_PARA_EXT_START_TYPE_END".to_owned())
}

/// The default of [`ExtensionSpec::end_type`].
fn fixed_end() -> EnumValue {
    EnumValue::Name("DCM_PARA_EXT_END_TYPE_FIXED".to_owned())
}

/// Return the value, the first derivative, and the second derivative of the polynomial with the coefficients `a` (from
/// the constant term) at `t`, with the Horner method. O(n) in the coefficients.
fn polynomial(a: &[f64], t: f64) -> [f64; 3] {
    let (mut p, mut d1, mut d2) = (0.0, 0.0, 0.0);
    for &c in a.iter().rev() {
        d2 = d2 * t + 2.0 * d1;
        d1 = d1 * t + p;
        p = p * t + c;
    }
    [p, d1, d2]
}

impl ParametricSpec {
    /// Return the local coordinates of the point and of the two derivatives at `t`. O(n) in the coefficients.
    fn local(&self, t: f64) -> CurveValues {
        let (s, c) = (d3u::maths::sin(t), d3u::maths::cos(t));
        let px = polynomial(&self.x, t);
        let py = polynomial(&self.y, t);
        let term = |k: usize, p: [f64; 3]| {
            [
                p[0] + self.cos[k] * c + self.sin[k] * s,
                p[1] - self.cos[k] * s + self.sin[k] * c,
                p[2] - self.cos[k] * c - self.sin[k] * s,
            ]
        };
        let (lx, ly) = (term(0, px), term(1, py));
        [[lx[0], ly[0]], [lx[1], ly[1]], [lx[2], ly[2]]]
    }

    /// Return the vector of the frame with the local coordinates `v`: `v.x d + v.y n`.
    fn turn(&self, v: [f64; 2]) -> [f64; 2] {
        let d = self.direction;
        [v[0] * d[0] - v[1] * d[1], v[0] * d[1] + v[1] * d[0]]
    }

    /// Return the point, the first derivative, and the second derivative of the curve at `t`. O(n) in the
    /// coefficients.
    #[must_use]
    pub fn evaluate(&self, t: f64) -> CurveValues {
        let [p, d1, d2] = self.local(t);
        let v = self.turn(p);
        [
            [self.origin[0] + v[0], self.origin[1] + v[1]],
            self.turn(d1),
            self.turn(d2),
        ]
    }

    /// Return the extension at the end `end` (`DCM_para_ext_end`: 0 is the minimum, 1 is the maximum), if the curve
    /// has one.
    #[must_use]
    pub fn extension(&self, end: i32) -> Option<&ExtensionSpec> {
        match end {
            0 => self.extension_min.as_ref(),
            1 => self.extension_max.as_ref(),
            _ => None,
        }
    }

    /// Return the point and the two derivatives of the extension at the end `end` at `t`: the line that touches the
    /// curve at the limit of that end. Refer to [`ExtensionSpec`].
    ///
    /// # Errors
    ///
    /// If the curve has no limits, or if `end` is not 0 or 1.
    pub fn evaluate_extension(&self, end: i32, t: f64) -> Result<CurveValues, String> {
        let limits = self
            .limits
            .ok_or("the curve has no limits, thus its extension has no start. Give the curve limits")?;
        let e = match end {
            0 => limits[0],
            1 => limits[1],
            other => {
                return Err(format!(
                    "the end {other} is not DCM_PARA_EXT_END_MIN or DCM_PARA_EXT_END_MAX"
                ));
            }
        };
        let [p, d1, _] = self.evaluate(e);
        let step = t - e;
        Ok([[p[0] + step * d1[0], p[1] + step * d1[1]], d1, [0.0, 0.0]])
    }

    /// Return the parameter of the discontinuity with the index `n`, from 1 (measured: the library asks for the
    /// indices 1 thru `parametric_n_discons`).
    ///
    /// # Errors
    ///
    /// If the curve has no discontinuity with that index.
    pub fn discontinuity(&self, n: i32) -> Result<f64, String> {
        usize::try_from(n)
            .ok()
            .and_then(|index| index.checked_sub(1))
            .and_then(|index| self.discontinuities.get(index).copied())
            .ok_or_else(|| {
                format!(
                    "the curve has {} discontinuities, and it has no discontinuity {n}",
                    self.discontinuities.len()
                )
            })
    }

    /// Move the frame with the rigid transform `m` (3×3, row order): the origin with all of `m`, and the direction
    /// with the 2×2 part only, as `transform_shape` moves the frame of an ellipse.
    pub fn transform(&mut self, m: &[f64; 9]) {
        let (o, d) = (self.origin, self.direction);
        self.origin = [m[0] * o[0] + m[1] * o[1] + m[2], m[3] * o[0] + m[4] * o[1] + m[5]];
        self.direction = [m[0] * d[0] + m[1] * d[1], m[3] * d[0] + m[4] * d[1]];
    }

    /// Make the curve again for `parametric_regenerate`: keep the origin in the history, and move the origin to
    /// `followed`, the position of the point of [`Self::follow`]. A curve with no point keeps its origin.
    pub fn regenerate(&mut self, followed: Option<[f64; 2]>) {
        self.history.push(self.origin);
        if let Some(position) = followed {
            self.origin = position;
        }
    }

    /// Undo the last regenerate for `parametric_undo_regenerate`: give the origin of before it, and return `true`.
    /// Return `false` if no regenerate has no undo.
    pub fn undo_regenerate(&mut self) -> bool {
        self.history.pop().is_some_and(|origin| {
            self.origin = origin;
            true
        })
    }
}

/// Regenerate the curve `id` of the model for `parametric_regenerate`: refer to [`ParametricSpec::regenerate`]. The
/// two hosts (the frustum of the original and the port runner) call this function.
///
/// # Errors
///
/// If `id` is not a parametric curve, or if the point that it follows is not a point.
pub fn regenerate(model: &mut crate::model::Model, id: u32) -> Result<(), String> {
    let follow = curve_mut(model, id)?.follow;
    let followed = follow
        .map(|point| match model.shape(point)? {
            crate::scenario::Shape::Point(p) => Ok(*p),
            other => Err(format!(
                "app#{id} follows app#{point}, which is a {other:?}, not a point"
            )),
        })
        .transpose()?;
    curve_mut(model, id)?.regenerate(followed);
    Ok(())
}

/// Undo the last regenerate of the curve `id` of the model for `parametric_undo_regenerate`: refer to
/// [`ParametricSpec::undo_regenerate`].
///
/// # Errors
///
/// If `id` is not a parametric curve.
pub fn undo_regenerate(model: &mut crate::model::Model, id: u32) -> Result<bool, String> {
    Ok(curve_mut(model, id)?.undo_regenerate())
}

/// Return the id and the data of the offset curve among the two application pointers of an offset callback: the first
/// pointer that is an offset curve of the model. The library gives the offset first and its curve second (measured in
/// `cb_offset_ellipse`). O(1).
///
/// # Errors
///
/// If no pointer is an offset curve of the model.
pub fn offset_of<'a>(
    model: &'a crate::model::Model,
    pointers: [*const std::ffi::c_void; 2],
    name: &str,
) -> Result<(u32, &'a OffsetSpec), String> {
    pointers
        .into_iter()
        .filter_map(crate::model::app_id)
        .find_map(|id| match model.shape(id) {
            Ok(crate::scenario::Shape::Offset(offset)) => Some((id, offset)),
            _ => None,
        })
        .ok_or_else(|| format!("{name} got no application pointer of an offset curve"))
}

/// Return the curve `id` of the model.
fn curve_mut(model: &mut crate::model::Model, id: u32) -> Result<&mut ParametricSpec, String> {
    match model.shape_mut(id)? {
        crate::scenario::Shape::Parametric(curve) => Ok(curve),
        other => Err(format!("app#{id} is a {other:?}, not a parametric curve")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A parabola `(t, t²)` in a frame at (1, 2) that is turned by 90 degrees.
    fn parabola() -> ParametricSpec {
        serde_json::from_str(
            r#"{ "origin": [1.0, 2.0], "direction": [0.0, 1.0], "x": [0.0, 1.0], "y": [0.0, 0.0, 1.0],
                 "limits": [-1.0, 2.0] }"#,
        )
        .unwrap()
    }

    #[test]
    fn a_polynomial_gives_its_value_and_two_derivatives() {
        assert_eq!(polynomial(&[1.0, 2.0, 3.0], 2.0), [17.0, 14.0, 6.0]);
        assert_eq!(polynomial(&[], 2.0), [0.0, 0.0, 0.0]);
    }

    #[test]
    fn the_frame_turns_the_local_values() {
        // L(2) = (2, 4), L' = (1, 4), L'' = (0, 2). The x axis of the frame is (0, 1), the normal is (-1, 0).
        assert_eq!(parabola().evaluate(2.0), [[-3.0, 4.0], [-4.0, 1.0], [-2.0, 0.0]]);
    }

    #[test]
    fn a_closed_curve_is_a_circle_of_its_trigonometric_terms() {
        let circle: ParametricSpec =
            serde_json::from_str(r#"{ "cos": [2.0, 0.0], "sin": [0.0, 2.0], "period": 6.283185307179586 }"#).unwrap();
        assert_eq!(circle.evaluate(0.0), [[2.0, 0.0], [0.0, 2.0], [-2.0, 0.0]]);
        assert_eq!(circle.extension(0), None);
    }

    #[test]
    fn the_extension_is_the_tangent_line_at_the_limit() {
        let curve = parabola();
        // P(2) = (-3, 4) and P'(2) = (-4, 1).
        assert_eq!(
            curve.evaluate_extension(1, 3.0),
            Ok([[-7.0, 5.0], [-4.0, 1.0], [0.0, 0.0]])
        );
        assert!(curve.evaluate_extension(2, 3.0).is_err());
        let open = ParametricSpec { limits: None, ..curve };
        assert!(open.evaluate_extension(0, 0.0).is_err());
    }

    #[test]
    fn a_transform_moves_the_origin_and_turns_the_direction() {
        let mut curve = parabola();
        curve.discontinuities = vec![0.5];
        curve.transform(&[0.0, -1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!((curve.origin, curve.direction), ([-1.0, 1.0], [-1.0, 0.0]));
        assert_eq!(curve.discontinuity(1), Ok(0.5));
        assert!(curve.discontinuity(0).is_err() && curve.discontinuity(2).is_err() && curve.discontinuity(-1).is_err());
    }

    #[test]
    fn an_undo_gives_the_origin_of_before_the_last_regenerate() {
        let scenario = crate::scenario::Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "parametric": { "x": [0.0, 1.0], "follow": 2 } },
                 { "id": 2, "point": [3.0, 4.0] }, { "id": 3, "parametric": { "follow": 1 } } ], "steps": [] }"#,
        )
        .unwrap();
        let mut model = crate::model::Model::from_scenario(&scenario).unwrap();
        let origin = |model: &crate::model::Model| model.shape(1).unwrap().values()[..2].to_vec();
        assert_eq!(undo_regenerate(&mut model, 1), Ok(false));
        regenerate(&mut model, 1).unwrap();
        assert_eq!(origin(&model), [3.0, 4.0]);
        assert_eq!(undo_regenerate(&mut model, 1), Ok(true));
        assert_eq!(origin(&model), [0.0, 0.0]);
        assert!(regenerate(&mut model, 3).is_err() && regenerate(&mut model, 2).is_err());
    }
}
