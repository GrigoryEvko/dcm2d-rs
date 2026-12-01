//! The profile `stubs` of the generator (task C.1ek): the CAD session of [`super::cad`], then calls of the smaller C
//! functions that task C.1ek ports.
//!
//! The steps before the calls are the steps of the CAD session of the same seed and size. The calls come at the end in
//! place of the calls of task T.4, because a stop of the port in one of them stops the run. Each call is a step
//! `enquire_spline` or a step `call` of [`crate::calls::CALLS`]:
//!
//! - `DCM_enquire_spline` of a spline or of a different geometry with a mask of fields
//! - `DCM_transform_spline` with a turn and a move of a spline, of a geometry that is not a spline, or of the null node
//! - `DCM_spline_discontinuities` of a spline with a derivative 0 thru the degree + 1, or of a different geometry
//! - `DCM_update_extensions` of a geometry or of the null node
//! - `DCM_query_copy_transform` of a geometry
//! - `DCM_move_to_set` of a geometry into a different geometry or out of its set
//! - `DCM_check_directed` of two geometries with a direction or with none, and `DCM_check_dimension` of two
//!   geometries with the application pointer of a live dimension
//! - `DCM_equal_distance_help_point` and `DCM_equal_distance_help_parameter` of a live d node (not an equal distance)
//!   on two geometries
//! - `DCM_add_e_value`, `DCM_add_e_pointer_value`, `DCM_add_v_to_e_value`, and `DCM_add_dv`: an equation with no
//!   term and a fixed constant, a fixed coefficient of a variable of the session, and a distance to a variable.
//!
//! The functions that add a node get the application pointer of a node of the scenario with no step: an equation
//! with no term, or a distance between the first two geometries. Its callbacks answer.
//!
//! A call that changes the model can get a solve of the CAD profile after it. The exact variant has no calls.

use super::cad::{rotation, translation};
use super::*;
use crate::calls::Arg;

/// Return a step that calls a C function of the table [`crate::calls::CALLS`].
fn call(function: &str, args: Vec<Arg>) -> Step {
    Step::Call {
        function: function.to_owned(),
        args,
    }
}

impl Sketch {
    /// Return the live splines of the design with their degrees, in the sequence of the live geometries. O(n) in the
    /// geometries.
    fn live_splines(&self) -> Vec<(u32, i32)> {
        self.live_g
            .iter()
            .filter_map(|g| match self.design.get(g) {
                Some(Shape::Spline(spline)) => Some((*g, spline.degree)),
                _ => None,
            })
            .collect()
    }

    /// Two to five calls of the functions of task C.1ek at the end of a session. Refer to the module documentation.
    /// O(n) in the geometries for each call.
    pub(super) fn stubs_calls(&mut self) {
        if self.knobs.exact {
            return;
        }
        for _ in 0..self.rng.between(2, 5) {
            let geometry = self.live_g.clone();
            let splines = self.live_splines();
            let weights = [0.17, 0.12, 0.12, 0.08, 0.12, 0.08, 0.12, 0.11, 0.08];
            let (step, changes) = match self.rng.weighted(&weights) {
                0 => (self.transform_spline_call(&geometry, &splines), true),
                1 => (self.discontinuities_call(&geometry, &splines), false),
                2 => {
                    let g = if self.rng.chance(0.1) {
                        Some(Arg::Null)
                    } else {
                        self.pick_geometry(&geometry, &splines).map(Arg::Node)
                    };
                    (g.map(|g| call("DCM_update_extensions", vec![g])), true)
                }
                3 => (
                    self.pick_geometry(&geometry, &splines)
                        .map(|g| call("DCM_query_copy_transform", vec![Arg::Node(g)])),
                    false,
                ),
                4 => (self.enquire_spline_step(&geometry, &splines), false),
                5 => (self.move_to_set_call(&geometry), true),
                6 => (self.equation_call(&geometry), true),
                7 => (self.check_call(&geometry), false),
                _ => (self.equal_distance_call(&geometry), false),
            };
            let Some(step) = step else { continue };
            self.steps.push(step);
            if changes && self.rng.chance(0.5) {
                self.cad_solve();
            }
        }
    }

    /// A step `enquire_spline` of a spline or of a different geometry, with one of these masks:
    ///
    /// - the scalar fields and the control point fields (0x2fff, no `CP_FREEDOMS`)
    /// - these fields and the interpolation fields (0xbf_c000), with or without `INTERP_CON_BAL`
    /// - a random set of the bits up to 0x800000, with no `CP_FREEDOMS`
    /// - the scalar fields with `CP_FREEDOMS`
    /// - the scalar fields with `SCALE_DIRECTION`, which a spline that is not scalable refuses.
    ///
    /// A spline of control points refuses the interpolation fields: these masks test the refusal too.
    fn enquire_spline_step(&mut self, geometry: &[u32], splines: &[(u32, i32)]) -> Option<Step> {
        const FIELDS: u32 = 0x2fff;
        const INTERPOLATION: u32 = 0xbf_c000;
        const CON_BAL: u32 = 0x40_0000;
        const CP_FREEDOMS: u32 = 0x1000;
        const SCALE_DIRECTION: u32 = 0x100_0000;
        let geometry = self.pick_geometry(geometry, splines)?;
        let mask = match self.rng.weighted(&[0.3, 0.2, 0.2, 0.18, 0.04, 0.08]) {
            0 => FIELDS,
            1 => FIELDS | INTERPOLATION,
            2 => FIELDS | INTERPOLATION | CON_BAL,
            3 => {
                let bits = u32::try_from(self.rng.below(1 << 24)).unwrap_or(0);
                bits & !CP_FREEDOMS
            }
            4 => FIELDS | CP_FREEDOMS,
            _ => FIELDS | SCALE_DIRECTION,
        };
        Some(Step::EnquireSpline { geometry, mask })
    }

    /// A call of `DCM_check_directed` on two different geometries with a unit direction (or, with the chance 0.2, no
    /// direction), or (with the chance 0.15) of `DCM_check_dimension` with the application pointer of a live dimension
    /// of the session (its callbacks give the type) on two different geometries.
    fn check_call(&mut self, geometry: &[u32]) -> Option<Step> {
        if geometry.len() < 2 {
            return None;
        }
        let first = self.rng.below(geometry.len());
        let mut second = self.rng.below(geometry.len() - 1);
        if second >= first {
            second += 1;
        }
        let (g1, g2) = (Arg::Node(geometry[first]), Arg::Node(geometry[second]));
        let dimensions = self.live_d.clone();
        // `DCM_check_dimension` usually gets to the temporary d node, which stops the port: it has the chance 0.15.
        if dimensions.is_empty() || self.rng.chance(0.85) {
            let vector = if self.rng.chance(0.2) {
                Vec::new()
            } else {
                unit_at(snap(self.rng.range(0.0, 360.0), 15.0)).to_vec()
            };
            return Some(call("DCM_check_directed", vec![g1, g2, Arg::Doubles(vector)]));
        }
        let d = dimensions[self.rng.below(dimensions.len())];
        Some(call(
            "DCM_check_dimension",
            vec![Arg::App(d), g1, g2, Arg::Null, Arg::Null],
        ))
    }

    /// A call of `DCM_equal_distance_help_point` or `DCM_equal_distance_help_parameter` with a live d node of the
    /// session (a dimension with two geometries or more, not an r node), on its first two geometries or (with the chance
    /// 0.3) on two random geometries. The CAD session makes no equal distance, thus the d node is not one.
    fn equal_distance_call(&mut self, geometry: &[u32]) -> Option<Step> {
        let d_nodes: Vec<(u32, [u32; 2])> = self
            .live_d
            .iter()
            .filter_map(|&d| {
                let spec = self.dimensions.iter().find(|spec| spec.id == d)?;
                match spec.geometry[..] {
                    [g1, g2, ..] => Some((d, [g1, g2])),
                    _ => None,
                }
            })
            .collect();
        if d_nodes.is_empty() || geometry.is_empty() {
            return None;
        }
        let (d, mut pair) = d_nodes[self.rng.below(d_nodes.len())];
        if self.rng.chance(0.3) {
            pair = [0, 1].map(|_| geometry[self.rng.below(geometry.len())]);
        }
        let function = if self.rng.chance(0.5) {
            "DCM_equal_distance_help_point"
        } else {
            "DCM_equal_distance_help_parameter"
        };
        Some(call(
            function,
            vec![Arg::Node(pair[0]), Arg::Node(pair[1]), Arg::Node(d)],
        ))
    }

    /// A call of `DCM_move_to_set`: a geometry into a different geometry (which is not a set: the CAD session makes no
    /// set), or out of its set (a null set), or (with the chance 0.05) a null geometry.
    fn move_to_set_call(&mut self, geometry: &[u32]) -> Option<Step> {
        if geometry.is_empty() {
            return None;
        }
        let g = if self.rng.chance(0.05) {
            Arg::Null
        } else {
            Arg::Node(geometry[self.rng.below(geometry.len())])
        };
        let set = if self.rng.chance(0.3) {
            Arg::Null
        } else {
            Arg::Node(geometry[self.rng.below(geometry.len())])
        };
        Some(call("DCM_move_to_set", vec![g, set]))
    }

    /// A call of one of the four functions of equations with values:
    ///
    /// - `DCM_add_e_value` with a constant
    /// - `DCM_add_e_pointer_value` with the application pointer of a new equation of the scenario with no step
    /// - `DCM_add_v_to_e_value` with an equation and a variable of the session: a new term, or the removal of a term
    /// - `DCM_add_dv` with a geometry, a variable, and the application pointer of a new distance of the scenario with
    ///   no step.
    fn equation_call(&mut self, geometry: &[u32]) -> Option<Step> {
        let value = snap(self.rng.range(-3.0, 3.0), 0.25);
        let (variables, equations) = self.live_variables_and_equations();
        match self.rng.weighted(&[0.25, 0.25, 0.3, 0.2]) {
            0 => Some(call("DCM_add_e_value", vec![Arg::F64(value)])),
            1 => {
                let spare = self.spare_equation();
                Some(call("DCM_add_e_pointer_value", vec![Arg::App(spare), Arg::F64(value)]))
            }
            2 => {
                if variables.is_empty() || equations.is_empty() {
                    return None;
                }
                let e = equations[self.rng.below(equations.len())];
                let v = variables[self.rng.below(variables.len())];
                Some(call(
                    "DCM_add_v_to_e_value",
                    vec![Arg::F64(value), Arg::Node(e), Arg::Node(v)],
                ))
            }
            _ => {
                if variables.is_empty() || geometry.len() < 2 {
                    return None;
                }
                let g = geometry[self.rng.below(geometry.len())];
                let v = variables[self.rng.below(variables.len())];
                let id = self.id();
                self.dimensions.push(DimensionSpec {
                    id,
                    d_type: EnumValue::Name("DCM_DISTANCE".to_owned()),
                    value: value.abs(),
                    geometry: vec![geometry[0], geometry[1]],
                    answers: BTreeMap::new(),
                    multipliers: Vec::new(),
                    help_parameters: BTreeMap::new(),
                    parameters: None,
                    help_points: BTreeMap::new(),
                    direction: None,
                });
                Some(call("DCM_add_dv", vec![Arg::App(id), Arg::Node(g), Arg::Node(v)]))
            }
        }
    }

    /// Return a spline of `splines` with the chance 0.6, else a geometry of `geometry`. `None` if the two are empty.
    fn pick_geometry(&mut self, geometry: &[u32], splines: &[(u32, i32)]) -> Option<u32> {
        if !splines.is_empty() && self.rng.chance(0.6) {
            return Some(splines[self.rng.below(splines.len())].0);
        }
        (!geometry.is_empty()).then(|| geometry[self.rng.below(geometry.len())])
    }

    /// A call of `DCM_transform_spline`: a turn by a small angle around a point near the origin, then a short move.
    /// The g node is a spline, a different geometry, or (with the chance 0.05) the null node.
    fn transform_spline_call(&mut self, geometry: &[u32], splines: &[(u32, i32)]) -> Option<Step> {
        let g = if self.rng.chance(0.05) {
            Arg::Null
        } else {
            Arg::Node(self.pick_geometry(geometry, splines)?)
        };
        let centre = [
            snap(self.rng.range(-2.0, 2.0), 0.5),
            snap(self.rng.range(-2.0, 2.0), 0.5),
        ];
        let turn = rotation(centre, self.rng.range(-0.3, 0.3));
        let step = scale(unit_at(self.rng.range(0.0, 360.0)), self.rng.range(0.0, 0.5));
        let moved = translation(step);
        // The move after the turn: the rows of the turn with the translation of the move added.
        let mut matrix = turn;
        matrix[0][2] += moved[0][2];
        matrix[1][2] += moved[1][2];
        Some(call("DCM_transform_spline", vec![g, Arg::Matrix(matrix)]))
    }

    /// A call of `DCM_spline_discontinuities`: a spline with a derivative 0 thru the degree + 1 (thus also the two values
    /// that give `BAD_DATA`), or a different geometry with the derivative 1.
    fn discontinuities_call(&mut self, geometry: &[u32], splines: &[(u32, i32)]) -> Option<Step> {
        let (g, n) = if splines.is_empty() || self.rng.chance(0.15) {
            (
                (!geometry.is_empty()).then(|| geometry[self.rng.below(geometry.len())])?,
                1,
            )
        } else {
            let (g, degree) = splines[self.rng.below(splines.len())];
            let top = usize::try_from(degree + 1).unwrap_or(0);
            (g, i32::try_from(self.rng.below(top + 1)).unwrap_or(0))
        };
        Some(call("DCM_spline_discontinuities", vec![Arg::Node(g), Arg::Int(n)]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_stubs_profile_keeps_the_cad_session_before_its_calls() {
        let mut calls = BTreeSet::new();
        for seed in 1..60 {
            let api = generate_with(GeneratorProfile::Stubs, seed, 20);
            assert!(api.name.starts_with("stubs_"), "seed {seed}");
            let cad = generate_with(GeneratorProfile::Cad, seed, 20);
            assert_eq!(api.geometry, cad.geometry, "seed {seed}");
            // The calls can add spare dimensions (and equations) after the nodes of the session.
            assert!(api.dimensions.len() >= cad.dimensions.len(), "seed {seed}");
            assert_eq!(api.dimensions[..cad.dimensions.len()], cad.dimensions, "seed {seed}");
            let first = api
                .steps
                .iter()
                .position(|s| matches!(s, Step::Call { .. } | Step::EnquireSpline { .. }))
                .unwrap_or(api.steps.len());
            assert!(cad.steps.len() >= first, "seed {seed}");
            assert_eq!(api.steps[..first], cad.steps[..first], "seed {seed}");
            for step in &api.steps[first..] {
                match step {
                    Step::Call { function, .. } => {
                        calls.insert(function.clone());
                    }
                    Step::EnquireSpline { .. } => {
                        calls.insert("DCM_enquire_spline".to_owned());
                    }
                    _ => {}
                }
            }
            assert_eq!(
                generate_with(GeneratorProfile::Stubs, seed, 20),
                api,
                "the same seed gives the same scenario"
            );
        }
        for function in [
            "DCM_enquire_spline",
            "DCM_transform_spline",
            "DCM_spline_discontinuities",
            "DCM_update_extensions",
            "DCM_query_copy_transform",
            "DCM_move_to_set",
            "DCM_add_e_value",
            "DCM_add_e_pointer_value",
            "DCM_check_directed",
            "DCM_equal_distance_help_point",
            "DCM_equal_distance_help_parameter",
        ] {
            assert!(calls.contains(function), "no call of {function}");
        }
        assert!(
            generate_exact_with(GeneratorProfile::Stubs, 4, 20)
                .steps
                .iter()
                .all(|s| !matches!(s, Step::Call { .. }))
        );
    }
}
