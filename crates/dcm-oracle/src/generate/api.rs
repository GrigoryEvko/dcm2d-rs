//! The profile `api` of the generator (task C.1ek): the CAD session of [`super::cad`], then calls of the smaller C
//! functions that task C.1ek ports.
//!
//! The steps before the calls are the steps of the CAD session of the same seed and size. The calls come at the end in
//! place of the calls of task T.4, because a stop of the port in one of them stops the run. Each call is a step `call`
//! of [`crate::calls::CALLS`]:
//!
//! - `DCM_transform_spline` with a turn and a move of a spline, of a geometry that is not a spline, or of the null node
//! - `DCM_spline_discontinuities` of a spline with a derivative 0 thru the degree + 1, or of a different geometry
//! - `DCM_update_extensions` of a geometry or of the null node
//! - `DCM_query_copy_transform` of a geometry.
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
    pub(super) fn api_calls(&mut self) {
        if self.knobs.exact {
            return;
        }
        for _ in 0..self.rng.between(2, 5) {
            let geometry = self.live_g.clone();
            let splines = self.live_splines();
            let (step, changes) = match self.rng.weighted(&[0.3, 0.25, 0.25, 0.2]) {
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
                _ => (
                    self.pick_geometry(&geometry, &splines)
                        .map(|g| call("DCM_query_copy_transform", vec![Arg::Node(g)])),
                    false,
                ),
            };
            let Some(step) = step else { continue };
            self.steps.push(step);
            if changes && self.rng.chance(0.5) {
                self.cad_solve();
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
    fn the_api_profile_keeps_the_cad_session_before_its_calls() {
        let mut calls = BTreeSet::new();
        for seed in 1..60 {
            let api = generate_with(GeneratorProfile::Api, seed, 20);
            let cad = generate_with(GeneratorProfile::Cad, seed, 20);
            assert_eq!(api.geometry, cad.geometry, "seed {seed}");
            assert_eq!(api.dimensions, cad.dimensions, "seed {seed}");
            let first = api
                .steps
                .iter()
                .position(|s| matches!(s, Step::Call { .. }))
                .unwrap_or(api.steps.len());
            assert!(cad.steps.len() >= first, "seed {seed}");
            assert_eq!(api.steps[..first], cad.steps[..first], "seed {seed}");
            for step in &api.steps[first..] {
                if let Step::Call { function, .. } = step {
                    calls.insert(function.clone());
                }
            }
            assert_eq!(
                generate_with(GeneratorProfile::Api, seed, 20),
                api,
                "the same seed gives the same scenario"
            );
        }
        for function in [
            "DCM_transform_spline",
            "DCM_spline_discontinuities",
            "DCM_update_extensions",
            "DCM_query_copy_transform",
        ] {
            assert!(calls.contains(function), "no call of {function}");
        }
        assert!(
            generate_exact_with(GeneratorProfile::Api, 4, 20)
                .steps
                .iter()
                .all(|s| !matches!(s, Step::Call { .. }))
        );
    }
}
