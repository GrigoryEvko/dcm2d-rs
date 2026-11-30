//! The frustum answers of the constructions of the geometry solver (task G.7): geometry slot 59
//! (`allow_zero_radius`, 0x5b16d0) and geometry slot 60 (`DCM2_geometry::allow_circle_inversion`, 0x5bba70).
//!
//! The constructions do not have the frustum. [`System::compute_answering`] runs a construction on copies of the
//! solver, and it asks the frustum each time that a copy asks a question with no answer (refer to
//! [`FrustumAnswers`]).

use dcm_frustum::app::Application;
use dcm_types::enums::AllowCircleInversion;

use super::common_line::cached_inversion;
use crate::construct::dispatch::{FrustumAnswers, FrustumQuestion, GeometrySolver};
use crate::construct::geometry::{frustum_read_count, frustum_reads_of, remove_frustum_reads};
use crate::model::arena::Id;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::GNode;

/// The option "allow circle inversion" (`FALLOW_CIRCLE_INVERSION`): its typed value is a
/// `DCM_allow_circle_inversion` (0 on, 1 off, 2 off strict).
const ALLOW_CIRCLE_INVERSION: i32 = 10130;

/// Bit 1 of the flag word +372 of a geometry: the answer of `circle_allow_inversion` is in the cache.
const INVERSION_CACHED: u32 = 2;

/// The value of slot 60 from the flag word +372 of a geometry with a cached answer (0x5bba8a thru 0x5bbaa0): 0
/// (`ON`) for bit 2, else 2 (`OFF_STRICT`) for bit 3, else 1 (`OFF`). O(1).
const fn cached_answer(word: u32) -> i32 {
    if word & 4 != 0 {
        AllowCircleInversion::On as i32
    } else if word & 8 != 0 {
        AllowCircleInversion::OffStrict as i32
    } else {
        AllowCircleInversion::Off as i32
    }
}

impl<F: Application> System<F> {
    /// `DCM2_geometry::allow_circle_inversion()` (0x5bba70) of the geometry of `g`: the answer 0, 1, or 2, and the
    /// new flag word +372 if the function writes the cache. O(1), plus one callback at most.
    ///
    /// 1. With bit 1 of +372 (a cached answer), the answer comes from +372 ([`cached_answer`]).
    /// 2. An internal geometry (slot 6) gives the typed value of option 10130, and it writes no cache.
    /// 3. Else the application answers (`DCM2_frustum_wrapper::circle_allow_inversion`), and
    ///    `cache_allow_circle_inversion` (0x5bb9e0) writes the answer into +372. The answer 3 (`DEFAULT`) becomes
    ///    the value of the option. Then the answer comes from +372.
    ///
    /// The caller writes the flag word after the solver: the cache is a part of the geometry, and the solver reads
    /// the system.
    pub(in crate::system) fn allow_circle_inversion(&self, g: Id<GNode>) -> (i32, Option<u32>) {
        let geometry = self.geometry(g);
        if geometry.flags_372 & INVERSION_CACHED != 0 {
            return (cached_answer(geometry.flags_372), None);
        }
        let option = self.globals.options.get(ALLOW_CIRCLE_INVERSION);
        if self.geometry_internal(g) {
            return (option, None);
        }
        let answer = self.app.circle_allow_inversion(geometry.app).0;
        let word = cached_inversion(geometry.flags_372, answer, option);
        (cached_answer(word), Some(word))
    }

    /// Run [`GeometrySolver::compute`] on `solver` and T for the variable circle `g`, with the answers of the
    /// frustum for its questions, and with the reads of a part child in the order of the original. The result is
    /// the status and the flag word +372 of the geometry of `g` if `allow_circle_inversion` wrote the cache. O(q·r)
    /// for q questions and r reads.
    ///
    /// The original asks the frustum at the point of each question. The port runs the construction on a copy of
    /// the solver and of T, with the answers that it has ([`FrustumAnswers`]). If the copy asks a new question, the
    /// reads of the copy after the question go out of the read log. The reads before the question stay: they occur
    /// before the answer. The port gets the answer (a callback) and runs a new copy. Each run reads the same values
    /// up to the last question, thus the port removes those reads of the next run. All the questions of the solver
    /// of a variable circle are about the geometry of `g`: each bond moves `g`.
    ///
    /// # Panics
    ///
    /// If a run does not read the same values as the last run up to its last question, and as
    /// [`GeometrySolver::compute`].
    pub(in crate::system) fn compute_answering(
        &self,
        solver: &mut GeometrySolver<'_>,
        t: &mut Transform2d,
        g: Id<GNode>,
    ) -> (TStatus, Option<u32>) {
        let mut answers = Vec::new();
        let mut seen = Vec::new();
        let mut cache = None;
        loop {
            let mut copy = solver.clone();
            copy.answers = FrustumAnswers {
                ask: true,
                answers: answers.clone(),
                used: 0,
                asked: None,
            };
            let mut moved = *t;
            let base = frustum_read_count();
            let r = copy.compute(&mut moved);
            let asked = copy.answers.asked;
            if let Some((_, at)) = asked {
                let _after_the_question = remove_frustum_reads(at..frustum_read_count());
            }
            let again = remove_frustum_reads(base..base + seen.len());
            assert!(
                again == seen,
                "a new run of a construction with the answers of the frustum reads other values of a part child \
                 before its last question: task K.3"
            );
            let Some((question, _)) = asked else {
                *solver = copy;
                *t = moved;
                return (r, cache);
            };
            seen.extend(frustum_reads_of(base..frustum_read_count()));
            let answer = match question {
                FrustumQuestion::ZeroRadius(_) => i32::from(self.allow_zero_radius(g)),
                FrustumQuestion::CircleInversion => {
                    let (answer, word) = self.allow_circle_inversion(g);
                    cache = word.or(cache);
                    answer
                }
            };
            answers.push(answer);
        }
    }
}
