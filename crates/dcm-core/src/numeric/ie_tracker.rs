//! The trackers of the inequality rows (task C.1le): `DCM2_subdiagram::update_inequalities(v, keep)` (0x75a240) with
//! `DCM2_ie_row_tracker_not_simplex` (vtable 0xd96900, constructor 0x651c30) and `DCM2_ie_row_tracker_simplex`
//! (vtable 0xd96950, constructor 0x651c60).
//!
//! The tracker (0x20 bytes) holds the subdiagram (+8), the count of the rows that it adds after the rows of the list
//! +304 (+16), the slack count (+20), the dword +24 (a row changed), and the byte +28 (a row loops). Its slots:
//!
//! | Slot | Function |
//! |---|---|
//! | 0 | `add_variable_g_row` (0x651620) |
//! | 1 | `remove_variable_g_row` (0x6515c0) |
//! | 2 | `add_inequality_row` (0x651530) |
//! | 3 | `remove_inequality_row` (0x6516b0) |
//! | 4 | `add_slack_to_ineq_row` (0x6515a0) |
//! | 5 | `update_inequality_rows` (0x6518c0, 0x651710) |
//!
//! The not-simplex tracker calls the slots 1 and 3 inline when they are the base functions, which they are for each
//! class. Thus a breakpoint at 0x6515c0 or 0x6516b0 does not see these calls.

use dcm_frustum::app::Application;

use super::row_lists::RowPlace;
use super::solve::RowAt;
use super::subdiagram::Subdiagram;
use crate::system::System;

/// The state of a `DCM2_ie_row_tracker` (0x20 bytes).
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct IeRowTracker {
    /// The count of the rows after the rows of the list +304 (+16)
    pub count: i32,
    /// The slack count (+20): +160 of the subdiagram at the start
    pub slack: i32,
    /// The dword +24: a row came into the matrix or went out of it
    pub changed: bool,
    /// The byte +28: an inequality row loops (`looping`, slot 5 of the interface)
    pub looping: bool,
}

/// The result 2 of `update_inequalities` (0x75a240): more rows than unknowns.
pub const TOO_MANY_ROWS: i32 = 2;

/// The result 3 of `update_inequalities` (0x75a240): an inequality row loops.
pub const LOOPING: i32 = 3;

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::update_inequalities(v, keep)` (0x75a240): the trackers of the inequality rows. The result is
    /// 2 ([`TOO_MANY_ROWS`]), 3 ([`LOOPING`]), or the dword +24 of the tracker: 1 if a row changed, else 0. O(i·(t +
    /// m)) in the inequality rows.
    ///
    /// `make_ie_row_tracker` (0x75a150) makes the tracker:
    ///
    /// - With +372 clear, `DCM2_ie_row_tracker_not_simplex` with the count 0 and the slack count +160. After slot 5
    ///   ([`Self::update_inequality_rows_not_simplex`]), m (+152) becomes +156 plus the count. The result is 2 for m >
    ///   n, else 3 with the byte +28, else the dword +24.
    /// - With +372, `DCM2_ie_row_tracker_simplex` with the count m − +156 and the slack count +160. After slot 5, m
    ///   becomes +156 plus the count, +160 gets the slack count, and the result is the dword +24. The function does not
    ///   compare m with n.
    ///
    /// `r` is the residual vector that slot 384 (`solved`) of a row reads, and `keep` (the argument a2) skips that
    /// test.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::update_inequality_rows_not_simplex`] and
    /// [`Self::update_inequality_rows_simplex`].
    pub fn update_inequalities(&mut self, s: &mut Subdiagram, r: &[f64], keep: bool) -> i32 {
        if s.linear_inequalities {
            let mut tracker = IeRowTracker {
                count: s.m - s.m_156,
                slack: s.m_160,
                ..IeRowTracker::default()
            };
            self.update_inequality_rows_simplex(s, &mut tracker);
            s.m = s.m_156 + tracker.count;
            s.m_160 = tracker.slack;
            return i32::from(tracker.changed);
        }
        let mut tracker = IeRowTracker {
            slack: s.m_160,
            ..IeRowTracker::default()
        };
        self.update_inequality_rows_not_simplex(s, r, keep, &mut tracker);
        s.m = s.m_156 + tracker.count;
        if s.m > s.n {
            TOO_MANY_ROWS
        } else if tracker.looping {
            LOOPING
        } else {
            i32::from(tracker.changed)
        }
    }

    /// `DCM2_ie_row_tracker_not_simplex::update_inequality_rows(v, keep)` (slot 5, 0x6518c0). O(i·(t + m)).
    ///
    /// Each inequality row of the list +328 from its head (the head must have the type 6 or 59):
    ///
    /// 1. `variable_g_row` (slot 6 of the interface, [`Self::inequality_variable_g_row`]) gives the row of the other
    ///    constraint of the simple inequality variable of the row, and the variable. A row in the list +320 gets
    ///    `measure_variable_g` (slot 424, [`Self::row_measure_variable_g`]): the variable gets the measured value.
    /// 2. An active row (slot 3, [`Self::inequality_row_active`]) goes to `add_inequality_row` (slot 2,
    ///    [`Self::tracker_add_inequality_row`]), and its variable row, if it has one, to `add_variable_g_row` (slot 0,
    ///    [`Self::tracker_add_variable_g_row`]).
    /// 3. Else `remove_inequality_row` (slot 3, [`Self::tracker_remove_inequality_row`]). A variable row in the list
    ///    +304 then goes to `remove_variable_g_row` (slot 1, [`Self::tracker_remove_variable_g_row`]). Without
    ///    `keep`, a variable row that is not solved (slot 384 with a_lin +272 and a_ang +280) then goes to
    ///    `add_variable_g_row` again. The test of slot 384 comes before the move.
    ///
    /// # Panics
    ///
    /// For a linear inequality row, and for the panics of the steps.
    pub fn update_inequality_rows_not_simplex(
        &mut self,
        s: &mut Subdiagram,
        r: &[f64],
        keep: bool,
        tracker: &mut IeRowTracker,
    ) {
        for k in (0..s.inequality_rows.len()).rev() {
            // A row that an earlier row of the walk moved out of the list +328 is not in the walk.
            if !s.inequality_rows[k].in_inequality_list() {
                continue;
            }
            let variable = self.inequality_variable_g_row(s, k);
            if let Some((place, v)) = variable
                && s.place_in_variable_list(place)
            {
                self.row_measure_variable_g(s, place, v);
            }
            if self.inequality_row_active(&s.inequality_rows[k]) {
                Self::tracker_add_inequality_row(s, k, tracker);
                if let Some((place, _)) = variable {
                    Self::tracker_add_variable_g_row(s, place, tracker);
                }
                continue;
            }
            Self::tracker_remove_inequality_row(s, k, tracker);
            let Some((place, _)) = variable else {
                continue;
            };
            if !s.place_in_main_list(place) {
                continue;
            }
            let unsolved = !keep && !self.place_solved(s, place, r, s.a_lin, s.a_ang);
            let place = Self::tracker_remove_variable_g_row(s, place, tracker);
            if unsolved {
                Self::tracker_add_variable_g_row(s, place, tracker);
            }
        }
    }

    /// `DCM2_ie_row_tracker_simplex::update_inequality_rows(v, keep)` (slot 5, 0x651710). The tracker removes no row,
    /// and it reads neither `v` nor `keep`. O(i·(t + m)).
    ///
    /// Each inequality row of the list +328 from its head (the head must have the type 6 or 59):
    ///
    /// 1. `variable_g_row` (slot 6 of the interface) and `measure_variable_g` of a row in the list +320, as in
    ///    [`Self::update_inequality_rows_not_simplex`].
    /// 2. An active row (slot 3 of the interface) that is not in the matrix (the byte +88 clear) goes to
    ///    `add_inequality_row` (slot 2 of the tracker, [`Self::tracker_add_inequality_row`]). Then
    ///    `add_slack_to_ineq_row` (slot 4, 0x6515a0, inline): the dword +92 of the row gets the slack count plus n
    ///    (+148), and the slack count increments. A variable row that is not in the list +304 then goes to
    ///    `add_variable_g_row` (slot 0, [`Self::tracker_add_variable_g_row`]).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn update_inequality_rows_simplex(&mut self, s: &mut Subdiagram, tracker: &mut IeRowTracker) {
        for k in (0..s.inequality_rows.len()).rev() {
            // A row that an earlier row of the walk moved out of the list +328 is not in the walk.
            if !s.inequality_rows[k].in_inequality_list() {
                continue;
            }
            let variable = self.inequality_variable_g_row(s, k);
            if let Some((place, v)) = variable
                && s.place_in_variable_list(place)
            {
                self.row_measure_variable_g(s, place, v);
            }
            if !self.inequality_row_active(&s.inequality_rows[k]) || s.inequality_rows[k].included {
                continue;
            }
            Self::tracker_add_inequality_row(s, k, tracker);
            s.inequality_rows[k].dword_92 = tracker.slack + s.n;
            tracker.slack += 1;
            if let Some((place, _)) = variable
                && !s.place_in_main_list(place)
            {
                Self::tracker_add_variable_g_row(s, place, tracker);
            }
        }
    }

    /// Slot 384 (`solved(r, tol1, tol2)`) of the row at `place` of the list +304. O(k) in the components.
    ///
    /// # Panics
    ///
    /// For a row of the list +320.
    #[must_use]
    pub fn place_solved(&self, s: &Subdiagram, place: RowPlace, r: &[f64], tol1: f64, tol2: f64) -> bool {
        match place {
            RowPlace::Main(RowAt::Matrix(i)) => self.matrix_row_solved(s, &s.rows[i], r, tol1, tol2),
            RowPlace::Main(RowAt::Equation(index)) => {
                let number = usize::try_from(s.nl_rows[index]).expect("an equation row of the list +304 has a number");
                self.equation_record_solved(s, index, number, r, tol1, tol2)
            }
            RowPlace::Variable(_) => panic!("slot 384 of a row of the list +320 has no caller"),
            RowPlace::Inequality(k) => self.inequality_row_solved(&s.inequality_rows[k], r, tol1),
        }
    }

    /// `DCM2_ie_row_tracker::add_inequality_row(row)` (slot 2, 0x651530) of the inequality row `k`. O(1).
    ///
    /// `update_included_in_matrix(true)` with a change sets the dword +24. `set_num_rows(1)`, then `set_ineq_row(+156
    /// + count)`, and the count adds `num_rows`. A looping row sets the byte +28.
    pub fn tracker_add_inequality_row(s: &mut Subdiagram, k: usize, tracker: &mut IeRowTracker) {
        let first = s.m_156 + tracker.count;
        let row = &mut s.inequality_rows[k];
        if row.update_included_in_matrix(true) {
            tracker.changed = true;
        }
        row.num_rows = 1;
        row.number = first;
        tracker.count += row.num_rows;
        if row.looping() {
            tracker.looping = true;
        }
    }

    /// `DCM2_ie_row_tracker::remove_inequality_row(row)` (slot 3, 0x6516b0) of the inequality row `k`. O(1).
    ///
    /// Only with a change of `update_included_in_matrix(false)`: the dword +24 is set, `set_ineq_row(0)`,
    /// `set_num_rows(-1)`, and a looping row sets the byte +28.
    pub fn tracker_remove_inequality_row(s: &mut Subdiagram, k: usize, tracker: &mut IeRowTracker) {
        let row = &mut s.inequality_rows[k];
        if !row.update_included_in_matrix(false) {
            return;
        }
        tracker.changed = true;
        row.number = 0;
        row.num_rows = -1;
        if row.looping() {
            tracker.looping = true;
        }
    }

    /// `DCM2_ie_row_tracker::add_variable_g_row(row)` (slot 0, 0x651620) of the row at `place`. The result is the new
    /// place. O(m).
    ///
    /// A first row number that is negative sets the dword +24. An inequality row of the type 6 with the count −1 gets
    /// the count 1 (a matrix row does not have the type 6). The first row number becomes +156 plus the count, the count adds the count of the rows
    /// (+64), and the row goes to the tail of the list +304 (`move_to_list(+304, 0)`, then `move_to_tail`).
    pub fn tracker_add_variable_g_row(s: &mut Subdiagram, place: RowPlace, tracker: &mut IeRowTracker) -> RowPlace {
        if s.place_first_number(place) < 0 {
            tracker.changed = true;
        }
        if let RowPlace::Inequality(k) = place {
            let row = &mut s.inequality_rows[k];
            if row.row_type() == super::inequality_row::INEQUALITY_ROW_TYPE && row.num_rows == -1 {
                row.num_rows = 1;
            }
        }
        s.set_place_first_number(place, s.m_156 + tracker.count);
        tracker.count += s.place_n_rows(place);
        s.move_to_main_tail(place)
    }

    /// `DCM2_ie_row_tracker::remove_variable_g_row(row)` (slot 1, 0x6515c0) of the row at `place`. The result is the
    /// new place. O(m).
    ///
    /// A row that is not in the list +320 goes to its head, sets the dword +24, and gets the first row number −1.
    pub fn tracker_remove_variable_g_row(s: &mut Subdiagram, place: RowPlace, tracker: &mut IeRowTracker) -> RowPlace {
        if s.place_in_variable_list(place) {
            return place;
        }
        let place = s.move_to_variable_list(place);
        tracker.changed = true;
        s.set_place_first_number(place, -1);
        place
    }
}
