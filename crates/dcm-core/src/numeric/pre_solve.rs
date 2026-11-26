//! `DCM2_subdiagram_pre_solve` (64 bytes): the pre-solve of the trial path of `DCM2_subdiagram::resolvable`
//! (0xaca400).
//!
//! The probe `the_original_pre_solve_steps` of `dcm-oracle` measures the steps of `full_pre_solve` (0x871240) in the
//! two numeric scenarios. `solve_external_equal_dists` changes nothing. `jiggle_dimension_values` (0x86dc80) changes
//! the three dimension values 3.0, 2.0, and 0.5 by a small amount. The pre-solve cases 1 to 5 give 0 and change
//! nothing. `solve_constraints(0, true)` gives 1 and moves the two members. `matrix_rank` then gives the estimate of
//! `resolvable`.

use core::f64::consts::TAU;

use d3u::maths;
use dcm_frustum::app::Application;

use super::cache::{RESTORE_DETAIL_1, StateCache, a_dimension};
use super::process::MatrixRow;
use super::subdiagram::Subdiagram;
use crate::measure::residual::{d_node_angle, r_node_an_angle};
use crate::system::System;
use crate::system::nodes::VNode;

/// The key of option 1038100 (`FX2D_BEHAVIOUR`): with the option on and no object at partition +3280, the mode is 2.
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The geometry type 17 (a circular pattern): `DCM2_r_node::an_angle` (0x93e9f0) of the type 27 reads it.
const CIRCULAR_PATTERN: i32 = 17;

/// The mode 0 (+40): `execute` calls `full_pre_solve`.
pub const MODE_FULL: i32 = 0;

/// The mode 1 (+40): `execute` calls `solve_constraints(0, true)`. The constructor does not write it.
pub const MODE_SOLVE: i32 = 1;

/// The mode 2 (+40): `execute` does nothing and gives 0.
pub const MODE_NONE: i32 = 2;

/// A `DCM2_subdiagram_pre_solve`. The g2 globals (+0), the manager globals (+8), the system (+16), and the
/// subdiagram (+24) are the arguments of the functions of the port. The cache of the caller (+48) is an argument of
/// [`System::execute_pre_solve`].
#[derive(Clone, PartialEq, Debug)]
pub struct PreSolve {
    /// The mode (+40): [`MODE_FULL`], [`MODE_SOLVE`], or [`MODE_NONE`]
    pub mode: i32,
    /// The own cache (+32): the constructor makes it after the jiggle, if the mode is not 2
    pub cache: Option<StateCache>,
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram_pre_solve(subdiagram, cache, with_cache)` (0x86d7c0). O(n + m).
    ///
    /// The mode is 2 if one of these conditions is true, else 0:
    ///
    /// - The subdiagram has a PGM loop dimension row (`contains_a_pgm_loop_dimension_row`). The rows of the slice
    ///   are `DCM2_dimension_row` objects.
    /// - The object at partition +3280 asks for it (slots 80 and 208). The port has no such object.
    /// - Option 1038100 is on (with no object at +3280).
    /// - A member is a regenerated parametric (the types 4 to 6), or `contains_pp_symmetry` (slot 104, 0xaa34b0,
    ///   which always gives 0) is true.
    /// - `with_cache` (the parameter byte 4) is clear.
    ///
    /// With the mode 0, the pre-solve makes its own [`StateCache`] of the present state.
    #[must_use]
    pub fn pre_solve(&self, s: &Subdiagram, with_cache: bool) -> PreSolve {
        let regenerated = s.g.iter().any(|r| (4..=6).contains(&self.geometry(r.node).kind.0));
        let blocked = self.globals.options.get(X2D_BEHAVIOUR) != 0 || regenerated;
        if blocked || !with_cache {
            return PreSolve {
                mode: MODE_NONE,
                cache: None,
            };
        }
        PreSolve {
            mode: MODE_FULL,
            cache: Some(self.state_cache(s, false)),
        }
    }

    /// `DCM2_subdiagram_pre_solve::execute()` (0x871360): the result is the strategy of `matrix_rank`. O(n + m) and
    /// the cost of the solve.
    ///
    /// 1. `solve_external_equal_dists` (0x86d980) runs only if the dword +212 of the types tables of the partition
    ///    (+2400) is not 0. The slice has no equal distance, and the probe measures no change.
    /// 2. The mode 1 calls `solve_constraints(0, true)`, the mode 2 gives 0, and the mode 0 calls `full_pre_solve`.
    /// 3. If the result is 0 (not for the mode 2): the restore of the own cache with the detail 1, the regeneration
    ///    of the members with active dependees (the types 4 to 6), and the delete of the own cache.
    ///
    /// `main` is the cache of `resolvable` (+48), which `full_pre_solve` restores on its path with
    /// `try_second_pre_solve`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::full_pre_solve`] and of [`Self::solve_constraints`].
    pub fn execute_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram, main: &StateCache) -> bool {
        let _ = main;
        let result = match pre.mode {
            MODE_NONE => return false,
            MODE_SOLVE => self.solve_constraints(s, 0, true),
            _ => self.full_pre_solve(pre, s),
        };
        if !result {
            if let Some(cache) = pre.cache.take() {
                self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
            }
            assert!(
                s.g.iter().all(|r| !(4..=6).contains(&self.geometry(r.node).kind.0)),
                "regenerate_during_compute (execute, 0x871360) is not in the slice"
            );
        }
        result
    }

    /// `DCM2_subdiagram_pre_solve::full_pre_solve()` (0x871240).
    ///
    /// 1. [`Self::jiggle_dimension_values`], then the pre-solve cases 1 to 4 until one gives a value that is not 0,
    ///    and else the case 5.
    /// 2. `solve_constraints(0, true)` with the byte +373 set. A result that is not 0 gives 1.
    /// 3. Else `presolve_without_dimensions` with the own cache, and `try_second_pre_solve` (a restore of the cache
    ///    of `resolvable`, a jiggle of 0.1, and `presolve_without_dimensions` again).
    ///
    /// # Panics
    ///
    /// If `solve_constraints` gives 0: `presolve_without_dimensions` (0x86e400) and `try_second_pre_solve` are not
    /// in the slice. Also for the panics of the cases and of `solve_constraints`.
    pub fn full_pre_solve(&mut self, pre: &mut PreSolve, s: &mut Subdiagram) -> bool {
        self.jiggle_dimension_values(s);
        let case = self.pre_solve_case_1(s)
            || self.pre_solve_case_2(s)
            || self.pre_solve_case_3(s)
            || self.pre_solve_case_4(s);
        if !case {
            let _ = self.pre_solve_case_5(s);
        }
        s.flag_373 = true;
        let solved = self.solve_constraints(s, 0, true);
        s.flag_373 = false;
        if solved {
            return true;
        }
        let cache = pre
            .cache
            .clone()
            .expect("the mode 0 of the pre-solve has its own cache");
        assert!(
            self.presolve_without_dimensions(s, &cache),
            "try_second_pre_solve of full_pre_solve (0x871240) is not in the slice"
        );
        true
    }

    /// `DCM2_subdiagram_pre_solve::presolve_without_dimensions(cache)` (0x870d70): a solve without the rows of the
    /// dimensions. The result is `true` if the solve converged and no removed dimension measures less than L.
    /// O(m) and the cost of the solve.
    ///
    /// 1. The result is `false` if S (+240) is not less than `(L / A) · 10`.
    /// 2. m becomes 0. The walk of the rows starts at the tail of the list +304 and follows +24, thus it has the
    ///    order of the construction. A row that [`Self::kept_without_dimensions`] keeps gets the next row numbers
    ///    (`set_row_numbers_from`, 0x6dbff0), and m increases. Each other row gets −1 (`omit_row`, 0x6dbf50), and its
    ///    node goes onto a stack with a flag.
    /// 3. s (+164) becomes max(m, n). With no removed node, the result is `false`.
    /// 4. The restore of `cache` with the detail 1, [`Self::jiggle_dimension_values`], `solve_constraints(0, true)`,
    ///    and [`Subdiagram::restore_rows`].
    /// 5. If the solve converged: slot 360 of each row with a flagged d node (`my_dnode`, slot 656). The measured
    ///    value of each removed node (slot 736 for an r node) must not be less than L in absolute value.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::kept_without_dimensions`], of the solve, and for a removed node that is not a
    /// radius of a circle.
    pub fn presolve_without_dimensions(&mut self, s: &mut Subdiagram, cache: &StateCache) -> bool {
        let size = s.size.expect("estimate_size runs before the pre-solve").size;
        let r = self.globals.resolutions;
        if size >= r.linear / r.angular * 10.0 {
            return false;
        }
        s.m = 0;
        let mut removed = Vec::new();
        for row in &mut s.rows {
            if self.kept_without_dimensions(row) {
                row.set_row_numbers_from(s.m);
                s.m += i32::try_from(row.numbers.len()).unwrap_or(i32::MAX);
            } else {
                row.omit_row(-1);
                removed.push(row.d);
            }
        }
        s.side = s.m.max(s.n);
        if removed.is_empty() {
            return false;
        }
        self.restore_state_from_cache(cache, s, RESTORE_DETAIL_1);
        self.jiggle_dimension_values(s);
        let solved = self.solve_constraints(s, 0, true);
        s.restore_rows();
        if !solved {
            return false;
        }
        for v in removed {
            let VNode::R(n) = v else {
                panic!(
                    "slot 360 of a row of a removed d node (presolve_without_dimensions, 0x870d70) is not in the slice"
                )
            };
            let node = &self.r_nodes[n];
            assert!(
                node.kind.0 == 3 && self.geometry(node.g_node).kind.0 == 2,
                "DCM2_r_node::measured_value (0x93e1f0) of the type {} is not in the slice",
                node.kind.0
            );
            if r.linear > self.circle_radius(node.g_node, true).abs() {
                return false;
            }
        }
        true
    }

    /// The test of `presolve_without_dimensions` (0x870d70) that keeps a row. O(1).
    ///
    /// The node of the row is `my_rnode` (slot 664: the r node of a radius row, null for a `DCM2_dimension_row`),
    /// else `my_dnode` (slot 656). The row stays if the node is null, if slot 656 of the node is true (0 for a d node
    /// and for an r node, `defining`), if the node has a variable (+128, null in the port), or if
    /// `solve_constraints_row` (slot 632) is true:
    ///
    /// - A dimension row (0x6d3330): true for a d node that is not a dimension (`a_dimension`). Else the internal
    ///   equal dimensions, the numerical occurrences, and the rigid bit (+232 bit 0).
    /// - A radius row (0x6d3200): `rigid_renormalised_radius` (slot 656 of the r node, or 0), then the rigid bit.
    ///
    /// # Panics
    ///
    /// For a d node that is a dimension and not rigid: its tests and the slot 360 of its row are not in the slice.
    #[must_use]
    pub fn kept_without_dimensions(&self, row: &MatrixRow) -> bool {
        match row.d {
            VNode::R(n) => self.r_nodes[n].rigid,
            VNode::D(d) => {
                let node = &self.d_nodes[d];
                if !a_dimension(node.kind) {
                    return true;
                }
                assert!(
                    node.rigid,
                    "presolve_without_dimensions (0x870d70) of a dimension d node is not in the slice"
                );
                true
            }
        }
    }

    /// `DCM2_subdiagram_pre_solve::jiggle_dimension_values()` (0x86dc80): add a small value to each dimension value
    /// of the v records. O(m).
    ///
    /// With `J = S / 1000` and `Ja = (J · A) / L` (the resolutions of the manager globals), and a counter i that
    /// goes 1, 2, …, 250, 1, and so on, `f = i / 249 + 1`:
    ///
    /// - A v record that is rigid (bit 0 of +232), an e node, or not a dimension (`a_dimension`) does not change.
    /// - An angle (`an_angle`, slot 840: `angle(false)` for a d node, `DCM2_r_node::an_angle` (0x93e9f0) for an r
    ///   node) gets `fmod(f · Ja + v, 2π)`.
    /// - Another dimension gets `J · f + v`. The original limits the increment to `0.1 · v · f` only for a v node
    ///   with an actual node (slot 536) that is not `defining` (slot 656 of that node). Then, if the increment is
    ///   more than `0.1 · v · f`, and `(0.1 · v · f) / 250` is more than L, the value becomes `v + 0.1 · v · f`.
    ///   Slot 536 of a `DCM2_d_node` is `actual_d_node` (0xb85430), which gives null. Slot 536 of an r node is
    ///   `actual_r_node` (0x93de10), which gives the r node, and its slot 656 (`defining`, 0x93dd40) gives 0. Thus
    ///   the limit applies only to an r node.
    ///
    /// `set_fvalue` writes the value (+48) with no other change. The first loop of the original calls slot 2480
    /// (`variable_g`, 0x60e5f0) of each member and ignores the result. The last loop changes the variable of each
    /// member with a variable g node (slot 2480). The port has no variable g node, thus slot 2480 gives null.
    pub fn jiggle_dimension_values(&mut self, s: &Subdiagram) {
        let size = s.size.expect("estimate_size runs before jiggle_dimension_values").size;
        let r = self.globals.resolutions;
        let jiggle = size / 1000.0;
        let angle_jiggle = (jiggle * r.angular) / r.linear;
        let mut counter = 0_u32;
        for v in &s.v {
            let (rigid, kind, angle, limited) = match v.node {
                VNode::D(d) => {
                    let d = &self.d_nodes[d];
                    (d.rigid, d.kind, d_node_angle(d.kind, false), false)
                }
                VNode::R(n) => {
                    let n = &self.r_nodes[n];
                    let circular = self.geometry(n.g_node).kind.0 == CIRCULAR_PATTERN;
                    (n.rigid, n.kind, r_node_an_angle(n.kind, circular), true)
                }
            };
            if rigid || !a_dimension(kind) {
                continue;
            }
            let data = self.data_mut(v.node);
            let value = data.value();
            counter = counter % 250 + 1;
            let factor = f64::from(counter) / 249.0 + 1.0;
            data.value = if angle {
                maths::fmod(factor * angle_jiggle + value, TAU)
            } else {
                let jiggled = jiggle * factor + value;
                let limit = 0.1 * value * factor;
                if limited && jiggled - value > limit && limit / 250.0 > r.linear {
                    value + limit
                } else {
                    jiggled
                }
            };
        }
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_1()` (0x86dfe0): a spline (type 5) member that depends on three
    /// control points. Each other member gives no change, and the result is `false`. O(n).
    ///
    /// # Panics
    ///
    /// For a member of the type 5.
    #[must_use]
    pub fn pre_solve_case_1(&self, s: &Subdiagram) -> bool {
        assert!(
            s.g.iter().all(|r| self.geometry(r.node).kind.0 != 5),
            "pre_solve_case_1 (0x86dfe0) of a spline member is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_2()` (0x86e8a0): one circle member (type 2 or 12), three v
    /// records, and three fixed neighbours. Else the result is `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a subdiagram of that shape.
    #[must_use]
    pub fn pre_solve_case_2(&self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() != 3 || s.fixed.len() != 3 {
            return false;
        }
        assert!(
            !matches!(self.geometry(s.g[0].node).kind.0, 2 | 12),
            "pre_solve_case_2 (0x86e8a0) of a circle is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_3()` (0x86eab0): one circle member (type 2 or 12), three v
    /// records, and two fixed neighbours. Else the result is `false`. O(1).
    ///
    /// The fixed neighbours must be one point (type 0) and one alias parametric (`an_alias_parametric`, 0x591380).
    /// The loop gives `false` at the first neighbour that is not the first alias parametric, if that neighbour is
    /// not a point or a point is already known. In `o4_tangent_circles` the line 1 stops the loop.
    ///
    /// # Panics
    ///
    /// For a point and an alias parametric: the tests of the v records (a coincident, a tangent, and an internal
    /// equal parameter value) and the move of the circle are not in the slice.
    #[must_use]
    pub fn pre_solve_case_3(&self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() != 3 || s.fixed.len() != 2 {
            return false;
        }
        if !matches!(self.geometry(s.g[0].node).kind.0, 2 | 12) {
            return false;
        }
        let (mut point, mut alias) = (false, false);
        for f in &s.fixed {
            if alias || !self.an_alias_parametric(f.node) {
                if self.geometry(f.node).kind.0 != 0 || point {
                    return false;
                }
                point = true;
            } else {
                alias = true;
            }
        }
        assert!(
            !(point && alias),
            "pre_solve_case_3 (0x86eab0) of a circle with a point and an alias parametric is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_4()` (0x86eee0): one ellipse member (type 3) and five v records.
    /// Else the result is `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a subdiagram of that shape.
    #[must_use]
    pub fn pre_solve_case_4(&self, s: &Subdiagram) -> bool {
        if s.g.len() != 1 || s.v.len() != 5 {
            return false;
        }
        assert!(
            self.geometry(s.g[0].node).kind.0 != 3,
            "pre_solve_case_4 (0x86eee0) of an ellipse is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::pre_solve_case_5()` (0x870350): more than 5 members, more than 9 v records, and
    /// more than 1 fixed neighbour, with an arc length equation. Else the result is `false`. O(1).
    ///
    /// # Panics
    ///
    /// For a subdiagram of that size.
    #[must_use]
    pub fn pre_solve_case_5(&self, s: &Subdiagram) -> bool {
        assert!(
            !(s.g.len() > 5 && s.v.len() > 9 && s.fixed.len() > 1),
            "pre_solve_case_5 (0x870350) of a large subdiagram is not in the slice"
        );
        false
    }

    /// `DCM2_subdiagram_pre_solve::restore_from_cache()` (0x86dac0): the restore of the own cache with the detail 1,
    /// and the delete of the cache. O(n + m).
    pub fn restore_pre_solve(&mut self, pre: &mut PreSolve, s: &Subdiagram) {
        if let Some(cache) = pre.cache.take() {
            self.restore_state_from_cache(&cache, s, RESTORE_DETAIL_1);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The parameter byte 4 gives the mode 0 and a cache. Without it the mode is 2, and `execute` gives 0.
    #[test]
    fn the_parameter_byte_4_selects_the_mode() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let pre = s.pre_solve(&sub, true);
        assert_eq!(pre.mode, MODE_FULL);
        assert_eq!(pre.cache, Some(s.state_cache(&sub, false)));
        let mut none = s.pre_solve(&sub, false);
        assert_eq!((none.mode, none.cache.is_none()), (MODE_NONE, true));
        let main = s.state_cache(&sub, false);
        assert!(!s.execute_pre_solve(&mut none, &mut sub, &main));
    }

    /// The restore of the pre-solve writes back the state of its cache and deletes the cache.
    #[test]
    fn the_restore_of_the_pre_solve_deletes_the_cache() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        let mut pre = s.pre_solve(&sub, true);
        let k = s.globals.apply_state.slot();
        let before = s.geometry(l2).slots.slots[k];
        s.geometry_mut(l2).slots.slots[k].tx += 1.0;
        s.restore_pre_solve(&mut pre, &sub);
        assert_eq!(s.geometry(l2).slots.slots[k], before);
        assert!(pre.cache.is_none());
    }

    /// Each dimension gets the next increment in the order of the v records. The coincident does not change.
    #[test]
    fn the_jiggle_of_the_dimension_values() {
        let (mut s, [_, l2, ..], d) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        let before: Vec<f64> = d.iter().map(|&x| s.d_nodes[x].data.value).collect();
        s.jiggle_dimension_values(&sub);
        let r = s.globals.resolutions;
        let mut counter = 0.0;
        for v in &sub.v {
            let node = v.d_node("the test");
            let i = d.iter().position(|&x| x == node).expect("a d node of the model");
            let after = s.d_nodes[node].data.value;
            match i {
                1 => assert_eq!(after, before[1], "the coincident"),
                0 => {
                    counter += 1.0;
                    let f = counter / 249.0 + 1.0;
                    let expected = maths::fmod(f * ((0.001 * r.angular) / r.linear) + 0.5, TAU);
                    assert_eq!(after.to_bits(), expected.to_bits(), "the angle");
                }
                _ => {
                    counter += 1.0;
                    let f = counter / 249.0 + 1.0;
                    assert_eq!(after.to_bits(), (0.001 * f + before[i]).to_bits(), "a distance");
                }
            }
        }
        assert!(!s.pre_solve_case_1(&sub) && !s.pre_solve_case_2(&sub) && !s.pre_solve_case_3(&sub));
        assert!(!s.pre_solve_case_4(&sub) && !s.pre_solve_case_5(&sub));
    }

    /// The calls 2 and 3 of `o4_tangent_circles`: the radius 11 is the only dimension of the three records, and gets
    /// the bits that `gdb` measures after `execute` (0xacaad1). The line 1 stops `pre_solve_case_3`. A large jiggle of
    /// an r node stops at `0.1 · v · f`.
    #[test]
    fn the_jiggle_of_the_radius_record_agrees_with_the_original() {
        let (mut s, sub, d) = crate::numeric::subdiagram::tests::circle_2_alone();
        let r11 = sub.v[2].node;
        s.jiggle_dimension_values(&sub);
        assert_eq!(s.data(r11).value.to_bits(), 0x3ff0_0839_9305_23fc);
        assert_eq!(s.d_nodes[d[0]].data.value.to_bits(), 0);
        assert!(!s.pre_solve_case_2(&sub) && !s.pre_solve_case_3(&sub) && !s.pre_solve_case_4(&sub));
        s.data_mut(r11).value = 0.001;
        s.jiggle_dimension_values(&sub);
        let f = 1.0_f64 / 249.0 + 1.0;
        assert_eq!(s.data(r11).value.to_bits(), (0.001 + 0.1 * 0.001 * f).to_bits());
    }

    /// After the jiggle of the trial path, the full pre-solve solves the free angle lines with the resolutions,
    /// moves the members, and clears +373 again.
    #[test]
    fn the_full_pre_solve_solves_the_free_angle_lines() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let main = s.state_cache(&sub, false);
        assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
        let k = s.globals.apply_state.slot();
        let jiggled = s.geometry(l2).slots.slots[k];
        let mut pre = s.pre_solve(&sub, true);
        assert!(s.execute_pre_solve(&mut pre, &mut sub, &main));
        assert_ne!(s.geometry(l2).slots.slots[k], jiggled);
        let mut r = vec![0.0; 4];
        let _ = s.residuals(&sub, &mut r);
        assert!(s.check_convergence(&sub, &r, true));
        assert!(!sub.flag_373);
        s.restore_pre_solve(&mut pre, &sub);
        assert_eq!(s.geometry(l2).slots.slots[k], jiggled);
    }
}
