//! The jiggle of the unknowns of a subdiagram: `DCM2_subdiagram::jiggle_and_restart(factor, step_data)` (0x761b90)
//! with `modify_geometries` (0x761600) and `DCM2_gm_canonical_modify` (0x5c5d90).
//!
//! The jiggle uses no random numbers. Unknown 0 gets 0.2·J, and unknown i ≥ 1 gets J·a, with J = (factor·0.01)·S and
//! a fixed sequence of a (notes section 66).

use d3u::geom::Vec2;
use d3u::maths;
use dcm_frustum::app::Application;

use super::process::MatrixRow;
use super::subdiagram::{NumericG, Subdiagram};
use crate::branch;
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::kinds::GeometryKind;
use crate::model::transform::Transform2d;
use crate::options::keys::ALLOW_ZERO_RADIUS;
use crate::system::System;
use crate::system::equal_distance::EqualSizeKind;
use crate::system::nodes::{DNode, GNode, VNode};

/// The key of option 1038100 (`FX2D_BEHAVIOUR`): with the option on, `jiggle_and_restart` does nothing.
const X2D_BEHAVIOUR: i32 = 1_038_100;

/// The geometry type 27: `jiggle_and_restart` does not test the bounds of such a member.
const TYPE_27: GeometryKind = GeometryKind(27);

/// The first factor a of the unknown 1 in `jiggle_and_restart` (0x761b90).
const FIRST_FACTOR: f64 = 0.379_238_475;

/// The increment of the factor a for each unknown.
const FACTOR_STEP: f64 = 0.179_238_475;

/// The number of components of the increment array of `modify_geometries` (48 bytes).
const MAX_COMPONENTS: usize = 6;

/// The option 10350: a uni-scalable set can have a negative scale.
const NEGATIVE_UNI_SCALE_OPTION: i32 = 10350;

/// The option 10370: the first scale of a bi-scalable set can be negative.
const NEGATIVE_BI_SCALE_1_OPTION: i32 = 10370;

/// The option 10380: the second scale of a bi-scalable set can be negative.
const NEGATIVE_BI_SCALE_2_OPTION: i32 = 10380;

/// Return the d node of a row whose vtable offset 368 (slot 46) is `DCM2_dimension_row::update_bonds` (0x6d0df0):
/// the dynamic root update of that d node. Else `None`. O(1).
///
/// Only a dimension row (vtable 0xde8f90) and a `DCM2_parametric_row` (0xdeb0a0) have that function. The offset 368
/// of a radius row (0xde9250), of a singular tangent row (0xdea860), of a pattern row (0xdea2e0), and of a
/// `DCM2_pp_on_l_row` (0xdeab20) is `DCM2_matrix_row::lock_parameters` (0x6cf370, one `retn`), measured in the
/// relocations of the vtables.
#[must_use]
pub(crate) fn update_bonds_d_node(row: &MatrixRow) -> Option<Id<DNode>> {
    match row.d {
        VNode::D(d)
            if row.singular.is_none()
                && row.pattern.is_none()
                && row.pp_on_l.is_none()
                && row.scale.is_none()
                && row.loop_row.is_none() =>
        {
            Some(d)
        }
        _ => None,
    }
}

/// Return the jiggle vector of `jiggle_and_restart` (0x761b90) for `n` unknowns: J = (factor·0.01)·size, the
/// unknown 0 gets 0.2·J, and the unknown i ≥ 1 gets J·a. The value a starts at 0.379238475 and increases by
/// 0.179238475 after each unknown. If a is then more than 0.5, the code subtracts 1.0. O(n).
#[must_use]
pub fn jiggle_vector(n: usize, factor: f64, size: f64) -> Vec<f64> {
    let j = (factor * 0.01) * size;
    let mut v = vec![0.0; n];
    if let Some(first) = v.first_mut() {
        *first = 0.2 * j;
    }
    let mut a = FIRST_FACTOR;
    for x in v.iter_mut().skip(1) {
        *x = j * a;
        a += FACTOR_STEP;
        // `comisd a, 0.5` with `jbe` (0x761d04): the subtraction runs only if a > 0.5.
        if !branch::jbe(a, 0.5) {
            a -= 1.0;
        }
    }
    v
}

/// The scale increment of slot 2000 of a scalable set (`corrected_increment_on_freedom`, 0x731d40 and 0x275280) for
/// the step data of the type 0: `((a / s) / (1.0 − a / s))·s`, in this order. The scale of a set is the product of the
/// factors `1 + u/s` of its steps, thus the increment −b of the inverse step gives the factor `1/(1 + b/s)`. O(1).
#[must_use]
pub fn inverse_scale_increment(a: f64, s: f64) -> f64 {
    a / s / (1.0 - a / s) * s
}

/// The sign test of `jiggle_and_restart` (0x761b90) for a free component with a minimum and no maximum. `x` is the
/// jiggle of the component, and `(value, minimum)` comes from [`System::variable_has_minimum`]. O(1).
///
/// - For `x ≥ 0`: the jiggle changes its sign if the minimum is more than `x + value`.
/// - For a negative `x` (or a NaN): the jiggle changes its sign. It gets its sign back if the minimum is more than
///   `value − x`.
#[must_use]
pub fn jiggle_away_from_minimum(x: f64, (value, minimum): (f64, f64)) -> f64 {
    if x >= 0.0 {
        if minimum > x + value { -x } else { x }
    } else if minimum > value - x {
        x
    } else {
        -x
    }
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::variable_has_minimum(g, c, ng, &value, &minimum, &flag)` (0x75cf20) for the types of the
    /// slice. The result is the present value and the minimum of the component `c`, or `None` without a minimum.
    /// O(1).
    ///
    /// Only the radius (the component 2) of a circle (type 2) has a minimum: the value is `circle_radius(true)`
    /// (slot 432) and the minimum is the linear resolution L (manager globals +88). Then the function calls slot 472
    /// ([`Self::allow_zero_radius`]) and ignores its result. That slot can ask the frustum function
    /// `circle_allow_zero_radius`. The pattern star (type 15) and the linear pattern (type 16) go to the default of the
    /// switch, as a point and a line: no minimum.
    ///
    /// The case 3 (an ellipse): the major radius (the component 3, slot 57 with `true`) and the minor radius (the
    /// component 4, slot 58 with `true`) have the minimum L. The other components have no minimum.
    ///
    /// The sets have a minimum of the scale and do not set the flag (the sixth argument). Refer to
    /// `scalable_set_minimum`. The flag is set for a circle and an ellipse only, thus
    /// [`Self::variable_restriction`] finds it from the type of the node.
    ///
    /// The cases 11 and 13 call slot 287 (`t_value_g_node`) of the g node. Only `DCM2_t_value_g_node` (0xb30110)
    /// overrides the base 0x270bf0, which gives null. The port has no t node, thus a variable g node, a
    /// `DCM2_equal_dist`, and each other node of these types have no minimum. Each type that has no case (the default
    /// of the switch) has no minimum. Each result of the slice has the flag (the sixth argument) set.
    ///
    /// # Panics
    ///
    /// For a t node (the type 27, slot 279 `t_node`).
    #[must_use]
    pub fn variable_has_minimum(&self, r: &NumericG, c: usize) -> Option<(f64, f64)> {
        let g = r.node;
        match self.geometry(g).kind.0 {
            // Slot 287 (`t_value_g_node`, 0x270bf0) gives null, thus the cases 11 and 13 return 0.
            11 | 13 => None,
            2 if c == 2 => {
                let value = self.circle_radius(g, true);
                let _ = self.allow_zero_radius(g);
                Some((value, self.globals.resolutions.linear))
            }
            2 => None,
            3 if matches!(c, 3 | 4) => {
                let view = self.bond_globals().view;
                let bond = self.bond_geometry(g);
                let value = if c == 3 {
                    bond.ellipse_major_radius(&view, true)
                } else {
                    bond.ellipse_minor_radius(&view, true)
                };
                Some((value, self.globals.resolutions.linear))
            }
            3 => None,
            kind @ 7..=9 => self.scalable_set_minimum(r, kind, c),
            27 => panic!("variable_has_minimum (0x75cf20) of the type 27 is not in the slice"),
            _ => None,
        }
    }

    /// The cases 7 thru 9 of `variable_has_minimum` (0x75cf20): the scale components of a scalable set record `r`.
    /// O(m) in the members for the type 7, else O(1).
    ///
    /// λ1 and λ2 are `scale_transform1` and `scale_transform2` (0x5b45f0) of the set geometry, with the angular
    /// resolution A of the manager globals (+96) for the zero test. `min_scaling(A)` (0x967240) is 100·A.
    ///
    /// - The type 7 (a scalable set), the component 3: the value is λ1·L, with L the angle scale of the record
    ///   (+40). The minimum m starts at 100·A·L. If the linear resolution E (+88) is more than m (`comisd` with
    ///   `jbe`), each member, from the head of the member list, changes m. A circle (the types 2 and 12) that cannot
    ///   have a zero radius (slot 472, [`Self::allow_zero_radius`]) with E ≤ r gives m = `maxsd(E / r, m)`, with r
    ///   the radius of slot 432 with `false`. An ellipse (type 3) does the same with its major radius (slot 57) and then
    ///   its minor radius (slot 58), each with `false`.
    /// - The type 8 (a uni-scalable set), the component 3, without the option 10350: the value is λ1·S, with S the
    ///   scale of the record (+80), and the minimum is 100·A·S.
    /// - The type 9 (a bi-scalable set): the component 3 without the option 10370 as the type 8, and the component 4
    ///   without the option 10380 with λ2.
    fn scalable_set_minimum(&self, r: &NumericG, kind: i32, c: usize) -> Option<(f64, f64)> {
        let g = r.node;
        let res = self.globals.resolutions;
        let state = self.globals.apply_state;
        let slots = &self.geometry(g).slots;
        match (kind, c) {
            (7, 3) => {
                let value = slots.scale_transform1(state, res.angular) * r.angle_scale;
                let mut minimum = res.angular * 100.0 * r.angle_scale;
                if branch::jbe(res.linear, minimum) {
                    return Some((value, minimum));
                }
                // Each radius r gives `maxsd(E / r, m)` unless E > r (`comisd` with `ja`, thus a NaN goes on).
                let limit = |radius: f64, minimum: &mut f64| {
                    if branch::jbe(res.linear, radius) {
                        *minimum = branch::maxsd(res.linear / radius, *minimum);
                    }
                };
                let view = self.bond_globals().view;
                for m in self.set_members(g) {
                    let kind = self.geometry(m).kind.0;
                    if matches!(kind, 2 | 12) && !self.allow_zero_radius(m) {
                        limit(self.circle_radius(m, false), &mut minimum);
                    }
                    if kind == 3 {
                        limit(self.bond_geometry(m).ellipse_major_radius(&view, false), &mut minimum);
                        limit(self.bond_geometry(m).ellipse_minor_radius(&view, false), &mut minimum);
                    }
                }
                Some((value, minimum))
            }
            (8, 3) if !self.globals.options.flag(NEGATIVE_UNI_SCALE_OPTION) => Some((
                slots.scale_transform1(state, res.angular) * r.scale_scale,
                res.angular * 100.0 * r.scale_scale,
            )),
            (9, 3) if !self.globals.options.flag(NEGATIVE_BI_SCALE_1_OPTION) => Some((
                slots.scale_transform1(state, res.angular) * r.scale_scale,
                res.angular * 100.0 * r.scale_scale,
            )),
            (9, 4) if !self.globals.options.flag(NEGATIVE_BI_SCALE_2_OPTION) => Some((
                slots.scale_transform2(state, res.angular) * r.scale_scale,
                res.angular * 100.0 * r.scale_scale,
            )),
            _ => None,
        }
    }

    /// `DCM2_subdiagram::variable_has_maximum(g, c, &value, &maximum)` (0x75d750). The result is the present value
    /// and the maximum of the component `c`, or `None` without a maximum. O(1).
    ///
    /// Only the types 11, 13, and 27 have a case. The types 11 and 13 call slot 287 (`t_value_g_node`), which gives
    /// null for each g node of the port (refer to [`Self::variable_has_minimum`]). Thus the result is `None`.
    ///
    /// # Panics
    ///
    /// For a t node (the type 27: slot 279 `t_node`, then slot 377 of the t node and slot 66 of its geometry).
    #[must_use]
    pub fn variable_has_maximum(&self, g: Id<GNode>, c: usize) -> Option<(f64, f64)> {
        let _ = c;
        let kind = self.geometry(g).kind.0;
        assert!(
            kind != 27,
            "variable_has_maximum (0x75d750) of a t node (the type 27) is not in the slice"
        );
        None
    }

    /// `DCM2_geometry::allow_zero_radius()` (slot 472, 0x5b16d0): `true` if the circle can have the radius zero.
    /// O(1).
    ///
    /// An internal geometry (slot 6, `internal`, [`Self::geometry_internal`]) gives option 10050
    /// (`ALLOW_ZERO_RADIUS`). Slot 6 of a `DCM2_copy_geometry` (a split child) gives the result of its original, thus
    /// the copy of an application circle asks the frustum. Else `DCM2_frustum_wrapper::circle_allow_zero_radius`
    /// (0x55d2a0) asks the frustum function (frustum slot 136) with the application pointer (+40), because the
    /// geometry has no PGM pointer (+48). A null application pointer gives 2 with no call. The answer 2
    /// (`DCM_ALLOW_ZERO_RADIUS_DEFAULT`) gives option 10050, and else the result is `true` for the answer 0
    /// (`DCM_ALLOW_ZERO_RADIUS_ON`).
    ///
    /// Measured with `gdb` in the generated COMSOL model 12015: the parent record of a circle and its split children
    /// in `post_iteration_check` (0x75d8a0) is a split child with the vtable 0xDAA5F8 (slot 6 is
    /// `DCM2_copy_geometry::internal`, 0x5b06f0, and the slots 10 and 11 are the base `app_frustum_pointer`, 0x2741f0,
    /// and `pgm_frustum_pointer`, 0x274200), +32 = 0, and the application pointer of the circle. The original then
    /// asks the frustum.
    #[must_use]
    pub fn allow_zero_radius(&self, g: Id<GNode>) -> bool {
        let geometry = self.geometry(g);
        if self.geometry_internal(g) || geometry.app == dcm_types::AppPtr::NULL {
            return self.globals.options.flag(ALLOW_ZERO_RADIUS);
        }
        match self.app.circle_allow_zero_radius(geometry.app).0 {
            2 => self.globals.options.flag(ALLOW_ZERO_RADIUS),
            answer => answer == 0,
        }
    }

    /// `DCM2_subdiagram::jiggle_and_restart(factor, step_data)` (0x761b90). The result is `true` if the function
    /// moved the geometries. O(n + m).
    ///
    /// 1. The result is `false` if the g2 globals byte +104 (`solving_for_foa`) is set, or if the partition +3280
    ///    asks for it, or if option 1038100 is on. The port has no object at +3280.
    /// 2. [`jiggle_vector`] with n unknowns (+148) and the size S (+240).
    /// 3. Slot 376 of each row from the head (`correct_jiggle_sign`). For a `DCM2_dimension_row` and for a radius row
    ///    (vtable 0xde9250) it is the empty 0x6cf0f0. A parametric row corrects the jiggle of its help parameters
    ///    ([`Self::parametric_correct_jiggle_sign`]).
    /// 4. For each member with no children (+60) and a type other than 27: a rho variable (slot 2488, 0 for a plain
    ///    g node) and a variable g node with t nodes (slot 2472, null) change the sign of the component 0. Then each
    ///    free component changes its sign at a bound of its variable (`variable_has_maximum`, 0x75d750, and
    ///    `variable_has_minimum`, 0x75cf20). Points and lines have no bound. The radius of a circle has a minimum and
    ///    no maximum ([`jiggle_away_from_minimum`]).
    /// 5. The inequality rows of the list +328 leave the matrix, and +160 becomes 0
    ///    ([`Self::jiggle_remove_inequality_rows`]).
    /// 6. [`Self::modify_geometries`] with the vector, and slot 680 of each row from the head (`recalculate_scales`,
    ///    0x456710, which returns 0 for a dimension row). An equal curvature row and an equal curvature derivative row
    ///    call `set_scale_factor(false)` ([`Self::equal_curvature_rows_recalculate_scales`]), which can change
    ///    `is_curvature` of the equal derivative d node. Measured with `gdb` in the wide session of the seed 15447: the
    ///    call from 0x761b90 writes `is_curvature` 0, and the relax of `update_help_points` then solves the radius
    ///    points (`DCM2_parametric_radius_points`, 0x783060), not the curvature points.
    ///
    /// # Panics
    ///
    /// For a member with bounds of a type other than a point, a line, a circle, an ellipse, a pattern star, or a linear pattern.
    pub fn jiggle_and_restart(&mut self, s: &mut Subdiagram, factor: f64, step_data: bool) -> bool {
        if self.subdiagram_solving_for_foa(s) || self.globals.options.get(X2D_BEHAVIOUR) != 0 {
            return false;
        }
        let size = s
            .size
            .expect("jiggle_and_restart (0x761b90) runs after estimate_size")
            .size;
        let n = usize::try_from(s.n).expect("n is not negative");
        let mut v = jiggle_vector(n, factor, size);
        for row in s.rows.iter().rev() {
            if let Some(p) = &row.parametric {
                self.parametric_correct_jiggle_sign(s, p, &mut v);
            }
            // `DCM2_equal_derivative_row::correct_jiggle_sign` (slot 47, 0x6d0e30): its one help parameter.
            if let Some(e) = &row.equal_derivative {
                self.parameter_correct_jiggle_sign(s, &e.parameter, &mut v);
            }
            if let Some(c) = &row.curve_length {
                self.curve_length_correct_jiggle_sign(s, c, &mut v);
            }
        }
        // Decompiled line 166: with +372, slot 416 (`type`) of the first inequality row of the list +328. The function
        // does not use the result, thus the step does nothing.
        for r in &s.g {
            let kind = self.geometry(r.node).kind;
            if r.children != 0 || kind == TYPE_27 {
                continue;
            }
            // `variable_has_maximum` gives `false` outside the types 11, 13, and 27, and `variable_has_minimum` gives
            // `false` for the default of its switch, which holds the types 0, 1, 5, 10, 15, and 16. A circle has a minimum for
            // its radius. A variable g node (type 13): slot 311 (`a_rho_variable`) is the base, and `use_t_nodes` is
            // false, thus the code goes to LABEL_24. The two bound tests then give `false`, because slot 287
            // (`t_value_g_node`, 0x270bf0) gives null. A size (type 11) has the same cases and the same slot 287. The
            // vector of an equal derivative (type 14) goes to the default of the two functions, which gives `false`.
            // The hub of a PGM loop dimension (type 24) has no freedoms (`n_freedoms` gives 0), thus the original
            // calls the two functions for no component of it.
            assert!(
                matches!(kind.0, 0..=3 | 5 | 7..=11 | 13..=16)
                    || (kind.0 == 24 && self.subdiagram_n_freedoms(s, r.node) == 0),
                "the variable bounds (0x75d750, 0x75cf20) of the type {} in jiggle_and_restart are not in the slice",
                kind.0
            );
            // With `use_t_nodes`, a variable g node (slot 309) with a free first component takes the path of the
            // decompiled line 215.
            assert!(
                kind.0 != 13 || !self.subdiagram_t_nodes(s),
                "the variable g node with use_t_nodes of jiggle_and_restart (0x761b90) comes with task {}",
                crate::system::value_nodes::TASK
            );
            for c in 0..self.subdiagram_n_freedoms(s, r.node) {
                if r.fixed_type(c) != 0 {
                    continue;
                }
                let Some(minimum) = self.variable_has_minimum(r, c) else {
                    continue;
                };
                let column = usize::try_from(r.comp(c)).expect("a free component has a column");
                v[column] = jiggle_away_from_minimum(v[column], minimum);
            }
        }
        self.jiggle_remove_inequality_rows(s);
        // With `step_data`, the step data of the type 1 (the qword 0xFFFFFFFF00000001 at 0x7621c1) go to
        // `modify_geometries`, which gives them only to slot 2000 of a member. Slot 2000 of a scalable set (0x731d40
        // and 0x275280) changes an increment only for the type 0. Thus the step data change nothing.
        let _ = step_data;
        self.modify_geometries(s, &v);
        // Slot 680 (`recalculate_scales`) of each row from the head of the list +304: only an equal curvature row and
        // an equal curvature derivative row act (`set_scale_factor(false)`).
        for index in (0..s.rows.len()).rev() {
            let _ = self.equal_curvature_rows_recalculate_scales(s, index);
        }
        true
    }

    /// Step 5 of [`Self::jiggle_and_restart`] (0x761b90, the decompiled lines 241 thru 299): each row of the
    /// inequality list +328 from its head, for a head of the type 6 or 59, leaves the matrix. O(i·(t + m)).
    ///
    /// For each row, `variable_g_row` (slot 6 of the interface) gives the row of the other constraint of its simple
    /// inequality variable. Then `update_included_in_matrix(false)` (slot 4): only with a change, m (+152) decreases
    /// by `num_rows` (slot 0), the row gets `set_ineq_row(0)` and `set_num_rows(-1)` (slots 2 and 1), and a variable
    /// row that is not in the list +320 moves to that list (`move_to_list(+320, 0)`, slot 20 of the row), and m
    /// decreases by its count of rows (+64). At the end, the slack count +160 becomes 0.
    ///
    /// Measured with `gdb` in the ineq session 192: after the jiggle of `process_failures_in_inequalities`
    /// (0xad2280), m goes from 2 back to 1, and the next `update_inequalities` puts the row in again (the result 1).
    pub fn jiggle_remove_inequality_rows(&self, s: &mut Subdiagram) {
        for k in (0..s.inequality_rows.len()).rev() {
            if !s.inequality_rows[k].in_inequality_list() {
                continue;
            }
            let variable = self.inequality_variable_g_row(s, k);
            let row = &mut s.inequality_rows[k];
            if !row.update_included_in_matrix(false) {
                continue;
            }
            s.m -= row.num_rows;
            row.number = 0;
            row.num_rows = -1;
            if let Some((place, _)) = variable
                && s.place_in_main_list(place)
            {
                let place = s.move_to_variable_list(place);
                s.m -= s.place_n_rows(place);
            }
        }
        s.m_160 = 0;
    }

    /// `DCM2_subdiagram::modify_geometries(vector, null)` (0x761600): add the increments of `v` to the member
    /// geometries. O(n + m).
    ///
    /// 1. +178 becomes 1.
    /// 2. For each member with k components: an array of 6 doubles is 0 in front of k and NaN from k. Each free
    ///    component c (fixed type 0) gets `v[column]`, with the column of the record itself (`comp`, 0x74d390). The
    ///    function does not read the owner (+24). Slot 2000 of a plain g node is the base
    ///    `corrected_increment_on_freedom`, which the code does not call. If a component is free, the byte +120 of
    ///    the numeric geometry changes the sign of the component 0, and the byte +52 of the record the sign of the
    ///    angle component. Then `canonical_modify` (slot 1984, [`Self::canonical_modify`]).
    /// 3. The linear accuracy (g2 +88) becomes min(Lg, E·S_o) for the regeneration of the members with active
    ///    dependees (the types 4 to 6), and then gets its old value back
    ///    ([`Self::regenerate_members_with_dependees`]).
    /// 4. For each row from the head of the list: the vtable offsets 640 and 352, and the offset 368. The offsets 640
    ///    and 352 are empty for each row class except the offset 352 of a parametric row (`update_variables`,
    ///    [`Self::parametric_update_variables`]) and of an equal derivative row (0x6cf330,
    ///    [`Self::parameter_update_variables`] of its help parameter). For a dimension row, a parametric row, and an
    ///    equal derivative row, the offset 368 is
    ///    `update_bonds` (0x6d0df0): `DCM2_dynamic_root_update` of the d node of the row. For the other row classes, it
    ///    is the empty `lock_parameters` (0x6cf370).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::canonical_modify`], [`Self::regenerate_members_with_dependees`], and of the dynamic root
    /// update.
    pub fn modify_geometries(&mut self, s: &mut Subdiagram, v: &[f64]) {
        self.modify_geometries_with(s, v, false);
    }

    /// [`Self::modify_geometries`] with the step data of the type 0 if `inverse` is set (`apply_inverse_step`,
    /// 0x761960). The other callers give no step data or a different type (1 for the jiggle, 2 for the trial steps of
    /// `solve_constraints`, 3 for the Newton steps, 4 for `solve_overconstrained`, and 5 for `minimise`, read in the
    /// disassembly). O(n + m).
    ///
    /// Slot 2000 of a scalable set (`corrected_increment_on_freedom`, 0x731d40 for the type 7 and 0x275280 for the
    /// types 8 and 9) changes the increment a of a scale component (`scale_1_component`, 3, and for the type 9
    /// `scale_2_component`, 4) for the step data of the type 0: `((a / s) / (1.0 − a / s))·s`, with s the angle scale
    /// (+40) for the type 7 and the scale (+80) for the types 8 and 9. Thus the inverse of a scale step gives the
    /// scale back. Slot 2000 of each other node is the base function, which the code does not call.
    pub fn modify_geometries_with(&mut self, s: &mut Subdiagram, v: &[f64], inverse: bool) {
        s.modified = true;
        for i in 0..s.g.len() {
            let r = &s.g[i];
            let k = r.columns.len();
            if k == 0 {
                continue;
            }
            let mut increments = [0.0; MAX_COMPONENTS];
            for x in increments.iter_mut().skip(k) {
                *x = f64::NAN;
            }
            let mut free = false;
            for (c, x) in increments.iter_mut().enumerate().take(k) {
                if r.fixed[c] != 0 {
                    continue;
                }
                let column = usize::try_from(r.columns[c]).expect("a free component has a column");
                *x = v[column];
                if inverse {
                    *x = self.corrected_increment_on_freedom(r, c, *x);
                }
                free = true;
            }
            if !free {
                continue;
            }
            if r.reversed {
                increments[0] = -increments[0];
            }
            if r.angle_reversed {
                let a = usize::try_from(self.subdiagram_angle_component(s, r.node))
                    .expect("a record with the byte +52 has an angle component");
                increments[a] = -increments[a];
            }
            self.canonical_modify(r, &increments);
            // The cases 3 and 5 of `DCM2_gm_canonical_modify` (0x5c5d90) and slot 248 of the sets (the types 7 thru
            // 10) move the reference point (+8) of the numeric geometry with the translation.
            if matches!(self.geometry(s.g[i].node).kind.0, 3 | 5 | 7..=10) {
                let r = &mut s.g[i];
                r.reference = r.reference + Vec2::new(increments[0], increments[1]);
            }
        }
        self.regenerate_members_with_dependees(s);
        for index in (0..s.rows.len()).rev() {
            if s.rows[index].parametric.is_some() {
                self.parametric_update_variables(s, index, v);
            }
            if s.rows[index].curve_length.is_some() {
                self.curve_length_update_variables(s, index, v);
            }
            // `DCM2_equal_derivative_row::update_variables` (slot 44, 0x6cf330): slot 9 of its help parameter.
            if let Some(e) = s.rows[index].equal_derivative.as_deref() {
                let mut p = e.parameter;
                self.parameter_update_variables(s, &mut p, v);
                if let Some(e) = s.rows[index].equal_derivative.as_deref_mut() {
                    e.parameter.numeric.value = p.numeric.value;
                }
            }
            if let Some(d) = update_bonds_d_node(&s.rows[index]) {
                self.d_dynamic_root_update(d);
            }
        }
    }

    /// Slot 2000 of the record `r` with the step data of the type 0 (`corrected_increment_on_freedom(c, a,
    /// step_data)`): refer to [`Self::modify_geometries_with`]. O(1).
    fn corrected_increment_on_freedom(&self, r: &NumericG, c: usize, a: f64) -> f64 {
        let kind = self.geometry(r.node).kind.0;
        let s = match kind {
            7 => r.angle_scale,
            8 | 9 => r.scale_scale,
            _ => return a,
        };
        if c == 3 || (kind == 9 && c == 4) {
            inverse_scale_increment(a, s)
        } else {
            a
        }
    }

    /// `DCM2_g_node::canonical_modify(increments, k)` (0x5919c0): slot 1984 of a plain g node is
    /// `canonical_modify_ng` (0x5919f0), which calls `DCM2_gm_canonical_modify(ng, increments, k)` (0x5c5d90) with the
    /// numeric geometry of the record. O(1).
    ///
    /// - A point (type 0): `then_translate((u0, u1))` of the geometry.
    /// - A line (type 1): with the direction d (slot 416, `direction(true, true)`) and n = (d.y, −d.x),
    ///   `then_translate(−u0·n)`. Then `sincos(−u1/L)` and `then_rotate` around the reference point (+8) with the
    ///   tolerances L, A, and E of the manager globals (0x5ba9b0).
    /// - A circle (type 2): `then_translate((u0, u1))`. Then, for k ≠ 2, `then_offset_1(δ)` (0xb18ac0) of the slot of
    ///   the present state with `δ = (r + u2) − r`, and r is `circle_radius(true)` (slot 432) after the translation.
    /// - An ellipse (type 3): refer to [`Self::ellipse_canonical_modify`].
    /// - A spline (type 5): refer to [`Self::spline_canonical_modify`].
    /// - A linear pattern (type 16): refer to [`Self::pattern_canonical_modify`].
    ///
    /// The geometry functions change the slot of the present state, outside the state 4 with the rigid flag.
    ///
    /// # Panics
    ///
    /// For the other types, which are not in the slice.
    pub fn canonical_modify(&mut self, r: &NumericG, increments: &[f64; MAX_COMPONENTS]) {
        let kind = self.geometry(r.node).kind;
        let state = self.globals.apply_state;
        let res = self.globals.resolutions;
        let k = state.slot();
        match kind.0 {
            0 => {
                let t = Vec2::new(increments[0], increments[1]);
                self.geometry_mut(r.node).slots.slots[k].then_translate(t);
            }
            1 => {
                // A split child has no cache of its own: its bond geometry reads the values of its copy.
                let d = if let Some(GeometryValue::Line { direction, .. }) = self.geometry(r.node).cached {
                    self.line_direction(r.node, direction)
                } else {
                    let view = self.bond_globals().view;
                    self.bond_geometry(r.node).line_direction(&view, true, true)
                };
                let n = Vec2::new(d.y, -d.x);
                let t = n * -increments[0];
                self.geometry_mut(r.node).slots.slots[k].then_translate(t);
                let (sin, cos) = maths::sincos(-increments[1] / r.angle_scale);
                self.geometry_mut(r.node).slots.slots[k].then_rotate_composed(
                    r.reference,
                    sin,
                    cos,
                    res.linear,
                    res.angular,
                    res.relative,
                );
            }
            2 => {
                let t = Vec2::new(increments[0], increments[1]);
                self.geometry_mut(r.node).slots.slots[k].then_translate(t);
                // k is 3 for a circle (`n_freedoms`), thus the radius always changes. The two reads of slot 432
                // come after the translation.
                let sum = self.circle_radius(r.node, true) + increments[2];
                let delta = sum - self.circle_radius(r.node, true);
                self.then_offset_1(r.node, delta);
            }
            3 => self.ellipse_canonical_modify(r, increments),
            5 => self.spline_canonical_modify(r, increments),
            16 => self.pattern_canonical_modify(r, increments),
            // A size of the application (type 11) has the slot 248 of a `DCM2_equal_dist` (0x47fdf0 in the vtable
            // 0xdce8e0).
            11 | 13 if self.g_nodes[r.node].equal_size.is_some() => match self.equal_size(r.node).kind {
                EqualSizeKind::Dist | EqualSizeKind::External => {
                    self.equal_scalar_canonical_modify(r.node, increments[0])
                }
                EqualSizeKind::Dir => self.equal_dir_canonical_modify(r.node, increments[0], r.angle_scale),
                EqualSizeKind::Cur => self.equal_cur_canonical_modify(r.node, increments[0], r.curvature_scale),
                EqualSizeKind::CurD => {
                    self.equal_cur_d_canonical_modify(r.node, increments[0], r.curvature_derivative_scale);
                }
                EqualSizeKind::First | EqualSizeKind::Second => {
                    unreachable!("a DCM2_equal_der has the type 14 (VECTOR)")
                }
                EqualSizeKind::Para => {
                    self.equal_para_canonical_modify(r.node, increments[0], r.parameter_scale);
                }
            },
            14 if self.g_nodes[r.node].equal_size.is_some() => {
                self.equal_der_canonical_modify(r.node, Vec2::new(increments[0], increments[1]));
            }
            13 => self.variable_canonical_modify(r, increments[0]),
            7..=10 => self.set_canonical_modify(r, increments),
            other => panic!("DCM2_gm_canonical_modify (0x5c5d90) of the type {other} is not in the slice"),
        }
    }

    /// Slot 248 (`canonical_modify_ng(ng, u, k)`) of a set record `r`: the transform T of the increments u goes to
    /// slot 236 of the set (`transform_geometry(T, false)`, [`Self::transform_geometry`]), which moves the members.
    /// C is the reference point of the record (+8) before the step, t = (u0, u1), L the angle scale (+40), and S the
    /// scale (+80). The reference point then gets `+ t`: refer to [`Self::modify_geometries`]. O(m) in the members.
    ///
    /// - The type 7 (`DCM2_scalable_set_g_node::canonical_modify_ng`, 0x7327d0): f = u3/L + 1.0. T is the rotation by
    ///   u2/L (`set_rotation(double)`), then `then_scale(f)`, then the translation (C + t) − T(C), with `apply(C, E)`
    ///   (E the relative resolution of the globals, +104). The original also multiplies the double +128 of the numeric
    ///   geometry by f, which no function reads.
    /// - The type 8 (`DCM2_uni_scalable_set_g_node::canonical_modify`, 0x73a6f0): T is the transform
    ///   `DCM2_transform_2d(C, e1, u3/S + 1.0, u2/L, t)` (0xb18ed0), with the scale direction e1 (`get_set_e1(true)`).
    /// - The type 9 (`DCM2_bi_scalable_set_g_node::canonical_modify`, 0x2b97b0): with k = 4, u4 becomes 0.0. T is
    ///   `DCM2_transform_2d(C, e1, u3/S + 1.0, u4/S + 1.0, u2/L, t)` (0xb18fb0).
    /// - The type 10 (`DCM2_set_g_node::canonical_modify_ng`, 0x963640): (s, c) = `sincos(u2/L)`, T is
    ///   `set_rotation(C, s, c, L_res)` with the linear resolution of the globals (+88), then `then_translate(t)`.
    fn set_canonical_modify(&mut self, r: &NumericG, increments: &[f64; MAX_COMPONENTS]) {
        let kind = self.geometry(r.node).kind.0;
        let res = self.globals.resolutions;
        let c = r.reference;
        let t = Vec2::new(increments[0], increments[1]);
        let l = r.angle_scale;
        let transform = match kind {
            7 => {
                let angle = increments[2] / l;
                let f = increments[3] / l + 1.0;
                let mut tr = Transform2d::IDENTITY;
                tr.set_rotation(angle);
                tr.then_scale_factor(f);
                let p = tr.apply_with_tolerance(c, res.relative);
                tr.then_translate((c + t) - p);
                tr
            }
            8 | 9 => {
                let angle = increments[2] / l;
                let s = r.scale_scale;
                let lambda1 = increments[3] / s + 1.0;
                let lambda2 = if kind == 9 {
                    let u4 = if r.columns.len() == 4 { 0.0 } else { increments[4] };
                    u4 / s + 1.0
                } else {
                    1.0
                };
                let e1 = self.aniso_set_direction_turned(r.node);
                Transform2d::anisotropic_about(c, e1, lambda1, lambda2, angle, t)
            }
            _ => {
                let (sin, cos) = maths::sincos(increments[2] / l);
                let mut tr = Transform2d::IDENTITY;
                tr.set_rotation_about(c, sin, cos, res.linear);
                tr.then_translate(t);
                tr
            }
        };
        self.transform_geometry(r.node, &transform);
    }

    /// The case 3 of `DCM2_gm_canonical_modify(ng, increments, k)` (0x5c5d90) for an ellipse record with k = 5
    /// components. O(1).
    ///
    /// 1. `sincos(u2/L)` with L the angle scale (+40), and `then_rotate` around the reference point (+8), as for a
    ///    line.
    /// 2. `then_offset_1(δ)` with `δ = (a + u3) − a`, then `then_offset_2(δ)` with `δ = (b + u4) − b`. a is the major
    ///    radius (slot 57 with `true`) and b the minor radius (slot 58 with `true`), each read two times after the
    ///    step before.
    /// 3. `then_translate((u0, u1))`. The reference point of the record then gets `+ (u0, u1)`: refer to
    ///    [`Self::modify_geometries`].
    ///
    /// The offsets use the slot of the present state and the tolerance E (g2 globals +104).
    ///
    /// # Panics
    ///
    /// For an ellipse record with 3 components or fewer (the paths with no rotation or with no radius).
    pub fn ellipse_canonical_modify(&mut self, r: &NumericG, increments: &[f64; MAX_COMPONENTS]) {
        assert!(
            r.columns.len() > 3,
            "DCM2_gm_canonical_modify (0x5c5d90) of an ellipse with {} components is not in the slice",
            r.columns.len()
        );
        let res = self.globals.resolutions;
        let k = self.globals.apply_state.slot();
        let (sin, cos) = maths::sincos(increments[2] / r.angle_scale);
        self.geometry_mut(r.node).slots.slots[k].then_rotate_composed(
            r.reference,
            sin,
            cos,
            res.linear,
            res.angular,
            res.relative,
        );
        let view = self.bond_globals().view;
        let major = |s: &Self| s.bond_geometry(r.node).ellipse_major_radius(&view, true);
        let sum = major(self) + increments[3];
        let delta = sum - major(self);
        self.then_offset_1(r.node, delta);
        let view = self.bond_globals().view;
        let minor = |s: &Self| s.bond_geometry(r.node).ellipse_minor_radius(&view, true);
        let sum = minor(self) + increments[4];
        let delta = sum - minor(self);
        self.then_offset_2(r.node, delta);
        let t = Vec2::new(increments[0], increments[1]);
        self.geometry_mut(r.node).slots.slots[k].then_translate(t);
    }

    /// The case 5 of `DCM2_gm_canonical_modify(ng, increments, k)` (0x5c5d90) for a spline record with k components
    /// (the case also has the types 4, 6, and 10). O(1).
    ///
    /// 1. For k > 2: `sincos(u2/L)` with L the angle scale (+40), and `then_rotate` around the reference point (+8),
    ///    as for an ellipse.
    /// 2. `then_translate((u0, u1))`. The reference point of the record then gets `+ (u0, u1)`: refer to
    ///    [`Self::modify_geometries`].
    pub fn spline_canonical_modify(&mut self, r: &NumericG, increments: &[f64; MAX_COMPONENTS]) {
        let res = self.globals.resolutions;
        let k = self.globals.apply_state.slot();
        if r.columns.len() > 2 {
            let (sin, cos) = maths::sincos(increments[2] / r.angle_scale);
            self.geometry_mut(r.node).slots.slots[k].then_rotate_composed(
                r.reference,
                sin,
                cos,
                res.linear,
                res.angular,
                res.relative,
            );
        }
        let t = Vec2::new(increments[0], increments[1]);
        self.geometry_mut(r.node).slots.slots[k].then_translate(t);
    }

    /// `DCM2_equal_scalar::canonical_modify_ng(ng, increments, k)` (slot 248, 0x47fdf0) of the equal size `g`, with the
    /// increment `u` of the component 0. O(1).
    ///
    /// The relocations of the vtable of `DCM2_equal_dist` (0xdc6670, the entry 0xdc6e40) give this function for slot
    /// 248. (The base class `DCM2_equal_size` has the plain `canonical_modify_ng`, 0x5919f0, at 0xdc5670, but the port
    /// makes only `DCM2_equal_dist` nodes.)
    ///
    /// 1. v = slot 377 (`size`, [`Self::equal_scalar_size`]) + u. The function adds no angle scale and no record
    ///    scale.
    /// 2. `DCM2_scalar_freedom::set_value(v, false)` of the scalar freedom (+208) in the present state, then +552 = v.
    ///
    /// # Panics
    ///
    /// For the byte +560 of the equal size (the x2d workflow or the localised solve, task K.5).
    pub fn equal_scalar_canonical_modify(&mut self, g: Id<GNode>, u: f64) {
        let v = self.equal_scalar_size(g) + u;
        let state = self.globals.apply_state;
        let es = self.g_nodes[g]
            .equal_size
            .as_deref_mut()
            .expect("the record is an equal size");
        es.set_value_in(state, v);
        es.size = v;
    }

    /// `DCM2_variable_g_node::canonical_modify_ng(ng, increments, k)` (slot 248, 0xb7de90) of a public variable, with
    /// the increment `u` of the component 0. O(1).
    ///
    /// 1. Without the byte +552 of the node, u becomes u / L, with L the angle scale of the numeric geometry (+40).
    /// 2. The step is u divided by the parameter scale of the numeric geometry (+48). The constructor of
    ///    `DCM2_numeric_geometry` (0x74dca0) writes 1.0 there, and `init_numeric_g` writes the scale of the curve for
    ///    the variable of the terms of a p node (`set_parameter_scale`, 0xaad050).
    /// 3. Slot 369 (`set_value(value + step, false, false)`, [`Self::public_variable_set_value`]), with the value of
    ///    the present state (`DCM2_variable::value(true)`, 0xb7baa0).
    ///
    /// The byte +552 is [`System::variable_resolution_byte`]: `distance_variable` (0xb7c3e0) of a dimension variable,
    /// which `DCM2_variable_g_node::initialise` (0xb7f7f0) writes, and the result of `determine_resolution`
    /// (0xb7c490) for a free variable. For a d node, it is true if the d node is not an angle (slot 105) and its type
    /// (+236) is not 25, 31, or 46 (the mask 0xFFFFBFFF7DFFFFFF).
    ///
    /// Measured with `gdb` in `x2_comsol_params` (step 130, the jiggle of the local subdiagram of the point 9): the
    /// variable of the DISTANCE 47 has +552 = 1, the numeric geometry has 1.0 at +40 and at +48, the increment is
    /// 0x3f6bda5119ce075f, and the value is the start value 0x3ffc95f1171c8358, in the state 1.
    ///
    /// # Panics
    ///
    /// For the variable of an r node, and for the variable g node of a chain.
    pub fn variable_canonical_modify(&mut self, r: &NumericG, u: f64) {
        let v = r.node;
        assert!(
            self.g_nodes[v].variable.is_none(),
            "canonical_modify_ng (0xb7de90) of the variable g node of a chain comes with task N.3"
        );
        let distance = self.variable_resolution_byte(v);
        let u = if distance { u } else { u / r.angle_scale };
        let step = u / r.parameter_scale;
        let value = self.public_variable(v).value_in(self.globals.apply_state);
        self.public_variable_set_value(v, value + step);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::{circle_2_alone, free_angle_lines};

    /// The corrected increment of an inverse step gives the scale back: the factor of the step times the factor of
    /// its inverse is 1 to a few units of the last place.
    #[test]
    fn the_inverse_scale_increment_gives_the_scale_back() {
        for (b, s) in [(0.3, 2.0), (-0.75, 3.0), (1.0e-3, 0.5)] {
            let inverse = inverse_scale_increment(-b, s);
            let product = (1.0 + b / s) * (1.0 + inverse / s);
            assert!((product - 1.0).abs() < 4.0 * f64::EPSILON, "{b} {s} {product}");
        }
        assert_eq!(inverse_scale_increment(0.0, 2.0).to_bits(), 0.0_f64.to_bits());
    }

    /// A distance variable adds the increment with no angle scale. The d node gets the new value of the variable.
    #[test]
    fn the_canonical_modify_of_a_distance_variable_adds_the_increment() {
        use dcm_types::AppPtr;
        let mut app = crate::system::test_app::TestApp::default();
        app.shapes.insert(1, crate::system::test_app::Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, crate::system::test_app::Shape::Point([3.0, 4.0]));
        app.dimensions.insert(3, (dcm_types::enums::DType::Distance, 5.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("point 2");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("distance");
        let v = s.add_dimension_variable(AppPtr::from_addr(5), d);
        s.globals.apply_state = crate::model::view::ApplyState(1);
        let mut r = NumericG::new(v);
        r.angle_scale = 4.0;
        s.variable_canonical_modify(&r, 0.25);
        assert_eq!(s.public_variable(v).value_in(s.globals.apply_state), 5.25);
        assert_eq!(s.d_nodes[d].data.value, 5.25);
        // An angle divides by the angle scale.
        s.d_nodes[d].kind = crate::model::kinds::ConstraintKind(1);
        s.variable_canonical_modify(&r, 1.0);
        assert_eq!(s.public_variable(v).value_in(s.globals.apply_state), 5.5);
    }

    /// The test application gives the answer 2 (`DCM_ALLOW_ZERO_RADIUS_DEFAULT`), thus option 10050 decides. An
    /// internal circle also reads the option.
    #[test]
    fn allow_zero_radius_reads_option_10050_for_the_default_answer() {
        let (mut s, sub, _) = circle_2_alone();
        let c2 = sub.g[0].node;
        for value in [1, 0] {
            let _ = s.globals.options.set_key(ALLOW_ZERO_RADIUS, value, || false);
            assert_eq!(s.allow_zero_radius(c2), value == 1);
        }
        s.geometry_mut(c2).internal = true;
        assert!(!s.allow_zero_radius(c2));
        let _ = s.globals.options.set_key(ALLOW_ZERO_RADIUS, 1, || false);
        assert!(s.allow_zero_radius(c2));
    }

    /// A jiggle that makes the value less than the minimum changes its sign. A negative jiggle changes its sign,
    /// unless the opposite jiggle also makes the value less than the minimum.
    #[test]
    fn the_jiggle_of_a_radius_goes_away_from_its_minimum() {
        assert_eq!(jiggle_away_from_minimum(0.5, (1.0, 0.1)), 0.5);
        assert_eq!(jiggle_away_from_minimum(0.5, (-1.0, 0.1)), -0.5);
        assert_eq!(jiggle_away_from_minimum(-0.5, (1.0, 0.1)), 0.5);
        assert_eq!(jiggle_away_from_minimum(-0.5, (-1.0, 0.1)), -0.5);
        assert!(jiggle_away_from_minimum(f64::NAN, (1.0, 0.1)).is_nan());
    }

    /// The trial jiggle of the calls 2 and 3 of `o4_tangent_circles` (measured with `gdb` after
    /// `jiggle_and_restart`, 0xacacda): the slot 0 of the circle 2 gets these offset 1, tx, and ty bits. In the call
    /// 2 only the radius is free. In the call 3 the radius jiggle is negative, thus its sign changes.
    #[test]
    fn the_trial_jiggle_of_the_circle_agrees_with_the_original() {
        for (anti_coi, expected) in [
            (true, [0x3f70_624d_d2f1_aa00_u64, 0, 0xbfc9_9999_9999_9998]),
            (
                false,
                [0x3f82_15b4_69a0_fb00, 0x3f70_624d_d2f1_a9fc, 0xbfc8_a10f_f11f_f97f],
            ),
        ] {
            let (mut s, mut sub, _) = circle_2_alone();
            sub.params_374 = !anti_coi;
            assert!(s.process_for_resolve(&mut sub, anti_coi));
            assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
            let k = s.globals.apply_state.slot();
            let t = s.geometry(sub.g[0].node).slots.slots[k];
            assert_eq!([t.offset_1, t.tx, t.ty].map(f64::to_bits), expected, "{anti_coi}");
            let (value, minimum) = s.variable_has_minimum(&sub.g[0], 2).expect("a minimum");
            assert!(value > 1.0 && minimum == s.globals.resolutions.linear);
            assert_eq!(s.variable_has_minimum(&sub.g[0], 0), None);
        }
    }

    /// The vector of the notes (section 66): 0.2·J, then J·a with a = 0.379238475, 0.55847695 − 1.0, and so on.
    #[test]
    fn the_jiggle_vector_has_the_fixed_sequence() {
        let v = jiggle_vector(4, 1.0, 1.0);
        assert_eq!(v[0].to_bits(), 0.002_f64.to_bits());
        assert_eq!(v[1].to_bits(), (0.01 * FIRST_FACTOR).to_bits());
        let a2 = (FIRST_FACTOR + FACTOR_STEP) - 1.0;
        assert_eq!(v[2].to_bits(), (0.01 * a2).to_bits());
        assert_eq!(v[3].to_bits(), (0.01 * (a2 + FACTOR_STEP)).to_bits());
        assert!(jiggle_vector(0, 1.0, 1.0).is_empty());
    }

    /// The offset 368 of a `DCM2_pp_on_l_row` is the empty `lock_parameters` (0x6cf370): the dynamic root update of
    /// a dimension row removes the flags 0x70000 of its d node, and the same row as a `DCM2_pp_on_l_row` keeps them.
    #[test]
    fn modify_geometries_updates_the_roots_only_of_a_dimension_row() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let i = sub
            .rows
            .iter()
            .position(|row| matches!(row.d, VNode::D(_)) && row.singular.is_none() && row.pattern.is_none())
            .expect("a dimension row");
        let VNode::D(d) = sub.rows[i].d else {
            unreachable!("the row has a d node")
        };
        let zero = vec![0.0; usize::try_from(sub.n).expect("n is not negative")];
        s.d_nodes[d].data.flags |= 0x4_0000;
        s.modify_geometries(&mut sub, &zero);
        assert_eq!(s.d_nodes[d].data.flags & 0x4_0000, 0, "a dimension row");
        let point = sub.g[0].node;
        sub.rows[i].pp_on_l = Some(crate::numeric::pp_on_l::PpOnL {
            p1: point,
            p2: point,
            line: point,
            last_chance: false,
            root: -1,
        });
        s.d_nodes[d].data.flags |= 0x4_0000;
        s.modify_geometries(&mut sub, &zero);
        assert_eq!(s.d_nodes[d].data.flags & 0x4_0000, 0x4_0000, "a pp_on_l row");
    }

    /// The jiggle moves each member of the free angle lines and sets +178.
    #[test]
    fn the_jiggle_moves_the_members() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        let k = s.globals.apply_state.slot();
        let before: Vec<_> = sub.g.iter().map(|r| s.geometry(r.node).slots.slots[k]).collect();
        assert!(s.jiggle_and_restart(&mut sub, 1.0, false));
        assert!(sub.modified);
        for (r, old) in sub.g.iter().zip(before) {
            assert_ne!(s.geometry(r.node).slots.slots[k], old);
        }
    }
}
