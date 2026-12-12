//! The ellipse geometry: `DCM2_ellipse` (constructor 0x43e210, vtable 0xDBDB38) and its reads of the application
//! (notes section 123).
//!
//! An ellipse enters through `add_g`: `g_identify` gives 3. The library makes a `DCM2_ellipse` in
//! `DCM2_g_node::make_geometry_data` (0x5e4750) for each value of option 10000. Then the cache refresh of `add_g` and
//! of each `re_evaluate` reads the four values of the application with slot 175 (`update_cached_value`, measured).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::edit::status_slot;
use super::nodes::{Bond, DNode, GNode, RNode, VNode};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::geometry::GeometryValue;
use crate::model::list::nodes_of;
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;

/// The types of `DCM2_dimension_data::help_point_available(g)` (0x386220): the mask 0x3C107C.
const HELP_POINT_TYPES: u32 = 0x003C_107C;
/// The flag 0x40 of the byte +122 of the dimension data (bit 0x400000 of the flag word +120): the help points of the
/// data.
const DATA_HELP_POINTS: u32 = 0x0040_0000;

/// The value that the constructor `DCM2_ellipse` (0x43e210) writes before the first read: the centre (0, 0), the
/// direction (1, 0), and the radii 2.0 and 1.0 (the 16 bytes at 0xB90D10 at +568).
pub const START_VALUE: GeometryValue = GeometryValue::Ellipse {
    centre: Vec2::ZERO,
    direction: Vec2::new(1.0, 0.0),
    major_radius: 2.0,
    minor_radius: 1.0,
};

/// The help parameter h2 that `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) gives for a point g1
/// and an ellipse g2 with a help parameter at end 1, in `failed_dimension_points` (0x38fd90): the help parameter of
/// [`crate::construct::ellipse::point_ellipse_dimension_points`]. The result is 3 on each path. O(k) in the iterations
/// of the projection.
///
/// Measured with `gdb` in the CAD model of the seed 19390 (the failed `re_evaluate` of the step 70): bit 0 of the
/// flag word +36 of the end is clear, `dm_help_point` writes 5.530918718829659 (`0x40161FA92818D496`) and the turning
/// point 5.393337929906842 (`0x401592C72DA4E7A8`), which `set_value` writes into the help parameter.
fn point_ellipse_failed_help_parameter(
    point: &crate::construct::geometry::BondGeometry,
    ellipse: &crate::construct::geometry::BondGeometry,
    data: &DimensionData,
    globals: &crate::construct::bond::BondGlobals,
) -> crate::model::help_parameter::HelpParameter {
    crate::construct::ellipse::point_ellipse_dimension_points(point, ellipse, data, &globals.view, Some(globals)).3
}

/// `DCM2_get_dimension_points(g1, g2, data, root, h1, h2)` (0x38dea0) of a curve (an ellipse, a spline, or a
/// parametric curve) with a help parameter at the end `end` and a circle at the other end: the result and the help
/// parameter of the curve. An ellipse takes [`crate::construct::ellipse::point_ellipse_dimension_points`], and the
/// other curves take [`crate::construct::spline_root::curve_circle_dimension_points`] with the circle root `root`
/// and the tolerances `tol`. O(k) in the iterations of the projection or of the solve.
///
/// # Panics
///
/// For the panics of the two functions.
fn curve_circle_dimension_points(
    g1: &crate::construct::geometry::BondGeometry,
    g2: &crate::construct::geometry::BondGeometry,
    data: &DimensionData,
    end: usize,
    root: i32,
    globals: &crate::construct::bond::BondGlobals,
    tol: crate::measure::correct_points::PointTolerances,
) -> (i32, crate::model::help_parameter::HelpParameter) {
    use crate::model::kinds::GeometryKind;
    let (curve, circle) = if end == 0 { (g1, g2) } else { (g2, g1) };
    if curve.kind == GeometryKind::ELLIPSE {
        let (r, _, _, help) =
            crate::construct::ellipse::point_ellipse_dimension_points(g1, g2, data, &globals.view, Some(globals));
        return (r, help);
    }
    let (r, help, _) =
        crate::construct::spline_root::curve_circle_dimension_points(curve, circle, data, end, globals, (root, tol));
    (r, help)
}

/// `failed_dimension_points(g1, g2, data, root, h1, h2)` (0x38fd90) of a curve with a help parameter at the end `end`
/// and a circle at the other end, from `DCM2_dm_update_help_points` (0x395280) of a d node that is not solved: `None`
/// for the result 0, else the help parameter of the curve. O(k) in the iterations of the dimension points.
///
/// The circle has a radius (the type bits 0x404), thus with the manager globals byte +32 clear:
///
/// 1. T1 and T2 are `transform_from_start` (0x5b4a80) of g1 and g2. Slot 38 of each geometry with the inverse of T
///    moves it to its start position (the port moves two copies).
/// 2. r = [`curve_circle_dimension_points`] of the moved geometries. A result 0 gives 0.
/// 3. If r is not 3, `find_help_points` (0x38a0b0) with the cases 1 to 7 runs on new help points. Its outputs go only
///    into the help points of the two ends that are vectors (`am_i_a_vector`, slot 9). The help point of the curve is a
///    help parameter, and the caller keeps no help point of the circle. Thus only the result (1 or 3) can change,
///    and the caller reads only a result of 0. The port does not run the cases.
/// 4. The geometries go back to their slots. If T1 and T2 are the identity to E and Lg (`am_i_identity`), the help
///    parameter of step 2 is the result.
/// 5. Else the help vector of the circle gets T2 (which `DCM2_get_dimension_points` does not read), and the result is
///    `DCM2_get_dimension_points` of g1 and g2 in their present positions.
///
/// C.1nk measured with `gdb` in the matrix session of the seed 1012 that the function gives 3 and writes the help
/// points.
///
/// # Panics
///
/// For the panics of [`curve_circle_dimension_points`].
fn failed_curve_circle_dimension_points(
    g1: &crate::construct::geometry::BondGeometry,
    g2: &crate::construct::geometry::BondGeometry,
    data: &DimensionData,
    end: usize,
    root: i32,
    globals: &crate::construct::bond::BondGlobals,
    tol: crate::measure::correct_points::PointTolerances,
) -> Option<crate::model::help_parameter::HelpParameter> {
    let view = &globals.view;
    let from_start = [g1, g2].map(|g| g.slots.slots[view.state.slot()]);
    let back = from_start.map(|t| {
        let mut inverse = Transform2d::IDENTITY;
        inverse.set_inverse(&t, view.epsilon);
        inverse
    });
    let (mut s1, mut s2) = (*g1, *g2);
    s1.apply_transform(&back[0], view);
    s2.apply_transform(&back[1], view);
    let (r, help) = curve_circle_dimension_points(&s1, &s2, data, end, root, globals, tol);
    if r == 0 {
        return None;
    }
    let identity = |t: &Transform2d| t.am_i_identity(view.epsilon, tol.accuracy);
    if identity(&from_start[0]) && identity(&from_start[1]) {
        return Some(help);
    }
    let (r, help) = curve_circle_dimension_points(g1, g2, data, end, root, globals, tol);
    (r != 0).then_some(help)
}

impl<F: Application> System<F> {
    /// `DCM2_ellipse::update_cached_value(all)` (slot 175, 0x43f120) of an application ellipse `ag`: return the
    /// answers of the application and the cached value.
    ///
    /// The callbacks, in this order: `ellipse_center` (frustum slot +72), `ellipse_direction` (+80),
    /// `ellipse_major_radius` (+88), and `ellipse_minor_radius`. The calls of the base getters have the transform
    /// argument 0, thus no transform applies. The direction argument of `D3U_normalise` is `byte +26 of the manager
    /// globals != 1` (0x43f236): the port has 0 in that byte, thus the direction is normalised, as for a line. The
    /// argument `all` has no effect.
    ///
    /// Then the original calls `bad_radii` (a const function, the result is not used), `flush_discontinuity_map`,
    /// `calc_par_acc` (+440), slot 112, and slot 200 (`update_bounds`). The port keeps no parameter accuracy, no
    /// discontinuity map, and no bounds. They have no callback, and the task that reads them adds them.
    pub(crate) fn read_ellipse(&self, ag: AppPtr) -> (GeometryValue, GeometryValue) {
        let centre = vec(self.app.ellipse_center(ag));
        let direction = vec(self.app.ellipse_direction(ag));
        let major_radius = self.app.ellipse_major_radius(ag);
        let minor_radius = self.app.ellipse_minor_radius(ag);
        let answers = GeometryValue::Ellipse {
            centre,
            direction,
            major_radius,
            minor_radius,
        };
        let value = GeometryValue::Ellipse {
            centre,
            direction: direction.normalised(),
            major_radius,
            minor_radius,
        };
        (answers, value)
    }

    /// Write the help parameters of the copy of the dimension data in a bond back to the d node of the bond `h`, after
    /// a construction. O(1).
    ///
    /// The original keeps a pointer to the dimension data of the d node in the bond (+16), thus
    /// `DCM2_dm_set_help_parameter` (0x38c9b0) of a construction (for example [`crate::construct::ellipse::t_p_pa`])
    /// writes the d node directly. The port keeps a copy, and this function writes only its help parameter ends. A d
    /// node with no help parameter end does not change. The argument is the copy
    /// ([`crate::construct::bond::BondData::dimension`]) and not the bond, because a bond can borrow a spline curve of
    /// the system.
    pub(crate) fn store_bond_help_parameters(&mut self, h: Id<Bond>, dimension: Option<DimensionData>) {
        let Some(data) = dimension else {
            return;
        };
        let d = self.bonds[h].d_node;
        let renormalised = self.split_nodes.renormalised.contains_key(&d);
        let node = &mut self.d_nodes[d].data;
        if node.parameters.iter().any(Option::is_some) {
            // The bond of a renormalised d node holds the data of the owner of slot 170, which can be its partner.
            assert!(
                !renormalised,
                "the help parameters of a renormalised d node (the owner of slot 170, 0x401180) come with task B.5"
            );
            node.parameters = data.parameters;
        }
    }

    /// The help point part of `DCM2_d_node::reset_for_compute(a1)` (0x3fe9c0) of the d node `d` in the partition `p`.
    /// O(1).
    ///
    /// 1. Slot 17 of the dimension data (+136, `reset_help_points(false, a1)`, 0x37fe20, read from the relocations of
    ///    the vtable 0xDB6468): [`Self::reset_help_points`], which calls [`Self::reset_end_help_points`] on end 0,
    ///    then end 1, for the base class.
    /// 2. If `a1` is `false` and [`Self::use_t_nodes`] is `false`: slot 20 (+160, `reset_all_locked_help`, 0x37ffc0),
    ///    [`Self::reset_all_locked_help`].
    ///
    /// Then the original calls `re_initialise_value` on the t node (+80) of each of the two bonds. The bonds of the
    /// port have no t node (task B.2). Last, an internal d node with an equal derivative handler (+288) gets
    /// [`Self::equal_derivative_handler_reset_for_compute`]. Measured with `gdb` in
    /// `b3_point_ellipse_distance`: the states 5 and 4 of the two compute passes do not call `update_hp_cache`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::reset_end_help_points`] and [`Self::reset_all_locked_help`].
    pub(crate) fn reset_dimension_help_points(&mut self, p: Id<Partition>, d: Id<DNode>, a1: bool) {
        let v = VNode::D(d);
        self.reset_help_points(v, false, a1);
        if !a1 && !self.use_t_nodes(p) {
            self.reset_all_locked_help(v);
        }
        // The last step of 0x3fe9c0: slot 6 of the handler (+288) of an internal equal derivative.
        if self.an_internal_equal_derivative(d) {
            self.equal_derivative_handler_reset_for_compute(d);
        }
    }

    /// `DCM2_d_node_list::update_help_points()` (0x72de00) of `tidy_up` (0x6486b0, decompiled lines 119 and 120) on
    /// `dimension_list` (+104), then on `system_dimension_list` (+144) of the partition `p`: slot 194
    /// ([`Self::update_d_node_help_points`]) of each d node from the head. O(d).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::update_d_node_help_points`].
    pub(crate) fn update_help_points(&mut self, p: Id<Partition>) {
        let q = &self.partitions[p];
        for list in [q.dimensions, q.system_dimensions] {
            for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
                self.update_d_node_help_points(d);
            }
        }
    }

    /// `DCM2_d_node::update_help_points()` (slot 194, 0x404b30) of the d node `d`. O(1).
    ///
    /// An equal derivative d node has its own slot ([`Self::equal_derivative_update_help_points`]), and an internal d
    /// node with an equal derivative handler (+288, slot 6 of the handler) calls the handler
    /// ([`Self::equal_derivative_handler_update_help_points`]). A d node with no help object
    /// (`DCM2_dimension_data::n_help_points` is 0) does not change. Else, with g1 and g2 the g nodes of the bond +120
    /// and of its pair:
    ///
    /// 1. If the public status (+496) of g1 or g2 is 3 (`G_OVER_DEFINED`), or the d status (`dcm_status`) is not 11:
    ///    a1 = `false` and the value 0.0. Else a1 = `true` and slot 95 (`solved_value`, 0x400f60, the result in
    ///    xmm0), or `value_for_help_points` of an equal distance handler.
    /// 2. If `directed_distance` (the clone 0x4024a0) is 0: slot 195, [`Self::update_help_data`] with a1 and the
    ///    value. Measured with `gdb` in `b3_point_ellipse_distance`: a1 = `true` and the values 1.0 and 0.5.
    ///
    /// # Panics
    ///
    /// For an internal equal distance (`value_for_help_points`, task B.4), for a directed distance or a type 38 with
    /// a directed record (task S.3), and for the stops of [`Self::update_help_data`].
    pub(crate) fn update_d_node_help_points(&mut self, d: Id<DNode>) {
        // Slot 194 of a curve length d node (0x2f3fe0) writes the help parameters of `get_help_parameters`.
        if self.d_nodes[d].kind == crate::model::kinds::ConstraintKind::CURVE_LENGTH {
            let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            assert!(
                !self.active_dependees(curve)
                    && self.geometry(curve).kind != crate::model::kinds::GeometryKind::PARAMETRIC,
                "DCM2_curve_length_d_node::update_help_points (0x2f3fe0) of a curve with active dependees or of a \
                 parametric curve of the application comes with task C.1ph: the compute of the original regenerates \
                 the curve more often"
            );
            self.curve_length_update_help_points(d);
            return;
        }
        // Slot 194 of a directed d node (0x3fff40) works on the data of the original DISTANCE.
        if self.d_is_directed(d) {
            self.directed_update_help_points(d);
            return;
        }
        // Slot 194 of a normal d node (0x740450) takes the help points from its supports.
        if self.is_normal_d(d) {
            self.normal_update_help_points(d);
            return;
        }
        // Slot 194 of an equal derivative d node (0x45fcd0), and the handler (+288) of an internal d node (0x471210).
        if self.equal_derivative_class(d).is_some() {
            self.equal_derivative_update_help_points(d);
            return;
        }
        if self.an_internal_equal_derivative(d) {
            self.equal_derivative_handler_update_help_points(d);
            return;
        }
        if !self.d_nodes[d].data.help_points.contains(&true) {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let over_defined = |s: &Self, g: Id<GNode>| s.g_nodes[g].status == 3;
        let solved = !over_defined(self, g1) && !over_defined(self, g2) && self.d_dcm_status(d) == 11;
        let (a1, value) = if solved {
            assert!(
                !self.an_internal_equal_distance(d),
                "DCM2_equal_distance_handler::value_for_help_points in DCM2_d_node::update_help_points (0x404b30) \
                 comes with task B.4"
            );
            (true, self.solved_value(d))
        } else {
            (false, 0.0)
        };
        let node = &self.d_nodes[d];
        if matches!(node.kind.0, 0 | 38) {
            assert!(
                node.data.directed.is_none(),
                "DCM2_d_node::directed_distance (0x4024a0) with a directed record in update_help_points comes with \
                 task S.3"
            );
        }
        self.update_help_data(d, a1, value);
    }

    /// `DCM2_curve_length_d_node::update_help_points()` (slot 194, 0x2f3fe0) of the curve length d node `d`. O(k) in
    /// the iterations of the relax.
    ///
    /// A d status (`dcm_status`) other than 11 changes nothing. Else `get_help_parameters(&t0, &t1)` (slot 192,
    /// `curve_length_help_parameters_raw`) from t0 = t1 = 0.0, with no test of its result. Then two new help points of
    /// the curve (`DCM2_new_help_point(curve, true)`) get `new_parameter` (slot 8) of t0 and t1, and the end 0 gets
    /// the first (`unlock_for_compute` and `set_help_point`), then the end 1 the second.
    ///
    /// The caller stops by name for a curve with active dependees (a spline with control points) and for a parametric
    /// curve of the application (the type 4), task C.1ph. With this function on those paths, the feat sessions of the
    /// seeds 1390, 1833 (a spline), and 1841 (a parametric curve) differ from the original, after an agreement of this
    /// function. In 1390 and 1841 the first difference is a `parametric_evaluator` of the parametric curve app#1 at
    /// 1.0 in the original, where the port reads `dimension_parameters` of the curve length d node. In 1833 (`gdb` on
    /// `update_parametric_help_data`, 0x8fd7b0, of the spline of the CURVE_LENGTH app#14), the original regenerates the spline four times in a row: in `d_node_overdef_row`, in
    /// `DCM2_subdiagram::resolvable`, and in two `process_for_compute` calls (the `DCM2_curve_length_row` constructor).
    /// The port regenerates it three times (one `process_for_compute`). Thus the original reads `dimension_parameters`
    /// of app#14 ten times and the port six times. The original of 1841 also regenerates the curve in
    /// `d_node_diag_row`, in `DCM2_subdiagram::resolvable`, and in `process_for_compute`, and the curve of the
    /// parametric g node in `compute_root`.
    ///
    /// # Panics
    ///
    /// For the panics of the relax and of [`Self::set_end_help_parameter`].
    fn curve_length_update_help_points(&mut self, d: Id<DNode>) {
        use crate::model::help_parameter::HelpParameter;
        if self.d_dcm_status(d) != 11 {
            return;
        }
        let curve = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let limits = crate::construct::curve_pair::help_limits(&self.bond_geometry(curve));
        let epsilon = self.bond_globals().epsilon;
        let (_, t) = self.curve_length_help_parameters_raw(d);
        for (end, ti) in t.into_iter().enumerate() {
            let mut h = HelpParameter::new(true);
            h.new_parameter(ti, limits, epsilon);
            self.set_end_help_parameter(d, end, &h);
        }
    }

    /// `DCM2_d_node::update_help_data(a1, a2)` (slot 195, 0x3fece0) of the d node `d`:
    /// `DCM2_dm_update_help_points(g1, g2, data, +244, a1, a2)` (0x395280). O(1).
    ///
    /// Then the original follows the d node chain at +272 to its last d node. A d node of the port has no such chain
    /// (the pointer is null), thus the last d node is `d`, and the copy of the help points to it does not run.
    ///
    /// `DCM2_dm_update_help_points`, with the ends that have a help object of a type of the mask 0x3C107C
    /// (`help_point_available`):
    ///
    /// 1. No such end: no change.
    /// 2. The readout bit of the data (the flag 0x40 of +122): [`Self::update_readout_help_points`].
    /// 3. Two geometries with a help vector (a point, a line, or a circle): [`Self::update_vector_help_points`].
    /// 4. Else, with `a1`: `DCM2_correct_dimension_points` with the target a2 gives the help points h1 and h2. A point
    ///    and an ellipse use [`crate::construct::ellipse::point_ellipse_correct_dimension_points`], a spline and a
    ///    point use [`crate::construct::spline_root::spline_point_correct_dimension_points`], and a point and a spline
    ///    use [`crate::construct::spline_root::point_spline_correct_dimension_points`]. A result other than 0 goes to
    ///    step 5. A result 0 of a spline and a point gives `DCM2_get_improved_dimension_points` (0x38ed50), which is
    ///    `DCM2_get_dimension_points` for two ends with no radius
    ///    ([`crate::construct::spline_root::spline_point_dimension_points`] or
    ///    [`crate::construct::spline_root::point_spline_dimension_points`]), and then step 5. A curve with a help
    ///    parameter and a circle with no help object take [`Self::update_circle_curve_help_points`]. A line and a curve
    ///    with a help parameter at end 1 take [`Self::update_curve_line_help_points`], and two curves with help
    ///    parameters take [`Self::update_curve_pair_help_points`].
    /// 5. For each such end: [`Self::set_end_help_parameter`].
    ///
    /// # Panics
    ///
    /// For `a1` = `false` with a help parameter (`failed_dimension_points`, task B.3), for an end that is not a help
    /// vector and not the help
    /// parameter of an ellipse at end 1 of a point and an ellipse or of a spline at end 0 of a spline and a point (task
    /// B.3), and for the panics of [`Self::update_readout_help_points`], [`Self::update_vector_help_points`], and the
    /// two `correct_dimension_points` functions.
    pub(crate) fn update_help_data(&mut self, d: Id<DNode>, a1: bool, a2: f64) {
        // Slot 195 of a normal d node (0x7404e0) is `relax_help_points(true)`, as its slot 194.
        if self.is_normal_d(d) {
            self.normal_update_help_points(d);
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let data = self.d_nodes[d].data;
        let available = [g1, g2]
            .map(|g| self.geometry(g).kind)
            .map(|k| u32::try_from(k.0).is_ok_and(|t| t <= 21 && HELP_POINT_TYPES & (1 << t) != 0));
        let available = [0, 1].map(|i| available[i] && data.help_points[i]);
        if !available.contains(&true) {
            return;
        }
        if data.flags & DATA_HELP_POINTS != 0 {
            self.update_readout_help_points(d, available);
            return;
        }
        let kinds = [g1, g2].map(|g| self.geometry(g).kind);
        if kinds.iter().all(|&k| super::update_help_points::has_help_vector(k)) {
            self.update_vector_help_points(d, available, a1, a2);
            return;
        }
        use crate::model::kinds::GeometryKind;
        let (bg1, bg2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let point_ellipse = bg1.kind == GeometryKind::POINT
            && matches!(bg2.kind, GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE)
            && available == [false, true]
            && data.parameters[1].is_some();
        // A conic and a parametric curve of the application take the path of a spline (refer to
        // `spline_point_dimension_points`).
        let curve =
            |k: GeometryKind| matches!(k, GeometryKind::SPLINE | GeometryKind::CONIC | GeometryKind::PARAMETRIC);
        let spline_point = curve(bg1.kind)
            && bg2.kind == GeometryKind::POINT
            && available == [true, false]
            && data.parameters[0].is_some();
        let point_spline = bg1.kind == GeometryKind::POINT
            && curve(bg2.kind)
            && available == [false, true]
            && data.parameters[1].is_some();
        // A spline or an ellipse and a line (the TANGENT support of a curve end of a NORMAL), or an ellipse and a point
        // (its COINCIDENT support).
        let curve_line = match bg1.kind {
            GeometryKind::SPLINE => bg2.kind == GeometryKind::LINE,
            GeometryKind::ELLIPSE => matches!(bg2.kind, GeometryKind::LINE | GeometryKind::POINT),
            _ => false,
        } && available == [true, false]
            && data.parameters[0].is_some();
        if curve_line {
            self.update_curve_line_help_points(d, 0, a1, a2);
            return;
        }
        // A line and an ellipse with the help parameter at end 1: the functions of the ellipse find the end of the
        // ellipse (`ellipse_end`), thus the steps are the steps of `curve_line` for end 1.
        let line_ellipse = bg1.kind == GeometryKind::LINE
            && bg2.kind == GeometryKind::ELLIPSE
            && available == [false, true]
            && data.parameters[1].is_some();
        if line_ellipse {
            self.update_curve_line_help_points(d, 1, a1, a2);
            return;
        }
        // A curve (an ellipse, a spline, or a parametric curve) with a help parameter and a circle with no help object.
        let circle = |k: GeometryKind| matches!(k, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE);
        let circle_curve = |k: GeometryKind| {
            matches!(
                k,
                GeometryKind::ELLIPSE | GeometryKind::SPLINE | GeometryKind::PARAMETRIC
            )
        };
        let curve_end = if circle_curve(bg1.kind) && circle(bg2.kind) && available == [true, false] {
            Some(0)
        } else if circle(bg1.kind) && circle_curve(bg2.kind) && available == [false, true] {
            Some(1)
        } else {
            None
        };
        if let Some(end) = curve_end.filter(|&end| data.parameters[end].is_some()) {
            self.update_circle_curve_help_points(d, end, a1, a2);
            return;
        }
        // A line with no help object and a spline, a conic, or a parametric curve with a help parameter at end 1.
        let line_curve = bg1.kind == GeometryKind::LINE
            && curve(bg2.kind)
            && available == [false, true]
            && data.parameters[1].is_some();
        if line_curve {
            // With `a1`, the matrix session of the seed 3810 differs from the original by 1 ULP in a later `transform`
            // output (the entry 548, after the agreement of this path from the entry 277), task C.1ph.
            assert!(
                !a1,
                "DCM2_correct_dimension_points of a line and a spline, a conic, or a parametric curve in \
                 DCM2_dm_update_help_points (0x395280) comes with task C.1ph: the matrix seed 3810 differs by 1 ULP"
            );
            self.update_curve_line_help_points(d, 1, a1, a2);
            return;
        }
        // Two curves, each with a help parameter at its end.
        let help_curve = crate::construct::curve_pair::is_help_parameter_curve;
        if help_curve(bg1.kind) && help_curve(bg2.kind) {
            self.update_curve_pair_help_points(d, available, a1, a2);
            return;
        }
        if !a1 {
            // `failed_dimension_points` (0x38fd90) of two ends with no radius (the type bits 0x404) is
            // `DCM2_get_dimension_points` (0x38dea0). A result 0 changes nothing (the label 10).
            let globals = self.bond_globals();
            let (end, result, help) = if point_spline {
                let (result, _, help) =
                    crate::construct::spline_root::point_spline_dimension_points(&bg1, &bg2, &data, &globals);
                (1, result, help)
            } else if point_ellipse {
                (1, 3, point_ellipse_failed_help_parameter(&bg1, &bg2, &data, &globals))
            } else if spline_point {
                let (result, help, _) =
                    crate::construct::spline_root::spline_point_dimension_points(&bg1, &bg2, &data, &globals);
                (0, result, help)
            } else {
                panic!(
                    "failed_dimension_points (0x38fd90) of a help parameter of the types {} and {} in \
                     DCM2_dm_update_help_points (0x395280) comes with task B.3",
                    bg1.kind.0, bg2.kind.0
                )
            };
            if result != 0 {
                self.set_end_help_parameter(d, end, &help);
            }
            return;
        }
        let (end, result, help) = if point_spline {
            let globals = self.bond_globals();
            let (result, help) =
                crate::construct::spline_root::point_spline_correct_dimension_points(&bg1, &bg2, &data, a2, &globals);
            (1, result, help)
        } else if point_ellipse {
            let globals = self.bond_globals();
            let (result, help) =
                crate::construct::ellipse::point_ellipse_correct_dimension_points(&bg1, &bg2, &data, a2, &globals);
            (1, result, help)
        } else if spline_point {
            let globals = self.bond_globals();
            let (result, help) =
                crate::construct::spline_root::spline_point_correct_dimension_points(&bg1, &bg2, &data, a2, &globals);
            (0, result, help)
        } else {
            panic!(
                "DCM2_dm_update_help_points (0x395280) of the types {} and {} comes with task B.3",
                bg1.kind.0, bg2.kind.0
            )
        };
        if result != 0 {
            self.set_end_help_parameter(d, end, &help);
            return;
        }
        // `LABEL_14`: `DCM2_get_improved_dimension_points` (0x38ed50) of two ends with no radius (the type bits 0x404)
        // is `DCM2_get_dimension_points`, and its result is not read. The pgm frustum pointer test has no effect.
        assert!(
            spline_point || point_spline || point_ellipse,
            "DCM2_get_improved_dimension_points in DCM2_dm_update_help_points (0x395280) of the types {} and {} comes \
             with task B.3",
            bg1.kind.0,
            bg2.kind.0
        );
        let globals = self.bond_globals();
        let help = if spline_point {
            crate::construct::spline_root::spline_point_dimension_points(&bg1, &bg2, &data, &globals).1
        } else if point_spline {
            crate::construct::spline_root::point_spline_dimension_points(&bg1, &bg2, &data, &globals).2
        } else {
            point_ellipse_failed_help_parameter(&bg1, &bg2, &data, &globals)
        };
        self.set_end_help_parameter(d, end, &help);
    }

    /// Step 4 and step 5 of [`Self::update_help_data`] for a curve (an ellipse, a spline, or a parametric curve) with a
    /// help parameter at the end `end` and a circle with no help object at the other end. O(k) in the iterations of the
    /// projection or of the solve.
    ///
    /// With `a1`, `DCM2_correct_dimension_points` (0x38f3c0) with the target `a2` and the circle root (+244) of `d`: an
    /// ellipse takes [`crate::construct::ellipse::point_ellipse_correct_dimension_points_at`], a spline or a parametric
    /// curve takes `curve_circle_correct_dimension_points` (`measure::correct_points`). A result other than 0 writes the
    /// help parameter of the curve into its end. A result 0 goes to `DCM2_get_improved_dimension_points` (0x38ed50):
    /// with a circle end, `DCM2_get_dimension_points` (0x38dea0), whose result 3 is the result, and its help parameter
    /// goes into the end of the curve (the label 6 of `DCM2_dm_update_help_points`).
    ///
    /// Measured with `gdb` in the feat sessions of the seeds 2687 and 4063 (the circle 2 and a spline): each call has
    /// `a1` = 1, and `DCM2_correct_dimension_points` gives 1.
    ///
    /// # Panics
    ///
    /// Without `a1` (`failed_dimension_points`, 0x38fd90, of a circle end, which moves the two geometries to their
    /// start positions), and for the results 0 and 2 of `DCM2_get_improved_dimension_points` (its `find_help_points`
    /// loops): task B.3. Also for the panics of the corrections and of the dimension points.
    fn update_circle_curve_help_points(&mut self, d: Id<DNode>, end: usize, a1: bool, a2: f64) {
        use crate::model::kinds::GeometryKind;
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let data = self.d_nodes[d].data;
        let root = self.d_nodes[d].circle_roots[1];
        let (bg1, bg2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let globals = self.bond_globals();
        let tol = self.point_tolerances();
        let ellipse = matches!(if end == 0 { bg1.kind } else { bg2.kind }, GeometryKind::ELLIPSE);
        if !a1 {
            // The label 10 of `DCM2_dm_update_help_points`: a result 0 changes no help point.
            if let Some(help) = failed_curve_circle_dimension_points(&bg1, &bg2, &data, end, root, &globals, tol) {
                self.set_end_help_parameter(d, end, &help);
            }
            return;
        }
        let (result, help) = if ellipse {
            crate::construct::ellipse::point_ellipse_correct_dimension_points_at(
                &bg1,
                &bg2,
                &data,
                a2,
                &globals,
                Some((root, tol)),
            )
        } else {
            crate::measure::correct_points::curve_circle_correct_dimension_points(
                &bg1, &bg2, &data, end, root, a2, &globals, tol,
            )
        };
        if result != 0 {
            self.set_end_help_parameter(d, end, &help);
            return;
        }
        let (improved, help) = curve_circle_dimension_points(&bg1, &bg2, &data, end, root, &globals, tol);
        assert!(
            improved == 3,
            "the result {improved} of DCM2_get_improved_dimension_points (0x38ed50) of a curve and a circle in \
             DCM2_dm_update_help_points (0x395280) comes with task B.3"
        );
        self.set_end_help_parameter(d, end, &help);
    }

    /// Step 4 and step 5 of [`Self::update_help_data`] for a spline or an ellipse g1 with a help parameter at end 0 and
    /// a line g2 with no help object, an ellipse g1 and a point g2, or a line g1 with no help object and an ellipse g2
    /// with a help parameter at end 1. `end` is the end of the help parameter. O(k) in the iterations of the solve.
    ///
    /// - Without `a1`: `failed_dimension_points` (0x38fd90) is `DCM2_get_dimension_points` (0x38dea0) for two ends
    ///   with no radius. A result other than 0 writes the help parameter into end 0, and a result 0 changes nothing.
    /// - With `a1`: `DCM2_correct_dimension_points` with the target `a2`. A result other than 0 writes its help
    ///   parameter into end 0. A result 0 goes to `DCM2_get_improved_dimension_points` (0x38ed50), which is
    ///   `DCM2_get_dimension_points` for two ends with no radius, and its help parameter goes into end 0 (the label 6
    ///   of the decompiled text). The pgm frustum pointer test has no effect.
    ///
    /// The functions of the port are [`crate::construct::ellipse::point_ellipse_dimension_points`] and
    /// [`crate::construct::ellipse::point_ellipse_correct_dimension_points`] for an ellipse,
    /// [`crate::construct::spline_root::spline_line_dimension_points`] and
    /// [`crate::construct::spline_root::spline_line_correct_dimension_points`] for a spline at end 0, and
    /// [`crate::construct::spline_root::line_spline_dimension_points`] and
    /// [`crate::construct::spline_root::line_spline_correct_dimension_points`] for a line g1 and a spline, a conic, or
    /// a parametric curve g2 at end 1.
    ///
    /// # Panics
    ///
    /// For the panics of the four functions.
    fn update_curve_line_help_points(&mut self, d: Id<DNode>, end: usize, a1: bool, a2: f64) {
        use crate::construct::ellipse::{point_ellipse_correct_dimension_points, point_ellipse_dimension_points};
        use crate::construct::spline_root::{
            line_spline_correct_dimension_points, line_spline_dimension_points, spline_line_correct_dimension_points,
            spline_line_dimension_points,
        };
        use crate::model::kinds::GeometryKind;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let data = self.d_nodes[d].data;
        let globals = self.bond_globals();
        let help = {
            let (curve, other) = (self.bond_geometry(g1), self.bond_geometry(g2));
            let ellipse = curve.kind == GeometryKind::ELLIPSE || other.kind == GeometryKind::ELLIPSE;
            let points = || {
                if ellipse {
                    (
                        3,
                        point_ellipse_dimension_points(&curve, &other, &data, &globals.view, Some(&globals)).3,
                    )
                } else if end == 0 {
                    let (result, h1, _) = spline_line_dimension_points(&curve, &other, &data, &globals);
                    (result, h1)
                } else {
                    let (result, _, h2) = line_spline_dimension_points(&curve, &other, &data, &globals);
                    (result, h2)
                }
            };
            if a1 {
                let (result, help) = if ellipse {
                    point_ellipse_correct_dimension_points(&curve, &other, &data, a2, &globals)
                } else if end == 0 {
                    spline_line_correct_dimension_points(&curve, &other, &data, a2, &globals)
                } else {
                    line_spline_correct_dimension_points(&curve, &other, &data, a2, &globals)
                };
                Some(if result == 0 { points().1 } else { help })
            } else {
                let (result, help) = points();
                (result != 0).then_some(help)
            }
        };
        if let Some(help) = help {
            self.set_end_help_parameter(d, end, &help);
        }
    }

    /// Step 4 and step 5 of [`Self::update_help_data`] for two curves of
    /// [`crate::construct::curve_pair::is_help_parameter_curve`] (an ellipse, an offset of an ellipse, a spline, a
    /// conic, or a parametric curve of the application). `available` gives the ends with a help point. O(k) in the
    /// iterations of the turning point.
    ///
    /// - Without `a1`: `failed_dimension_points` (0x38fd90) is `DCM2_get_dimension_points` (0x38dea0) for two ends
    ///   with no radius ([`crate::construct::curve_pair::curves_dimension_points`]). A result other than 0 writes the
    ///   two help parameters, and a result 0 changes nothing (the label 10).
    /// - With `a1`: `DCM2_correct_dimension_points` with the target `a2`
    ///   ([`crate::construct::curve_pair::curves_correct_dimension_points_with_help`]). A result other than 0 writes
    ///   the help points of the caller: the help parameters of the correction, or new help parameters if the
    ///   correction writes none. A result 0 goes to `DCM2_get_improved_dimension_points` (0x38ed50), which is
    ///   `DCM2_get_dimension_points` for two ends with no radius. Its help parameters go into the ends with no test of
    ///   its result (the label 6). The pgm frustum pointer test has no effect.
    ///
    /// The label 6 writes end 0 first, then end 1, each only if its help point is available.
    ///
    /// # Panics
    ///
    /// For the panics of the two functions of the curve pair, and of [`Self::set_end_help_parameter`].
    fn update_curve_pair_help_points(&mut self, d: Id<DNode>, available: [bool; 2], a1: bool, a2: f64) {
        use crate::construct::curve_pair::{curves_correct_dimension_points_with_help, curves_dimension_points};
        use crate::model::help_parameter::HelpParameter;
        let [g1, g2] = self.d_nodes[d].bonds.map(|h| self.bonds[h].g_node);
        let data = self.d_nodes[d].data;
        let globals = self.bond_globals();
        let (bg1, bg2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let help = if a1 {
            let (result, help) =
                curves_correct_dimension_points_with_help(&bg1, &bg2, &data, a2, &globals, globals.linear);
            if result == 0 {
                let (_, h1, h2) = curves_dimension_points(&bg1, &bg2, &data, &globals);
                [h1, h2]
            } else {
                help.unwrap_or([HelpParameter::new(false); 2])
            }
        } else {
            let (result, h1, h2) = curves_dimension_points(&bg1, &bg2, &data, &globals);
            if result == 0 {
                return;
            }
            [h1, h2]
        };
        for (end, h) in help.iter().enumerate() {
            if available[end] {
                self.set_end_help_parameter(d, end, h);
            }
        }
    }

    /// The write of one end in `DCM2_dm_update_help_points` (0x395280, the decompiled lines 70 to 79):
    /// `DCM2_dimension_data::unlock_for_compute(end)` (0x386470) writes 0 into +32 of the help object, then
    /// `DCM2_dimension_data::set_help_point(g, h)` (0x3864e0) calls `DCM2_dim_end::set_help_point` (0x389850). Unless
    /// +28 or +32 is 1, slot 28 of the help parameter (`set_value(DCM2_help_point *)`, 0x61aac0) writes `set_value(t)`
    /// with t = `parameter(true)` of `help`, with no map into the limits. O(1).
    ///
    /// Measured with `gdb` in `x2_comsol_spline`: a locked end (+28 = 1) does not change, and an end with +28 = 0 gets
    /// the reset state 2.
    ///
    /// # Panics
    ///
    /// If the end `end` has no help parameter.
    fn set_end_help_parameter(&mut self, d: Id<DNode>, end: usize, help: &crate::model::help_parameter::HelpParameter) {
        let state = self.globals.apply_state;
        let Some(e) = self.d_nodes[d].data.parameters[end].as_mut() else {
            panic!("DCM2_dimension_data::set_help_point (0x3864e0) of an end with no help parameter")
        };
        e.help.dword_32 = 0;
        if e.help.dword_28 != 1 {
            e.help.set_value(state, help.parameter(state, true));
        }
    }

    /// `DCM2_g_node::ellipse_resolvable(alt, util)` (0x9096c0) of the ellipse g node `g`: the resolvable code of an
    /// ellipse in the tree of `resolvable` (0x90a110, decompiled line 289). O(r + b) in the radius bonds and the bonds.
    ///
    /// 1. The active radius bonds (+176): a MAJOR_RADIUS (10) and a MINOR_RADIUS (11) each count one constraint. A
    ///    second one of a type gives 0. No active bond (+168) gives 4.
    /// 2. The active bonds from the head, by the type of the d node: 0 and 7 (and 6 after its count) count one
    ///    position constraint, and `an_alias_parametric` of the partner. A third one goes to `locally_resolvable`. 1, 4,
    ///    and 5 count one constraint. 2 counts two (a second one gives 0). 44 and 45 count one, with the radius of the
    ///    same type. 73, 75, 76, 77, and 80 give 0. A DEPENDENCE (15) or a SIMPLE_DEPENDENCE (24) whose dependee is
    ///    `g` gives 0. Each other type counts nothing. A COINCIDENT (6) with bit 0 of +296 gives 4 if it is the only
    ///    constraint.
    /// 3. A PARAMETER_VALUE (46) goes to `locally_resolvable` if an earlier one has `g` as its first end and is not
    ///    an internal equal parameter value. Else, with `g` as its first end, it counts in v80, an internal equal
    ///    parameter value also counts in v47, and v88 gets the geometry type of its second end. With `g` as its
    ///    second end, it counts in v79. A PARAMETER_VALUE that is not an internal equal dimension counts one
    ///    constraint.
    /// 4. After each bond: more than 5 constraints, two of the types 1, 4, and 5, two of a radius, or two internal
    ///    equal parameter values (v47) give 0.
    /// 5. The end: the tests of the decompiled lines 239 to 294 give 4, 3, 0, or `locally_resolvable`. LABEL_92 gives
    ///    4 if v80 is 0, or if v80 is 1 and v88 is not a line (type 1).
    ///
    /// `locally_resolvable(alt, 0)` (0x9095e0) of an ellipse is `locally_numerical_resolvable(0)` (0x909090). Measured
    /// with `gdb` in the generated CAD model of seed 12854: `star_set_resolvable`, `partial_star_resolvable`, and
    /// `rigid_dist_rearrangement_resolvable` give 0, and `locally_numerical_resolvable` gives 23.
    ///
    /// # Panics
    ///
    /// For the d node types 40, 42, 64, and 71, for two position constraints with all the partners of
    /// the line test (`line_through_points`, task B.3), and for the panics of `locally_numerical_resolvable`.
    #[must_use]
    pub(crate) fn ellipse_resolvable(&self, g: Id<GNode>) -> i32 {
        // `locally_resolvable(alt, 0)` (0x9095e0) of an ellipse: `star_set_resolvable`, `partial_star_resolvable`,
        // slot 262 (`equal_distance_chain_resolvable`, 0x471750), and `rigid_dist_rearrangement_resolvable` give 0 for
        // the type 3, and the code 13 test needs the types 1, 2, or 12. Then `locally_numerical_resolvable(0)`, and
        // `arc_height_resolvable` and `min_dist_ineq_resolvable` give 0 for the type 3.
        let locally = |s: &Self| s.locally_numerical_resolvable(g, 0);
        let node = &self.g_nodes[g];
        // v7 and v8: one MAJOR_RADIUS and one MINOR_RADIUS. v6: the constraint count.
        let (mut major, mut minor, mut n) = (0, 0, 0);
        if let Some(list) = node.radius_bonds {
            let mut h = self.radius_bond_lists[list].head();
            let mut i = 0;
            while i < node.radius_bond_counts.0[0] {
                let Some(cur) = h else { break };
                match self.r_nodes[self.radius_bonds[cur].r_node].kind.0 {
                    10 if major == 1 => return 0,
                    10 => (n, major) = (n + 1, 1),
                    11 if minor == 1 => return 0,
                    11 => (n, minor) = (n + 1, 1),
                    _ => {}
                }
                h = self.radius_bonds[cur].links.next();
                i += 1;
            }
        }
        let count = node.bond_counts.0[0];
        if count <= 0 {
            return 4;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, node.bonds);
        // The names of the decompiled text: v13 (types 1, 4, 5), v18 (44), v16 (45), v49 (2), v50 (6), v48 (0, 6,
        // 7), v86 (a parametric partner), and the partners v82 (2), v83 (4, 5), v84 and v81 (6). For the type 46:
        // v80 (g is the first end), v79 (g is the second end), v47 (an internal equal parameter value with g as the
        // first end), and v88 (the geometry type of the second end of the last type 46 with g as the first end).
        let (mut v13, mut v18, mut v16, mut v49, mut v50, mut v48) = (0, 0, 0, 0, 0, 0);
        let (mut v79, mut v80, mut v47, mut v88) = (0, 0, 0, 23);
        let mut v86 = false;
        let (mut v81, mut v82, mut v83, mut v84) = (None, None, None, None);
        for &h in bonds.iter().take(usize::try_from(count).unwrap_or(0)) {
            let d = self.bonds[h].d_node;
            let partner = self.partner(h);
            let kind = self.d_nodes[d].kind.0;
            let mut position = false;
            match kind {
                1 => (v13, n) = (v13 + 1, n + 1),
                2 => {
                    if v49 != 0 {
                        return 0;
                    }
                    (v82, n, v49) = (Some(partner), n + 2, 2);
                }
                4 | 5 => (v83, v13, n) = (Some(partner), v13 + 1, n + 1),
                6 => {
                    v50 += 1;
                    match v50 {
                        1 => v84 = Some(partner),
                        2 => v81 = Some(partner),
                        _ => {}
                    }
                    if self.d_nodes[d].flags & 1 != 0 {
                        return 4 * i32::from(n == 0 && count == 1);
                    }
                    position = true;
                }
                0 | 7 => position = true,
                44 if major == 1 => return 0,
                44 => (v18, n) = (v18 + 1, n + 1),
                45 if minor == 1 => return 0,
                45 => (v16, n) = (v16 + 1, n + 1),
                73 | 75 | 76 | 77 | 80 => return 0,
                // The case 0x2E: v22 is v47 ^ 1 & (v80 > 0), and the test of LABEL_13 keeps v47 at 0 or 1.
                46 if v47 == 0 && v80 > 0 => return locally(self),
                46 => {
                    let node = &self.d_nodes[d];
                    if self.bonds[node.bonds[0]].g_node == g {
                        // `an_internal_equal_parameter_value` (0x40caa0): the handler +288 of a type 46.
                        v47 += i32::from(node.equal.is_some());
                        v80 += 1;
                        v88 = self.geometry(self.bonds[node.bonds[1]].g_node).kind.0;
                    } else {
                        v79 += 1;
                    }
                    if !self.an_internal_equal_dimension(d) {
                        n += 1;
                    }
                }
                // The cases 0xF and 0x18: v22 is set if g is the dependee (the g node of the second bond).
                15 | 24 if self.d_dependee(d) == Some(g) => return 0,
                15 | 24 => {}
                40 | 42 | 64 | 71 => {
                    panic!("the d node type {kind} in DCM2_g_node::ellipse_resolvable (0x9096c0) comes with task B.3")
                }
                _ => {}
            }
            if position {
                if v48 > 1 {
                    return locally(self);
                }
                n += 1;
                v48 += 1;
                v86 = self.an_alias_parametric(partner);
            }
            if n > 5 || v13 > 1 || v18 + major > 1 || v16 + minor > 1 || v47 > 1 {
                return 0;
            }
        }
        let (v14, v15, v23, v24) = (major, minor, v18 + major, v16 + minor);
        // LABEL_92: no type 46 with g as the first end, or one whose second end is not a line, gives 4.
        let label_92 = |s: &Self| {
            if v80 == 0 || (v80 == 1 && v88 != 1) {
                4
            } else {
                locally(s)
            }
        };
        match v48 {
            2 => {
                if n != 5 || v83.is_none() || v81.is_none() || v84.is_none() || v82.is_none() {
                    return locally(self);
                }
                panic!(
                    "DCM2_g_node::line_through_points in DCM2_g_node::ellipse_resolvable (0x9096c0) comes with task B.3"
                )
            }
            1 if v49 == 0 => {
                if v13 + v15 + v16 + v23 == n - 1 {
                    4
                } else if v16 | v18 | v15 | v14 != 0 {
                    locally(self)
                } else if v13 == 0 {
                    if v79 + v80 > 1 { locally(self) } else { 4 }
                } else {
                    label_92(self)
                }
            }
            1 => {
                if v86 || (v16 | v18 | v14 | v15 | (v80 + v79)) != 0 {
                    locally(self)
                } else if v13 != 0 {
                    label_92(self)
                } else {
                    4
                }
            }
            _ => {
                if v15 + v16 + v14 + v18 + v49 + v13 != n {
                    if v79 + v80 != 0 {
                        return 0;
                    }
                    if v18 > 1 || v16 > 1 {
                        return if v49 != 0 && v23 != 1 && v13 == 0 && v24 == 0 {
                            0
                        } else {
                            3
                        };
                    }
                }
                4
            }
        }
    }

    /// `DCM2_imply_ellipse_cardinal_points(system)` (0x455580) of the partition `p`, at the decompiled line 587 of
    /// `prune_overconstrained` (0x644410). O(c·b) in the classes of the ellipses and their bond items.
    ///
    /// The original acts only with the type classes ([`Self::use_type_classes`]) and if [`Self::use_t_nodes`] is
    /// `true`. Then, for each class E of the types table of the ellipses (the index 4, the mask 519) of the active tt,
    /// from the head, that is not empty and not contradicted (the state 5):
    ///
    /// 1. D is the direction class of the first member of E (`DCM2_type_class::type_class(1)`, 0xb33f30), and R its
    ///    perpendicular class (slot 30). D or R must have more than one member.
    /// 2. Each bond item of E from the head that is active (+52 is 0) and whose d node is a TANGENT (7): the class L
    ///    of its partner item (+80) must be a line class (the mask 1025) that is not contradicted, and the direction
    ///    class of L must be D or R. The bond of the item must have a t node (+80) whose class is not contradicted and
    ///    has a state other than 2, 3, and 4.
    /// 3. Then a new `DCM2_t_node` at a cardinal point of the ellipse (0 or π for R, π/2 or 3π/2 for D, with
    ///    `DCM2_map_into_range` of the value of the t node), its `initialise_internal`, and `make_equal_to` of the t
    ///    value g node of the t node of the bond (`verify_t_value_g_node`, 0xb04590). The result is `true`, and the
    ///    prune starts again.
    ///
    /// Else the result is `false`, and the prune continues with `DCM2_prune_reflexive`. The port has no t value g
    /// node, thus it stops at step 3.
    ///
    /// The four ellipse scenarios (`b3_` and `e2_`) give `false` (measured with `gdb`): option 10510 is 1, but the
    /// byte +16 and the t node counts are 0.
    ///
    /// # Panics
    ///
    /// At step 3 (the t value g nodes, task C.1ml). Also for an ellipse class with no direction class, and for a t
    /// node of step 2 with no class: the original reads a null class there.
    pub(crate) fn imply_ellipse_cardinal_points(&self, p: Id<Partition>) {
        use super::type_classes::{FcState, GComp, TypeClass};
        if !self.use_type_classes() || !self.use_t_nodes(p) {
            return;
        }
        let tt = self.active_tt(p);
        let tc = &self.type_classes;
        let Some(tables) = tc.tables.get(&(p, tt)) else {
            return;
        };
        let index = GComp::ELLIPSE.index().expect("the ellipses have a types table");
        // `DCM2_type_class::type_class(comp)` (0xb33f30): the class of the first member for a sub component.
        let sub = |c: Id<TypeClass>, comp: GComp| {
            let class = tc.class(c);
            let &first = class.members.first()?;
            if !class.kind().has_sub_component(comp) {
                return None;
            }
            tc.type_class_unchecked(first, comp, class.tt)
        };
        let many = |c: Id<TypeClass>| tc.class(c).members.len() > 1;
        for &e in &tables.classes[index] {
            let class = tc.class(e);
            if class.members.is_empty() || class.includes_contradiction() {
                continue;
            }
            let dir = sub(e, GComp::DIRECTION).expect("an ellipse class has a direction class");
            let perpendicular = tc.class(dir).perpendicular;
            if !many(dir) && !perpendicular.is_some_and(many) {
                continue;
            }
            for &i in &class.items {
                let Some(item) = tc.item(i) else {
                    continue;
                };
                if item.passive || self.d_nodes[self.bonds[item.bond].d_node].kind.0 != 7 {
                    continue;
                }
                let Some(line) = item.partner.and_then(|x| tc.item(x)).map(|x| x.class) else {
                    continue;
                };
                if tc.class(line).kind() != GComp::LINE || tc.class(line).includes_contradiction() {
                    continue;
                }
                let line_dir = sub(line, GComp::DIRECTION);
                if line_dir != Some(dir) && line_dir != perpendicular {
                    continue;
                }
                let Some(t) = self.bonds[item.bond].t_node else {
                    continue;
                };
                let t_class = tc.class(
                    self.own_type_class(t)
                        .expect("a t node of a class item has a type class"),
                );
                if t_class.includes_contradiction()
                    || matches!(t_class.state, FcState::Defined | FcState::Fixed | FcState::Frozen)
                {
                    continue;
                }
                super::t_nodes::t_node_stop(
                    "the t node at a cardinal point and its t value g node (verify_t_value_g_node, 0xb04590) of \
                     DCM2_imply_ellipse_cardinal_points",
                    0x45_5580,
                );
            }
        }
    }
}

/// The four reads of an ellipse in the apply-transforms state of the system: slot 55 (`ellipse_centre(true)`), slot
/// 56 (`ellipse_direction(true, true)`), slot 57 (`ellipse_major_radius(true)`), and slot 58
/// (`ellipse_minor_radius(true)`), in this order.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct EllipseReads {
    /// The centre (slot 55)
    pub centre: Vec2,
    /// The normalised direction (slot 56)
    pub direction: Vec2,
    /// The major radius (slot 57)
    pub major_radius: f64,
    /// The minor radius (slot 58)
    pub minor_radius: f64,
}

/// The under-defined bits of an ellipse: the case 3 of `DCM2_underdef_g_status_calc::calculate()` (0xb60640) with the
/// byte a5 (+60) clear. `jiggled` holds the reads in the state of the jiggled compute, and `solved` the reads in the
/// state of the solve. O(1).
///
/// The bits: 16 if `|c′ − c| > d`, plus 8 if `|u′ × u| > a`, plus 2 if `|a′ − a| > d` (the major radius), plus 4 if
/// `|b′ − b| > d` (the minor radius). The compares are `comisd` with `setnbe` (the centre), `jbe` over the add (the
/// direction, 0xb61421), and `cmova` (the radii), thus a NaN gives no bit. With a5, the bit 8 also comes from
/// `u′·u < 0`, but a solve gives a5 = `false`.
#[must_use]
pub fn ellipse_underdefined_bits(jiggled: EllipseReads, solved: EllipseReads, d: f64, a: f64) -> i32 {
    let mut bits = if (jiggled.centre - solved.centre).length() > d {
        16
    } else {
        0
    };
    if jiggled.direction.cross(solved.direction).abs() > a {
        bits += 8;
    }
    if (jiggled.major_radius - solved.major_radius).abs() > d {
        bits += 2;
    }
    if (jiggled.minor_radius - solved.minor_radius).abs() > d {
        bits += 4;
    }
    bits
}

impl<F: Application> System<F> {
    /// Read an ellipse g node in the apply-transforms state of the system ([`EllipseReads`]): the reads of
    /// `DCM2_underdef_g_status_calc::calculate` (0xb60640, case 3). An ellipse has a cache, thus no read sends a
    /// callback. O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse, and for a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub(crate) fn ellipse_reads(&self, g: Id<GNode>) -> EllipseReads {
        let geometry = self.bond_geometry(g);
        let ctx = self.bond_globals().view;
        EllipseReads {
            centre: geometry.ellipse_centre(&ctx, true),
            direction: geometry.ellipse_direction(&ctx, true, true),
            major_radius: geometry.ellipse_major_radius(&ctx, true),
            minor_radius: geometry.ellipse_minor_radius(&ctx, true),
        }
    }

    /// The major radius of the ellipse g node `g`: slot 57, `DCM2_ellipse::ellipse_major_radius(transformed)`
    /// (0x43ef80). O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse, and for a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub(crate) fn ellipse_major_radius(&self, g: Id<GNode>, transformed: bool) -> f64 {
        let ctx = self.bond_globals().view;
        self.bond_geometry(g).ellipse_major_radius(&ctx, transformed)
    }

    /// The minor radius of the ellipse g node `g`: slot 58, `DCM2_ellipse::ellipse_minor_radius(transformed)`
    /// (0x43f0a0). O(1).
    ///
    /// # Panics
    ///
    /// If the geometry is not an ellipse, and for a scale of a kind other than 0 (task B.3).
    #[must_use]
    pub(crate) fn ellipse_minor_radius(&self, g: Id<GNode>, transformed: bool) -> f64 {
        let ctx = self.bond_globals().view;
        self.bond_geometry(g).ellipse_minor_radius(&ctx, transformed)
    }

    /// The radii of the ellipse g node `g` in `DCM2_gm_apply_transform` (0x5c1e40, decompiled lines 62 to 80), with
    /// `t` the transform of the apply-transforms state. O(1).
    ///
    /// 1. If offset 1 of `t` is not zero to the linear accuracy (g2 globals +88): the callback `set_major_radius`
    ///    with slot 57 (`ellipse_major_radius(true)`), from `DCM2_frustum_wrapper::set_major_radius` (0x55d020).
    /// 2. Then, if offset 2 is not zero to the same tolerance: the callback `set_minor_radius` with slot 58, from
    ///    `DCM2_frustum_wrapper::set_minor_radius` (0x55d0f0).
    ///
    /// The type bit of an ellipse (0x8) has no bit of 0x404, thus no `set_radius`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::ellipse_major_radius`].
    pub(crate) fn output_ellipse_radii(&self, g: Id<GNode>, t: &Transform2d) {
        let tol_l = self.globals.linear_accuracy;
        let app = self.geometry(g).app;
        if !t.am_i_zero_offset_1(tol_l) {
            self.app.set_major_radius(app, self.ellipse_major_radius(g, true));
        }
        if !t.am_i_zero_offset_2(tol_l) {
            self.app.set_minor_radius(app, self.ellipse_minor_radius(g, true));
        }
    }

    /// The case 3 of `DCM2_gm_jiggle` (0x5c25c0, the instructions 0x5c2690 thru 0x5c27db): the two offsets of the
    /// jiggle of the ellipse g node `g`, after the transform. O(1).
    ///
    /// 1. With a = slot 57 (`ellipse_major_radius(true)`): `then_offset_1((a + o1) − a)`. The second read of a comes
    ///    after the add.
    /// 2. Then, with b = slot 58 (`ellipse_minor_radius(true)`): `then_offset_2((b + o2) − b)`. The offset 1 of step
    ///    1 has no effect on b.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::ellipse_major_radius`], and for a slot with a scale of a kind other than 0 (task
    /// B.5).
    pub(crate) fn jiggle_ellipse_offsets(&mut self, g: Id<GNode>, offset_1: f64, offset_2: f64) {
        let sum = self.ellipse_major_radius(g, true) + offset_1;
        let delta = sum - self.ellipse_major_radius(g, true);
        self.then_offset_1(g, delta);
        let sum = self.ellipse_minor_radius(g, true) + offset_2;
        let delta = sum - self.ellipse_minor_radius(g, true);
        self.then_offset_2(g, delta);
    }

    /// `DCM2_g_node::apply_ellipse_internals()` (0x8fd1a0), which `apply_internal` (slot 188, 0x8fd530) calls for an
    /// ellipse g node `g`. O(1): an ellipse has a maximum of two active radius bonds.
    ///
    /// 1. No radius bond list (+176), or an active count (+16 of the list) of 0 or less, gives 2. A count more than 2
    ///    gives 0.
    /// 2. For each active radius bond from the head: slot 158 of the r node (`effective_value`,
    ///    [`Self::r_effective_type_value`]) gives the type and the value v. A renormalise r node of a split ellipse
    ///    (0x93f750) gives the measured radius of the ellipse of the defining r node of its radius freedom: thus the
    ///    parent ellipse gets the radii of a solved split child. If L > |v| (`comisd` with `jbe`, thus a NaN passes),
    ///    the r node gets the status 8 as in `invalid_radius`. Then the result becomes the worse of the result and slot
    ///    96 (`value_t_status`): 2 for an r node with no variable (0xb856d0), and the t status of the radius freedom
    ///    for a renormalise r node (0x93ef60).
    /// 3. Two radii of the same type give 0.
    /// 4. For each active radius bond from the head, with an r node status that is not 6 thru 9
    ///    (`DCM2_not_consistent`, 0x7310c0): a MAJOR_RADIUS (10) gives `then_offset_1(v − a)` with a = slot 57
    ///    (`ellipse_major_radius(true)`). A MINOR_RADIUS (11) gives `then_offset_2(v − b)` with b = slot 58.
    ///
    /// # Panics
    ///
    /// For the rigid set test of a value that L > |v| (task G.7, refer to `invalid_radius`), and for the panics of
    /// [`Self::ellipse_major_radius`].
    pub(crate) fn apply_ellipse_internals(&mut self, g: Id<GNode>) -> TStatus {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return TStatus::Exact;
        };
        let count = node.radius_bond_counts.0[0];
        if count > 2 {
            return TStatus::Failed;
        }
        let rs: Vec<Id<RNode>> = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(usize::try_from(count).unwrap_or(0))
            .map(|h| self.radius_bonds[h].r_node)
            .collect();
        if rs.is_empty() {
            return TStatus::Exact;
        }
        let linear = self.globals.resolutions.linear;
        let mut values = Vec::with_capacity(rs.len());
        let mut result = TStatus::Exact;
        for &r in &rs {
            let (kind, v) = self.r_effective_type_value(r);
            if !jbe(linear, v.abs()) {
                let _ = self.invalid_radius(g, r);
            }
            values.push((kind.0, v));
            // Slot 96 (`value_t_status`): 2 for an r node with no variable, the t status of the radius freedom for a
            // renormalise r node (0x93ef60).
            result = result.worse(self.renormalise_value_t_status(r).unwrap_or(TStatus::Exact));
        }
        if let [(k1, _), (k2, _)] = values[..]
            && k1 == k2
        {
            return TStatus::Failed;
        }
        let k = status_slot(self.globals.apply_state.0);
        for (&r, &(kind, v)) in rs.iter().zip(&values) {
            if (6..=9).contains(&self.r_nodes[r].s_status[k]) {
                continue;
            }
            match kind {
                10 => {
                    let delta = v - self.ellipse_major_radius(g, true);
                    self.then_offset_1(g, delta);
                }
                11 => {
                    let delta = v - self.ellipse_minor_radius(g, true);
                    self.then_offset_2(g, delta);
                }
                _ => {}
            }
        }
        result
    }
}

/// Make a vector of a callback answer.
const fn vec(v: [f64; 2]) -> Vec2 {
    Vec2::new(v[0], v[1])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::kinds::GeometryKind;
    use crate::system::test_app::{Shape, TestApp};

    /// The key of option 1038100 (`FX2D_BEHAVIOUR`).
    const X2D_BEHAVIOUR: i32 = 1_038_100;
    /// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default).
    const EQUIVALENCE_PROCESSING: i32 = 10_510;

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([1.0, 0.5], [3.0, 4.0], 3.0, 1.5));
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn add_g_reads_the_four_values_of_an_ellipse_in_the_order_of_the_original() {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        assert_eq!(
            s.app.take_log(),
            [
                "g_identify(1)",
                "ellipse_center(1)",
                "ellipse_direction(1)",
                "ellipse_major_radius(1)",
                "ellipse_minor_radius(1)"
            ]
        );
        let g = s.geometry(e);
        assert_eq!(g.kind, GeometryKind::ELLIPSE);
        assert_eq!(
            g.cached,
            Some(GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(3.0, 4.0).normalised(),
                major_radius: 3.0,
                minor_radius: 1.5,
            })
        );
        assert_eq!(
            g.answers,
            Some(GeometryValue::Ellipse {
                centre: Vec2::new(1.0, 0.5),
                direction: Vec2::new(3.0, 4.0),
                major_radius: 3.0,
                minor_radius: 1.5,
            })
        );
    }

    #[test]
    fn each_cache_refresh_reads_the_ellipse_again() {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.app.take_log();
        s.update_g_cache(e, true, 0);
        assert_eq!(s.app.take_log().len(), 4);
    }

    /// The system with the ellipse 1 in one partition, and the id of that partition.
    fn system_with_partition() -> (System<TestApp>, Id<Partition>) {
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.partition_of(e);
        (s, p)
    }

    #[test]
    fn the_cardinal_points_do_nothing_with_no_t_node() {
        let (s, p) = system_with_partition();
        assert!(!s.use_t_nodes(p));
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn the_byte_of_the_t_nodes_alone_finds_no_t_star() {
        let (mut s, p) = system_with_partition();
        s.globals.backdoor.create_t_nodes = true;
        assert!(s.use_t_nodes(p));
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn the_cardinal_points_walk_no_class_with_no_types_tables() {
        let (mut s, p) = system_with_partition();
        s.partitions[p].global_data.t_nodes = 1;
        assert!(s.use_type_classes() && s.use_t_nodes(p));
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn the_cardinal_points_do_nothing_without_the_two_options() {
        let (mut s, p) = system_with_partition();
        s.partitions[p].global_data.t_nodes = 1;
        let _ = s.globals.options.set_key(EQUIVALENCE_PROCESSING, 0, || false);
        assert!(!s.use_type_classes());
        s.imply_ellipse_cardinal_points(p);
        let _ = s.globals.options.set_key(X2D_BEHAVIOUR, 1, || false);
        assert!(s.use_type_classes(), "option 1038100 alone lets the function act");
        s.imply_ellipse_cardinal_points(p);
    }

    #[test]
    fn the_under_defined_bits_of_an_ellipse_count_each_change() {
        let (s, p) = system_with_partition();
        let e = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[p].unknown)
            .into_iter()
            .next()
            .expect("the ellipse is in the unknown list");
        let x0 = s.ellipse_reads(e);
        assert_eq!(x0.centre, Vec2::new(1.0, 0.5));
        assert_eq!(x0.direction, Vec2::new(3.0, 4.0).normalised());
        assert_eq!((x0.major_radius, x0.minor_radius), (3.0, 1.5));
        assert_eq!(ellipse_underdefined_bits(x0, x0, 1.0e-10, 1.0e-10), 0);
        let moved = EllipseReads {
            centre: x0.centre + Vec2::new(1.0, 0.0),
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(moved, x0, 1.0e-10, 1.0e-10), 16);
        let turned = EllipseReads {
            direction: Vec2::new(0.0, 1.0),
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(turned, x0, 1.0e-10, 1.0e-10), 8);
        let resized = EllipseReads {
            major_radius: 4.0,
            minor_radius: 1.0,
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(resized, x0, 1.0e-10, 1.0e-10), 2 + 4);
        // A NaN gives no bit.
        let nan = EllipseReads {
            major_radius: f64::NAN,
            ..x0
        };
        assert_eq!(ellipse_underdefined_bits(nan, x0, 1.0e-10, 1.0e-10), 0);
    }

    /// The ellipse 1, the point 2 at (0, 3), and the DISTANCE 10 between them, with the help parameter 1.2 on the
    /// ellipse.
    fn system_with_distance() -> (System<TestApp>, Id<DNode>) {
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([0.0, 3.0]));
        s.app.dimensions.insert(10, (dcm_types::enums::DType::Distance, 1.0));
        s.app.help_parameters.borrow_mut().insert((10, 1), 1.2);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(10), p, e).expect("a distance");
        (s, d)
    }

    #[test]
    fn the_reset_of_the_d_node_resets_a_solved_help_parameter_and_reads_no_callback_in_the_state_4() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.app.take_log();
        let end = |s: &System<TestApp>| s.d_nodes[d].data.parameters[1].expect("an end");
        // A new help parameter (+72 = 3) does not change. The state 5 is in the mask 8496: no callback.
        s.globals.apply_state = ApplyState(5);
        let before = end(&s);
        s.reset_dimension_help_points(p, d, false);
        assert_eq!(end(&s), before);
        // A solved help parameter in the state 4: slot 1 becomes −slot 0, +72 becomes 0, and bit 0 of +36 clears.
        let e = s.d_nodes[d].data.parameters[1].as_mut().expect("an end");
        e.help.set_value(ApplyState(4), 1.25);
        e.help.undo_for_dynamic = false;
        e.mask |= 1;
        e.help.dword_32 = 1;
        let slot_0 = e.help.slots[0];
        s.globals.apply_state = ApplyState(4);
        s.reset_dimension_help_points(p, d, false);
        let after = end(&s);
        assert_eq!(after.help.slots[1].to_bits(), (-slot_0).to_bits());
        assert_eq!((after.help.reset_state, after.mask & 1, after.help.dword_32), (0, 0, 0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_reset_in_the_state_2_reads_the_parameter_of_the_application() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.app.take_log();
        s.globals.apply_state = ApplyState(2);
        s.reset_dimension_help_points(p, d, false);
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        // update_hp_cache(end, true): set_value of the mapped parameter 1.2 into slot 2.
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!((end.help.reset_state, end.help.slots[2]), (2, 1.2 - end.help.base));
        // With a1 = true, the update does not run.
        s.reset_dimension_help_points(p, d, true);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_reset_of_the_partition_resets_the_d_nodes_of_the_system_dimension_list() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        let p = s.partition_of(s.bonds[s.d_nodes[d].bonds[0]].g_node);
        let list = s.partitions[p].system_dimensions;
        crate::model::list::move_to_list(&mut s.d_nodes, &mut s.d_lists, d, Some(list), None);
        s.globals.apply_state = ApplyState(4);
        let e = s.d_nodes[d].data.parameters[1].as_mut().expect("an end");
        e.help.set_value(ApplyState(4), 1.25);
        e.help.undo_for_dynamic = false;
        let slot_0 = e.help.slots[0];
        let k = crate::system::edit::status_slot(4);
        s.d_nodes[d].s_status[k] = 3;
        s.reset_for_compute(p, false);
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!((end.help.slots[1], end.help.reset_state), (-slot_0, 0));
        assert_eq!(s.d_nodes[d].s_status[k], 11);
    }

    #[test]
    fn the_reset_of_a_locked_help_parameter_reads_the_parameter_again_and_sets_bit_0() {
        let (mut s, d) = system_with_distance();
        let p = s.main;
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").help.dword_28 = 1;
        s.app.take_log();
        s.reset_dimension_help_points(p, d, false);
        // `reset_end_help_points` returns for +28 = 1. `reset_locked_help` calls `update_hp_cache(end, false)` (the
        // PGM flag of the manager globals +371 is 0), which reads the parameter with `new_parameter`.
        assert_eq!(s.app.take_log(), ["ellipse_dimension_parameter(10, 1)"]);
        let end = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!(end.mask & 1, 1);
        assert_eq!(end.help.base.to_bits(), 1.2_f64.to_bits());
    }

    #[test]
    fn the_store_writes_the_help_parameters_of_the_bond_to_the_d_node() {
        let (mut s, d) = system_with_distance();
        let h = s.d_nodes[d].bonds[0];
        let mut dimension = s.load_into_bond(h, false).0.dimension;
        let data = dimension.as_mut().expect("dimension data");
        let end = data.parameters[1].as_mut().expect("an end");
        end.help.set_value(crate::model::view::ApplyState(2), 1.5);
        end.mask |= 1;
        let expected = data.parameters;
        let kind = data.kind;
        s.store_bond_help_parameters(h, dimension);
        assert_eq!(s.d_nodes[d].data.parameters, expected);
        // Only the help parameters change.
        assert_eq!(s.d_nodes[d].data.kind, kind);
        // A bond with no dimension data changes nothing.
        s.store_bond_help_parameters(h, None);
        assert_eq!(s.d_nodes[d].data.parameters, expected);
    }

    #[test]
    fn the_update_of_the_help_points_of_a_d_node_that_is_not_solved_writes_the_present_parameter() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        s.globals.apply_state = ApplyState(2);
        let p = s.partition_of(s.bonds[s.d_nodes[d].bonds[0]].g_node);
        let view = s.bond_globals().view;
        let help = crate::construct::ellipse::point_ellipse_help_parameter(&s.d_nodes[d].data, 1, &view);
        // Bit 0 of the mask: a solve wrote the parameter.
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").mask |= 1;
        let before = s.d_nodes[d].data.parameters[1].expect("an end");
        s.app.take_log();
        // The d node is not solved (its d status is not 11): `failed_dimension_points` of a point and an ellipse is
        // `DCM2_get_dimension_points`, and the ellipse end gets `parameter(true)` of a new help parameter.
        s.update_help_points(p);
        let after = s.d_nodes[d].data.parameters[1].expect("an end");
        let mut expected = before.help;
        expected.set_value(ApplyState(2), help.parameter(ApplyState(2), true));
        assert_eq!(after.help.slots.map(f64::to_bits), expected.slots.map(f64::to_bits));
        assert_eq!((after.help.reset_state, after.help.dword_32), (expected.reset_state, 0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_update_of_the_help_points_with_no_solved_parameter_projects_the_point_onto_the_ellipse() {
        use crate::model::view::ApplyState;
        let (mut s, d) = system_with_distance();
        s.globals.apply_state = ApplyState(2);
        let [h1, h2] = s.d_nodes[d].bonds;
        let (g1, g2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        let p = s.partition_of(g1);
        s.d_nodes[d].data.parameters[1].as_mut().expect("an end").mask &= !1;
        // `LABEL_42` of `DCM2_get_dimension_points`: the turning point of the point and the ellipse.
        s.update_help_points(p);
        let view = s.bond_globals().view;
        let t = s.d_nodes[d].data.parameters[1]
            .expect("an end")
            .help
            .parameter(ApplyState(2), true);
        let (point, ellipse) = (s.bond_geometry(g1), s.bond_geometry(g2));
        let e = ellipse.ellipse_evaluator(&view, t, true);
        // The projection: the tangent at t is perpendicular to the point minus P(t).
        let normal = (point.value(&view) - e.point).dot(e.first) / e.first.length();
        assert!(
            normal.abs() < 1e-9,
            "the tangent component {normal} of the projection is not zero"
        );
    }

    #[test]
    fn the_update_of_the_help_data_gives_the_bits_of_the_original() {
        use crate::model::view::ApplyState;
        // Measured with gdb at 0x395280 in b3_point_ellipse_distance (call 1): the state 4 and this help object. The
        // help object does not change, and the set_value of 0x61aac0 gets the base 0x3FF28EADA516302B of h2.
        let (mut s, d) = system_with_distance();
        s.globals.apply_state = ApplyState(4);
        let end = s.d_nodes[d].data.parameters[1].as_mut().expect("an end");
        end.help.base = f64::from_bits(0x3FF3_3333_3333_3333);
        end.help.slots = [
            f64::from_bits(0xBFA4_90B1_C3A0_6100),
            -0.0,
            f64::from_bits(0xBFA4_DDEB_ACF9_8560),
            0.0,
            0.0,
        ];
        (end.help.reset_state, end.status, end.mask) = (2, 2, 1);
        end.help.undo_for_dynamic = false;
        end.help.dword_32 = 1;
        let before = *end;
        let [h1, h2] = s.d_nodes[d].bonds;
        let (g1, g2) = (s.bond_geometry(s.bonds[h1].g_node), s.bond_geometry(s.bonds[h2].g_node));
        let view = s.bond_globals().view;
        let data = s.d_nodes[d].data;
        assert_eq!(
            crate::construct::ellipse::point_ellipse_help_parameter(&data, 1, &view)
                .base
                .to_bits(),
            0x3FF2_8EAD_A516_302B
        );
        let (_, w1, w2, _) = crate::construct::ellipse::point_ellipse_dimension_points(&g1, &g2, &data, &view, None);
        s.app.take_log();
        s.update_help_data(d, true, (w1 - w2).length());
        let after = s.d_nodes[d].data.parameters[1].expect("an end");
        assert_eq!(after.help.slots.map(f64::to_bits), before.help.slots.map(f64::to_bits));
        assert_eq!(after.help.base.to_bits(), before.help.base.to_bits());
        assert_eq!((after.help.reset_state, after.help.dword_32), (2, 0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_root_of_a_point_on_an_ellipse_clears_keep() {
        // root_from_one clears the flag before DCM2_r_p_pa (measured in b3_point_ellipse_distance: keep becomes 0).
        let (mut s, d) = system_with_distance();
        let p = s.bonds[s.d_nodes[d].bonds[0]].g_node;
        let mut keep = true;
        assert!(s.calculate_roots_keep(p, 0, Some(&mut keep)));
        assert!(!keep);
        // With no flag, the result is the same.
        assert!(s.calculate_roots(p, 0));
    }

    #[test]
    fn the_bond_of_an_ellipse_that_moves_gets_the_values_of_the_ellipse_case() {
        let (s, d) = system_with_distance();
        let h = s.d_nodes[d].bonds[1];
        assert_eq!(s.geometry(s.bonds[h].g_node).kind, GeometryKind::ELLIPSE);
        let (b, ok) = s.load_into_bond(h, true);
        assert!(!b.to_centre);
        assert_eq!(b.value_valid, ok);
        assert_eq!(b.effective_value.to_bits(), b.value.to_bits());
        assert_eq!(b.solved_value.to_bits(), s.solved_value(d).to_bits());
        // Without a value, only the byte to the centre changes.
        let (b, _) = s.load_into_bond(h, false);
        assert!(!b.to_centre);
    }

    #[test]
    fn the_ellipse_of_b3_ellipse_point_radii_is_resolvable_with_the_code_4() {
        // Measured with gdb at 0x90aa18: the result 4 in the two re_evaluate steps.
        use dcm_types::enums::DType;
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([3.5, 1.0]));
        s.app.dimensions.insert(10, (DType::Coincident, 0.0));
        s.app.dimensions.insert(11, (DType::MajorRadius, 4.0));
        s.app.dimensions.insert(12, (DType::MinorRadius, 2.5));
        s.app.dimensions.insert(13, (DType::MajorRadius, 4.5));
        s.app.help_parameters.borrow_mut().insert((10, 1), 0.5);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        // No bond gives 4.
        assert_eq!(s.ellipse_resolvable(e), 4);
        s.add_d(AppPtr::from_addr(10), p, e).expect("a coincident");
        s.add_r(AppPtr::from_addr(11), e).expect("a major radius");
        s.add_r(AppPtr::from_addr(12), e).expect("a minor radius");
        // The two radii and the coincident: 1 + 1 + 0 + 1 = 3 − 1, thus 4.
        assert_eq!(s.ellipse_resolvable(e), 4);
        // A second MAJOR_RADIUS gives 0.
        s.add_r(AppPtr::from_addr(13), e).expect("a major radius");
        assert_eq!(s.ellipse_resolvable(e), 0);
    }

    /// The ellipse 1, the point 2, and a PARAMETER_VALUE d node from the ellipse to the point (or from the point to
    /// the ellipse, with `reversed`). The d node is not an internal equal parameter value.
    fn system_with_parameter_value(reversed: bool) -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        use crate::model::ConstraintKind;
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([3.5, 1.0]));
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let list = s.partitions[s.partition_of(e)].system_dimensions;
        let (g1, g2) = if reversed { (p, e) } else { (e, p) };
        let d = s.construct_plain_d_node(g1, g2, ConstraintKind::PARAMETER_VALUE, list);
        s.activate(d);
        (s, e, p)
    }

    #[test]
    fn a_parameter_value_with_no_other_constraint_gives_0() {
        // v6 = 1 is not the sum 0 of the counts, and v80 (the ellipse first) or v79 (the ellipse second) is 1.
        for reversed in [false, true] {
            let (s, e, _) = system_with_parameter_value(reversed);
            assert_eq!(s.g_nodes[e].bond_counts.0[0], 1);
            assert_eq!(s.ellipse_resolvable(e), 0);
        }
    }

    #[test]
    fn a_second_parameter_value_from_the_ellipse_goes_to_the_local_subdiagram() {
        // The first PARAMETER_VALUE sets v80, and it is not an internal equal parameter value (v47 is 0). Thus the
        // second one goes to `locally_resolvable`.
        use crate::model::ConstraintKind;
        let (mut s, e, p) = system_with_parameter_value(false);
        let list = s.partitions[s.partition_of(e)].system_dimensions;
        let d = s.construct_plain_d_node(e, p, ConstraintKind::PARAMETER_VALUE, list);
        s.activate(d);
        assert_eq!(s.ellipse_resolvable(e), s.locally_numerical_resolvable(e, 0));
    }

    #[test]
    fn a_concentric_a_coincident_and_a_radius_give_the_code_of_the_local_subdiagram() {
        // The configuration of the generated CAD model of seed 12854 (measured with gdb): a free point concentric
        // with the ellipse, a fixed point on it, and a MAJOR_RADIUS. `locally_numerical_resolvable(0)` gives 23.
        use dcm_types::enums::DType;
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([1.0, 0.5]));
        s.app.shapes.insert(3, Shape::Point([4.0, 0.5]));
        s.app.dimensions.insert(10, (DType::Concentric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::MajorRadius, 3.0));
        s.app.help_parameters.borrow_mut().insert((11, 1), 0.5);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let centre = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let on = s.add_g(AppPtr::from_addr(3)).expect("a point");
        s.fix(on);
        s.add_d(AppPtr::from_addr(10), centre, e).expect("a concentric");
        s.add_d(AppPtr::from_addr(11), on, e).expect("a coincident");
        // Without a radius, the concentric and the coincident give 4.
        assert_eq!(s.ellipse_resolvable(e), 4);
        s.add_r(AppPtr::from_addr(12), e).expect("a major radius");
        assert_eq!(s.ellipse_resolvable(e), s.locally_numerical_resolvable(e, 0));
        assert_eq!(s.ellipse_resolvable(e), 23);
    }

    #[test]
    fn an_ellipse_is_centre_defined_if_each_active_bond_is_a_concentric() {
        // Measured with gdb in the generated CAD models of seed 6236 (one active CONCENTRIC gives `true` with and
        // without `one`) and seed 12854 (the active types [2, 6], [2, 4, 6], and [2, 4, 2, 6] give `false` with and
        // without `one`).
        use dcm_types::enums::DType;
        let mut s = system();
        s.app.shapes.insert(2, Shape::Point([1.0, 0.5]));
        s.app.shapes.insert(3, Shape::Point([4.0, 0.5]));
        s.app.shapes.insert(4, Shape::Point([1.0, 0.5]));
        s.app.dimensions.insert(10, (DType::Concentric, 0.0));
        s.app.dimensions.insert(11, (DType::Coincident, 0.0));
        s.app.dimensions.insert(12, (DType::Concentric, 0.0));
        s.app.help_parameters.borrow_mut().insert((11, 1), 0.5);
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let [centre, on, other] = [2, 3, 4].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a point"));
        // No active bond gives `true`.
        assert!(s.a_centre_defined_ellipse(e, false));
        s.add_d(AppPtr::from_addr(10), centre, e).expect("a concentric");
        assert!(s.a_centre_defined_ellipse(e, true) && s.a_centre_defined_ellipse(e, false));
        s.add_d(AppPtr::from_addr(12), other, e).expect("a concentric");
        assert!(s.a_centre_defined_ellipse(e, true) && s.a_centre_defined_ellipse(e, false));
        // A COINCIDENT makes the result `false`, also with `one`: the node has three active bonds.
        s.add_d(AppPtr::from_addr(11), on, e).expect("a coincident");
        assert!(!s.a_centre_defined_ellipse(e, true) && !s.a_centre_defined_ellipse(e, false));
    }

    #[test]
    fn the_jiggle_of_an_ellipse_adds_the_two_offsets_after_the_transform() {
        use crate::model::view::ApplyState;
        use crate::system::jiggle::{Jiggler, PerturbationGenerator};
        let mut s = system();
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.app.take_log();
        s.globals.apply_state = ApplyState(12);
        let mut j = Jiggler::new(10);
        assert!(s.jiggle_g_node(e, &mut j, 1.0, true));
        let (t, o1, o2) = PerturbationGenerator::new(&s.globals, 1.0, true).make_transform4(0.1);
        let slot = s.geometry(e).slots.slots[2];
        assert_eq!((slot.c, slot.s, slot.tx, slot.ty), (t.c, t.s, t.tx, t.ty));
        assert_eq!(slot.offset_1.to_bits(), ((3.0 + o1) - 3.0).to_bits());
        assert_eq!(slot.offset_2.to_bits(), ((1.5 + o2) - 1.5).to_bits());
        assert_ne!(slot.offset_1, slot.offset_2);
        // The reads in the state give the radii with the offsets. The state 0 gives the cached radii.
        assert_eq!(s.ellipse_major_radius(e, true), slot.offset_1 + 3.0);
        assert_eq!(s.ellipse_minor_radius(e, true), slot.offset_2 + 1.5);
        assert_eq!(s.ellipse_major_radius(e, false), 3.0);
        assert!(s.app.take_log().is_empty());
    }

    /// The system with the ellipse 1, a MAJOR_RADIUS 11 of `major`, and a MINOR_RADIUS 12 of 2.5, in the state 4.
    fn system_with_radii(major: f64) -> (System<TestApp>, Id<GNode>, [Id<RNode>; 2]) {
        use crate::model::view::ApplyState;
        use dcm_types::enums::DType;
        let mut s = system();
        s.app.dimensions.insert(11, (DType::MajorRadius, major));
        s.app.dimensions.insert(12, (DType::MinorRadius, 2.5));
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        let r1 = s.add_r(AppPtr::from_addr(11), e).expect("a major radius");
        let r2 = s.add_r(AppPtr::from_addr(12), e).expect("a minor radius");
        s.globals.apply_state = ApplyState(4);
        s.app.take_log();
        (s, e, [r1, r2])
    }

    #[test]
    fn the_internals_of_an_ellipse_take_the_values_of_its_radius_nodes() {
        let (mut s, e, _) = system_with_radii(4.0);
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        let slot = s.geometry(e).slots.slots[s.globals.apply_state.slot()];
        assert_eq!((slot.offset_1, slot.offset_2), (4.0 - 3.0, 2.5 - 1.5));
        assert_eq!(
            (s.ellipse_major_radius(e, true), s.ellipse_minor_radius(e, true)),
            (4.0, 2.5)
        );
        // A second call changes nothing: the reads include the offsets.
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        let again = s.geometry(e).slots.slots[s.globals.apply_state.slot()];
        assert_eq!((again.offset_1, again.offset_2), (1.0, 1.0));
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_internals_after_the_jiggle_give_the_bits_of_the_original() {
        // Measured with gdb in step 14 of b3_ellipse_point_radii (the radii 3 and 2): the jiggle of the state 5 gives
        // the deltas at 0x5c2733 and 0x5c27db. Then 0x8fd4cf and 0x8fd47f give the deltas of the minor radius, then
        // of the major radius.
        use crate::model::view::ApplyState;
        let mut s = system();
        s.app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        s.app.dimensions.insert(11, (dcm_types::enums::DType::MajorRadius, 4.0));
        s.app.dimensions.insert(12, (dcm_types::enums::DType::MinorRadius, 2.5));
        let e = s.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        s.add_r(AppPtr::from_addr(11), e).expect("a major radius");
        s.add_r(AppPtr::from_addr(12), e).expect("a minor radius");
        s.globals.apply_state = ApplyState(5);
        let k = s.globals.apply_state.slot();
        let (j1, j2) = (
            f64::from_bits(0x3F53_D013_405C_3000),
            f64::from_bits(0x3F50_12AD_FEE1_2000),
        );
        s.then_offset_1(e, j1);
        s.then_offset_2(e, j2);
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        let slot = s.geometry(e).slots.slots[k];
        let (d1, d2) = (
            f64::from_bits(0x3FEF_F617_F65F_D1E8),
            f64::from_bits(0x3FDF_EFED_5201_1EE0),
        );
        assert_eq!((4.0 - (j1 + 3.0)).to_bits(), d1.to_bits());
        assert_eq!((2.5 - (j2 + 2.0)).to_bits(), d2.to_bits());
        assert_eq!(
            (slot.offset_1.to_bits(), slot.offset_2.to_bits()),
            ((j1 + d1).to_bits(), (j2 + d2).to_bits())
        );
    }

    #[test]
    fn the_output_sends_each_radius_with_an_offset() {
        let (mut s, e, [r1, r2]) = system_with_radii(4.0);
        // No offset: no callback.
        let k = s.globals.apply_state.slot();
        let t = s.geometry(e).slots.slots[k];
        s.output_ellipse_radii(e, &t);
        assert!(s.app.take_log().is_empty());
        // The two radius nodes are not satisfied before the internals, and satisfied after them.
        assert!(!s.r_node_satisfied(r1) && !s.r_node_satisfied(r2));
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        assert!(s.r_node_satisfied(r1) && s.r_node_satisfied(r2));
        let t = s.geometry(e).slots.slots[k];
        s.output_ellipse_radii(e, &t);
        assert_eq!(s.app.take_log(), ["set_major_radius(1, 4)", "set_minor_radius(1, 2.5)"]);
        // Only offset 2: only the minor radius.
        s.geometry_mut(e).slots.slots[k].offset_1 = 0.0;
        let t = s.geometry(e).slots.slots[k];
        s.output_ellipse_radii(e, &t);
        assert_eq!(s.app.take_log(), ["set_minor_radius(1, 2.5)"]);
    }

    #[test]
    fn a_radius_node_that_is_not_consistent_does_not_move_the_ellipse() {
        let (mut s, e, [r1, _]) = system_with_radii(4.0);
        let k = status_slot(s.globals.apply_state.0);
        s.r_nodes[r1].s_status[k] = 7;
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        let slot = s.geometry(e).slots.slots[s.globals.apply_state.slot()];
        assert_eq!((slot.offset_1, slot.offset_2), (0.0, 1.0));
    }

    #[test]
    fn a_zero_radius_gives_the_status_8_and_two_radii_of_one_type_fail() {
        let (mut s, e, [r1, r2]) = system_with_radii(0.0);
        // The state 2 is in CSWTCH.180, thus the status 8 with no rigid set test.
        s.globals.apply_state = crate::model::view::ApplyState(2);
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Exact);
        let k = status_slot(2);
        assert_eq!(s.r_nodes[r1].s_status[k], 8);
        let slot = s.geometry(e).slots.slots[s.globals.apply_state.slot()];
        assert_eq!((slot.offset_1, slot.offset_2), (0.0, 1.0));
        // Two radii of the same type give 0.
        s.r_nodes[r2].data.kind = s.r_nodes[r1].data.kind;
        assert_eq!(s.apply_ellipse_internals(e), TStatus::Failed);
        // No radius node gives 2.
        let mut plain = system();
        let g = plain.add_g(AppPtr::from_addr(1)).expect("an ellipse");
        assert_eq!(plain.apply_ellipse_internals(g), TStatus::Exact);
    }

    #[test]
    fn the_start_value_is_the_value_of_the_constructor() {
        assert_eq!(
            crate::system::nodes::Geometry::new(GeometryKind::ELLIPSE, AppPtr::from_addr(1), false).cached,
            Some(START_VALUE)
        );
    }
}
