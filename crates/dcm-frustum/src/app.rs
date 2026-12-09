//! The Rust form of the callbacks that a first solve needs.
//!
//! A first solve is a model with points, lines, circles, and one distance. The traits of this
//! module hold the callbacks of that solve, the resolution queries of a dimension refresh, the
//! status callbacks, and the control callbacks. The other groups of [`crate::groups::Group`] have
//! no trait yet: each one gets its trait with the task that ports its callers.
//!
//! Rules of the traits:
//!
//! - A method has a body only if the default function of the original library is a constant
//!   or has no effect. The documentation of the method gives the address of that function.
//! - An output pointer of the C callback becomes the return value of the method.
//! - The receiver is `&self`. The library can call the callbacks from tasks of
//!   `run_multiple_tasks` (refer to [`Control::run_multiple_tasks`]). Thus an application keeps
//!   its changed state behind a lock.
//!
//! The library does not read the C result of 62 callbacks (measured on Linux and Windows:
//! no read of `eax`, `rax`, or `xmm0` after the call). These methods return `()`.

use core::ffi::CStr;

pub use dcm_types::AppPtr;
use dcm_types::enums::{
    DNodeStatus, DType, DebugMessageType, FOutcome, GNodeStatus, GType, NodeType, SatisfiedStatus, TaskOutcome,
};
use dcm_types::ffi;
use dcm_types::handles::{AnyNode, VNode};

/// The answer of `DCM_directed_distance`.
///
/// The library gives the callback the direction (0, 0) and the line pointer null
/// (`DCM2_dimension_data::update_cached_dir_dist_data`, 0x385520). Thus a callback that writes
/// nothing gives these two values.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DirectedDistance {
    /// The `DCM_directed_type`, as a raw C value. The library reads values that the C enum does not
    /// name: a value of 0 or less deletes the record, and a value more than 3 keeps the old record.
    pub kind: ffi::DCM_directed_type,
    /// The direction. The library keeps it only for type 1.
    pub direction: [f64; 2],
    /// The application pointer of the line. The library keeps it only for the types 2 and 3.
    pub line: AppPtr,
}

impl DirectedDistance {
    /// The answer of the default function `default_directed_distance` (0x540ef0): the type 0
    /// (`DCM_NOT_DIRECTED`), and the two outputs not written.
    pub const NOT_DIRECTED: Self = Self {
        kind: ffi::DCM_directed_type(0),
        direction: [0.0, 0.0],
        line: AppPtr::NULL,
    };
}

/// The answer of `DCM_conic_update`: the fields of the `DCM_conic_data` that the application gives with
/// `DCM_update_conic` in the callback. The library accepts only the bits of the mask of the callback.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ConicUpdateAnswer {
    /// The `DCM_conic_data_mask` of the given fields
    pub mask: u32,
    /// The Bezier rho (the bit `DCM_CONIC_BEZIER_RHO`)
    pub rho: f64,
}

/// The library reads one geometry: group [`crate::groups::Group::GeometryRead`].
///
/// The original has no default for these callbacks. If a field is null, the method of
/// `DCM2_application_frustum` sends "unregistered frustum function" to
/// `integration_debug_message` and then calls the null field.
pub trait GeometryRead {
    /// Return the type of a geometry. Field `g_identify`, method 0x541330.
    /// `DCM2_idimension_system::add_g` calls it through `DCM2_frustum_geometry_type` (0x5b3810).
    fn g_identify(&self, g: AppPtr) -> GType;

    /// Return the position of a point. Field `point_point`, method 0x5414a0.
    /// The journal writes the two output values with `vector2` after the call.
    fn point_point(&self, g: AppPtr) -> [f64; 2];

    /// Return a point on a line. Field `line_point`, method 0x541610.
    fn line_point(&self, g: AppPtr) -> [f64; 2];

    /// Return the direction of a line. Field `line_direction`, method 0x541780.
    fn line_direction(&self, g: AppPtr) -> [f64; 2];

    /// Return the centre of a circle. Field `circle_center`, method 0x5418f0.
    fn circle_center(&self, g: AppPtr) -> [f64; 2];

    /// Return the radius of a circle. Field `circle_radius`, method 0x541a60.
    /// The library reads the result from `xmm0`.
    fn circle_radius(&self, g: AppPtr) -> f64;
}

/// The library reads one dimension: group [`crate::groups::Group::DimensionRead`].
pub trait DimensionRead {
    /// Return the type of a dimension. Field `dimension_type`, method 0x542bb0.
    /// `add_d` and `add_r` call it through `DCM2_frustum_dimension_type` (0x383700).
    fn dimension_type(&self, d: AppPtr) -> DType;

    /// Return the value of a dimension. Field `dimension_value`, method 0x542eb0.
    /// `DCM2_dimension_data::value` calls it through the wrapper 0x55e390.
    fn dimension_value(&self, d: AppPtr) -> f64;

    /// Return the help point of a dimension on a geometry, or `None` for `DCM_FALSE`.
    /// Field `dimension_point`, method 0x5434b0. The original has no default.
    ///
    /// The C callback writes the point and returns a 32-bit `DCM_logical` (journal writer
    /// `DCU_boolean`). The internal overload 0x5411e0 gives the argument order: the dimension,
    /// then the geometry. `DCM2_encode_help_points` (0x383710, called by
    /// `DCM2_d_node::make_dimension_data`) asks for a help point only if the type of a geometry
    /// is in the bit mask 0x3C107C. The circle is in that mask if the internal type numbers
    /// are the numbers of `DCM_g_type` (interpretation). If the library must have a point and
    /// gets `None`, it sends "dimension_point should return DCM_TRUE and a position" to
    /// `integration_debug_message` (`DCM2_dimension_data::frustum_dimension_point`, 0x3860c0).
    fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]>;
    /// Tell if a distance has a direction. Field `directed_distance` (28), method
    /// `DCM2_application_frustum::directed_distance` (slot 28 of the frustum object), default
    /// 0x540ef0.
    ///
    /// The full cache refresh of a dimension calls it only with the flag 0x4 of the dimension data
    /// (a DISTANCE or EQUAL between two geometries of the raw mask 0x3C107D).
    fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
        let _ = d;
        DirectedDistance::NOT_DIRECTED
    }

    /// Return the help point of an EQUAL_DISTANCE dimension on two geometries, or `None` for `DCM_FALSE`. Field
    /// `equal_distance_dimension_point` (26), default 0x540f10 (`DCM_FALSE`, no write).
    fn equal_distance_dimension_point(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]> {
        let _ = (d, g1, g2);
        None
    }

    /// Return the raw C result and the start value of a winding angle. Field `winding_angle_start_value` (42), default
    /// 0x541030 (it writes nothing and returns 0). The value of an adapter is 0.0 if the callback writes nothing.
    fn winding_angle_start_value(&self, d: AppPtr) -> (i32, f64) {
        let _ = d;
        (0, 0.0)
    }

    /// Return the two parameters of a dimension. Field `dimension_parameters` (75), default 0x540f70 (it writes two
    /// zero values).
    fn dimension_parameters(&self, d: AppPtr) -> [f64; 2] {
        let _ = d;
        [0.0, 0.0]
    }

    /// Return the parameter of an EQUAL_DISTANCE dimension on two geometries. Field
    /// `equal_distance_dimension_parameter` (76), default 0x540f90 (it writes 0.0 and returns 1).
    fn equal_distance_dimension_parameter(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (ffi::DCM_equal_distance_parameter, f64) {
        let _ = (d, g1, g2);
        (ffi::DCM_equal_distance_parameter(1), 0.0)
    }

    /// Return the parameter of a dimension on an ellipse. Field `ellipse_dimension_parameter` (80), default 0x540fb0
    /// (it writes nothing and returns 1). The value of an adapter is 0.0 if the callback writes nothing.
    fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        let _ = (d, g);
        (ffi::DCM_ellipse_parameter(1), 0.0)
    }

    // The dimension callbacks of task CB.X3.

    /// Return the type of the value of an equal value dimension (`DCM_EQUAL`, 38). Field `equal_value_dimension_type`
    /// (22), method 0x542d30. The original has no default: the core asks [`Control::registered_function`] before the
    /// call, as `equal_value_dimension_type_fn_registered` (0x540e30) does.
    ///
    /// # Panics
    ///
    /// The default panics, because the original calls the null field.
    fn equal_value_dimension_type(&self, d: AppPtr) -> ffi::DCM_d_type {
        let _ = d;
        panic!("the application did not register DCM_equal_value_dimension_type, which has no default")
    }
}

/// The library asks how to resolve an ambiguous constraint: group
/// [`crate::groups::Group::Resolution`].
///
/// Each method returns the raw C value, because the library also reads values that the C enum
/// does not name. Each default is a constant function of the original. The full cache refresh of a
/// dimension (`DCM2_dimension_data::update_cache`, 0x385740) calls these methods only when the flag
/// bits of the dimension data permit them (notes section 97.4).
pub trait Resolution {
    /// The alignment of a directed distance. Field `dd_alignment` (29), default 0x540f00 (0,
    /// `NOT_SPECIFIED`). The library keeps f(answer) with f(2) = 1, f(3) = 2, f(0, 1, 4, 5) = 0, and
    /// f(other values) = 2.
    fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        let _ = d;
        ffi::DCM_alignment(0)
    }
    /// The alignment of a dimension. Field `dimension_alignment` (36), default 0x5412c0 (0,
    /// `NOT_SPECIFIED`).
    fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        let _ = d;
        ffi::DCM_alignment(0)
    }
    /// The alignment of a SYMMETRIC dimension. Field `symmetry_alignment` (37), default 0x5412d0 (0).
    /// `DCM2_frustum_wrapper::dimension_alignment` (0x55d590) calls it in place of `dimension_alignment`
    /// for the type 9, and keeps the answers 1 to 3. It gives 0 for the other answers.
    fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        let _ = d;
        ffi::DCM_sym_alignment(0)
    }
    /// The alignment of a tangency. Field `tangent_alignment` (34), default 0x5411b0 (3, `FREE`).
    fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        let _ = d;
        ffi::DCM_tan_alignment(3)
    }
    /// The alignment of a normal constraint. Field `normal_alignment` (35), default 0x541020 (3,
    /// `FREE`).
    fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        let _ = (d, g1, g2);
        ffi::DCM_norm_alignment(3)
    }
    /// Tell if a dimension is rigid. Field `dimension_rigid` (39), default 0x541280 (0,
    /// `NON_RIGID`).
    fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        let _ = d;
        ffi::DCM_d_rigidity(0)
    }
    /// The half spaces of a dimension. Field `dimension_half_space` (40), default 0x541050 (no
    /// effect).
    ///
    /// The library sets the two outputs to 0 (`NOT_SPECIFIED`) before the call
    /// (`update_cached_half_spaces`, 0x3850e0). It gives a null pointer for an output that it does
    /// not want: `want` tells which outputs have a pointer. The library ignores the returned value of
    /// an output with no pointer. The default returns the two zero values.
    fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let _ = (d, g1, g2, want);
        (ffi::DCM_half_space(0), ffi::DCM_half_space(0))
    }

    // The resolution callbacks of tasks CB.X1 thru CB.X5.

    /// Return the alignment of an equal derivative. Field `equal_derivative_alignment` (33), method 0x547ff0, default
    /// `default_equal_derivative_alignment` (0x5412b0: 2, `DCM_ED_ALIGNMENT_CURRENT`).
    fn equal_derivative_alignment(&self, d: AppPtr) -> ffi::DCM_ed_alignment {
        let _ = d;
        ffi::DCM_ed_alignment::DCM_ED_ALIGNMENT_CURRENT
    }

    /// The half spaces of an equal distance. Field `equal_distance_half_space` (41), method 0x549520, default
    /// `default_half_space` (0x541050, no effect). The outputs have the rules of [`Self::dimension_half_space`].
    fn equal_distance_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let _ = (d, g1, g2, want);
        (ffi::DCM_half_space(0), ffi::DCM_half_space(0))
    }

    /// Return the resolution of a zero diamond of four geometries. `diamond` is the resolution that the library
    /// proposes. Field `resolve_zero_diamond` (32), method 0x547d90, default `default_resolve_zero_diamond` (0x541160:
    /// 0, `DCM_ZD_DEFAULT`, with no read of `diamond`).
    fn resolve_zero_diamond(
        &self,
        g1: AppPtr,
        g2: AppPtr,
        g3: AppPtr,
        g4: AppPtr,
        diamond: ffi::DCM_diamond_type,
    ) -> ffi::DCM_diamond_type {
        let _ = (g1, g2, g3, g4, diamond);
        ffi::DCM_diamond_type::DCM_ZD_DEFAULT
    }
}

/// The library asks for a property of a geometry: group [`crate::groups::Group::GeometryProperty`].
pub trait GeometryProperty {
    /// The bias of the transform of a geometry, and its weight. Field `g_transform_bias` (12), default 0x541040
    /// (it writes the weight 0.0 and returns 0).
    ///
    /// Each full cache refresh calls it for each free application geometry, after the geometry read
    /// (`DCM2_resolving_bias::update_cache`, 0x8fc1f0). The answer 1 gives the bias kind 0, the answer 2 the
    /// kind 2, and other answers the kind 1 (notes section 110.4).
    fn g_transform_bias(&self, g: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let _ = g;
        (ffi::DCM_transform_bias(0), 0.0)
    }

    /// Tell if a circle can have the radius zero. Field `circle_allow_zero_radius` (10), default 0x540e70 (2,
    /// `DCM_ALLOW_ZERO_RADIUS_DEFAULT`).
    fn circle_allow_zero_radius(&self, g: AppPtr) -> ffi::DCM_allow_zero_radius {
        let _ = g;
        ffi::DCM_allow_zero_radius(2)
    }

    /// Tell if a circle can become inverted. Field `circle_allow_inversion` (11), default 0x540e80 (3,
    /// `DCM_ALLOW_CIRCLE_INVERSION_DEFAULT`).
    fn circle_allow_inversion(&self, g: AppPtr) -> ffi::DCM_allow_circle_inversion {
        let _ = g;
        ffi::DCM_allow_circle_inversion(3)
    }

    /// The bias of the transform of a variable, and its weight. Field `v_transform_bias` (13), default 0x541290 (it
    /// writes the weight 0.0 and returns 0).
    fn v_transform_bias(&self, v: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let _ = v;
        (ffi::DCM_transform_bias(0), 0.0)
    }

    /// The transform of a relative transform node, in row order. Field `relative_transform_transform` (16), default
    /// 0x5411d0 (it writes nothing and returns 1, `DCM_RELATIVE_TRANSFORM_TRANSFORM_IDENTITY`). The default gives the
    /// identity with the code 1.
    fn relative_transform_transform(&self, r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        let _ = r;
        (ffi::DCM_relative_transform_transform_return(1), IDENTITY)
    }

    /// The transform from the original to a copy, in row order. Field `copy_transform` (17), default 0x540eb0 (it
    /// writes the identity). A read of the C result by the library is not measured, thus the method gives only the
    /// matrix.
    fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        let _ = (copy, original);
        IDENTITY
    }

    // The scaling callbacks of tasks CB.S1 thru CB.S5.

    /// Return the centre of a scalable set, spline, or conic, and the code 0 (origin), 1 (default), or 2 (specified with
    /// the geometry). Field `scaling_centre` (14), method `get_scaling_centre` (0x550940), default
    /// `default_scaling_centre` (0x540df0: 1, `DCM_SCALING_CENTRE_DEFAULT`, with no write). The default gives the null
    /// geometry.
    ///
    /// From the reading of the code: the callers are `update_scaling_centre_cache` and `get_centre` of a set (0x7311b0,
    /// 0x732d00), a spline (0x989660, 0x9977f0), and a conic (0x3085c0, 0x30edf0). For an unregistered field,
    /// `get_scaling_centre` calls `default_scaling_centre_default` (0x540e10: 1 and the null geometry) with the option
    /// 10210 `FSCALING_CENTRE_ORIGIN` at 1, or `default_scaling_centre_origin` (0x540e00: 0 and the null geometry) with
    /// the option at 0. The caches of a spline and of a conic keep the written pointer at +56 as a `DCM2_g_node *`, and
    /// only with the code 2. Thus the second value of the result is possibly the g node of the centre and not an
    /// application pointer. No scenario measures the code 2.
    ///
    /// Measured in `cb_scalable_set` and `cb_scalable_set_origin`: the code 1 scales the set about a member, and the code
    /// 0 scales it about the origin.
    fn scaling_centre(&self, set: AppPtr) -> (ffi::DCM_scaling_centre_return, AppPtr) {
        let _ = set;
        (ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_DEFAULT, AppPtr::NULL)
    }

    /// Return the scale direction of a set with one scale direction. Field `scale_direction` (15), method 0x5421c0,
    /// default `default_scale_direction` (0x540e20: it writes the zero vector and gives 0,
    /// `DCM_SCALING_DIRECTION_SPECIFIED`).
    fn scale_direction(&self, set: AppPtr) -> (ffi::DCM_scaling_direction_return, [f64; 2]) {
        let _ = set;
        (
            ffi::DCM_scaling_direction_return::DCM_SCALING_DIRECTION_SPECIFIED,
            [0.0; 2],
        )
    }

    /// Return the start value of a `DCM_DISTANCE_SIZE` geometry. Field `size_start_value` (20), method 0x549810. The
    /// original has no default: with no function, `add_g` sends "missing frustum function" (notes section 97.5). The
    /// core asks [`Control::registered_function`] before the call.
    ///
    /// # Panics
    ///
    /// The default panics, because the original calls the null field.
    fn size_start_value(&self, g: AppPtr) -> f64 {
        let _ = g;
        panic!("the application did not register DCM_size_start_value, which has no default")
    }
}

/// The identity 3 by 3 transform, which `default_copy_transform` (0x540eb0) writes.
pub const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// The library moves a geometry: group [`crate::groups::Group::GeometryOutput`].
///
/// `DCM2_gm_apply_transform` (0x5c1e40) calls the two methods after an evaluation. The option
/// `FVTK_FRUSTUM_MODE` (key 1038200) stops each output call of the original.
pub trait GeometryOutput {
    /// Move a geometry with a 3 by 3 transform. Field `transform`, method 0x54d180.
    /// The library does not read the C result.
    fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]);

    /// Give a circle its new radius. Field `set_radius`, method 0x54c7c0.
    /// The library does not read the C result.
    fn set_radius(&self, g: AppPtr, radius: f64);

    /// Give the new transform from the original to a copy, in row order. Field `update_copy_transform` (58), default
    /// 0x540ee0 (no effect).
    fn update_copy_transform(&self, copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]) {
        let _ = (copy, original, matrix);
    }

    /// Tell the application that the library changed a spline. Field `spline_changed` (83), default 0x540f50 (no
    /// effect).
    fn spline_changed(&self, g: AppPtr) {
        let _ = g;
    }

    /// Ask the application for the new data of a spline. `mask` gives the fields of the `DCM_bs_data` (for example
    /// 0x400, `CP_VECTORS`). The application can give the data with `DCM_update_spline`. Field `spline_update` (82),
    /// method 0x545960, default 0x540f60 (no effect).
    fn spline_update(&self, g: AppPtr, mask: u32) {
        let _ = (g, mask);
    }

    // The output callbacks of tasks CB.C1, CB.C2, and CB.S3 thru CB.S5.

    /// Ask the application for the new data of a conic. `mask` gives the fields of the conic data. Field
    /// `conic_update` (85), method 0x545b10, default `default_conic_update` (0x541140, no effect).
    ///
    /// The C application answers with a call of `DCM_update_conic` in the callback. A Rust application gives that
    /// answer as the result: the library applies it as `DCM2_conic_g_node_data::frustum_response_update_conic`
    /// (0x30b550) does, and then tells the result with [`Self::conic_update_answered`]. `None` is no answer, as the
    /// default.
    fn conic_update(&self, g: AppPtr, mask: u32) -> Option<ConicUpdateAnswer> {
        let _ = (g, mask);
        None
    }

    /// The result of the answer of [`Self::conic_update`]: the `DCM_conic_status` of `DCM_update_conic`, and the second
    /// mask of its data (offset 4). The library calls it only after an answer. It is not a callback of the original:
    /// it is the return of the call of `DCM_update_conic` in the callback.
    fn conic_update_answered(&self, g: AppPtr, status: i32, bad_mask: u32) {
        let _ = (g, status, bad_mask);
    }

    /// Tell the application that the library changed a conic. Field `conic_changed` (86), method 0x54dfe0, default
    /// `default_conic_changed` (no effect).
    fn conic_changed(&self, g: AppPtr) {
        let _ = g;
    }

    /// Give the scale of a scalable set (the types 7 and 8). Field `scale_transform` (45), method 0x54cf70, default
    /// `default_scale_transform` (no effect). `DCM2_gm_apply_transform` (0x5c1e40) calls it if the scale is not 1.
    fn scale_transform(&self, value: f64, g: AppPtr) {
        let _ = (value, g);
    }

    /// Give the two scales of a set with two scales (the type 9). Field `bi_scale_transform` (46), method 0x54cd30,
    /// default `default_bi_scale_transform` (no effect).
    fn bi_scale_transform(&self, value1: f64, value2: f64, g: AppPtr) {
        let _ = (value1, value2, g);
    }

    /// Give the change of the value of a `DCM_DISTANCE_SIZE` geometry, from the value of the last `size_start_value`.
    /// Field `size_transform` (57), method 0x550770. The library does not read the C result. Measured in
    /// `cb_distance_size`: a size from 2.5 to 4 gives 1.5, and the next solve asks `size_start_value` again.
    fn size_transform(&self, g: AppPtr, value: f64) {
        let _ = (g, value);
    }
}

/// The library reads or changes an ellipse: the ellipse members of the groups
/// [`crate::groups::Group::GeometryRead`] and [`crate::groups::Group::GeometryOutput`].
///
/// The original has no default for these fields. An adapter sends "unregistered frustum function" for a null field,
/// as [`GeometryRead`] does. [`Application`] includes this trait (task B.3).
pub trait Ellipses {
    /// Return the center of an ellipse. Field `ellipse_center` (6).
    fn ellipse_center(&self, g: AppPtr) -> [f64; 2];

    /// Return the major direction of an ellipse. Field `ellipse_direction` (7).
    fn ellipse_direction(&self, g: AppPtr) -> [f64; 2];

    /// Return the major radius of an ellipse. Field `ellipse_major_radius` (8).
    fn ellipse_major_radius(&self, g: AppPtr) -> f64;

    /// Return the minor radius of an ellipse. Field `ellipse_minor_radius` (9).
    fn ellipse_minor_radius(&self, g: AppPtr) -> f64;

    /// Give an ellipse its new major radius. Field `set_major_radius` (48).
    fn set_major_radius(&self, g: AppPtr, radius: f64);

    /// Give an ellipse its new minor radius. Field `set_minor_radius` (49).
    fn set_minor_radius(&self, g: AppPtr, radius: f64);
}

/// The library reads or changes the help point or the help parameter of a dimension: the members of the groups
/// [`crate::groups::Group::DimensionRead`] and [`crate::groups::Group::ValueOutput`] with no default.
///
/// An adapter sends "unregistered frustum function" for a null field. [`Application`] includes this trait (task B.3).
pub trait HelpParameters {
    /// Return the parameter of the help point of a dimension on a parametric geometry. Field `dimension_parameter`
    /// (74).
    fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64;

    /// Give the new help point of a dimension on a geometry. Field `dimension_point_update` (25). A read of the C
    /// result by the library is not measured, and `BasicCGHandler::DCM_dimension_point_update` of COMSOL (BCH
    /// 0x46740) gives no value.
    fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]);

    /// Give the new parameter of the help point of a dimension. Field `dimension_parameter_update` (77).
    fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr);
}

/// The point and the first two derivatives of a curve at one parameter, as the three output vectors of
/// `DCM_parametric_evaluator` give them.
pub type CurveValues = [[f64; 2]; 3];

/// Stop because the core calls a field with no default that the application did not register. The original sends
/// "unregistered frustum function" and calls the null field at this point (notes, section 12.3).
#[cold]
#[track_caller]
fn unregistered(name: &str) -> ! {
    panic!("the application did not register {name}, which has no default (unregistered frustum function)")
}

/// The library evaluates a parametric curve (`DCM_PARAMETRIC`, 4) and its extensions, and asks the application to
/// regenerate the curve: group [`crate::groups::Group::Parametric`] (fields 62 to 73).
///
/// Each method has a default body that is the same as a null field of the original: the default function of the
/// library for the 4 fields that have one, and a named stop for the other 8 (the original sends "unregistered frustum
/// function" and calls the null field). A `requested` value is `true` for each output pointer that the library gives:
/// the library gives null for an output that it does not want (measured), and an adapter gives null for each `false`.
pub trait Parametrics {
    /// Return the two limits of the parameter, or `None` (`DCM_FALSE`) for a curve with no limits. Field
    /// `parametric_limits` (62), method 0x543d30.
    fn parametric_limits(&self, g: AppPtr) -> Option<[f64; 2]> {
        let _ = g;
        unregistered("DCM_parametric_limits")
    }

    /// Return the period of the parameter, 0 for an open curve. Field `parametric_period` (63), method 0x543f50.
    fn parametric_period(&self, g: AppPtr) -> f64 {
        let _ = g;
        unregistered("DCM_parametric_period")
    }

    /// Return the direction of the frame of the curve. Field `parametric_direction` (64), method 0x5442c0.
    fn parametric_direction(&self, g: AppPtr) -> [f64; 2] {
        let _ = g;
        unregistered("DCM_parametric_direction")
    }

    /// Return the point and the two derivatives at the parameter `t`, for the outputs of `requested`. Field
    /// `parametric_evaluator` (65), method 0x5440d0.
    fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues {
        let _ = (g, t, requested);
        unregistered("DCM_parametric_evaluator")
    }

    /// Return the number of discontinuities. Field `parametric_n_discons` (66), default 0x541170 (0).
    fn parametric_n_discons(&self, g: AppPtr) -> i32 {
        let _ = g;
        0
    }

    /// Return the parameter of the discontinuity `n` (from 1) and the point and the two derivatives on the side
    /// `side`, for the outputs of `requested` (the parameter first). Field `parametric_discon_data` (67), method
    /// 0x544950.
    fn parametric_discon_data(
        &self,
        g: AppPtr,
        n: i32,
        side: ffi::DCM_discontinuity_side,
        requested: [bool; 4],
    ) -> (f64, CurveValues) {
        let _ = (g, n, side, requested);
        unregistered("DCM_parametric_discon_data")
    }

    /// Return the side of a discontinuity for the p node `p`. Field `p_node_discon_side` (68), default 0x5411c0
    /// (`DCM_PN_DEFAULT`).
    fn p_node_discon_side(&self, p: AppPtr) -> ffi::DCM_pn_discon_side {
        let _ = p;
        ffi::DCM_pn_discon_side::DCM_PN_DEFAULT
    }

    /// Return the kind of the extension at the end `end` and its three types. Field `parametric_extension_data` (69),
    /// default 0x540f40 (`DCM_PARA_EXT_NONE`, and it writes no type: the adapter gives 0 for each type).
    fn parametric_extension_data(
        &self,
        g: AppPtr,
        end: ffi::DCM_para_ext_end,
    ) -> (
        ffi::DCM_para_ext,
        ffi::DCM_para_ext_type,
        ffi::DCM_para_ext_start_type,
        ffi::DCM_para_ext_end_type,
    ) {
        let _ = (g, end);
        (
            ffi::DCM_para_ext::DCM_PARA_EXT_NONE,
            ffi::DCM_para_ext_type(0),
            ffi::DCM_para_ext_start_type(0),
            ffi::DCM_para_ext_end_type(0),
        )
    }

    /// Return the two parameters of the extension at the end `end`. Field `parametric_extension_parameters` (70),
    /// method 0x545040.
    fn parametric_extension_parameters(&self, g: AppPtr, end: ffi::DCM_para_ext_end) -> [f64; 2] {
        let _ = (g, end);
        unregistered("DCM_parametric_extension_parameters")
    }

    /// Return the point and the two derivatives of the extension at the end `end` at `t`, for the outputs of
    /// `requested`. Field `parametric_extension_evaluator` (71), method 0x545210.
    fn parametric_extension_evaluator(
        &self,
        g: AppPtr,
        t: f64,
        end: ffi::DCM_para_ext_end,
        requested: [bool; 3],
    ) -> CurveValues {
        let _ = (g, t, end, requested);
        unregistered("DCM_parametric_extension_evaluator")
    }

    /// Make the curve again. Field `parametric_regenerate` (72), method 0x544440.
    fn parametric_regenerate(&self, g: AppPtr) {
        let _ = g;
        unregistered("DCM_parametric_regenerate");
    }

    /// Undo the last regenerate, and return `true` if the application did it. Field `parametric_undo_regenerate`
    /// (73), default 0x540f30 (`DCM_FALSE`).
    fn parametric_undo_regenerate(&self, g: AppPtr) -> bool {
        let _ = g;
        false
    }
}

/// The library reads the data of an offset curve (`DCM_add_offset_g`) and gives the application the new data: group
/// [`crate::groups::Group::Offset`] and the member `update_offset_data` of
/// [`crate::groups::Group::GeometryOutput`] (fields 87 to 89).
///
/// The original has no default for these fields. Each default body is a named stop, the same as a null field.
pub trait Offsets {
    /// Return the side of the offset curve `offset` of the curve `parent`. Field `offset_orientation` (87), method
    /// 0x545430.
    fn offset_orientation(&self, offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side {
        let _ = (offset, parent);
        unregistered("DCM_offset_orientation")
    }

    /// Return the distance of the offset curve `offset` from the curve `parent`. Field `offset_distance` (88), method
    /// 0x5455d0.
    fn offset_distance(&self, offset: AppPtr, parent: AppPtr) -> f64 {
        let _ = (offset, parent);
        unregistered("DCM_offset_distance")
    }

    /// Give the application the new side and distance of an offset curve. Field `update_offset_data` (89), method
    /// 0x545770.
    fn update_offset_data(&self, offset: AppPtr, parent: AppPtr, side: ffi::DCM_offset_side, distance: f64, n: i32) {
        let _ = (offset, parent, side, distance, n);
        unregistered("DCM_update_offset_data");
    }
}

/// The library tells the application a new help point or a new parameter of a dimension: the members of group
/// [`crate::groups::Group::ValueOutput`] with a default function of no effect.
///
/// [`Application`] includes this trait (task CB.X1). The core calls no method of it yet: the callers in the original
/// are the arc length d node (`output_winding_angle`, 0x283c30) and the help point and parameter outputs, and the port
/// stops by name before them.
pub trait ValueOutput {
    /// Give the new help point of an EQUAL_DISTANCE dimension on two geometries. Field
    /// `equal_distance_dimension_point_update` (27), default 0x540f20 (no effect).
    fn equal_distance_dimension_point_update(&self, d: AppPtr, g1: AppPtr, g2: AppPtr, point: [f64; 2]) {
        let _ = (d, g1, g2, point);
    }

    /// Give the two new parameters of a dimension. Field `dimension_parameters_update` (78), default 0x540f80 (no
    /// effect).
    fn dimension_parameters_update(&self, d: AppPtr, values: [f64; 2]) {
        let _ = (d, values);
    }

    /// Give the new parameter of an EQUAL_DISTANCE dimension on two geometries. Field
    /// `equal_distance_dimension_parameter_update` (79), default 0x540fa0 (no effect).
    fn equal_distance_dimension_parameter_update(&self, value: f64, d: AppPtr, g1: AppPtr, g2: AppPtr) {
        let _ = (value, d, g1, g2);
    }

    /// Give the solved value of a winding angle (task CB.X1). Field `winding_angle_new_value` (43), method 0x550130,
    /// default `default_winding_angle_new_value` (0x5411a0, no effect). The library does not read the C result.
    fn winding_angle_new_value(&self, value: f64, d: AppPtr) {
        let _ = (value, d);
    }
}

/// The library tells the application a new status: group
/// [`crate::groups::Group::StatusOutput`].
///
/// Each default function of the original has no effect. After an evaluation,
/// `App_outputter::execute` (0x634fe0) calls these functions for one partition, in this order
/// (measured):
///
/// 1. `DCM2_notify_inversions_to_application` for each geometry
/// 2. `DCM2_d_node_list::output_help_points` for two lists of dimensions
/// 3. `DCM2_idimension_system::output_all_transforms`
/// 4. `DCM2_idimension_system::output_all_g_statuses`
/// 5. `output_status` of the lists of dimensions, radius nodes, and equations
/// 6. `output_pattern_values` and `output_winding_angles`
/// 7. `DCM2_high_level_pgm_d_node_list::output_status`.
///
/// The callbacks that each step makes come from the function names (interpretation): step 1
/// gives the inversions, step 3 the transforms, steps 4, 5, and 7 the statuses. Virtual calls
/// connect each step to its callbacks, and this study did not follow them.
///
/// Other sources of status calls (measured callers): `fix`, `freeze`, and `propagate_changed`
/// of the nodes. The satisfied statuses come from `DCM2_d_node::output_satisfied_status`, not
/// from `App_outputter`.
///
/// The library can run the partitions as parallel tasks (refer to
/// [`Control::run_multiple_tasks`]). Then the order between two partitions is not known.
///
/// The name `old` for the first status and `new` for the second status is an interpretation.
pub trait StatusOutput {
    /// A geometry has a new status. Field `g_status`, default 0x540fe0.
    ///
    /// If the status-version option (key 10060) is 0 thru 2, the wrapper 0x55ffc0 changes the
    /// statuses 6 thru 8 to `G_NOT_CONSISTENT` before the call.
    fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        let _ = (old, new, g);
    }

    /// A geometry has a new underdefined mask. Field `new_underdefined_status`, default 0x540ff0.
    /// The journal writes the two values with `uds_mask`.
    fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        let _ = (old, new, g);
    }

    /// A variable has a new status. Field `v_status`, default 0x541240.
    fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        let _ = (old, new, v);
    }

    /// A parameter node has a new status. Field `p_status`, default 0x541110.
    fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        let _ = (old, new, p);
    }

    /// A dimension has a new status. Field `d_status`, default 0x541250.
    fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        let _ = (old, new, d);
    }

    /// An equation has a new status. Field `e_status`, default 0x541260.
    fn e_status(&self, old: DNodeStatus, new: DNodeStatus, e: AppPtr) {
        let _ = (old, new, e);
    }

    /// The result of a satisfied check of a dimension. Field `d_satisfied_status`,
    /// default 0x541000. The satisfied mode of the output blocker stops this call.
    fn d_satisfied_status(&self, status: SatisfiedStatus, d: AppPtr) {
        let _ = (status, d);
    }

    /// The result of a satisfied check of a radius node. Field `r_satisfied_status`,
    /// default 0x5412e0.
    fn r_satisfied_status(&self, status: SatisfiedStatus, r: AppPtr) {
        let _ = (status, r);
    }

    /// The result of a satisfied check of an equation. Field `e_satisfied_status`,
    /// default 0x541100.
    fn e_satisfied_status(&self, status: SatisfiedStatus, e: AppPtr) {
        let _ = (status, e);
    }

    /// A circle is inverted. Field `circle_inverted`, default 0x541320.
    fn circle_inverted(&self, g: AppPtr) {
        let _ = g;
    }

    /// A circle became inverted in the last evaluation. Field `circle_just_inverted`,
    /// default 0x541150.
    fn circle_just_inverted(&self, g: AppPtr) {
        let _ = g;
    }

    /// A spline has a new status. Field `spline_status`, default 0x541300.
    fn spline_status(&self, g: AppPtr) {
        let _ = g;
    }
}

/// A set of tasks that the application can run in parallel.
///
/// The C form is the `void *` argument of `DCM_run_multiple_tasks`. The application runs each
/// task with `DCM_run_single_task(tasks, index)` (`dimension_system::run_single_task`,
/// 0x3abc20). `DCM2_task_manager::call_frustum` (0xaeb470) makes the call.
///
/// The application calls [`TaskSet::run`] during its callback `run_multiple_tasks`, while
/// the library waits for the tasks. Each task changes the system, thus the task set of the
/// core runs one task at a time, on the thread of the solve.
pub trait TaskSet: Sync {
    /// Return the number of tasks.
    fn count(&self) -> usize;

    /// Run the task with this index, from 0 to `count() - 1`. The index is the C `int` of
    /// `DCM_run_single_task`: an index out of that range gives
    /// `DCM_TASK_OUTCOME_INVALID` (`DCM2_idim_sys_manager::run_single_task`, 0x693c90).
    fn run(&self, index: i32) -> TaskOutcome;
}

/// Abort tests, erase notices, tasks, and debug messages: group
/// [`crate::groups::Group::Control`].
pub trait Control {
    /// Return true to stop the current operation. Field `abort_dcm`, method 0x547960,
    /// default 0x5412a0 (returns `DCM_FALSE`).
    ///
    /// The argument is the application pointer of the dimension system. The library reads a
    /// 32-bit result and journals it with `DCU_boolean`. `DCM2_user_abort` (0x55b210) calls it.
    fn abort_dcm(&self, ds: AppPtr) -> bool {
        let _ = ds;
        false
    }

    /// Return true to stop the current operation. Field `abort`, method 0x547bc0,
    /// default 0x541010 (returns `DCM_FALSE`). The C callback has no argument.
    fn abort(&self) -> bool {
        false
    }

    /// The library erased a node. Field `erased_node`, method 0x54b200, default 0x5410c0.
    ///
    /// `DCM2_high_frustum_wrapper::erased_node` (0x61d530 thru 0x61d940) makes the call, one
    /// overload for each node type. The oracle measured the arguments: the node type, the node of
    /// the library, and the application pointer of that node. The erase of a point erases its
    /// constraints first, and each one gets its own call.
    fn erased_node(&self, kind: NodeType, node: AnyNode, app: AppPtr) {
        let _ = (kind, node, app);
    }

    /// Run all tasks of a set, possibly in parallel. Field `run_multiple_tasks`,
    /// method 0x54b850.
    ///
    /// The default of the original is `singlethread_run_multiple_tasks` (0x5410e0). It returns
    /// `DCM_F_OUTCOME_NOT_REGISTERED` and runs no task. For that result and for
    /// `DCM_F_OUTCOME_NOT_IMPLEMENTED`, the library runs the tasks itself, one after the other
    /// (`DCM2_idim_sys_manager::output_data`, 0x69ad10). `call_frustum` changes a result of 4
    /// or more to `DCM_F_OUTCOME_NOT_IMPLEMENTED`.
    fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        let _ = (ds, tasks);
        FOutcome::NotRegistered
    }

    /// Receive a debug message. Field `integration_debug_message`, method 0x54b3f0,
    /// default 0x5410d0.
    ///
    /// The library sends "unregistered frustum function" here, with the C name of the null
    /// field as the second text. If this field has the default and `debug_message` does not,
    /// the library sends the message to `debug_message`.
    fn integration_debug_message(&self, ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        let _ = (ds, kind, text1, text2);
    }

    /// Receive a debug message without the dimension system. Field `debug_message`,
    /// method 0x54b660, default 0x5410f0.
    fn debug_message(&self, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        let _ = (kind, text1, text2);
    }

    /// Return the address of the function that the application registered for the frustum field `field` (the name
    /// without `DCM_`), or 0 if the field has no function. The library calls its default function for a field with
    /// no function. The journal writes the address in the frustum table of `DCM_register_frustum_functions0`, and it
    /// writes `# No function registered - using default.` for a call of a default function (`frus_app.cpp`).
    ///
    /// The default gives 0: the journal of an application with no answer shows no registered function.
    fn registered_function(&self, field: &str) -> usize {
        let _ = field;
        0
    }

    /// Return the pointer of a node that the journal writes, for example in `DCM_erased_node`. The C interface gives
    /// the C pointer of the node. The default gives a value that no other live node has: the bits 36 thru 38 hold the
    /// node type (6 for a high-level PGM d node), the bits 4 thru 35 hold the index of the node, and the bits 41 thru
    /// 46 are set.
    fn journal_node_pointer(&self, node: AnyNode) -> usize {
        let (kind, index) = match node {
            AnyNode::G(n) => (0, n.index()),
            AnyNode::D(n) => (1, n.index()),
            AnyNode::R(n) => (2, n.index()),
            AnyNode::E(n) => (3, n.index()),
            AnyNode::V(n) => (4, n.index()),
            AnyNode::P(n) => (5, n.index()),
            AnyNode::L(n) => (6, n.index()),
        };
        0x7e00_0000_0000 | (kind << 36) | ((index as usize) << 4)
    }
}

/// The library reads a variable or an equation: group [`crate::groups::Group::VariableEquation`] (notes section
/// 47.3).
///
/// The library calls each method through the frustum object at manager globals +208. The application frustum gives
/// the pointers unchanged.
pub trait Equations {
    /// Return the start value of a free variable. Field `variable_start_value` (offset 720). The original has no
    /// default.
    fn variable_start_value(&self, v: AppPtr) -> f64;

    /// Return the start sign of the variable of a distance. Field `variable_dist_start_sign` (offset 728), default
    /// `default_variable_dist_start_sign` (0x5412f0, 2, `DCM_VDIST_KEEP`).
    fn variable_dist_start_sign(&self, v: AppPtr) -> ffi::DCM_var_dist_sign {
        let _ = v;
        ffi::DCM_var_dist_sign::DCM_VDIST_KEEP
    }

    /// Give the solved value of a variable to the application. Field `variable_new_value` (offset 744). The original
    /// has no default. The library does not read the C result.
    fn variable_new_value(&self, value: f64, v: AppPtr);

    /// Return the type of an equation. Field `equation_type` (offset 752), default `default_equation_type` (0,
    /// `DCM_LINEAR_EQUATION`).
    fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        let _ = e;
        ffi::DCM_e_type::DCM_LINEAR_EQUATION
    }

    /// Return the constant k of a linear equation. Field `equation_constant_value` (offset 760). The original has no
    /// default.
    fn equation_constant_value(&self, e: AppPtr) -> f64;

    /// Return the coefficient of a term of a linear equation. Field `equation_coefficient_value` (offset 768). The
    /// three pointers are the application pointers of the e node, the variable, and the coefficient (measured). The
    /// original has no default.
    fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64;

    /// Return the `DCM_equation_status` and the residual of a non-linear equation. Field `equation_residual` (offset
    /// 776), method 0x5473d0. The original has no default. The library reads the residual only for
    /// `DCM_EQUATION_OK` (`DCM2_non_linear_equation::residual`, 0x45c9c0).
    ///
    /// The application can read the variables with `DCM_value` during the call, as COMSOL does (notes section 47.7).
    /// `values` gives the values that `DCM_value` gives at this point of the solve.
    fn equation_residual(&self, e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64);

    /// Return the `DCM_equation_status` and the derivative of a non-linear equation for one term. Field
    /// `equation_derivative_value` (offset 784), method 0x546eb0, default `default_equation_derivative_value`
    /// (0x540fd0: `DCM_EQUATION_FAIL` with no write). The three pointers are the application pointers of the e node,
    /// the variable, and the coefficient (measured). The library reads the derivative only for `DCM_EQUATION_OK`.
    fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let _ = (e, v, c);
        (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0)
    }

    // The variable and inequality callbacks of tasks CB.V2 thru CB.V5.

    /// Return the start value of the variable of an angle, and the code 0 (`DCM_VARIABLE_ANGLE_KEEP`) or 1
    /// (`DCM_VARIABLE_ANGLE_VALUE`). Field `variable_angle_value` (offset 736), method 0x5467d0, default
    /// `default_variable_angle_value` (0x540fc0: 0 with no write). The library writes 0.0 into the value before the
    /// call and reads it only for the code 1 (`DCM2_variable::update_angle_start_value`, 0xb7b790).
    fn variable_angle_value(&self, v: AppPtr) -> (ffi::DCM_variable_angle_return, f64) {
        let _ = v;
        (ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_KEEP, 0.0)
    }

    /// Return the `DCM_equation_status` and the derivative of a non-linear equation for a p node term. Field
    /// `equation_p_node_derivative_value` (offset 792), method 0x547140, default
    /// `default_equation_p_node_derivative_value` (`DCM_EQUATION_FAIL` with no write). The three pointers have the
    /// sequence of [`Self::equation_derivative_value`].
    fn equation_p_node_derivative_value(&self, e: AppPtr, p: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let _ = (e, p, c);
        (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0)
    }

    /// Write the minimum of an inequality into `value`, and return the integer result of the C callback: 0
    /// (`DCM_FALSE`) for no minimum, else the inequality has a minimum. Field `inequality_minimum` (offset 800),
    /// method 0x5475a0. The original has no default.
    ///
    /// The library gives the address of its own double, and the callback can write it also when its result is 0.
    /// `DCM2_inequality::update_cache` (0x45cb70) gives the cached minimum (+48) of the equation object, thus a write
    /// with the result 0 changes the cache. The journal writes the result with `DCU_boolean`.
    ///
    /// # Panics
    ///
    /// The default panics, because the original calls the null field.
    fn inequality_minimum(&self, e: AppPtr, value: &mut f64) -> i32 {
        let _ = (e, value);
        panic!("the application did not register DCM_inequality_minimum, which has no default")
    }

    /// Write the maximum of an inequality into `value`, and return the integer result of the C callback: 0 for no
    /// maximum. Field `inequality_maximum` (offset 808), method 0x547780. The original has no default. The rules of
    /// [`Self::inequality_minimum`] apply, with the cached maximum (+56).
    ///
    /// # Panics
    ///
    /// The default panics, because the original calls the null field.
    fn inequality_maximum(&self, e: AppPtr, value: &mut f64) -> i32 {
        let _ = (e, value);
        panic!("the application did not register DCM_inequality_maximum, which has no default")
    }
}

/// The values that `DCM_value` gives during a callback of the solve.
///
/// The residual callback of COMSOL (`CGVarParLinEquation::equation_residual`) reads each variable with `DCM_value`.
/// The library is in the solve at that point, thus `DCM_value` gives the value of the solve
/// (`DCM2_variable_g_node::enquire_value`, 0xb7dca0). The library gives this reader to [`Equations::equation_residual`].
pub trait VariableValues {
    /// Return the value that `DCM_value` gives for the variable with the handle `v`, or `None` if `v` is not a live
    /// variable of the system.
    fn value(&self, v: VNode) -> Option<f64>;
}

/// The library reads and writes the values of a pattern: group [`crate::groups::Group::Pattern`] and the pattern parts
/// of the groups [`crate::groups::Group::Resolution`] and [`crate::groups::Group::ValueOutput`] (notes section 47.10).
///
/// The library calls each method through the frustum object at manager globals +208. The application frustum gives
/// the pointers unchanged.
pub trait Patterns {
    /// Return the multiplier of a patterned dimension `d` between the geometries `g1` and `g2`. Field
    /// `pattern_multiplier` (offset 240), method 0x543970. The original has no default.
    fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32;

    /// Return the two multipliers of a 2D patterned dimension `d` between `g1` and `g2`. Field
    /// `pattern_2d_multipliers` (offset 248). The original has no default.
    fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32);

    /// Return the start value of a pattern, and the code 0 (default) or 1 (specified). Field `pattern_start_value`
    /// (offset 144), method 0x549990, default 0x541130.
    ///
    /// The method writes 0.0 into the value before the call. The default gives 0 and does not write the value. Thus
    /// the default answer is (0, 0.0).
    fn pattern_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64) {
        let _ = pattern;
        (
            ffi::DCM_pattern_start_value_return::DCM_PATTERN_START_VALUE_DEFAULT,
            0.0,
        )
    }

    /// Return the two start values of a 2D pattern, and the code 0 (default) or 1 (specified). Field
    /// `pattern_2d_start_value` (offset 152), default 0x541190 (it gives 0 and writes no value). The two values 0.0 of
    /// the default answer are an interpretation from [`Self::pattern_start_value`]: the method is not read.
    fn pattern_2d_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64) {
        let _ = pattern;
        (
            ffi::DCM_pattern_start_value_return::DCM_PATTERN_START_VALUE_DEFAULT,
            0.0,
            0.0,
        )
    }

    /// Give the solved value of a pattern to the application. Field `pattern_value_update` (offset 440), method
    /// 0x550340, default 0x541060 (no effect). The library does not read the C result.
    fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        let _ = (pattern, value);
    }

    /// Give the two solved values of a 2D pattern to the application. Field `pattern_2d_value_update` (offset 448),
    /// default 0x541070 (no effect).
    fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        let _ = (pattern, value1, value2);
    }

    /// Return the alignment of a circular pattern. Field `circular_pattern_alignment` (offset 304), default 0x541270
    /// (0, `NOT_SPECIFIED`).
    fn circular_pattern_alignment(&self, pattern: AppPtr) -> ffi::DCM_circ_patt_alignment {
        let _ = pattern;
        ffi::DCM_circ_patt_alignment(0)
    }
}

/// All callback groups that the solver core calls. Each type that implements the fourteen traits implements this
/// trait.
pub trait Application:
    GeometryRead
    + GeometryProperty
    + DimensionRead
    + Resolution
    + GeometryOutput
    + ValueOutput
    + StatusOutput
    + Control
    + Equations
    + Patterns
    + Ellipses
    + HelpParameters
    + Parametrics
    + Offsets
{
}

impl<T> Application for T where
    T: GeometryRead
        + GeometryProperty
        + DimensionRead
        + Resolution
        + GeometryOutput
        + ValueOutput
        + StatusOutput
        + Control
        + Equations
        + Patterns
        + Ellipses
        + HelpParameters
        + Parametrics
        + Offsets
        + ?Sized
{
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Quiet;
    impl StatusOutput for Quiet {}
    impl Control for Quiet {}

    #[test]
    fn the_default_journal_pointers_of_two_kinds_are_different() {
        struct NoAnswer;
        impl Control for NoAnswer {}
        let g = AnyNode::G(dcm_types::handles::GNode::new(1).unwrap());
        let d = AnyNode::D(dcm_types::handles::DNode::new(1).unwrap());
        assert_eq!(NoAnswer.journal_node_pointer(g), 0x7e00_0000_0010);
        assert_eq!(NoAnswer.journal_node_pointer(d), 0x7e10_0000_0010);
        assert_eq!(NoAnswer.registered_function("g_identify"), 0);
    }

    #[test]
    fn the_parametric_defaults_agree_with_the_original() {
        struct Curve;
        impl Parametrics for Curve {}
        impl Offsets for Curve {}
        let max = ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX;
        assert_eq!(Curve.parametric_n_discons(AppPtr::NULL), 0);
        assert_eq!(
            Curve.p_node_discon_side(AppPtr::NULL),
            ffi::DCM_pn_discon_side::DCM_PN_DEFAULT
        );
        assert_eq!(
            Curve.parametric_extension_data(AppPtr::NULL, max).0,
            ffi::DCM_para_ext::DCM_PARA_EXT_NONE
        );
        assert!(!Curve.parametric_undo_regenerate(AppPtr::NULL));
        let stop = std::panic::catch_unwind(|| Curve.parametric_limits(AppPtr::NULL));
        assert!(stop.is_err());
        assert!(std::panic::catch_unwind(|| Curve.offset_distance(AppPtr::NULL, AppPtr::NULL)).is_err());
    }

    #[test]
    fn control_defaults_agree_with_the_original() {
        let q = Quiet;
        assert!(!q.abort_dcm(AppPtr::NULL));
        assert!(!q.abort());
        struct NoTasks;
        impl TaskSet for NoTasks {
            fn count(&self) -> usize {
                0
            }
            fn run(&self, _: i32) -> TaskOutcome {
                TaskOutcome::Ok
            }
        }
        assert_eq!(q.run_multiple_tasks(AppPtr::NULL, &NoTasks), FOutcome::NotRegistered);
        q.g_status(GNodeStatus::Unknown, GNodeStatus::WellDefined, AppPtr::NULL);
    }

    impl Resolution for Quiet {}
    impl GeometryProperty for Quiet {}
    impl ValueOutput for Quiet {}

    #[test]
    fn the_defaults_of_the_misc_callbacks_agree_with_the_original() {
        let (q, p) = (Quiet, AppPtr::NULL);
        assert_eq!(q.equal_derivative_alignment(p).0, 2);
        assert_eq!(q.equal_distance_half_space(p, p, p, (true, true)).0.0, 0);
        assert_eq!(
            q.resolve_zero_diamond(p, p, p, p, ffi::DCM_diamond_type::DCM_ZD_POINTS)
                .0,
            0
        );
        assert_eq!(q.scaling_centre(p), (ffi::DCM_scaling_centre_return(1), AppPtr::NULL));
        assert_eq!(q.scale_direction(p), (ffi::DCM_scaling_direction_return(0), [0.0; 2]));
        q.winding_angle_new_value(1.0, p);
        let size = std::panic::catch_unwind(|| Quiet.size_start_value(AppPtr::NULL));
        assert!(size.is_err());
    }

    #[test]
    fn pattern_defaults_agree_with_the_original() {
        struct Fixed;
        impl Patterns for Fixed {
            fn pattern_multiplier(&self, _: AppPtr, _: AppPtr, _: AppPtr) -> i32 {
                2
            }
            fn pattern_2d_multipliers(&self, _: AppPtr, _: AppPtr, _: AppPtr) -> (i32, i32) {
                (1, 2)
            }
        }
        let default = ffi::DCM_pattern_start_value_return::DCM_PATTERN_START_VALUE_DEFAULT;
        assert_eq!(Fixed.pattern_start_value(AppPtr::NULL), (default, 0.0));
        assert_eq!(Fixed.pattern_2d_start_value(AppPtr::NULL), (default, 0.0, 0.0));
        assert_eq!(
            Fixed.circular_pattern_alignment(AppPtr::NULL),
            ffi::DCM_circ_patt_alignment(0)
        );
        assert_eq!(Fixed.pattern_multiplier(AppPtr::NULL, AppPtr::NULL, AppPtr::NULL), 2);
        assert_eq!(
            Fixed.pattern_2d_multipliers(AppPtr::NULL, AppPtr::NULL, AppPtr::NULL),
            (1, 2)
        );
        Fixed.pattern_value_update(AppPtr::NULL, 1.5);
        Fixed.pattern_2d_value_update(AppPtr::NULL, 1.5, 2.5);
    }

    #[test]
    fn equation_defaults_agree_with_the_original() {
        struct Linear;
        impl Equations for Linear {
            fn variable_start_value(&self, _: AppPtr) -> f64 {
                0.0
            }
            fn variable_new_value(&self, _: f64, _: AppPtr) {}
            fn equation_constant_value(&self, _: AppPtr) -> f64 {
                0.0
            }
            fn equation_coefficient_value(&self, _: AppPtr, _: AppPtr, _: AppPtr) -> f64 {
                0.0
            }
            fn equation_residual(&self, _: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64) {
                let v = VNode::new(1).expect("1 is not 0");
                (
                    ffi::DCM_equation_status::DCM_EQUATION_OK,
                    values.value(v).unwrap_or(-1.0),
                )
            }
        }
        struct One;
        impl VariableValues for One {
            fn value(&self, v: VNode) -> Option<f64> {
                (v.index() == 1).then_some(1.5)
            }
        }
        let ok = ffi::DCM_equation_status::DCM_EQUATION_OK;
        assert_eq!(Linear.equation_residual(AppPtr::NULL, &One), (ok, 1.5));
        assert_eq!(
            Linear
                .equation_derivative_value(AppPtr::NULL, AppPtr::NULL, AppPtr::NULL)
                .0,
            ffi::DCM_equation_status::DCM_EQUATION_FAIL
        );
        assert_eq!(Linear.equation_type(AppPtr::NULL), ffi::DCM_e_type::DCM_LINEAR_EQUATION);
        assert_eq!(
            Linear.variable_dist_start_sign(AppPtr::NULL),
            ffi::DCM_var_dist_sign::DCM_VDIST_KEEP
        );
    }
}
