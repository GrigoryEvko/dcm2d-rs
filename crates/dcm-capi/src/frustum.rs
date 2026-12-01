//! The application of the core for the C interface: the callbacks of the registered `DCM_frustum_functions` table.
//!
//! [`CApp`] implements the callback traits of `dcm-frustum`. Each method calls the field of the table that the
//! application registered, with the application pointers that the application gave to the add functions. The core
//! keeps these pointers as [`AppPtr`] values and gives them back without a change. Thus the application gets its own
//! pointers.
//!
//! The rules of `DCM2_application_frustum` (notes sections 12.1 and 12.3):
//!
//! - A null field with a default function: no call, and the result of the default. The trait documentation gives
//!   the address of each default.
//! - A null field with no default: the method sends message type 0, "unregistered frustum function", and the C name
//!   of the field to the message callbacks. Then it calls the null field. This adapter stops the process at that
//!   point.
//! - `abort_dcm` with no function calls the deprecated `abort` if the application registered it (0x547960).
//! - `integration_debug_message` with no function sends the message to `debug_message` if the application registered
//!   it (0x54b3f0).
//!
//! The adapter gives a C enum value to the core only through `TryFrom`. A value that the port does not know stops
//! the process, because the core has no path for it.

use core::cell::{RefCell, RefMut};
use core::ffi::{CStr, c_void};

use dcm_frustum::app::{
    AppPtr, Control, DimensionRead, DirectedDistance, Ellipses, Equations, GeometryOutput, GeometryProperty,
    GeometryRead, HelpParameters, IDENTITY, Patterns, Resolution, StatusOutput, TaskSet, ValueOutput, VariableValues,
};
use dcm_frustum::app::{CurveValues, Offsets, Parametrics};
use dcm_types::enums::{DNodeStatus, DType, DebugMessageType, FOutcome, GNodeStatus, GType, NodeType, SatisfiedStatus};
use dcm_types::ffi::{self, DCM_frustum_functions};
use dcm_types::handles::AnyNode;

use crate::fatal;
use crate::handles::{Handles, NodeId};
use crate::tasks::CTasks;

mod automatic;

/// The first text of the message for a field with no function and no default (notes section 12.3).
const UNREGISTERED: &CStr = c"unregistered frustum function";

/// The first text of the messages of `set_default_frustum` (0x550de0) for a deprecated function that the application
/// also registered.
const EQUIVALENT: &CStr = c"equivalent functions registered";

/// The type of the C callbacks that write two values of a geometry: a point or a direction.
type VectorFn = unsafe extern "C" fn(values: *mut f64, app_ptr: *mut c_void);

/// The application of a system of the C interface.
#[derive(Debug)]
pub struct CApp {
    /// The table that the application registered. A null field has no function.
    table: DCM_frustum_functions,
    /// The application pointer of the system (manager globals +80): the first argument of the message callback
    ds_app: AppPtr,
    /// The C pointers of the live nodes
    handles: RefCell<Handles>,
    /// The maths frustum table of the manager globals (+152). The constructor writes null fields.
    maths: ffi::DCM_maths_frustum_functions,
}

impl Default for CApp {
    /// An application with no registered callback and the null application pointer.
    fn default() -> Self {
        Self {
            table: DCM_frustum_functions::default(),
            ds_app: AppPtr::NULL,
            handles: RefCell::default(),
            maths: ffi::DCM_maths_frustum_functions::default(),
        }
    }
}

impl CApp {
    /// Return the maths frustum table: the null fields of the constructor, or the table of the last registration.
    #[must_use]
    pub const fn maths(&self) -> &ffi::DCM_maths_frustum_functions {
        &self.maths
    }

    /// `dimension_system::register_maths_frustum_functions(table)` (0x3b18f0): keep the table if its three LAPACK
    /// fields (`dgels`, `dgesdd`, and `dgesv`) all have a function or all are null. The result is `true` if the table
    /// is kept. A table with one or two of the three functions gives `false` and changes nothing.
    ///
    /// After the copy, `DCM2_internal_maths_frustum::get_version` reads the version of the table.
    ///
    /// # Panics
    ///
    /// For a table with the LAPACK functions or with `maths_get_version`: the solvers of the port use their own
    /// LAPACK code, and the calls of the application functions have no port (task T.4).
    pub fn register_maths(&mut self, table: ffi::DCM_maths_frustum_functions) -> bool {
        let set = [table.dgels.is_some(), table.dgesdd.is_some(), table.dgesv.is_some()];
        if set != [false; 3] && set != [true; 3] {
            return false;
        }
        assert!(
            set == [false; 3] && table.maths_get_version.is_none(),
            "the LAPACK functions of the application in the maths frustum (DCM2_internal_maths_frustum, \
             dimension_system::register_maths_frustum_functions at 0x3b18f0) come with task T.4"
        );
        self.maths = table;
        true
    }
    /// Set the application pointer of the system, which the messages of this adapter give to the application.
    pub fn set_ds_app(&mut self, ds_app: AppPtr) {
        self.ds_app = ds_app;
    }

    /// Return the table of the last registration, or a table of null fields before the first registration.
    #[must_use]
    pub const fn table(&self) -> &DCM_frustum_functions {
        &self.table
    }

    /// Return the C pointers of the live nodes. The borrow must end before the next callback.
    pub fn handles(&self) -> RefMut<'_, Handles> {
        self.handles.borrow_mut()
    }

    /// Return the C pointer of a node. The first call for a node makes its pointer. O(1) amortized.
    pub fn pointer(&self, id: NodeId) -> *mut c_void {
        self.handles().pointer(id)
    }

    /// Keep a copy of the table of the application, as `DCM2_application_frustum::set_functions` (0x552d80) does.
    /// Then send the two messages of `set_default_frustum` (0x550de0) for a deprecated function that the application
    /// also registered.
    pub fn register(&mut self, table: DCM_frustum_functions) {
        self.table = table;
        let hidden = DebugMessageType::HiddenFunction.into();
        if self.table.abort_dcm.is_some() && self.table.abort.is_some() {
            self.message(hidden, EQUIVALENT, c"abort_dcm hides deprecated function abort");
        }
        if self.table.integration_debug_message.is_some() && self.table.debug_message.is_some() {
            self.message(
                hidden,
                EQUIVALENT,
                c"integration_debug_message hides deprecated function debug_message",
            );
        }
    }

    /// Send a message of the library to the application: `DCM2_application_frustum::integration_debug_message`
    /// (0x54b3f0) with the application pointer of the system.
    pub fn message(&self, kind: ffi::DCM_debug_message_type, text1: &CStr, text2: &CStr) {
        self.route_message(self.ds_app, kind, text1, text2);
    }

    /// Call `integration_debug_message`, or `debug_message` if only that field has a function (0x54b3f0).
    fn route_message(&self, ds: AppPtr, kind: ffi::DCM_debug_message_type, text1: &CStr, text2: &CStr) {
        if let Some(f) = self.table.integration_debug_message {
            // SAFETY: the application registered `f` with the C signature of the field. The texts are zero-terminated
            // and stay valid during the call.
            unsafe { f(ds.as_raw(), kind, text1.as_ptr(), text2.as_ptr()) };
        } else if let Some(f) = self.table.debug_message {
            // SAFETY: as above, for the field `debug_message`.
            unsafe { f(kind, text1.as_ptr(), text2.as_ptr()) };
        }
    }

    /// Return the function of a field that has no default, or send "unregistered frustum function" and stop.
    fn required<T>(&self, field: Option<T>, name: &CStr) -> T {
        field.unwrap_or_else(|| {
            self.message(DebugMessageType::UnregisteredFrustumFunction.into(), UNREGISTERED, name);
            fatal(
                &name.to_string_lossy(),
                "the application did not register this callback, which has no default. The original calls the null \
                 field at this point",
            )
        })
    }

    /// Call a callback that writes two values. The library sets the two values to zero before the call
    /// (`DCM2_point::update_cached_value`, 0x5b8040).
    fn vector(&self, field: Option<VectorFn>, name: &CStr, g: AppPtr) -> [f64; 2] {
        let f = self.required(field, name);
        let mut values = [0.0; 2];
        // SAFETY: the application registered `f` with the C signature of the field. `values` has room for two values.
        unsafe { f(values.as_mut_ptr(), g.as_raw()) };
        values
    }
}

/// Stop the process because a callback gave a C enum value that the port does not know.
fn unknown_value(name: &str, value: i32) -> ! {
    fatal(
        name,
        &format!("the application gave the value {value}, and the port has no path for that value"),
    )
}

impl GeometryRead for CApp {
    fn g_identify(&self, g: AppPtr) -> GType {
        let f = self.required(self.table.g_identify, c"DCM_g_identify");
        // SAFETY: the application registered `f` with the C signature of the field.
        let raw = unsafe { f(g.as_raw()) };
        GType::try_from(raw).unwrap_or_else(|_| unknown_value("DCM_g_identify", raw.0))
    }

    fn point_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.point_point, c"DCM_point_point", g)
    }

    fn line_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.line_point, c"DCM_line_point", g)
    }

    fn line_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.line_direction, c"DCM_line_direction", g)
    }

    fn circle_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.circle_center, c"DCM_circle_center", g)
    }

    fn circle_radius(&self, g: AppPtr) -> f64 {
        let f = self.required(self.table.circle_radius, c"DCM_circle_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) }
    }
}

impl GeometryProperty for CApp {
    fn g_transform_bias(&self, g: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let Some(f) = self.table.g_transform_bias else {
            return (ffi::DCM_transform_bias(0), 0.0);
        };
        let mut weight = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `weight` is one writable value.
        let kind = unsafe { f(g.as_raw(), &raw mut weight) };
        (kind, weight)
    }

    fn circle_allow_zero_radius(&self, g: AppPtr) -> ffi::DCM_allow_zero_radius {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .circle_allow_zero_radius
            .map_or(ffi::DCM_allow_zero_radius(2), |f| unsafe { f(g.as_raw()) })
    }

    fn circle_allow_inversion(&self, g: AppPtr) -> ffi::DCM_allow_circle_inversion {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .circle_allow_inversion
            .map_or(ffi::DCM_allow_circle_inversion(3), |f| unsafe { f(g.as_raw()) })
    }

    fn v_transform_bias(&self, v: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let Some(f) = self.table.v_transform_bias else {
            return (ffi::DCM_transform_bias(0), 0.0);
        };
        let mut weight = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `weight` is one writable value.
        let kind = unsafe { f(v.as_raw(), &raw mut weight) };
        (kind, weight)
    }

    fn relative_transform_transform(&self, r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        let Some(f) = self.table.relative_transform_transform else {
            return (ffi::DCM_relative_transform_transform_return(1), IDENTITY);
        };
        // The content of the buffer of the library before the call is not measured. The adapter gives the identity.
        let mut matrix = IDENTITY;
        // SAFETY: the application registered `f` with the C signature of the field. `matrix` holds nine writable values.
        let code = unsafe { f(matrix.as_mut_ptr(), r.as_raw()) };
        (code, matrix)
    }

    fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        let mut matrix = IDENTITY;
        if let Some(f) = self.table.copy_transform {
            // SAFETY: the application registered `f` with the C signature of the field. `matrix` holds nine writable
            // values.
            unsafe { f(copy.as_raw(), original.as_raw(), matrix.as_mut_ptr()) };
        }
        matrix
    }

    fn scaling_centre(&self, set: AppPtr) -> (ffi::DCM_scaling_centre_return, AppPtr) {
        let Some(f) = self.table.scaling_centre else {
            return (ffi::DCM_scaling_centre_return::DCM_SCALING_CENTRE_DEFAULT, AppPtr::NULL);
        };
        let mut centre: *mut c_void = core::ptr::null_mut();
        // SAFETY: the application registered `f` with the C signature of the field. `centre` is one writable pointer.
        let code = unsafe { f(set.as_raw(), &raw mut centre) };
        (code, AppPtr::from_raw(centre))
    }

    fn scale_direction(&self, set: AppPtr) -> (ffi::DCM_scaling_direction_return, [f64; 2]) {
        let mut direction = [0.0; 2];
        let Some(f) = self.table.scale_direction else {
            return (
                ffi::DCM_scaling_direction_return::DCM_SCALING_DIRECTION_SPECIFIED,
                direction,
            );
        };
        // SAFETY: the application registered `f` with the C signature of the field. `direction` has room for two
        // values.
        let code = unsafe { f(set.as_raw(), direction.as_mut_ptr()) };
        (code, direction)
    }

    fn size_start_value(&self, g: AppPtr) -> f64 {
        let f = self.required(self.table.size_start_value, c"DCM_size_start_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) }
    }
}

impl DimensionRead for CApp {
    fn dimension_type(&self, d: AppPtr) -> DType {
        let f = self.required(self.table.dimension_type, c"DCM_dimension_type");
        // SAFETY: the application registered `f` with the C signature of the field.
        let raw = unsafe { f(d.as_raw()) };
        DType::try_from(raw).unwrap_or_else(|_| unknown_value("DCM_dimension_type", raw.0))
    }

    fn dimension_value(&self, d: AppPtr) -> f64 {
        let f = self.required(self.table.dimension_value, c"DCM_dimension_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d.as_raw()) }
    }

    fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]> {
        let f = self.required(self.table.dimension_point, c"DCM_dimension_point");
        let mut values = [0.0; 2];
        // SAFETY: the application registered `f` with the C signature of the field. `values` has room for two values.
        let found = unsafe { f(values.as_mut_ptr(), d.as_raw(), g.as_raw()) };
        // The library reads a 32-bit `DCM_logical` (the journal writer `DCU_boolean`), thus the truncation.
        (found as i32 != 0).then_some(values)
    }

    fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
        let Some(f) = self.table.directed_distance else {
            return DirectedDistance::NOT_DIRECTED;
        };
        // The library gives the direction (0, 0) and the line null (0x385520).
        let mut direction = [0.0; 2];
        let mut line: *mut c_void = core::ptr::null_mut();
        // SAFETY: the application registered `f` with the C signature of the field. The two outputs are writable.
        let kind = unsafe { f(d.as_raw(), direction.as_mut_ptr(), &raw mut line) };
        DirectedDistance {
            kind,
            direction,
            line: AppPtr::from_raw(line),
        }
    }

    fn equal_distance_dimension_point(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]> {
        let f = self.table.equal_distance_dimension_point?;
        let mut values = [0.0; 2];
        // SAFETY: the application registered `f` with the C signature of the field. `values` has room for two values.
        let found = unsafe { f(values.as_mut_ptr(), d.as_raw(), g1.as_raw(), g2.as_raw()) };
        // As for `dimension_point`, the library reads a 32-bit `DCM_logical`, thus the truncation.
        (found as i32 != 0).then_some(values)
    }

    fn winding_angle_start_value(&self, d: AppPtr) -> (i32, f64) {
        let Some(f) = self.table.winding_angle_start_value else {
            return (0, 0.0);
        };
        let mut value = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let code = unsafe { f(&raw mut value, d.as_raw()) };
        (code, value)
    }

    fn dimension_parameters(&self, d: AppPtr) -> [f64; 2] {
        let mut values = [0.0; 2];
        if let Some(f) = self.table.dimension_parameters {
            // SAFETY: the application registered `f` with the C signature of the field. `values` has room for two
            // values.
            unsafe { f(d.as_raw(), values.as_mut_ptr()) };
        }
        values
    }

    fn equal_distance_dimension_parameter(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (ffi::DCM_equal_distance_parameter, f64) {
        let Some(f) = self.table.equal_distance_dimension_parameter else {
            return (ffi::DCM_equal_distance_parameter(1), 0.0);
        };
        let mut value = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let code = unsafe { f(d.as_raw(), g1.as_raw(), g2.as_raw(), &raw mut value) };
        (code, value)
    }

    fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        let Some(f) = self.table.ellipse_dimension_parameter else {
            return (ffi::DCM_ellipse_parameter(1), 0.0);
        };
        let mut value = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let code = unsafe { f(d.as_raw(), g.as_raw(), &raw mut value) };
        (code, value)
    }

    fn equal_value_dimension_type(&self, d: AppPtr) -> ffi::DCM_d_type {
        let f = self.required(self.table.equal_value_dimension_type, c"DCM_equal_value_dimension_type");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d.as_raw()) }
    }
}

impl Resolution for CApp {
    fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .dd_alignment
            .map_or(ffi::DCM_alignment(0), |f| unsafe { f(d.as_raw()) })
    }

    fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .dimension_alignment
            .map_or(ffi::DCM_alignment(0), |f| unsafe { f(d.as_raw()) })
    }

    fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .symmetry_alignment
            .map_or(ffi::DCM_sym_alignment(0), |f| unsafe { f(d.as_raw()) })
    }

    fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .tangent_alignment
            .map_or(ffi::DCM_tan_alignment(3), |f| unsafe { f(d.as_raw()) })
    }

    fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .normal_alignment
            .map_or(ffi::DCM_norm_alignment(3), |f| unsafe {
                f(d.as_raw(), g1.as_raw(), g2.as_raw())
            })
    }

    fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .dimension_rigid
            .map_or(ffi::DCM_d_rigidity(0), |f| unsafe { f(d.as_raw()) })
    }

    fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let mut first = ffi::DCM_half_space(0);
        let mut second = ffi::DCM_half_space(0);
        if let Some(f) = self.table.dimension_half_space {
            // The library sets each output to 0 before the call, and gives null for an output that it does not want
            // (`update_cached_half_spaces`, 0x3850e0).
            let first_out = if want.0 { &raw mut first } else { core::ptr::null_mut() };
            let second_out = if want.1 { &raw mut second } else { core::ptr::null_mut() };
            // SAFETY: the application registered `f` with the C signature of the field. Each output is null or one
            // writable value.
            unsafe { f(d.as_raw(), g1.as_raw(), g2.as_raw(), first_out, second_out) };
        }
        (first, second)
    }

    fn equal_derivative_alignment(&self, d: AppPtr) -> ffi::DCM_ed_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .equal_derivative_alignment
            .map_or(ffi::DCM_ed_alignment::DCM_ED_ALIGNMENT_CURRENT, |f| unsafe {
                f(d.as_raw())
            })
    }

    fn equal_distance_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let mut first = ffi::DCM_half_space(0);
        let mut second = ffi::DCM_half_space(0);
        if let Some(f) = self.table.equal_distance_half_space {
            // The outputs have the rules of `dimension_half_space`.
            let first_out = if want.0 { &raw mut first } else { core::ptr::null_mut() };
            let second_out = if want.1 { &raw mut second } else { core::ptr::null_mut() };
            // SAFETY: the application registered `f` with the C signature of the field. Each output is null or one
            // writable value.
            unsafe { f(d.as_raw(), g1.as_raw(), g2.as_raw(), first_out, second_out) };
        }
        (first, second)
    }

    fn resolve_zero_diamond(
        &self,
        g1: AppPtr,
        g2: AppPtr,
        g3: AppPtr,
        g4: AppPtr,
        diamond: ffi::DCM_diamond_type,
    ) -> ffi::DCM_diamond_type {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .resolve_zero_diamond
            .map_or(ffi::DCM_diamond_type::DCM_ZD_DEFAULT, |f| unsafe {
                f(g1.as_raw(), g2.as_raw(), g3.as_raw(), g4.as_raw(), diamond)
            })
    }
}

impl GeometryOutput for CApp {
    fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]) {
        let f = self.required(self.table.transform, c"DCM_transform");
        let mut values = *matrix;
        // SAFETY: the application registered `f` with the C signature of the field. `values` holds the nine values of
        // the 3 by 3 matrix in row order.
        unsafe { f(values.as_mut_ptr().cast::<f64>(), g.as_raw()) };
    }

    fn set_radius(&self, g: AppPtr, radius: f64) {
        let f = self.required(self.table.set_radius, c"DCM_set_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(radius, g.as_raw()) };
    }

    fn update_copy_transform(&self, copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]) {
        if let Some(f) = self.table.update_copy_transform {
            let mut values = *matrix;
            // SAFETY: the application registered `f` with the C signature of the field. `values` holds the nine values
            // of the matrix in row order.
            unsafe { f(copy.as_raw(), original.as_raw(), values.as_mut_ptr()) };
        }
    }

    fn spline_changed(&self, g: AppPtr) {
        if let Some(f) = self.table.spline_changed {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) };
        }
    }

    fn spline_update(&self, g: AppPtr, mask: u32) {
        if let Some(f) = self.table.spline_update {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw(), mask) };
        }
    }

    /// The C callback gives its answer with a call of `DCM_update_conic` into the system. The port has no call into a
    /// system during a callback, thus the callback runs with an open answer slot (refer to [`crate::conics`]): the call
    /// of `DCM_update_conic` puts the data into the slot and returns `OK`, and the core applies the answer after the
    /// callback.
    fn conic_update(&self, g: AppPtr, mask: u32) -> Option<dcm_frustum::app::ConicUpdateAnswer> {
        let f = self.table.conic_update?;
        let _slot = crate::conics::AnswerSlot::open();
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw(), mask) };
        crate::conics::AnswerSlot::take()
    }

    fn conic_update_answered(&self, _g: AppPtr, status: i32, bad_mask: u32) {
        if status != 0 || bad_mask != 0 {
            fatal(
                "DCM_update_conic",
                "the answer in the callback DCM_conic_update has the status of the core {status} with the bad mask \
                 {bad_mask}, but the call in the callback returned OK. The port has no call into a system during a \
                 callback",
            );
        }
    }

    fn conic_changed(&self, g: AppPtr) {
        if let Some(f) = self.table.conic_changed {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) };
        }
    }

    fn scale_transform(&self, value: f64, g: AppPtr) {
        if let Some(f) = self.table.scale_transform {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(value, g.as_raw()) };
        }
    }

    fn bi_scale_transform(&self, value1: f64, value2: f64, g: AppPtr) {
        if let Some(f) = self.table.bi_scale_transform {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(value1, value2, g.as_raw()) };
        }
    }

    /// The original has no default for this field. `DCM2_application_frustum::size_transform` (0x550770) does nothing
    /// if the option 1038200 is set, if the pointer is null, or if the byte +32 of the manager globals is set. Else,
    /// with a null field, it sends "unregistered frustum function" and then calls the null field. Thus this method
    /// stops by name with a null field. The core must apply the three conditions before the call.
    fn size_transform(&self, g: AppPtr, value: f64) {
        let f = self.required(self.table.size_transform, c"DCM_size_transform");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw(), value) };
    }
}

impl Ellipses for CApp {
    fn ellipse_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.ellipse_center, c"DCM_ellipse_center", g)
    }

    fn ellipse_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector(self.table.ellipse_direction, c"DCM_ellipse_direction", g)
    }

    fn ellipse_major_radius(&self, g: AppPtr) -> f64 {
        let f = self.required(self.table.ellipse_major_radius, c"DCM_ellipse_major_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) }
    }

    fn ellipse_minor_radius(&self, g: AppPtr) -> f64 {
        let f = self.required(self.table.ellipse_minor_radius, c"DCM_ellipse_minor_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) }
    }

    fn set_major_radius(&self, g: AppPtr, radius: f64) {
        let f = self.required(self.table.set_major_radius, c"DCM_set_major_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(radius, g.as_raw()) };
    }

    fn set_minor_radius(&self, g: AppPtr, radius: f64) {
        let f = self.required(self.table.set_minor_radius, c"DCM_set_minor_radius");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(radius, g.as_raw()) };
    }
}

impl HelpParameters for CApp {
    fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64 {
        let f = self.required(self.table.dimension_parameter, c"DCM_dimension_parameter");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d.as_raw(), g.as_raw()) }
    }

    fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]) {
        let f = self.required(self.table.dimension_point_update, c"DCM_dimension_point_update");
        let mut values = point;
        // SAFETY: the application registered `f` with the C signature of the field. `values` holds two values.
        unsafe { f(values.as_mut_ptr(), d.as_raw(), g.as_raw()) };
    }

    fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr) {
        let f = self.required(self.table.dimension_parameter_update, c"DCM_dimension_parameter_update");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(value, d.as_raw(), g.as_raw()) };
    }
}

/// Return a pointer to the two values of `values` if `requested`, else null: the library gives null for an output of a
/// curve callback that it does not want (measured in `cb_parametric_open`).
fn requested_out(requested: bool, values: &mut [f64; 2]) -> *mut f64 {
    if requested {
        values.as_mut_ptr()
    } else {
        core::ptr::null_mut()
    }
}

/// Call a C callback that writes the point and the two derivatives of a curve into the outputs of `requested`.
fn curve_values(requested: [bool; 3], call: impl FnOnce(*mut f64, *mut f64, *mut f64)) -> CurveValues {
    let mut values = [[0.0; 2]; 3];
    let [a, b, c] = &mut values;
    call(
        requested_out(requested[0], a),
        requested_out(requested[1], b),
        requested_out(requested[2], c),
    );
    values
}

impl Parametrics for CApp {
    fn parametric_limits(&self, g: AppPtr) -> Option<[f64; 2]> {
        let f = self.required(self.table.parametric_limits, c"DCM_parametric_limits");
        let (mut low, mut high) = (0.0, 0.0);
        // SAFETY: the application registered `f` with the C signature of the field. Each output holds one value.
        let limited = unsafe { f(&raw mut low, &raw mut high, g.as_raw()) };
        (limited != 0).then_some([low, high])
    }

    fn parametric_period(&self, g: AppPtr) -> f64 {
        let f = self.required(self.table.parametric_period, c"DCM_parametric_period");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) }
    }

    fn parametric_direction(&self, g: AppPtr) -> [f64; 2] {
        let f = self.required(self.table.parametric_direction, c"DCM_parametric_direction");
        let mut values = [0.0; 2];
        // SAFETY: the application registered `f` with the C signature of the field. `values` has room for two values.
        unsafe { f(values.as_mut_ptr(), g.as_raw()) };
        values
    }

    fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues {
        let f = self.required(self.table.parametric_evaluator, c"DCM_parametric_evaluator");
        // SAFETY: the application registered `f` with the C signature of the field. Each output is null or holds two
        // values.
        curve_values(requested, |a, b, c| unsafe { f(a, b, c, g.as_raw(), t) })
    }

    fn parametric_n_discons(&self, g: AppPtr) -> i32 {
        self.table.parametric_n_discons.map_or(0, |f| {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) }
        })
    }

    fn parametric_discon_data(
        &self,
        g: AppPtr,
        n: i32,
        side: ffi::DCM_discontinuity_side,
        requested: [bool; 4],
    ) -> (f64, CurveValues) {
        let f = self.required(self.table.parametric_discon_data, c"DCM_parametric_discon_data");
        let mut t = 0.0;
        let t_out = if requested[0] {
            &raw mut t
        } else {
            core::ptr::null_mut()
        };
        let wanted = [requested[1], requested[2], requested[3]];
        // SAFETY: the application registered `f` with the C signature of the field. Each output is null or holds its
        // values.
        let values = curve_values(wanted, |a, b, c| unsafe { f(t_out, a, b, c, g.as_raw(), n, side) });
        (t, values)
    }

    fn p_node_discon_side(&self, p: AppPtr) -> ffi::DCM_pn_discon_side {
        self.table
            .p_node_discon_side
            .map_or(ffi::DCM_pn_discon_side::DCM_PN_DEFAULT, |f| {
                // SAFETY: the application registered `f` with the C signature of the field.
                unsafe { f(p.as_raw()) }
            })
    }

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
        let (mut kind, mut start, mut stop) = (
            ffi::DCM_para_ext_type(0),
            ffi::DCM_para_ext_start_type(0),
            ffi::DCM_para_ext_end_type(0),
        );
        let Some(f) = self.table.parametric_extension_data else {
            return (ffi::DCM_para_ext::DCM_PARA_EXT_NONE, kind, start, stop);
        };
        // SAFETY: the application registered `f` with the C signature of the field. Each output holds one value.
        let extended = unsafe { f(&raw mut kind, &raw mut start, &raw mut stop, g.as_raw(), end) };
        (extended, kind, start, stop)
    }

    fn parametric_extension_parameters(&self, g: AppPtr, end: ffi::DCM_para_ext_end) -> [f64; 2] {
        let f = self.required(
            self.table.parametric_extension_parameters,
            c"DCM_parametric_extension_parameters",
        );
        let (mut first, mut second) = (0.0, 0.0);
        // SAFETY: the application registered `f` with the C signature of the field. Each output holds one value.
        unsafe { f(&raw mut first, &raw mut second, g.as_raw(), end) };
        [first, second]
    }

    fn parametric_extension_evaluator(
        &self,
        g: AppPtr,
        t: f64,
        end: ffi::DCM_para_ext_end,
        requested: [bool; 3],
    ) -> CurveValues {
        let f = self.required(
            self.table.parametric_extension_evaluator,
            c"DCM_parametric_extension_evaluator",
        );
        // SAFETY: the application registered `f` with the C signature of the field. Each output is null or holds two
        // values.
        curve_values(requested, |a, b, c| unsafe { f(a, b, c, g.as_raw(), t, end) })
    }

    fn parametric_regenerate(&self, g: AppPtr) {
        let f = self.required(self.table.parametric_regenerate, c"DCM_parametric_regenerate");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(g.as_raw()) };
    }

    fn parametric_undo_regenerate(&self, g: AppPtr) -> bool {
        self.table.parametric_undo_regenerate.is_some_and(|f| {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) != 0 }
        })
    }
}

impl Offsets for CApp {
    fn offset_orientation(&self, offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side {
        let f = self.required(self.table.offset_orientation, c"DCM_offset_orientation");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(offset.as_raw(), parent.as_raw()) }
    }

    fn offset_distance(&self, offset: AppPtr, parent: AppPtr) -> f64 {
        let f = self.required(self.table.offset_distance, c"DCM_offset_distance");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(offset.as_raw(), parent.as_raw()) }
    }

    fn update_offset_data(&self, offset: AppPtr, parent: AppPtr, side: ffi::DCM_offset_side, distance: f64, n: i32) {
        let f = self.required(self.table.update_offset_data, c"DCM_update_offset_data");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(offset.as_raw(), parent.as_raw(), side, distance, n) };
    }
}

impl ValueOutput for CApp {
    fn equal_distance_dimension_point_update(&self, d: AppPtr, g1: AppPtr, g2: AppPtr, point: [f64; 2]) {
        if let Some(f) = self.table.equal_distance_dimension_point_update {
            let mut values = point;
            // SAFETY: the application registered `f` with the C signature of the field. `values` holds two values.
            unsafe { f(values.as_mut_ptr(), d.as_raw(), g1.as_raw(), g2.as_raw()) };
        }
    }

    fn dimension_parameters_update(&self, d: AppPtr, values: [f64; 2]) {
        if let Some(f) = self.table.dimension_parameters_update {
            let mut values = values;
            // SAFETY: the application registered `f` with the C signature of the field. `values` holds two values.
            unsafe { f(d.as_raw(), values.as_mut_ptr()) };
        }
    }

    fn equal_distance_dimension_parameter_update(&self, value: f64, d: AppPtr, g1: AppPtr, g2: AppPtr) {
        if let Some(f) = self.table.equal_distance_dimension_parameter_update {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(value, d.as_raw(), g1.as_raw(), g2.as_raw()) };
        }
    }

    fn winding_angle_new_value(&self, value: f64, d: AppPtr) {
        if let Some(f) = self.table.winding_angle_new_value {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(value, d.as_raw()) };
        }
    }
}

impl StatusOutput for CApp {
    fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        if let Some(f) = self.table.g_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old.into(), new.into(), g.as_raw()) };
        }
    }

    fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        if let Some(f) = self.table.new_underdefined_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old, new, g.as_raw()) };
        }
    }

    fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        if let Some(f) = self.table.v_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old.into(), new.into(), v.as_raw()) };
        }
    }

    fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        if let Some(f) = self.table.p_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old.into(), new.into(), p.as_raw()) };
        }
    }

    fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        if let Some(f) = self.table.d_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old.into(), new.into(), d.as_raw()) };
        }
    }

    fn e_status(&self, old: DNodeStatus, new: DNodeStatus, e: AppPtr) {
        if let Some(f) = self.table.e_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(old.into(), new.into(), e.as_raw()) };
        }
    }

    fn d_satisfied_status(&self, status: SatisfiedStatus, d: AppPtr) {
        if let Some(f) = self.table.d_satisfied_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(status.into(), d.as_raw()) };
        }
    }

    fn r_satisfied_status(&self, status: SatisfiedStatus, r: AppPtr) {
        if let Some(f) = self.table.r_satisfied_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(status.into(), r.as_raw()) };
        }
    }

    fn e_satisfied_status(&self, status: SatisfiedStatus, e: AppPtr) {
        if let Some(f) = self.table.e_satisfied_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(status.into(), e.as_raw()) };
        }
    }

    fn circle_inverted(&self, g: AppPtr) {
        if let Some(f) = self.table.circle_inverted {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) };
        }
    }

    fn circle_just_inverted(&self, g: AppPtr) {
        if let Some(f) = self.table.circle_just_inverted {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) };
        }
    }

    fn spline_status(&self, g: AppPtr) {
        if let Some(f) = self.table.spline_status {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(g.as_raw()) };
        }
    }
}

impl Equations for CApp {
    fn variable_start_value(&self, v: AppPtr) -> f64 {
        let f = self.required(self.table.variable_start_value, c"DCM_variable_start_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(v.as_raw()) }
    }

    fn variable_dist_start_sign(&self, v: AppPtr) -> ffi::DCM_var_dist_sign {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .variable_dist_start_sign
            .map_or(ffi::DCM_var_dist_sign::DCM_VDIST_KEEP, |f| unsafe { f(v.as_raw()) })
    }

    fn variable_new_value(&self, value: f64, v: AppPtr) {
        let f = self.required(self.table.variable_new_value, c"DCM_variable_new_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(value, v.as_raw()) };
    }

    fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .equation_type
            .map_or(ffi::DCM_e_type::DCM_LINEAR_EQUATION, |f| unsafe { f(e.as_raw()) })
    }

    fn equation_constant_value(&self, e: AppPtr) -> f64 {
        let f = self.required(self.table.equation_constant_value, c"DCM_equation_constant_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(e.as_raw()) }
    }

    fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64 {
        let f = self.required(self.table.equation_coefficient_value, c"DCM_equation_coefficient_value");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(e.as_raw(), v.as_raw(), c.as_raw()) }
    }

    /// The callback can call `DCM_value` on this system: refer to [`crate::solve_values`]. The residual is 0.0 if the
    /// callback does not write it.
    fn equation_residual(&self, e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64) {
        let f = self.required(self.table.equation_residual, c"DCM_equation_residual");
        let mut r = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. The residual is writable.
        let status = crate::solve_values::with_values(self, values, || unsafe { f(e.as_raw(), &raw mut r) });
        (status, r)
    }

    fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let Some(f) = self.table.equation_derivative_value else {
            return (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0);
        };
        let mut d = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. The derivative is writable.
        let status = unsafe { f(e.as_raw(), v.as_raw(), c.as_raw(), &raw mut d) };
        (status, d)
    }

    fn variable_angle_value(&self, v: AppPtr) -> (ffi::DCM_variable_angle_return, f64) {
        // The library writes 0.0 into the value before the call (0xb7b790).
        let mut value = 0.0;
        let Some(f) = self.table.variable_angle_value else {
            return (ffi::DCM_variable_angle_return::DCM_VARIABLE_ANGLE_KEEP, value);
        };
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let code = unsafe { f(v.as_raw(), &raw mut value) };
        (code, value)
    }

    fn equation_p_node_derivative_value(&self, e: AppPtr, p: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let Some(f) = self.table.equation_p_node_derivative_value else {
            return (ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0);
        };
        let mut d = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. The derivative is writable.
        let status = unsafe { f(e.as_raw(), p.as_raw(), c.as_raw(), &raw mut d) };
        (status, d)
    }

    fn inequality_minimum(&self, e: AppPtr) -> Option<f64> {
        let f = self.required(self.table.inequality_minimum, c"DCM_inequality_minimum");
        let mut value = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let found = unsafe { f(&raw mut value, e.as_raw()) };
        (found != 0).then_some(value)
    }

    fn inequality_maximum(&self, e: AppPtr) -> Option<f64> {
        let f = self.required(self.table.inequality_maximum, c"DCM_inequality_maximum");
        let mut value = 0.0;
        // SAFETY: the application registered `f` with the C signature of the field. `value` is one writable value.
        let found = unsafe { f(&raw mut value, e.as_raw()) };
        (found != 0).then_some(value)
    }
}

impl Patterns for CApp {
    fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32 {
        let f = self.required(self.table.pattern_multiplier, c"DCM_pattern_multiplier");
        // SAFETY: the application registered `f` with the C signature of the field.
        unsafe { f(d.as_raw(), g1.as_raw(), g2.as_raw()) }
    }

    fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32) {
        let f = self.required(self.table.pattern_2d_multipliers, c"DCM_pattern_2d_multipliers");
        let (mut m1, mut m2) = (0, 0);
        // SAFETY: the application registered `f` with the C signature of the field. The two outputs are writable.
        unsafe { f(d.as_raw(), g1.as_raw(), g2.as_raw(), &raw mut m1, &raw mut m2) };
        (m1, m2)
    }

    fn pattern_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64) {
        // The method 0x549990 writes 0.0 into the value before the call.
        let mut value = 0.0;
        let code = self.table.pattern_start_value.map_or(
            ffi::DCM_pattern_start_value_return::DCM_PATTERN_START_VALUE_DEFAULT,
            // SAFETY: the application registered the function with the C signature of the field.
            |f| unsafe { f(&raw mut value, pattern.as_raw()) },
        );
        (code, value)
    }

    fn pattern_2d_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64) {
        let (mut value1, mut value2) = (0.0, 0.0);
        let code = self.table.pattern_2d_start_value.map_or(
            ffi::DCM_pattern_start_value_return::DCM_PATTERN_START_VALUE_DEFAULT,
            // SAFETY: the application registered the function with the C signature of the field.
            |f| unsafe { f(&raw mut value1, &raw mut value2, pattern.as_raw()) },
        );
        (code, value1, value2)
    }

    fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        if let Some(f) = self.table.pattern_value_update {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(pattern.as_raw(), value) };
        }
    }

    fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        if let Some(f) = self.table.pattern_2d_value_update {
            // SAFETY: the application registered `f` with the C signature of the field.
            unsafe { f(pattern.as_raw(), value1, value2) };
        }
    }

    fn circular_pattern_alignment(&self, pattern: AppPtr) -> ffi::DCM_circ_patt_alignment {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table
            .circular_pattern_alignment
            .map_or(ffi::DCM_circ_patt_alignment(0), |f| unsafe { f(pattern.as_raw()) })
    }
}

impl Control for CApp {
    fn abort_dcm(&self, ds: AppPtr) -> bool {
        if let Some(f) = self.table.abort_dcm {
            // SAFETY: the application registered `f` with the C signature of the field.
            let answer = unsafe { f(ds.as_raw()) };
            // The library reads a 32-bit `DCM_logical` (method 0x547960), thus the truncation.
            answer as i32 != 0
        } else {
            // With the default `abort_dcm`, the method calls the deprecated `abort` if it has a function (0x547960).
            self.abort()
        }
    }

    fn abort(&self) -> bool {
        // SAFETY: the application registered the function with the C signature of the field.
        self.table.abort.is_some_and(|f| unsafe { f() } != 0)
    }

    fn erased_node(&self, kind: NodeType, node: AnyNode, app: AppPtr) {
        let taken = self.handles().take(node);
        let Some(mut anchor) = taken else {
            fatal(
                "DCM_erased_node",
                &format!("the core erased the node {node:?}, which has no C pointer"),
            )
        };
        if let Some(f) = self.table.erased_node {
            // SAFETY: the application registered `f` with the C signature of the field. The anchor stays allocated
            // until the call returns, thus no other node has its address during the call.
            unsafe { f(kind.into(), anchor.pointer(), app.as_raw()) };
        }
    }

    /// The core calls this method only in the parallel mode of option 10400. With no function, the default
    /// `singlethread_run_multiple_tasks` (0x5410e0) runs no task and gives `DCM_F_OUTCOME_NOT_REGISTERED`.
    ///
    /// The method gives the registered function a [`CTasks`] as the task set. `DCM_run_single_task` runs no task
    /// (refer to [`crate::tasks`]). `DCM2_task_manager::call_frustum` (0xaeb470) changes a result of 4 or more (an
    /// unsigned compare) to 2, `DCM_F_OUTCOME_NOT_IMPLEMENTED`.
    ///
    /// # Panics
    ///
    /// After the call, if the application asked for a task: the port has no parallel solve (task B.8). The C function
    /// of the system catches the panic.
    fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        let Some(f) = self.table.run_multiple_tasks else {
            return FOutcome::NotRegistered;
        };
        let set = CTasks::new(tasks);
        // SAFETY: the application registered `f` with the C signature of the field. `set` stays on this stack until
        // the call returns, thus `DCM_run_single_task` can read it during the call.
        let result = unsafe { f(ds.as_raw(), set.count(), set.as_ptr()) };
        if let Some(index) = set.requested() {
            panic!(
                "DCM_run_single_task: the application asked for the task {index}, and the parallel solve of the \
                 partitions comes with task B.8"
            );
        }
        let value = if (0..4).contains(&result.0) { result.0 } else { 2 };
        FOutcome::try_from(ffi::DCM_f_outcome(value)).unwrap_or_else(|_| unknown_value("DCM_run_multiple_tasks", value))
    }

    fn integration_debug_message(&self, ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.route_message(ds, kind.into(), text1, text2);
    }

    fn debug_message(&self, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        if let Some(f) = self.table.debug_message {
            // SAFETY: the application registered `f` with the C signature of the field. The texts are zero-terminated.
            unsafe { f(kind.into(), text1.as_ptr(), text2.as_ptr()) };
        }
    }

    /// Return the address in the field `field` of the registered table, or 0 for a null field or an unknown name.
    /// O(n) in the 122 fields.
    fn registered_function(&self, field: &str) -> usize {
        let Some(index) = dcm_frustum::FIELDS.iter().position(|known| known.name == field) else {
            return 0;
        };
        // SAFETY: the table has 122 fields of 8 bytes in the order of `FIELDS` (the test `fields_agree_with_the_table`
        // of dcm-frustum), and each field is an `Option` of a function pointer with the null value for `None`.
        let words: &[usize; 122] = unsafe { &*(&raw const self.table).cast() };
        words[index]
    }

    /// Return the C pointer of a live node, or the default value of the trait for a node with no C pointer. O(1).
    fn journal_node_pointer(&self, node: AnyNode) -> usize {
        let address = self.handles.borrow().address(node);
        address.unwrap_or_else(|| {
            fatal(
                "the journal",
                &format!("the core gave the node {node:?}, which has no C pointer"),
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A `symmetry_alignment` callback that gives 2 for each dimension.
    unsafe extern "C" fn symmetry_two(_: *mut c_void) -> ffi::DCM_sym_alignment {
        ffi::DCM_sym_alignment(2)
    }

    #[test]
    fn a_registered_symmetry_alignment_gets_the_call() {
        let mut app = CApp::default();
        assert_eq!(app.symmetry_alignment(AppPtr::NULL), ffi::DCM_sym_alignment(0));
        app.register(DCM_frustum_functions {
            symmetry_alignment: Some(symmetry_two),
            ..DCM_frustum_functions::default()
        });
        assert_eq!(app.symmetry_alignment(AppPtr::NULL), ffi::DCM_sym_alignment(2));
    }

    /// Write 1 thru 6 into the three outputs of an evaluator that are not null, and t into the first value.
    ///
    /// # Safety
    ///
    /// Each pointer must be null or point to two writable values.
    unsafe fn write_curve(a: *mut f64, b: *mut f64, c: *mut f64, t: f64) {
        for (pointer, first) in [(a, 1.0), (b, 3.0), (c, 5.0)] {
            if !pointer.is_null() {
                // SAFETY: the caller guarantees room for two values.
                unsafe { pointer.cast::<[f64; 2]>().write([first + t, first + 1.0]) };
            }
        }
    }

    /// A `parametric_evaluator` that writes the values of [`write_curve`].
    unsafe extern "C" fn evaluator(a: *mut f64, b: *mut f64, c: *mut f64, _: *mut c_void, t: f64) {
        // SAFETY: the adapter gives null or room for two values.
        unsafe { write_curve(a, b, c, t) };
    }

    /// A `parametric_discon_data` that writes the parameter 0.5 + n and the values of [`write_curve`].
    unsafe extern "C" fn discon_data(
        t: *mut f64,
        a: *mut f64,
        b: *mut f64,
        c: *mut f64,
        _: *mut c_void,
        n: core::ffi::c_int,
        _: ffi::DCM_discontinuity_side,
    ) {
        if !t.is_null() {
            // SAFETY: the adapter gives null or room for one value.
            unsafe { t.write(0.5 + f64::from(n)) };
        }
        // SAFETY: the adapter gives null or room for two values.
        unsafe { write_curve(a, b, c, 0.0) };
    }

    /// A `parametric_limits` that gives `DCM_FALSE` and writes nothing.
    unsafe extern "C" fn no_limits(_: *mut f64, _: *mut f64, _: *mut c_void) -> core::ffi::c_int {
        0
    }

    #[test]
    fn the_curve_callbacks_give_null_for_an_output_that_is_not_requested() {
        let mut app = CApp::default();
        let g = AppPtr::NULL;
        let end = ffi::DCM_para_ext_end::DCM_PARA_EXT_END_MAX;
        assert_eq!(app.parametric_n_discons(g), 0);
        assert_eq!(app.p_node_discon_side(g), ffi::DCM_pn_discon_side::DCM_PN_DEFAULT);
        assert_eq!(
            app.parametric_extension_data(g, end).0,
            ffi::DCM_para_ext::DCM_PARA_EXT_NONE
        );
        assert!(!app.parametric_undo_regenerate(g));
        app.register(DCM_frustum_functions {
            parametric_evaluator: Some(evaluator),
            parametric_discon_data: Some(discon_data),
            parametric_limits: Some(no_limits),
            ..DCM_frustum_functions::default()
        });
        assert_eq!(
            app.parametric_evaluator(g, 0.25, [true, true, false]),
            [[1.25, 2.0], [3.25, 4.0], [0.0, 0.0]]
        );
        assert_eq!(
            app.parametric_evaluator(g, 0.0, [true, false, true]),
            [[1.0, 2.0], [0.0, 0.0], [5.0, 6.0]]
        );
        assert_eq!(
            app.parametric_discon_data(
                g,
                2,
                ffi::DCM_discontinuity_side::DCM_DS_LOWER,
                [true, false, false, false]
            ),
            (2.5, [[0.0; 2]; 3])
        );
        assert_eq!(
            app.parametric_discon_data(
                g,
                2,
                ffi::DCM_discontinuity_side::DCM_DS_UPPER,
                [false, true, true, true]
            ),
            (0.0, [[1.0, 2.0], [3.0, 4.0], [5.0, 6.0]])
        );
        assert_eq!(app.parametric_limits(g), None);
    }

    /// A set of two tasks that must not run.
    struct TwoTasks;

    impl TaskSet for TwoTasks {
        fn count(&self) -> usize {
            2
        }

        fn run(&self, _: usize) -> dcm_types::enums::TaskOutcome {
            unreachable!("the adapter runs no task")
        }
    }

    /// A `run_multiple_tasks` that runs no task and gives 7, which `call_frustum` changes to 2.
    unsafe extern "C" fn tasks_seven(_: *mut c_void, n: core::ffi::c_int, _: *mut c_void) -> ffi::DCM_f_outcome {
        ffi::DCM_f_outcome(5 + n)
    }

    /// A `run_multiple_tasks` that asks for the last task.
    unsafe extern "C" fn tasks_last(_: *mut c_void, n: core::ffi::c_int, tasks: *mut c_void) -> ffi::DCM_f_outcome {
        // SAFETY: `tasks` is the task set of the call in progress.
        unsafe { crate::tasks::DCM_run_single_task(core::ptr::null_mut(), tasks, n - 1) };
        ffi::DCM_f_outcome::DCM_F_OUTCOME_OK
    }

    #[test]
    fn run_multiple_tasks_continues_in_series_or_stops_at_a_task() {
        let mut app = CApp::default();
        assert_eq!(app.run_multiple_tasks(AppPtr::NULL, &TwoTasks), FOutcome::NotRegistered);
        app.register(DCM_frustum_functions {
            run_multiple_tasks: Some(tasks_seven),
            ..DCM_frustum_functions::default()
        });
        assert_eq!(
            app.run_multiple_tasks(AppPtr::NULL, &TwoTasks),
            FOutcome::NotImplemented
        );
        app.register(DCM_frustum_functions {
            run_multiple_tasks: Some(tasks_last),
            ..DCM_frustum_functions::default()
        });
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            app.run_multiple_tasks(AppPtr::NULL, &TwoTasks)
        }));
        let text = stop.expect_err("the adapter stops at the task");
        assert!(text.downcast_ref::<String>().is_some_and(|t| t.contains("task 1")));
    }
}
