//! The adapter that calls the application frustum: `frus_app`, `frus_manager`, `frus_maths`.
//!
//! [`AppFrustum`] is the port of `DCM2_application_frustum` (unit `frus_app.cpp`, 0x540e30 thru 0x553110): the
//! [`System`](crate::system::System) holds the application in it, thus each call of the core to a callback goes
//! through it. It dereferences to the application, thus the core and the layers above it use the application as
//! before.
//!
//! Each callback of the original takes a journal line number, also with no open journal, and writes two journal lines
//! (notes, section 125.5). The adapter does the same for the callbacks of [`PORTED`]. Each other callback takes a line
//! number, and it stops the process with a named panic if the journal is open with the frustum lines on, because the
//! port has no form of its lines.

use core::ffi::CStr;
use core::ops::{Deref, DerefMut};

use d3u::journal::{Call, Journaller};
use dcm_frustum::FIELDS;
use dcm_frustum::app::{
    Application, Control, DimensionRead, DirectedDistance, Ellipses, Equations, GeometryOutput, GeometryProperty,
    GeometryRead, HelpParameters, Patterns, Resolution, StatusOutput, TaskSet, VariableValues,
};
use dcm_types::enums::{DNodeStatus, DType, DebugMessageType, FOutcome, GNodeStatus, GType, NodeType, SatisfiedStatus};
use dcm_types::handles::AnyNode;
use dcm_types::{AppPtr, ffi, texts};

/// The comment of a call of a default function (69 functions of `frus_app.cpp` hold the text).
pub const DEFAULT_COMMENT: &str = "No function registered - using default.";

/// The callbacks whose journal lines have a port, by the field name.
pub const PORTED: [&str; 23] = [
    "abort_dcm",
    "circle_allow_inversion",
    "circle_allow_zero_radius",
    "circle_center",
    "circle_radius",
    "d_status",
    "dimension_half_space",
    "dimension_rigid",
    "dimension_type",
    "dimension_value",
    "directed_distance",
    "erased_node",
    "g_identify",
    "g_status",
    "g_transform_bias",
    "line_direction",
    "line_point",
    "new_underdefined_status",
    "point_point",
    "set_radius",
    "spline_changed",
    "symmetry_alignment",
    "transform",
];

/// Return `true` if the library has a default function for the field `field`. O(n) in the 122 fields.
fn has_default(field: &str) -> bool {
    FIELDS
        .iter()
        .any(|known| known.name == field && known.default.is_some())
}

/// The application of a system with the journal of its calls: `DCM2_application_frustum`.
#[derive(Debug, Default)]
pub struct AppFrustum<F> {
    /// The application
    app: F,
    /// The journaller of the system (manager globals +0)
    journal: Journaller,
    /// The address of the system object in the API lines (`D3U_journal` +16). 0 gives the address of the journaller
    system: usize,
}

impl<F> Deref for AppFrustum<F> {
    type Target = F;

    fn deref(&self) -> &F {
        &self.app
    }
}

impl<F> DerefMut for AppFrustum<F> {
    fn deref_mut(&mut self) -> &mut F {
        &mut self.app
    }
}

impl<F> AppFrustum<F> {
    /// Hold `app` with a new journaller.
    pub fn new(app: F) -> Self {
        Self {
            app,
            journal: Journaller::default(),
            system: 0,
        }
    }

    /// Return the application.
    pub fn into_inner(self) -> F {
        self.app
    }

    /// Return the address of the application in the adapter at `this`. The function makes no reference to the
    /// adapter, thus it is correct also during a call that holds a reference.
    ///
    /// # Safety
    ///
    /// `this` must point to a live adapter.
    pub const unsafe fn app_of(this: *const Self) -> *const F {
        // SAFETY: the caller guarantees a live adapter, and the place projection makes no reference.
        unsafe { &raw const (*this).app }
    }

    /// Return the journaller of the system.
    pub const fn journaller(&self) -> &Journaller {
        &self.journal
    }

    /// Return the address of the system object that the API lines write: the address of `set_journal_system`, or the
    /// address of the journaller.
    pub fn journal_system(&self) -> usize {
        if self.system == 0 {
            self.journal.address()
        } else {
            self.system
        }
    }

    /// Set the address of the system object that the API lines write, for example the `dimension_system *` of the C
    /// interface.
    pub const fn set_journal_system(&mut self, address: usize) {
        self.system = address;
    }
}

impl<F: Application> AppFrustum<F> {
    /// Start the journal call of the callback `name`.
    fn frustum(&self, name: &'static str) -> Call {
        self.journal.frustum_call(name)
    }

    /// Write the comment of a default function, if the call writes lines, the application registered no function for
    /// `field`, and the library has a default for it.
    fn default_comment(&self, call: &Call, field: &str) {
        if call.writes() && self.app.registered_function(field) == 0 && has_default(field) {
            call.comment(DEFAULT_COMMENT);
        }
    }

    /// Take the line number of a callback with no port of its lines, and stop if the call writes lines.
    ///
    /// # Panics
    ///
    /// If the journal is open with the frustum lines on.
    fn unported(&self, name: &'static str) {
        let call = self.frustum(name);
        assert!(
            !call.writes(),
            "the journal lines of the callback {name} (frus_app.cpp) have no port (task B.7, part a)"
        );
    }

    /// Write the two lines of a callback with one application pointer and a result, around `run`.
    fn one_pointer<R>(
        &self,
        name: &'static str,
        p: AppPtr,
        run: impl FnOnce() -> R,
        result: impl FnOnce(&mut d3u::journal::Line<'_>, &R),
    ) -> R {
        let mut call = self.frustum(name);
        call.line(|l| {
            l.pointer(p.addr());
        });
        self.default_comment(&call, &name[4..]);
        let value = run();
        call.line(|l| {
            l.pointer(p.addr()).returning();
            result(l, &value);
        });
        value
    }

    /// Write the two lines of a callback with an output vector and an application pointer, around `run`.
    fn vector_out(&self, name: &'static str, p: AppPtr, run: impl FnOnce() -> [f64; 2]) -> [f64; 2] {
        let mut call = self.frustum(name);
        let out = [0.0_f64; 2];
        call.line(|l| {
            l.pointer(out.as_ptr().addr()).pointer(p.addr());
        });
        let value = run();
        call.line(|l| {
            l.vector(&value).pointer(p.addr());
        });
        value
    }

    /// Write the two equal lines of a callback with no result, around `run`.
    fn same_lines(&self, name: &'static str, write: impl Fn(&mut d3u::journal::Line<'_>), run: impl FnOnce()) {
        let mut call = self.frustum(name);
        call.line(&write);
        self.default_comment(&call, &name[4..]);
        run();
        call.line(&write);
    }
}

impl<F: Application> GeometryRead for AppFrustum<F> {
    fn g_identify(&self, g: AppPtr) -> GType {
        self.one_pointer(
            "DCM_g_identify",
            g,
            || self.app.g_identify(g),
            |l, &t| {
                let value = ffi::DCM_g_type::from(t).0;
                l.enumeration(texts::DCM_g_type(value), value);
            },
        )
    }

    fn point_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_point_point", g, || self.app.point_point(g))
    }

    fn line_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_line_point", g, || self.app.line_point(g))
    }

    fn line_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_line_direction", g, || self.app.line_direction(g))
    }

    fn circle_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_circle_center", g, || self.app.circle_center(g))
    }

    fn circle_radius(&self, g: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_circle_radius",
            g,
            || self.app.circle_radius(g),
            |l, &r| {
                l.double(r);
            },
        )
    }
}

impl<F: Application> DimensionRead for AppFrustum<F> {
    fn dimension_type(&self, d: AppPtr) -> DType {
        self.one_pointer(
            "DCM_dimension_type",
            d,
            || self.app.dimension_type(d),
            |l, &t| {
                let value = ffi::DCM_d_type::from(t).0;
                l.enumeration(texts::DCM_d_type(value), value);
            },
        )
    }

    fn dimension_value(&self, d: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_dimension_value",
            d,
            || self.app.dimension_value(d),
            |l, &v| {
                l.double(v);
            },
        )
    }

    fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]> {
        self.unported("DCM_dimension_point");
        self.app.dimension_point(d, g)
    }

    fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
        let mut call = self.frustum("DCM_directed_distance");
        let (direction, line) = ([0.0_f64; 2], [0_usize; 1]);
        let outputs = (direction.as_ptr().addr(), line.as_ptr().addr());
        call.line(|l| {
            l.pointer(d.addr()).pointer(outputs.0).pointer(outputs.1);
        });
        self.default_comment(&call, "directed_distance");
        let answer = self.app.directed_distance(d);
        let kind = answer.kind.0;
        assert!(
            kind == 0 || !call.writes(),
            "directed_distance (0x543030): the journal lines of the directed type {kind} have no port (task B.7)"
        );
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(outputs.0)
                .pointer(outputs.1)
                .returning()
                .enumeration(texts::DCM_directed_type(kind), kind);
        });
        answer
    }

    fn equal_distance_dimension_point(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]> {
        self.unported("DCM_equal_distance_dimension_point");
        self.app.equal_distance_dimension_point(d, g1, g2)
    }

    fn winding_angle_start_value(&self, d: AppPtr) -> (i32, f64) {
        self.unported("DCM_winding_angle_start_value");
        self.app.winding_angle_start_value(d)
    }

    fn dimension_parameters(&self, d: AppPtr) -> [f64; 2] {
        self.unported("DCM_dimension_parameters");
        self.app.dimension_parameters(d)
    }

    fn equal_distance_dimension_parameter(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (ffi::DCM_equal_distance_parameter, f64) {
        self.unported("DCM_equal_distance_dimension_parameter");
        self.app.equal_distance_dimension_parameter(d, g1, g2)
    }

    fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        self.unported("DCM_ellipse_dimension_parameter");
        self.app.ellipse_dimension_parameter(d, g)
    }
}

impl<F: Application> Resolution for AppFrustum<F> {
    fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.unported("DCM_dd_alignment");
        self.app.dd_alignment(d)
    }

    fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.unported("DCM_dimension_alignment");
        self.app.dimension_alignment(d)
    }

    fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        self.one_pointer(
            "DCM_symmetry_alignment",
            d,
            || self.app.symmetry_alignment(d),
            |l, a| {
                l.enumeration(texts::DCM_sym_alignment(a.0), a.0);
            },
        )
    }

    fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        self.unported("DCM_tangent_alignment");
        self.app.tangent_alignment(d)
    }

    fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        self.unported("DCM_normal_alignment");
        self.app.normal_alignment(d, g1, g2)
    }

    fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        self.one_pointer(
            "DCM_dimension_rigid",
            d,
            || self.app.dimension_rigid(d),
            |l, r| {
                l.enumeration(texts::DCM_d_rigidity(r.0), r.0);
            },
        )
    }

    fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let mut call = self.frustum("DCM_dimension_half_space");
        let out = [0_i32; 2];
        let pointers = [
            if want.0 { out.as_ptr().addr() } else { 0 },
            if want.1 { out[1..].as_ptr().addr() } else { 0 },
        ];
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(g1.addr())
                .pointer(g2.addr())
                .pointer(pointers[0])
                .pointer(pointers[1]);
        });
        self.default_comment(&call, "dimension_half_space");
        let answer = self.app.dimension_half_space(d, g1, g2, want);
        call.line(|l| {
            l.pointer(d.addr()).pointer(g1.addr()).pointer(g2.addr());
            for (pointer, value) in pointers.into_iter().zip([answer.0.0, answer.1.0]) {
                if pointer == 0 {
                    l.pointer(0);
                } else {
                    l.contents_enum(texts::DCM_half_space(value), value);
                }
            }
        });
        answer
    }
}

impl<F: Application> GeometryProperty for AppFrustum<F> {
    fn g_transform_bias(&self, g: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let mut call = self.frustum("DCM_g_transform_bias");
        let weight = [0.0_f64; 1];
        call.line(|l| {
            l.pointer(g.addr()).pointer(weight.as_ptr().addr());
        });
        self.default_comment(&call, "g_transform_bias");
        let answer = self.app.g_transform_bias(g);
        call.line(|l| {
            l.pointer(g.addr())
                .contents_double(answer.1)
                .returning()
                .enumeration(texts::DCM_transform_bias(answer.0.0), answer.0.0);
        });
        answer
    }

    fn circle_allow_zero_radius(&self, g: AppPtr) -> ffi::DCM_allow_zero_radius {
        self.one_pointer(
            "DCM_circle_allow_zero_radius",
            g,
            || self.app.circle_allow_zero_radius(g),
            |l, a| {
                l.enumeration(texts::DCM_allow_zero_radius(a.0), a.0);
            },
        )
    }

    fn circle_allow_inversion(&self, g: AppPtr) -> ffi::DCM_allow_circle_inversion {
        self.one_pointer(
            "DCM_circle_allow_inversion",
            g,
            || self.app.circle_allow_inversion(g),
            |l, a| {
                l.enumeration(texts::DCM_allow_circle_inversion(a.0), a.0);
            },
        )
    }

    fn v_transform_bias(&self, v: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        self.unported("DCM_v_transform_bias");
        self.app.v_transform_bias(v)
    }

    fn relative_transform_transform(&self, r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        self.unported("DCM_relative_transform_transform");
        self.app.relative_transform_transform(r)
    }

    fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        self.unported("DCM_copy_transform");
        self.app.copy_transform(copy, original)
    }
}

impl<F: Application> GeometryOutput for AppFrustum<F> {
    fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.transform(matrix).pointer(g.addr());
        };
        self.same_lines("DCM_transform", write, || self.app.transform(g, matrix));
    }

    fn set_radius(&self, g: AppPtr, radius: f64) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(radius).pointer(g.addr());
        };
        self.same_lines("DCM_set_radius", write, || self.app.set_radius(g, radius));
    }

    fn update_copy_transform(&self, copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]) {
        self.unported("DCM_update_copy_transform");
        self.app.update_copy_transform(copy, original, matrix);
    }

    fn spline_changed(&self, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g.addr());
        };
        self.same_lines("DCM_spline_changed", write, || self.app.spline_changed(g));
    }
}

impl<F: Application> Ellipses for AppFrustum<F> {
    fn ellipse_center(&self, g: AppPtr) -> [f64; 2] {
        self.unported("DCM_ellipse_center");
        self.app.ellipse_center(g)
    }

    fn ellipse_direction(&self, g: AppPtr) -> [f64; 2] {
        self.unported("DCM_ellipse_direction");
        self.app.ellipse_direction(g)
    }

    fn ellipse_major_radius(&self, g: AppPtr) -> f64 {
        self.unported("DCM_ellipse_major_radius");
        self.app.ellipse_major_radius(g)
    }

    fn ellipse_minor_radius(&self, g: AppPtr) -> f64 {
        self.unported("DCM_ellipse_minor_radius");
        self.app.ellipse_minor_radius(g)
    }

    fn set_major_radius(&self, g: AppPtr, radius: f64) {
        self.unported("DCM_set_major_radius");
        self.app.set_major_radius(g, radius);
    }

    fn set_minor_radius(&self, g: AppPtr, radius: f64) {
        self.unported("DCM_set_minor_radius");
        self.app.set_minor_radius(g, radius);
    }
}

impl<F: Application> HelpParameters for AppFrustum<F> {
    fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64 {
        self.unported("DCM_dimension_parameter");
        self.app.dimension_parameter(d, g)
    }

    fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]) {
        self.unported("DCM_dimension_point_update");
        self.app.dimension_point_update(d, g, point);
    }

    fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr) {
        self.unported("DCM_dimension_parameter_update");
        self.app.dimension_parameter_update(value, d, g);
    }
}

impl<F: Application> StatusOutput for AppFrustum<F> {
    fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        let (a, b) = (ffi::g_node_status::from(old).0, ffi::g_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::g_node_status(a), a)
                .enumeration(texts::g_node_status(b), b)
                .pointer(g.addr());
        };
        self.same_lines("DCM_g_status", write, || self.app.g_status(old, new, g));
    }

    fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.bits(u32::from_ne_bytes(old.to_ne_bytes()), texts::DCM_underdefined_g_status)
                .bits(u32::from_ne_bytes(new.to_ne_bytes()), texts::DCM_underdefined_g_status)
                .pointer(g.addr());
        };
        self.same_lines("DCM_new_underdefined_status", write, || {
            self.app.new_underdefined_status(old, new, g);
        });
    }

    fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        self.unported("DCM_v_status");
        self.app.v_status(old, new, v);
    }

    fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        self.unported("DCM_p_status");
        self.app.p_status(old, new, p);
    }

    fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        let (a, b) = (ffi::d_node_status::from(old).0, ffi::d_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::d_node_status(a), a)
                .enumeration(texts::d_node_status(b), b)
                .pointer(d.addr());
        };
        self.same_lines("DCM_d_status", write, || self.app.d_status(old, new, d));
    }

    fn e_status(&self, old: DNodeStatus, new: DNodeStatus, e: AppPtr) {
        self.unported("DCM_e_status");
        self.app.e_status(old, new, e);
    }

    fn d_satisfied_status(&self, status: SatisfiedStatus, d: AppPtr) {
        self.unported("DCM_d_satisfied_status");
        self.app.d_satisfied_status(status, d);
    }

    fn r_satisfied_status(&self, status: SatisfiedStatus, r: AppPtr) {
        self.unported("DCM_r_satisfied_status");
        self.app.r_satisfied_status(status, r);
    }

    fn e_satisfied_status(&self, status: SatisfiedStatus, e: AppPtr) {
        self.unported("DCM_e_satisfied_status");
        self.app.e_satisfied_status(status, e);
    }

    fn circle_inverted(&self, g: AppPtr) {
        self.unported("DCM_circle_inverted");
        self.app.circle_inverted(g);
    }

    fn circle_just_inverted(&self, g: AppPtr) {
        self.unported("DCM_circle_just_inverted");
        self.app.circle_just_inverted(g);
    }

    fn spline_status(&self, g: AppPtr) {
        self.unported("DCM_spline_status");
        self.app.spline_status(g);
    }
}

impl<F: Application> Control for AppFrustum<F> {
    fn abort_dcm(&self, ds: AppPtr) -> bool {
        self.one_pointer(
            "DCM_abort_dcm",
            ds,
            || self.app.abort_dcm(ds),
            |l, &stop| {
                l.boolean(i32::from(stop));
            },
        )
    }

    fn abort(&self) -> bool {
        self.unported("DCM_abort");
        self.app.abort()
    }

    fn erased_node(&self, kind: NodeType, node: AnyNode, app: AppPtr) {
        let value = ffi::DCM_node_type::from(kind).0;
        let pointer = self.app.journal_node_pointer(node);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::DCM_node_type(value), value)
                .pointer(pointer)
                .pointer(app.addr());
        };
        self.same_lines("DCM_erased_node", write, || self.app.erased_node(kind, node, app));
    }

    fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        self.unported("DCM_run_multiple_tasks");
        self.app.run_multiple_tasks(ds, tasks)
    }

    fn integration_debug_message(&self, ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.unported("DCM_integration_debug_message");
        self.app.integration_debug_message(ds, kind, text1, text2);
    }

    fn debug_message(&self, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.unported("DCM_debug_message");
        self.app.debug_message(kind, text1, text2);
    }

    fn registered_function(&self, field: &str) -> usize {
        self.app.registered_function(field)
    }

    fn journal_node_pointer(&self, node: AnyNode) -> usize {
        self.app.journal_node_pointer(node)
    }
}

impl<F: Application> Equations for AppFrustum<F> {
    fn variable_start_value(&self, v: AppPtr) -> f64 {
        self.unported("DCM_variable_start_value");
        self.app.variable_start_value(v)
    }

    fn variable_dist_start_sign(&self, v: AppPtr) -> ffi::DCM_var_dist_sign {
        self.unported("DCM_variable_dist_start_sign");
        self.app.variable_dist_start_sign(v)
    }

    fn variable_new_value(&self, value: f64, v: AppPtr) {
        self.unported("DCM_variable_new_value");
        self.app.variable_new_value(value, v);
    }

    fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        self.unported("DCM_equation_type");
        self.app.equation_type(e)
    }

    fn equation_constant_value(&self, e: AppPtr) -> f64 {
        self.unported("DCM_equation_constant_value");
        self.app.equation_constant_value(e)
    }

    fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64 {
        self.unported("DCM_equation_coefficient_value");
        self.app.equation_coefficient_value(e, v, c)
    }

    fn equation_residual(&self, e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64) {
        self.unported("DCM_equation_residual");
        self.app.equation_residual(e, values)
    }

    fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        self.unported("DCM_equation_derivative_value");
        self.app.equation_derivative_value(e, v, c)
    }
}

impl<F: Application> Patterns for AppFrustum<F> {
    fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32 {
        self.unported("DCM_pattern_multiplier");
        self.app.pattern_multiplier(d, g1, g2)
    }

    fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32) {
        self.unported("DCM_pattern_2d_multipliers");
        self.app.pattern_2d_multipliers(d, g1, g2)
    }

    fn pattern_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64) {
        self.unported("DCM_pattern_start_value");
        self.app.pattern_start_value(pattern)
    }

    fn pattern_2d_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64) {
        self.unported("DCM_pattern_2d_start_value");
        self.app.pattern_2d_start_value(pattern)
    }

    fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        self.unported("DCM_pattern_value_update");
        self.app.pattern_value_update(pattern, value);
    }

    fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        self.unported("DCM_pattern_2d_value_update");
        self.app.pattern_2d_value_update(pattern, value1, value2);
    }

    fn circular_pattern_alignment(&self, pattern: AppPtr) -> ffi::DCM_circ_patt_alignment {
        self.unported("DCM_circular_pattern_alignment");
        self.app.circular_pattern_alignment(pattern)
    }
}
