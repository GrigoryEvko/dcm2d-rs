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
use core::ptr::NonNull;

use d3u::journal::{Call, Journaller};
use dcm_frustum::FIELDS;
use dcm_frustum::app::{
    Application, Control, DimensionRead, DirectedDistance, Ellipses, Equations, GeometryOutput, GeometryProperty,
    GeometryRead, HelpParameters, Patterns, Resolution, StatusOutput, TaskSet, ValueOutput, VariableValues,
};
use dcm_frustum::app::{ConicUpdateAnswer, CurveValues, Offsets, Parametrics};
use dcm_types::enums::{DNodeStatus, DType, DebugMessageType, FOutcome, GNodeStatus, GType, NodeType, SatisfiedStatus};
use dcm_types::handles::AnyNode;
use dcm_types::{AppPtr, ffi, texts};

use crate::construct::geometry::{FrustumRead, take_frustum_reads};

mod automatic;

/// The comment of a call of a default function (69 functions of `frus_app.cpp` hold the text).
pub const DEFAULT_COMMENT: &str = "No function registered - using default.";

/// The callbacks whose journal lines have a port, by the field name.
pub const PORTED: [&str; 30] = [
    "dimension_point",
    "pattern_multiplier",
    "pattern_2d_multipliers",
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
    "dimension_alignment",
    "v_status",
    "v_transform_bias",
    "variable_dist_start_sign",
];

/// The callbacks with no port of their lines whose default calls of the port have the count of the original: the
/// call of a default takes one line number with no guess (refer to `AppFrustum::unported`).
///
/// Each method of `frus_app.cpp` for these fields calls `next_line` (0xb6aff0) one time before the default, for
/// example `pattern_start_value` (0x549990) and `tangent_alignment` (0x5481b0). `spline_status` (0x54de00) calls
/// nothing with option 1038200 (the caller tests it). Measured in the api profile (task C.1jx): of the 635 sessions
/// whose first guess was one of these defaults, 632 give the line number of the original in the header of each debug
/// transmit file and in the first line of each journal file that the port writes before its stop. The three others
/// (the seeds 2112, 2479, and 3829) had more calls of the default `abort_dcm`, which makes no guess: the port tested
/// for an abort after each task of the parallel path of `Task_distributor::execute_all` (task C.1kh). After the fix of
/// the rational flag of the spline update mask, the 60 sessions whose first guess was `spline_update` (0x545960) or
/// `autodim_dir_weight` agree in the same way. `get_scaling_centre` (0x550940) also calls `next_line` one time before
/// its default (`default_scaling_centre_origin`, or `default_scaling_centre_default` with option 10210): the eight
/// sessions of the api profile whose first guess was this default in the spline and conic writers of the debug
/// transmit file (task C.1kd) give the line numbers of the original. `equal_distance_half_space` (0x549520) with an
/// application pointer of the d node does the same: the seven sessions whose first guess was this default in the
/// EQUAL_DISTANCE lines of `write_constraint` (task C.1kd) agree in the same way.
const COUNTED_DEFAULTS: [&str; 11] = [
    "spline_update",
    "autodim_dir_weight",
    "pattern_start_value",
    "pattern_2d_start_value",
    "tangent_alignment",
    "spline_status",
    "resolve_zero_diamond",
    "autodim_weight",
    "autocon_weight",
    "scaling_centre",
    "equal_distance_half_space",
];

/// Return `true` if the library has a default function for the field `field`. O(n) in the 122 fields.
fn has_default(field: &str) -> bool {
    FIELDS
        .iter()
        .any(|known| known.name == field && known.default.is_some())
}

/// The tokens of the two lines of the callback `DCM_conic_update`: `%g [ BITS ]`, with the names of the bits 0 thru 10
/// of `DCM_conic_data_mask` that `conic_mask` (0x66a6f0) reads.
fn conic_update_tokens(l: &mut d3u::journal::Line<'_>, g: AppPtr, mask: u32) {
    /// The bits that `conic_mask` (0x66a6f0) reads: 0 thru 10.
    const CONIC_MASK_BITS: u32 = 0x7FF;
    l.pointer(g.addr())
        .bits(mask & CONIC_MASK_BITS, texts::DCM_conic_data_mask);
}

/// An application in its own allocation, owned through a raw pointer: a `Box` whose pointer stays valid for the
/// copies of [`Owned::as_ptr`] after each mutable reference ends.
///
/// The system holds the adapter, thus a reference to an application inline in the adapter is a reference into the
/// system. With its own allocation, the callback `run_multiple_tasks` can hold its reference to the application while
/// a task of the parallel solve takes the system as `&mut` (refer to [`crate::system::tasks`]). A reader with no
/// access to the system can keep the address (for example the readers of `DCM_value` in `dcm-capi`).
struct Owned<F>(NonNull<F>);

// SAFETY: `Owned` owns its application as a `Box` does, thus it can go to a different thread if the application can.
unsafe impl<F: Send> Send for Owned<F> {}

// SAFETY: a shared `Owned` gives only shared references to its application, as a `Box` does.
unsafe impl<F: Sync> Sync for Owned<F> {}

impl<F> Owned<F> {
    /// Move `app` into a new allocation.
    fn new(app: F) -> Self {
        Self(NonNull::from(Box::leak(Box::new(app))))
    }

    /// Return the application, and free its allocation.
    fn into_inner(self) -> F {
        let this = core::mem::ManuallyDrop::new(self);
        // SAFETY: the pointer came from `Box::leak` in `new`, and `this` does not run `Drop`. Thus the allocation goes
        // one time.
        *unsafe { Box::from_raw(this.0.as_ptr()) }
    }

    /// Return the address of the application.
    const fn as_ptr(&self) -> *const F {
        self.0.as_ptr().cast_const()
    }
}

impl<F> Drop for Owned<F> {
    fn drop(&mut self) {
        // SAFETY: the pointer came from `Box::leak` in `new`, and only `drop` and `into_inner` free it.
        drop(unsafe { Box::from_raw(self.0.as_ptr()) });
    }
}

impl<F> Deref for Owned<F> {
    type Target = F;

    fn deref(&self) -> &F {
        // SAFETY: `Owned` holds a live application, and it is borrowed for the lifetime of the result.
        unsafe { self.0.as_ref() }
    }
}

impl<F> DerefMut for Owned<F> {
    fn deref_mut(&mut self) -> &mut F {
        // SAFETY: as `deref`, and the mutable borrow of `Owned` excludes all other references through it.
        unsafe { self.0.as_mut() }
    }
}

impl<F: core::fmt::Debug> core::fmt::Debug for Owned<F> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        (**self).fmt(f)
    }
}

impl<F: Default> Default for Owned<F> {
    fn default() -> Self {
        Self::new(F::default())
    }
}

/// The application of a system with the journal of its calls: `DCM2_application_frustum`.
#[derive(Debug, Default)]
pub struct AppFrustum<F> {
    /// The application, in its own allocation
    app: Owned<F>,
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
            app: Owned::new(app),
            journal: Journaller::default(),
            system: 0,
        }
    }

    /// Return the application.
    pub fn into_inner(self) -> F {
        self.app.into_inner()
    }

    /// Return the address of the application. The application is in its own allocation, thus the address stays the
    /// same for the life of the adapter, also when the system moves. A shared reference made from it is correct while
    /// no mutable reference to the application exists: only the registration of the callbacks makes one, through
    /// [`DerefMut`]. O(1).
    pub const fn app_ptr(&self) -> *const F {
        self.app.as_ptr()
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
    /// Start the journal call of the callback `name`. Before it, the reads of the geometries with no cache
    /// ([`Self::send_frustum_reads`]) go to the application: thus each read comes before the next callback, as in
    /// the original, which calls the application at the read.
    pub(crate) fn frustum(&self, name: &'static str) -> Call {
        self.send_frustum_reads();
        self.journal.frustum_call(name)
    }

    /// Send the callbacks of the read log of this thread, in their order: `line_point` for each read of a base point,
    /// and `line_direction` for each read of a direction. O(r) in the reads.
    ///
    /// The readers of a part child with no cache (`System::read_value`) record each read in the log, because they
    /// have no access to the application. An empty log sends nothing. The callbacks of the reads call this function
    /// again with an empty log.
    ///
    /// # Panics
    ///
    /// If an answer of the application is not bit for bit the value that the read used. The port reads the answers of
    /// the last refresh, thus the application must not change a geometry during a solve.
    pub(crate) fn send_frustum_reads(&self) {
        for read in take_frustum_reads() {
            let (name, used, answer) = match read {
                FrustumRead::LinePoint(app, used) => ("line_point", used, self.line_point(app)),
                FrustumRead::LineDirection(app, used) => ("line_direction", used, self.line_direction(app)),
            };
            assert!(
                answer[0].to_bits() == used.x.to_bits() && answer[1].to_bits() == used.y.to_bits(),
                "{name} gave {answer:?}, but the port used {used:?} for a geometry with no cache (0x5b4110). The \
                 application must not change a geometry during a solve: task K.3"
            );
        }
    }

    /// Write the comment of a default function, if the call writes lines, the application registered no function for
    /// `field`, and the library has a default for it.
    pub(crate) fn default_comment(&self, call: &Call, field: &str) {
        if call.writes() && self.app.registered_function(field) == 0 && has_default(field) {
            call.comment(DEFAULT_COMMENT);
        }
    }

    /// Take the line number of a callback with no port of its lines, and stop if the call writes lines.
    ///
    /// Each frustum function of `DCM2_application_frustum` takes one line number (one `D3U_journal`, for example
    /// `circle_allow_inversion`, 0x542560). A function that the application registered is in the log, thus the
    /// comparison of the log checks the count of its calls. A function with no registration runs its default, which
    /// is not in the log: the call keeps a guess (refer to `Journaller::guess`), because the count of the default
    /// calls of the port is not checked. The defaults of [`COUNTED_DEFAULTS`] make no guess.
    ///
    /// # Panics
    ///
    /// If the journal is open with the frustum lines on.
    pub(crate) fn unported(&self, name: &'static str) {
        let call = self.frustum(name);
        assert!(
            !call.writes(),
            "the journal lines of the callback {name} (frus_app.cpp) have no port (task B.7, part a)"
        );
        let field = name.strip_prefix("DCM_").unwrap_or(name);
        if self.app.registered_function(field) == 0 && !COUNTED_DEFAULTS.contains(&field) {
            self.journal.guess(name);
        }
    }

    /// Write the two lines of a callback with one application pointer and a result, around `run`.
    pub(crate) fn one_pointer<R>(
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
    pub(crate) fn vector_out(&self, name: &'static str, p: AppPtr, run: impl FnOnce() -> [f64; 2]) -> [f64; 2] {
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
    pub(crate) fn same_lines(
        &self,
        name: &'static str,
        write: impl Fn(&mut d3u::journal::Line<'_>),
        run: impl FnOnce(),
    ) {
        let mut call = self.frustum(name);
        call.line(&write);
        self.default_comment(&call, &name[4..]);
        run();
        call.line(&write);
    }
}

/// The callbacks of [`GeometryRead`]. Each method of the following blocks is the journal wrapper of the trait method
/// with the same name. A method of a type has priority over a trait method, thus the core calls the wrapper also in a
/// module that has only `Application` in scope.
impl<F: Application> AppFrustum<F> {
    pub(crate) fn g_identify(&self, g: AppPtr) -> GType {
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

    pub(crate) fn point_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_point_point", g, || self.app.point_point(g))
    }

    pub(crate) fn line_point(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_line_point", g, || self.app.line_point(g))
    }

    pub(crate) fn line_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_line_direction", g, || self.app.line_direction(g))
    }

    pub(crate) fn circle_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_circle_center", g, || self.app.circle_center(g))
    }

    pub(crate) fn circle_radius(&self, g: AppPtr) -> f64 {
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

/// The callbacks of [`DimensionRead`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn dimension_type(&self, d: AppPtr) -> DType {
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

    pub(crate) fn dimension_value(&self, d: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_dimension_value",
            d,
            || self.app.dimension_value(d),
            |l, &v| {
                l.double(v);
            },
        )
    }

    /// The method 0x5434b0: the second line has the point as `vector2` and `TRUE`, or the output pointer and `FALSE`.
    pub(crate) fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]> {
        let mut call = self.frustum("DCM_dimension_point");
        let out = [0.0_f64; 2];
        call.line(|l| {
            l.pointer(out.as_ptr().addr()).pointer(d.addr()).pointer(g.addr());
        });
        let answer = self.app.dimension_point(d, g);
        call.line(|l| {
            match answer {
                Some(point) => l.vector(&point),
                None => l.pointer(out.as_ptr().addr()),
            };
            l.pointer(d.addr())
                .pointer(g.addr())
                .returning()
                .boolean(i32::from(answer.is_some()));
        });
        answer
    }

    pub(crate) fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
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

    pub(crate) fn equal_distance_dimension_point(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]> {
        self.unported("DCM_equal_distance_dimension_point");
        self.app.equal_distance_dimension_point(d, g1, g2)
    }

    /// [`Self::winding_angle_start_from`] with the output 0.0 before the call.
    pub(crate) fn winding_angle_start_value(&self, d: AppPtr) -> (i32, f64) {
        self.winding_angle_start_from(d, 0.0)
    }

    /// `DCM2_application_frustum::winding_angle_start_value(&value, ad)` (0x548c80, frustum slot 97): `( %out %d )`,
    /// the comment of the default, then `( &value %d ) : BOOLEAN`. `initial` is the value of the output of the caller
    /// before the call: the second line always gives the contents of the output.
    ///
    /// The application of the port gives the value 0.0 if it writes nothing, thus the second line of an answer 0 gives
    /// `initial`, the value of the original if the callback writes nothing.
    pub(crate) fn winding_angle_start_from(&self, d: AppPtr, initial: f64) -> (i32, f64) {
        let mut call = self.frustum("DCM_winding_angle_start_value");
        let out = [initial];
        call.line(|l| {
            l.pointer(out.as_ptr().addr()).pointer(d.addr());
        });
        self.default_comment(&call, "winding_angle_start_value");
        let (code, value) = self.app.winding_angle_start_value(d);
        let contents = if code != 0 { value } else { initial };
        call.line(|l| {
            l.contents_double(contents).pointer(d.addr()).returning().boolean(code);
        });
        (code, value)
    }

    pub(crate) fn dimension_parameters(&self, d: AppPtr) -> [f64; 2] {
        self.unported("DCM_dimension_parameters");
        self.app.dimension_parameters(d)
    }

    pub(crate) fn equal_distance_dimension_parameter(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (ffi::DCM_equal_distance_parameter, f64) {
        self.unported("DCM_equal_distance_dimension_parameter");
        self.app.equal_distance_dimension_parameter(d, g1, g2)
    }

    /// `DCM2_application_frustum::ellipse_dimension_parameter(d, g, out)`: `DCM_ellipse_dimension_parameter ( %d %g
    /// %out )`, the comment of the default, then `DCM_ellipse_dimension_parameter ( %d %g &value ) : TYPE`. The
    /// library writes 0.0 into the output before the call, and the second line always gives its contents.
    pub(crate) fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        let mut call = self.frustum("DCM_ellipse_dimension_parameter");
        let out = [0.0_f64; 1];
        call.line(|l| {
            l.pointer(d.addr()).pointer(g.addr()).pointer(out.as_ptr().addr());
        });
        self.default_comment(&call, "ellipse_dimension_parameter");
        let answer = self.app.ellipse_dimension_parameter(d, g);
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(g.addr())
                .contents_double(answer.1)
                .returning()
                .enumeration(texts::DCM_ellipse_parameter(answer.0.0), answer.0.0);
        });
        answer
    }
}

/// The callbacks of [`Resolution`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.unported("DCM_dd_alignment");
        self.app.dd_alignment(d)
    }

    /// Measured in a COMSOL journal: `DCM_dimension_alignment ( %d )`, then
    /// `DCM_dimension_alignment ( %d ) : DCM_ALIGNMENT_NOT_SPECIFIED`.
    pub(crate) fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.one_pointer(
            "DCM_dimension_alignment",
            d,
            || self.app.dimension_alignment(d),
            |l, a| {
                l.enumeration(texts::DCM_alignment(a.0), a.0);
            },
        )
    }

    pub(crate) fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        self.one_pointer(
            "DCM_symmetry_alignment",
            d,
            || self.app.symmetry_alignment(d),
            |l, a| {
                l.enumeration(texts::DCM_sym_alignment(a.0), a.0);
            },
        )
    }

    /// `DCM2_application_frustum::tangent_alignment` (0x5481b0): `DCM_tangent_alignment ( %d )`, the comment of the
    /// default, then `DCM_tangent_alignment ( %d ) : ALIGNMENT` (the text of `DCM2_enum_to_string`, 0x667390).
    pub(crate) fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        self.one_pointer(
            "DCM_tangent_alignment",
            d,
            || self.app.tangent_alignment(d),
            |l, r| {
                l.enumeration(texts::DCM_tan_alignment(r.0), r.0);
            },
        )
    }

    pub(crate) fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        self.unported("DCM_normal_alignment");
        self.app.normal_alignment(d, g1, g2)
    }

    pub(crate) fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        self.one_pointer(
            "DCM_dimension_rigid",
            d,
            || self.app.dimension_rigid(d),
            |l, r| {
                l.enumeration(texts::DCM_d_rigidity(r.0), r.0);
            },
        )
    }

    pub(crate) fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        self.half_space_lines("DCM_dimension_half_space", d, g1, g2, want, || {
            self.app.dimension_half_space(d, g1, g2, want)
        })
    }

    /// The lines of the two half space callbacks `dimension_half_space` and `equal_distance_half_space`: `( %d %g1 %g2
    /// %out1 %out2 )`, the comment of the default, the answer, then `( %d %g1 %g2 &HS1 &HS2 )`, with `NULL` for an
    /// output that the caller does not want.
    fn half_space_lines(
        &self,
        name: &'static str,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
        ask: impl FnOnce() -> (ffi::DCM_half_space, ffi::DCM_half_space),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        let mut call = self.frustum(name);
        let out = [0_i32; 2];
        let pointers = [
            if want.0 { out.as_ptr().addr() } else { 0 },
            if want.1 { out[1..].as_ptr().addr() } else { 0 },
        ];
        // `DCM2_application_frustum::dimension_half_space` (0x549230) writes each output with
        // `operator<<(D3U_journal &, void const *)`, a null output also, and in the second line a null output again as
        // a pointer (0x5494a5, 0x5494b8).
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(g1.addr())
                .pointer(g2.addr())
                .pointer(pointers[0])
                .pointer(pointers[1]);
        });
        self.default_comment(&call, &name[4..]);
        let answer = ask();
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

/// The callbacks of [`GeometryProperty`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn g_transform_bias(&self, g: AppPtr) -> (ffi::DCM_transform_bias, f64) {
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

    pub(crate) fn circle_allow_zero_radius(&self, g: AppPtr) -> ffi::DCM_allow_zero_radius {
        self.one_pointer(
            "DCM_circle_allow_zero_radius",
            g,
            || self.app.circle_allow_zero_radius(g),
            |l, a| {
                l.enumeration(texts::DCM_allow_zero_radius(a.0), a.0);
            },
        )
    }

    pub(crate) fn circle_allow_inversion(&self, g: AppPtr) -> ffi::DCM_allow_circle_inversion {
        self.one_pointer(
            "DCM_circle_allow_inversion",
            g,
            || self.app.circle_allow_inversion(g),
            |l, a| {
                l.enumeration(texts::DCM_allow_circle_inversion(a.0), a.0);
            },
        )
    }

    /// The lines of `g_transform_bias` with the name `DCM_v_transform_bias`. Measured in a COMSOL journal:
    /// `DCM_v_transform_bias ( %v %out )`, the comment of the default, then
    /// `DCM_v_transform_bias ( %v &0 ) : DCM_TRANSFORM_BIAS_NONE`.
    pub(crate) fn v_transform_bias(&self, v: AppPtr) -> (ffi::DCM_transform_bias, f64) {
        let mut call = self.frustum("DCM_v_transform_bias");
        let weight = [0.0_f64; 1];
        call.line(|l| {
            l.pointer(v.addr()).pointer(weight.as_ptr().addr());
        });
        self.default_comment(&call, "v_transform_bias");
        let answer = self.app.v_transform_bias(v);
        call.line(|l| {
            l.pointer(v.addr())
                .contents_double(answer.1)
                .returning()
                .enumeration(texts::DCM_transform_bias(answer.0.0), answer.0.0);
        });
        answer
    }

    /// `DCM2_application_frustum::relative_transform_transform(transform, r)` (0x542720): `( %out %r )`, the comment
    /// of the default, then `( [ MATRIX ] %r ) : RETURN`. For the answer `DCM_RELATIVE_TRANSFORM_IDENTITY` the
    /// original writes the eight values 1, 0, 0, 0, 1, 0, 0, 0 into its local before the second line, and the ninth
    /// value stays 0. Thus the line gives the matrix with 0 in its last value.
    pub(crate) fn relative_transform_transform(
        &self,
        r: AppPtr,
    ) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        let mut call = self.frustum("DCM_relative_transform_transform");
        let out = [[0.0_f64; 3]; 3];
        call.line(|l| {
            l.pointer(out.as_ptr().addr()).pointer(r.addr());
        });
        self.default_comment(&call, "relative_transform_transform");
        let answer = self.app.relative_transform_transform(r);
        call.line(|l| {
            let kind = answer.0.0;
            let matrix = if answer.0 == ffi::DCM_relative_transform_transform_return::DCM_RELATIVE_TRANSFORM_IDENTITY {
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 0.0]]
            } else {
                answer.1
            };
            l.transform(&matrix)
                .pointer(r.addr())
                .returning()
                .enumeration(texts::DCM_relative_transform_transform_return(kind), kind);
        });
        answer
    }

    /// `DCM2_application_frustum::copy_transform(copy, original, matrix)` (0x5429c0): `( %copy %original %out )`, the
    /// comment of the default, then `( %copy %original [ MATRIX ] )`.
    pub(crate) fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        let mut call = self.frustum("DCM_copy_transform");
        let out = [[0.0_f64; 3]; 3];
        call.line(|l| {
            l.pointer(copy.addr())
                .pointer(original.addr())
                .pointer(out.as_ptr().addr());
        });
        self.default_comment(&call, "copy_transform");
        let matrix = self.app.copy_transform(copy, original);
        call.line(|l| {
            l.pointer(copy.addr()).pointer(original.addr()).transform(&matrix);
        });
        matrix
    }
}

/// The callbacks of [`GeometryOutput`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.transform(matrix).pointer(g.addr());
        };
        self.same_lines("DCM_transform", write, || self.app.transform(g, matrix));
    }

    pub(crate) fn set_radius(&self, g: AppPtr, radius: f64) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(radius).pointer(g.addr());
        };
        self.same_lines("DCM_set_radius", write, || self.app.set_radius(g, radius));
    }

    /// `DCM2_application_frustum::update_copy_transform` (0x54d430): two equal lines `( %copy %original M )`, with the
    /// comment of the default between them.
    pub(crate) fn update_copy_transform(&self, copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(copy.addr()).pointer(original.addr()).transform(matrix);
        };
        self.same_lines("DCM_update_copy_transform", write, || {
            self.app.update_copy_transform(copy, original, matrix);
        });
    }

    pub(crate) fn spline_changed(&self, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g.addr());
        };
        self.same_lines("DCM_spline_changed", write, || self.app.spline_changed(g));
    }

    /// `DCM2_application_frustum::spline_update(g, mask)` (0x545960): the two lines `( %g [ BITS ] )`. The mask goes
    /// through `spline_mask` (0x669770), which writes the names of the set bits 0 thru 24 (`DCM_bs_data_mask`) with
    /// `|` between them.
    pub(crate) fn spline_update(&self, g: AppPtr, mask: u32) {
        /// The bits that `spline_mask` reads: 0 thru 24.
        const SPLINE_MASK_BITS: u32 = 0x1FF_FFFF;
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g.addr())
                .bits(mask & SPLINE_MASK_BITS, texts::DCM_bs_data_mask);
        };
        self.same_lines("DCM_spline_update", write, || self.app.spline_update(g, mask));
    }
}

/// The callbacks of [`Ellipses`].
impl<F: Application> AppFrustum<F> {
    /// Measured in the journals of the API profile: `DCM_ellipse_center ( %out %g )`, then
    /// `DCM_ellipse_center ( &( x y ) %g )`, as `DCM_point_point`.
    pub(crate) fn ellipse_center(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_ellipse_center", g, || self.app.ellipse_center(g))
    }

    /// Measured in the journals of the API profile: the lines of [`Self::ellipse_center`].
    pub(crate) fn ellipse_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_ellipse_direction", g, || self.app.ellipse_direction(g))
    }

    /// Measured in the journals of the API profile: `DCM_ellipse_major_radius ( %g )`, then
    /// `DCM_ellipse_major_radius ( %g ) : r`, as `DCM_circle_radius`.
    pub(crate) fn ellipse_major_radius(&self, g: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_ellipse_major_radius",
            g,
            || self.app.ellipse_major_radius(g),
            |l, &r| {
                l.double(r);
            },
        )
    }

    /// Measured in the journals of the API profile: the lines of [`Self::ellipse_major_radius`].
    pub(crate) fn ellipse_minor_radius(&self, g: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_ellipse_minor_radius",
            g,
            || self.app.ellipse_minor_radius(g),
            |l, &r| {
                l.double(r);
            },
        )
    }

    /// `DCM2_application_frustum::set_major_radius(radius, g)` (0x54c990): two equal lines `( radius %g )`, as
    /// [`Self::set_radius`].
    pub(crate) fn set_major_radius(&self, g: AppPtr, radius: f64) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(radius).pointer(g.addr());
        };
        self.same_lines("DCM_set_major_radius", write, || self.app.set_major_radius(g, radius));
    }

    /// `DCM2_application_frustum::set_minor_radius(radius, g)` (0x54cb60): the lines of [`Self::set_major_radius`].
    pub(crate) fn set_minor_radius(&self, g: AppPtr, radius: f64) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(radius).pointer(g.addr());
        };
        self.same_lines("DCM_set_minor_radius", write, || self.app.set_minor_radius(g, radius));
    }
}

/// The callbacks of [`HelpParameters`].
impl<F: Application> AppFrustum<F> {
    /// `DCM2_application_frustum::dimension_parameter` (0x545cc0): `( %d %g )`, then `( %d %g ) : t`.
    pub(crate) fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64 {
        let mut call = self.frustum("DCM_dimension_parameter");
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(d.addr()).pointer(g.addr());
        };
        call.line(write);
        self.default_comment(&call, "dimension_parameter");
        let t = self.app.dimension_parameter(d, g);
        call.line(|l| {
            write(l);
            l.returning().double(t);
        });
        t
    }

    /// `DCM2_application_frustum::dimension_point_update(point, d, g)` (0x54d7a0): two equal lines
    /// `( &( x y ) %d %g )` (`vector2`). The field has no default.
    pub(crate) fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.vector(&point).pointer(d.addr()).pointer(g.addr());
        };
        self.same_lines("DCM_dimension_point_update", write, || {
            self.app.dimension_point_update(d, g, point);
        });
    }

    /// `DCM2_application_frustum::dimension_parameter_update(value, d, g)` (0x54e1c0): two equal lines
    /// `( value %d %g )`. The field has no default.
    pub(crate) fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(value).pointer(d.addr()).pointer(g.addr());
        };
        self.same_lines("DCM_dimension_parameter_update", write, || {
            self.app.dimension_parameter_update(value, d, g);
        });
    }
}

/// The evaluator of a parametric curve in a bond (refer to `construct::parametric`): the deferred reads of the
/// geometries with no cache, then the callback.
impl<F: Application> crate::construct::parametric::ParametricCallbacks for AppFrustum<F> {
    fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues {
        self.send_frustum_reads();
        Self::parametric_evaluator(self, g, t, requested)
    }

    fn parametric_discon_data(&self, g: AppPtr, n: i32, upper: bool, requested: [bool; 3]) -> CurveValues {
        self.send_frustum_reads();
        let side = if upper {
            ffi::DCM_discontinuity_side::DCM_DS_UPPER
        } else {
            ffi::DCM_discontinuity_side::DCM_DS_LOWER
        };
        let [p, d1, d2] = requested;
        Self::parametric_discon_data(self, g, n, side, [false, p, d1, d2]).1
    }
}

/// The callbacks of [`Parametrics`] (`frus_app.cpp` 0x543d30 thru 0x5445a0) and [`Offsets`] (0x545430 thru
/// 0x545770). The parametric curve of the application calls the members of [`Parametrics`] (refer to
/// `system::parametric`). `DCM_add_offset_g` is a stub of `dcm-capi`, thus no path of the core calls [`Offsets`].
impl<F: Application> AppFrustum<F> {
    /// `DCM2_application_frustum::parametric_limits(&lo, &hi, g)` (0x543d30): `( %lo %hi %g )`, then
    /// `( &lo &hi %g ) : TRUE` with the contents of the two outputs, or `( %lo %hi %g ) : FALSE`.
    pub(crate) fn parametric_limits(&self, g: AppPtr) -> Option<[f64; 2]> {
        let mut call = self.frustum("DCM_parametric_limits");
        let out = [0.0_f64; 2];
        let outputs = [out.as_ptr().addr(), out.as_ptr().wrapping_add(1).addr()];
        call.line(|l| {
            l.pointer(outputs[0]).pointer(outputs[1]).pointer(g.addr());
        });
        let answer = self.app.parametric_limits(g);
        call.line(|l| {
            match answer {
                Some([lo, hi]) => l.contents_double(lo).contents_double(hi),
                None => l.pointer(outputs[0]).pointer(outputs[1]),
            };
            l.pointer(g.addr()).returning().boolean(i32::from(answer.is_some()));
        });
        answer
    }

    pub(crate) fn parametric_period(&self, g: AppPtr) -> f64 {
        self.unported("DCM_parametric_period");
        self.app.parametric_period(g)
    }

    /// `DCM2_application_frustum::parametric_direction` (0x5442c0): `( %out %g )`, then `( &( x y ) %g )`, as
    /// `DCM_point_point`.
    pub(crate) fn parametric_direction(&self, g: AppPtr) -> [f64; 2] {
        self.vector_out("DCM_parametric_direction", g, || self.app.parametric_direction(g))
    }

    /// `DCM2_application_frustum::parametric_evaluator(p, d1, d2, g, t)` (0x5440d0): `( %p %d1 %d2 %g t )`, then
    /// `( &( P ) &( D1 ) &( D2 ) %g t )`. An output that the library does not request is null: `NULL` in the two
    /// lines. The field has no default, thus no comment.
    pub(crate) fn parametric_evaluator(&self, g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues {
        let mut call = self.frustum("DCM_parametric_evaluator");
        let out = [[0.0_f64; 2]; 3];
        let pointers: [usize; 3] = core::array::from_fn(|k| if requested[k] { out[k].as_ptr().addr() } else { 0 });
        call.line(|l| {
            for &pointer in &pointers {
                l.pointer(pointer);
            }
            l.pointer(g.addr()).double(t);
        });
        let values = self.app.parametric_evaluator(g, t, requested);
        call.line(|l| {
            for (k, value) in values.iter().enumerate() {
                if requested[k] {
                    l.vector(value);
                } else {
                    l.pointer(0);
                }
            }
            l.pointer(g.addr()).double(t);
        });
        values
    }

    /// `DCM2_application_frustum::parametric_n_discons(g)` (0x544790): `( %g )`, the comment of the default, then
    /// `( %g ) : n`.
    pub(crate) fn parametric_n_discons(&self, g: AppPtr) -> i32 {
        self.one_pointer(
            "DCM_parametric_n_discons",
            g,
            || self.app.parametric_n_discons(g),
            |l, &n| {
                l.int(n);
            },
        )
    }

    pub(crate) fn parametric_discon_data(
        &self,
        g: AppPtr,
        n: i32,
        side: ffi::DCM_discontinuity_side,
        requested: [bool; 4],
    ) -> (f64, CurveValues) {
        self.unported("DCM_parametric_discon_data");
        self.app.parametric_discon_data(g, n, side, requested)
    }

    pub(crate) fn p_node_discon_side(&self, p: AppPtr) -> ffi::DCM_pn_discon_side {
        self.unported("DCM_p_node_discon_side");
        self.app.p_node_discon_side(p)
    }

    pub(crate) fn parametric_extension_data(&self, g: AppPtr, end: ffi::DCM_para_ext_end) -> ExtensionData {
        self.unported("DCM_parametric_extension_data");
        self.app.parametric_extension_data(g, end)
    }

    pub(crate) fn parametric_extension_parameters(&self, g: AppPtr, end: ffi::DCM_para_ext_end) -> [f64; 2] {
        self.unported("DCM_parametric_extension_parameters");
        self.app.parametric_extension_parameters(g, end)
    }

    pub(crate) fn parametric_extension_evaluator(
        &self,
        g: AppPtr,
        t: f64,
        end: ffi::DCM_para_ext_end,
        requested: [bool; 3],
    ) -> CurveValues {
        self.unported("DCM_parametric_extension_evaluator");
        self.app.parametric_extension_evaluator(g, t, end, requested)
    }

    /// `DCM2_application_frustum::parametric_regenerate(g)` (0x544440): two equal lines `( %g )`. The field has no
    /// default.
    pub(crate) fn parametric_regenerate(&self, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g.addr());
        };
        self.same_lines("DCM_parametric_regenerate", write, || self.app.parametric_regenerate(g));
    }

    pub(crate) fn parametric_undo_regenerate(&self, g: AppPtr) -> bool {
        self.unported("DCM_parametric_undo_regenerate");
        self.app.parametric_undo_regenerate(g)
    }

    /// `DCM2_application_frustum::offset_orientation` (the journal lines `( %offset %parent )`, then
    /// `: DCM_offset_side`).
    pub(crate) fn offset_orientation(&self, offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side {
        let mut call = self.frustum("DCM_offset_orientation");
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(offset.addr()).pointer(parent.addr());
        };
        call.line(write);
        self.default_comment(&call, "offset_orientation");
        let side = self.app.offset_orientation(offset, parent);
        call.line(|l| {
            write(l);
            l.returning().enumeration(texts::DCM_offset_side(side.0), side.0);
        });
        side
    }

    /// `DCM2_application_frustum::offset_distance` (the journal lines `( %offset %parent )`, then `: distance`).
    pub(crate) fn offset_distance(&self, offset: AppPtr, parent: AppPtr) -> f64 {
        let mut call = self.frustum("DCM_offset_distance");
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(offset.addr()).pointer(parent.addr());
        };
        call.line(write);
        self.default_comment(&call, "offset_distance");
        let distance = self.app.offset_distance(offset, parent);
        call.line(|l| {
            write(l);
            l.returning().double(distance);
        });
        distance
    }

    /// `DCM2_application_frustum::update_offset_data` (0x545770): two equal lines `( %offset %parent side distance n
    /// )`, with the `DCM_offset_side` text, around the callback. The function has no default, thus no comment.
    pub(crate) fn update_offset_data(
        &self,
        offset: AppPtr,
        parent: AppPtr,
        side: ffi::DCM_offset_side,
        distance: f64,
        n: i32,
    ) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(offset.addr())
                .pointer(parent.addr())
                .enumeration(texts::DCM_offset_side(side.0), side.0)
                .double(distance)
                .int(n);
        };
        self.same_lines("DCM_update_offset_data", write, || {
            self.app.update_offset_data(offset, parent, side, distance, n);
        });
    }
}

/// The answer of `parametric_extension_data`: the kind of the extension and its three types.
type ExtensionData = (
    ffi::DCM_para_ext,
    ffi::DCM_para_ext_type,
    ffi::DCM_para_ext_start_type,
    ffi::DCM_para_ext_end_type,
);

/// The callbacks of [`StatusOutput`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        let (a, b) = (ffi::g_node_status::from(old).0, ffi::g_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::g_node_status(a), a)
                .enumeration(texts::g_node_status(b), b)
                .pointer(g.addr());
        };
        self.same_lines("DCM_g_status", write, || self.app.g_status(old, new, g));
    }

    pub(crate) fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.bits(u32::from_ne_bytes(old.to_ne_bytes()), texts::DCM_underdefined_g_status)
                .bits(u32::from_ne_bytes(new.to_ne_bytes()), texts::DCM_underdefined_g_status)
                .pointer(g.addr());
        };
        self.same_lines("DCM_new_underdefined_status", write, || {
            self.app.new_underdefined_status(old, new, g);
        });
    }

    /// The lines of `g_status` with the name `DCM_v_status`. Measured in a COMSOL journal:
    /// `DCM_v_status ( G_UNKNOWN G_WELL_DEFINED %v )` two times, with the comment of the default between them.
    pub(crate) fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        let (a, b) = (ffi::g_node_status::from(old).0, ffi::g_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::g_node_status(a), a)
                .enumeration(texts::g_node_status(b), b)
                .pointer(v.addr());
        };
        self.same_lines("DCM_v_status", write, || self.app.v_status(old, new, v));
    }

    /// `DCM2_application_frustum::p_status` (0x54f510): the lines of [`Self::v_status`] with the name `DCM_p_status`.
    pub(crate) fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        let (a, b) = (ffi::g_node_status::from(old).0, ffi::g_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::g_node_status(a), a)
                .enumeration(texts::g_node_status(b), b)
                .pointer(p.addr());
        };
        self.same_lines("DCM_p_status", write, || self.app.p_status(old, new, p));
    }

    pub(crate) fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        let (a, b) = (ffi::d_node_status::from(old).0, ffi::d_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::d_node_status(a), a)
                .enumeration(texts::d_node_status(b), b)
                .pointer(d.addr());
        };
        self.same_lines("DCM_d_status", write, || self.app.d_status(old, new, d));
    }

    /// The lines of `d_status` with the name `DCM_e_status` (0x54f2e0 has the operators of 0x54f0b0).
    pub(crate) fn e_status(&self, old: DNodeStatus, new: DNodeStatus, e: AppPtr) {
        let (a, b) = (ffi::d_node_status::from(old).0, ffi::d_node_status::from(new).0);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::d_node_status(a), a)
                .enumeration(texts::d_node_status(b), b)
                .pointer(e.addr());
        };
        self.same_lines("DCM_e_status", write, || self.app.e_status(old, new, e));
    }

    /// `d_satisfied_status` (0x54f740): the two lines are the same, the `DCM_satisfied_status` and the node.
    pub(crate) fn d_satisfied_status(&self, status: SatisfiedStatus, d: AppPtr) {
        self.satisfied_lines("DCM_d_satisfied_status", status, d, || {
            self.app.d_satisfied_status(status, d);
        });
    }

    /// The lines of `d_satisfied_status` with the name `DCM_r_satisfied_status`.
    pub(crate) fn r_satisfied_status(&self, status: SatisfiedStatus, r: AppPtr) {
        self.satisfied_lines("DCM_r_satisfied_status", status, r, || {
            self.app.r_satisfied_status(status, r);
        });
    }

    /// The lines of `d_satisfied_status` with the name `DCM_e_satisfied_status` (0x54fb60 has the operators of
    /// 0x54f740).
    pub(crate) fn e_satisfied_status(&self, status: SatisfiedStatus, e: AppPtr) {
        self.satisfied_lines("DCM_e_satisfied_status", status, e, || {
            self.app.e_satisfied_status(status, e);
        });
    }

    /// The two same lines of a satisfied status callback around `run`: the status and the node.
    fn satisfied_lines(&self, name: &'static str, status: SatisfiedStatus, node: AppPtr, run: impl FnOnce()) {
        let value = ffi::DCM_satisfied_status::from(status).0;
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::DCM_satisfied_status(value), value)
                .pointer(node.addr());
        };
        self.same_lines(name, write, run);
    }

    pub(crate) fn circle_inverted(&self, g: AppPtr) {
        self.unported("DCM_circle_inverted");
        self.app.circle_inverted(g);
    }

    pub(crate) fn circle_just_inverted(&self, g: AppPtr) {
        self.unported("DCM_circle_just_inverted");
        self.app.circle_just_inverted(g);
    }

    /// `DCM2_application_frustum::spline_status` (0x54de00): two equal lines `( %g )`, with the comment of the default
    /// between them.
    pub(crate) fn spline_status(&self, g: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g.addr());
        };
        self.same_lines("DCM_spline_status", write, || self.app.spline_status(g));
    }
}

/// The callbacks of [`Control`].
impl<F: Application> AppFrustum<F> {
    pub(crate) fn abort_dcm(&self, ds: AppPtr) -> bool {
        self.one_pointer(
            "DCM_abort_dcm",
            ds,
            || self.app.abort_dcm(ds),
            |l, &stop| {
                l.boolean(i32::from(stop));
            },
        )
    }

    pub(crate) fn abort(&self) -> bool {
        self.unported("DCM_abort");
        self.app.abort()
    }

    pub(crate) fn erased_node(&self, kind: NodeType, node: AnyNode, app: AppPtr) {
        let value = ffi::DCM_node_type::from(kind).0;
        let pointer = self.app.journal_node_pointer(node);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(texts::DCM_node_type(value), value)
                .pointer(pointer)
                .pointer(app.addr());
        };
        self.same_lines("DCM_erased_node", write, || self.app.erased_node(kind, node, app));
    }

    pub(crate) fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        // SAFETY: `self` is a live adapter.
        unsafe { Self::run_multiple_tasks_at(self, ds, tasks) }
    }

    /// `run_multiple_tasks` of the adapter at `this` (method 0x54b850). The function holds a reference to the adapter
    /// only for the journal guard before the callback. During the callback it holds only the reference of the
    /// application, which is in its own allocation. Thus a task that the application runs can take the system that
    /// holds the adapter as `&mut` (refer to [`crate::system::tasks`]).
    ///
    /// # Safety
    ///
    /// `this` must point to a live adapter. No mutable reference to the adapter or to its application can exist during
    /// the call.
    ///
    /// The method writes `( %ds n %tasks )` with the application pointer of the system, the count, and the address of
    /// the task set, then the lines of each `DCM_run_single_task` of the application (one level deeper), then
    /// `( %ds n %tasks ) : DCM_f_outcome`. The task set of the original is a stack object, whose address the
    /// application gives back to `DCM_run_single_task`: the port writes the address of the task set.
    ///
    /// # Panics
    ///
    /// If the journal is open and the application did not register the function: the default
    /// `singlethread_run_multiple_tasks` (0x5410e0) has no port of its lines (task B.7, part a).
    pub(crate) unsafe fn run_multiple_tasks_at(this: *const Self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        const NAME: &str = "DCM_run_multiple_tasks";
        let address = std::ptr::from_ref(tasks).cast::<()>().addr();
        let n = i32::try_from(tasks.count()).unwrap_or(i32::MAX);
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(ds.addr()).int(n).pointer(address);
        };
        // SAFETY: the caller guarantees a live adapter with no mutable reference. The shared references end before
        // the callback, and the journal call holds only its own reference of the journaller.
        let (mut call, app) = unsafe {
            let call = (*this).frustum(NAME);
            let registered = (*this).app.registered_function("run_multiple_tasks") != 0;
            assert!(
                registered || !call.writes(),
                "the journal lines of the callback {NAME} (frus_app.cpp) have no port (task B.7, part a)"
            );
            if !registered && !COUNTED_DEFAULTS.contains(&"run_multiple_tasks") {
                (*this).journal.guess(NAME);
            }
            (call, (*this).app_ptr())
        };
        call.line(write);
        // SAFETY: the application lives as long as the adapter, and the caller guarantees no mutable reference to it.
        let outcome = unsafe { &*app }.run_multiple_tasks(ds, tasks);
        call.line(|l| {
            write(l);
            l.returning();
            let value = outcome as i32;
            l.enumeration(texts::DCM_f_outcome(value), value);
        });
        outcome
    }

    pub(crate) fn integration_debug_message(&self, ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.unported("DCM_integration_debug_message");
        self.app.integration_debug_message(ds, kind, text1, text2);
    }

    pub(crate) fn debug_message(&self, kind: DebugMessageType, text1: &CStr, text2: &CStr) {
        self.unported("DCM_debug_message");
        self.app.debug_message(kind, text1, text2);
    }

    pub(crate) fn registered_function(&self, field: &str) -> usize {
        self.app.registered_function(field)
    }

    pub(crate) fn journal_node_pointer(&self, node: AnyNode) -> usize {
        self.app.journal_node_pointer(node)
    }
}

/// The callbacks of [`Equations`].
impl<F: Application> AppFrustum<F> {
    /// `DCM2_application_frustum::variable_start_value` (0x546490): `( %v )`, then `( %v ) : value`.
    pub(crate) fn variable_start_value(&self, v: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_variable_start_value",
            v,
            || self.app.variable_start_value(v),
            |l, &value| {
                l.double(value);
            },
        )
    }

    /// Measured in a COMSOL journal: `DCM_variable_dist_start_sign ( %v )`, the comment of the default, then
    /// `DCM_variable_dist_start_sign ( %v ) : DCM_VDIST_KEEP`.
    pub(crate) fn variable_dist_start_sign(&self, v: AppPtr) -> ffi::DCM_var_dist_sign {
        self.one_pointer(
            "DCM_variable_dist_start_sign",
            v,
            || self.app.variable_dist_start_sign(v),
            |l, sign| {
                l.enumeration(texts::DCM_var_dist_sign(sign.0), sign.0);
            },
        )
    }

    /// `variable_new_value` (0x54e850): the two lines are the same, the value with `operator<<(double)` and the
    /// variable.
    pub(crate) fn variable_new_value(&self, value: f64, v: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(value).pointer(v.addr());
        };
        self.same_lines("DCM_variable_new_value", write, || {
            self.app.variable_new_value(value, v)
        });
    }

    /// `equation_type` (0x5469b0): `DCM_equation_type ( %e )`, then `DCM_equation_type ( %e ) : DCM_e_type`.
    pub(crate) fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        self.one_pointer(
            "DCM_equation_type",
            e,
            || self.app.equation_type(e),
            |l, t| {
                l.enumeration(texts::DCM_e_type(t.0), t.0);
            },
        )
    }

    /// Measured in the journals of the API profile: `DCM_equation_constant_value ( %e )`, then
    /// `DCM_equation_constant_value ( %e ) : -1`.
    pub(crate) fn equation_constant_value(&self, e: AppPtr) -> f64 {
        self.one_pointer(
            "DCM_equation_constant_value",
            e,
            || self.app.equation_constant_value(e),
            |l, &value| {
                l.double(value);
            },
        )
    }

    /// Measured in the journals of the API profile: `DCM_equation_coefficient_value ( %e %v %c )`, then
    /// `DCM_equation_coefficient_value ( %e %v %c ) : 1`.
    pub(crate) fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64 {
        let mut call = self.frustum("DCM_equation_coefficient_value");
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(e.addr()).pointer(v.addr()).pointer(c.addr());
        };
        call.line(write);
        self.default_comment(&call, "equation_coefficient_value");
        let value = self.app.equation_coefficient_value(e, v, c);
        call.line(|l| {
            write(l);
            l.returning().double(value);
        });
        value
    }

    /// `DCM2_application_frustum::equation_residual` (0x5473d0): the line `e out`, then `e out ) : status` for a status
    /// that is not `DCM_EQUATION_OK`, else `e &value ) : DCM_EQUATION_OK`. The function writes no comment for a
    /// default.
    pub(crate) fn equation_residual(&self, e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64) {
        self.equation_value("DCM_equation_residual", &[e], false, || {
            self.app.equation_residual(e, values)
        })
    }

    /// `DCM2_application_frustum::equation_derivative_value` (0x546eb0): the lines of [`Self::equation_residual`] with
    /// the three pointers `e v c`, and the comment of the default between them.
    pub(crate) fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        self.equation_value("DCM_equation_derivative_value", &[e, v, c], true, || {
            self.app.equation_derivative_value(e, v, c)
        })
    }

    /// The two lines of an equation callback with the application pointers `pointers`, an output value, and a
    /// status, around `run`. With `comment`, the comment of a default comes between the two lines.
    fn equation_value(
        &self,
        name: &'static str,
        pointers: &[AppPtr],
        comment: bool,
        run: impl FnOnce() -> (ffi::DCM_equation_status, f64),
    ) -> (ffi::DCM_equation_status, f64) {
        let mut call = self.frustum(name);
        let out = 0.0_f64;
        let address = std::ptr::from_ref(&out).addr();
        call.line(|l| {
            for p in pointers {
                l.pointer(p.addr());
            }
            l.pointer(address);
        });
        if comment {
            self.default_comment(&call, &name[4..]);
        }
        let (status, value) = run();
        call.line(|l| {
            for p in pointers {
                l.pointer(p.addr());
            }
            if status == ffi::DCM_equation_status::DCM_EQUATION_OK {
                l.contents_double(value);
            } else {
                l.pointer(address);
            }
            l.returning()
                .enumeration(texts::DCM_equation_status(status.0), status.0);
        });
        (status, value)
    }
}

/// The callbacks of [`Patterns`].
impl<F: Application> AppFrustum<F> {
    /// `DCM2_application_frustum::pattern_multiplier` (0x543970) has no default: `DCM_pattern_multiplier ( %p %p %p )`,
    /// then the same pointers, `) :`, and the `int` result. Measured in the journals of the API profile.
    pub(crate) fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32 {
        let mut call = self.frustum("DCM_pattern_multiplier");
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(d.addr()).pointer(g1.addr()).pointer(g2.addr());
        };
        call.line(write);
        let value = self.app.pattern_multiplier(d, g1, g2);
        call.line(|l| {
            write(l);
            l.returning().int(value);
        });
        value
    }

    /// `DCM2_application_frustum::pattern_2d_multipliers` (0x543b30) has no default:
    /// `DCM_pattern_2d_multipliers ( %p %p %p %p %p )` with the two output pointers, then the three pointers and the
    /// contents of the two outputs (`contents(D3U_journal &, int const *)`, 0xb6e6e0: `&%d`).
    pub(crate) fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32) {
        let mut call = self.frustum("DCM_pattern_2d_multipliers");
        let out = [0_i32; 2];
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(g1.addr())
                .pointer(g2.addr())
                .pointer(out.as_ptr().addr())
                .pointer(out[1..].as_ptr().addr());
        });
        let (m1, m2) = self.app.pattern_2d_multipliers(d, g1, g2);
        call.line(|l| {
            l.pointer(d.addr())
                .pointer(g1.addr())
                .pointer(g2.addr())
                .contents(&m1.to_string())
                .contents(&m2.to_string());
        });
        (m1, m2)
    }

    /// `DCM2_application_frustum::pattern_start_value(out, p)` (0x549990): `DCM_pattern_start_value ( %out %p )`,
    /// the comment of the default, then `DCM_pattern_start_value ( %out %p ) : DCM_PATTERN_START_VALUE_DEFAULT`. The
    /// output pointer comes first (the first argument of the callback). The default gives 0 and does not write the
    /// output, thus the second line has its pointer.
    ///
    /// # Panics
    ///
    /// For a function of the application in an open journal: the line of the value is not measured (task B.7,
    /// part a).
    pub(crate) fn pattern_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64) {
        let mut call = self.frustum("DCM_pattern_start_value");
        assert!(
            self.app.registered_function("pattern_start_value") == 0 || !call.writes(),
            "the journal lines of the callback DCM_pattern_start_value of a function of the application have no port \
             (task B.7, part a)"
        );
        let out = [0.0_f64; 1];
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(out.as_ptr().addr()).pointer(pattern.addr());
        };
        call.line(write);
        self.default_comment(&call, "pattern_start_value");
        let answer = self.app.pattern_start_value(pattern);
        call.line(|l| {
            if answer.0.0 == 0 {
                write(l);
            } else {
                l.contents_double(answer.1).pointer(pattern.addr());
            }
            l.returning()
                .enumeration(texts::DCM_pattern_start_value_return(answer.0.0), answer.0.0);
        });
        answer
    }

    /// `DCM2_application_frustum::pattern_2d_start_value(&v1, &v2, p)` (0x549ba0): `( %v1 %v2 %p )`, the comment of the
    /// default, then `( &v1 &v2 %p ) : RETURN` for an answer that is not 0, or `( %v1 %v2 %p ) :
    /// DCM_PATTERN_START_VALUE_DEFAULT`.
    pub(crate) fn pattern_2d_start_value(&self, pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64) {
        let mut call = self.frustum("DCM_pattern_2d_start_value");
        let out = [0.0_f64; 2];
        let outputs = [out.as_ptr().addr(), out.as_ptr().wrapping_add(1).addr()];
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(outputs[0]).pointer(outputs[1]).pointer(pattern.addr());
        };
        call.line(write);
        self.default_comment(&call, "pattern_2d_start_value");
        let answer = self.app.pattern_2d_start_value(pattern);
        call.line(|l| {
            let kind = answer.0.0;
            if kind == 0 {
                write(l);
            } else {
                l.contents_double(answer.1)
                    .contents_double(answer.2)
                    .pointer(pattern.addr());
            }
            l.returning()
                .enumeration(texts::DCM_pattern_start_value_return(kind), kind);
        });
        answer
    }

    /// Measured in the journals of the API profile: two equal lines `DCM_pattern_value_update ( %p value )`.
    pub(crate) fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        self.same_lines(
            "DCM_pattern_value_update",
            |l| {
                l.pointer(pattern.addr()).double(value);
            },
            || self.app.pattern_value_update(pattern, value),
        );
    }

    /// `DCM2_application_frustum::pattern_2d_value_update(p, v1, v2)` (0x550540): two equal lines `( %p v1 v2 )`, with
    /// the comment of the default between them.
    pub(crate) fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(pattern.addr()).double(value1).double(value2);
        };
        self.same_lines("DCM_pattern_2d_value_update", write, || {
            self.app.pattern_2d_value_update(pattern, value1, value2);
        });
    }

    pub(crate) fn circular_pattern_alignment(&self, pattern: AppPtr) -> ffi::DCM_circ_patt_alignment {
        self.unported("DCM_circular_pattern_alignment");
        self.app.circular_pattern_alignment(pattern)
    }
}

/// The callbacks of the conics, the splines, the variables, the inequalities, the scaling, and the others (tasks CB.C1
/// thru CB.X6). Each one takes its journal line number, and none has a port of its lines.
impl<F: Application> AppFrustum<F> {
    pub(crate) fn equal_derivative_alignment(&self, d: AppPtr) -> ffi::DCM_ed_alignment {
        self.unported("DCM_equal_derivative_alignment");
        self.app.equal_derivative_alignment(d)
    }

    pub(crate) fn equal_distance_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        // `DCM2_application_frustum::equal_distance_half_space`: the lines of `dimension_half_space` (measured in the
        // journals of the API profile).
        self.half_space_lines("DCM_equal_distance_half_space", d, g1, g2, want, || {
            self.app.equal_distance_half_space(d, g1, g2, want)
        })
    }

    pub(crate) fn resolve_zero_diamond(
        &self,
        g1: AppPtr,
        g2: AppPtr,
        g3: AppPtr,
        g4: AppPtr,
        diamond: ffi::DCM_diamond_type,
    ) -> ffi::DCM_diamond_type {
        // `DCM2_application_frustum::resolve_zero_diamond`: `( %g1 %g2 %g3 %g4 DCM_diamond_type )`, the comment of the
        // default, then the same tokens and `: DCM_diamond_type` (measured in the journals of the API profile).
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(g1.addr())
                .pointer(g2.addr())
                .pointer(g3.addr())
                .pointer(g4.addr())
                .enumeration(texts::DCM_diamond_type(diamond.0), diamond.0);
        };
        let mut call = self.frustum("DCM_resolve_zero_diamond");
        call.line(write);
        self.default_comment(&call, "resolve_zero_diamond");
        let answer = self.app.resolve_zero_diamond(g1, g2, g3, g4, diamond);
        call.line(|l| {
            write(l);
            l.returning().enumeration(texts::DCM_diamond_type(answer.0), answer.0);
        });
        answer
    }

    /// `DCM2_application_frustum::get_scaling_centre(set, out)` (0x550940): `DCM_scaling_centre ( %set %out )`, then
    /// for the answers 0 and 1 `DCM_scaling_centre ( %set %out ) : DCM_SCALING_CENTRE_ORIGIN` (or `_DEFAULT`). With
    /// no function of the application, the library uses a default of its own (the origin, or the default with option
    /// 10210), which writes no comment. Another answer writes no second line.
    ///
    /// # Panics
    ///
    /// For the answer 2 (`DCM_SCALING_CENTRE_SPECIFIED`) in an open journal: the line of the contents of the output
    /// pointer is not measured (task B.7, part a).
    pub(crate) fn scaling_centre(&self, set: AppPtr) -> (ffi::DCM_scaling_centre_return, AppPtr) {
        let mut call = self.frustum("DCM_scaling_centre");
        let out = [0_usize; 1];
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(set.addr()).pointer(out.as_ptr().addr());
        };
        call.line(write);
        let answer = self.app.scaling_centre(set);
        let text = match answer.0.0 {
            0 => Some("DCM_SCALING_CENTRE_ORIGIN"),
            1 => Some("DCM_SCALING_CENTRE_DEFAULT"),
            2 => {
                assert!(
                    !call.writes(),
                    "the journal line of DCM_scaling_centre with a specified centre (the contents of the output \
                     pointer) is not measured (task B.7, part a)"
                );
                None
            }
            _ => None,
        };
        if let Some(text) = text {
            call.line(|l| {
                write(l);
                l.returning().token(text);
            });
        }
        answer
    }

    /// `DCM2_application_frustum::scale_direction` (0x5421c0): the journal lines `( %out %set )`, then `( &( x y ) %set
    /// ) : DCM_scaling_direction_return` with the vector that the application wrote (the default writes zeros).
    pub(crate) fn scale_direction(&self, set: AppPtr) -> (ffi::DCM_scaling_direction_return, [f64; 2]) {
        let mut call = self.frustum("DCM_scale_direction");
        let out = [0.0_f64; 2];
        call.line(|l| {
            l.pointer(out.as_ptr().addr()).pointer(set.addr());
        });
        self.default_comment(&call, "scale_direction");
        let answer = self.app.scale_direction(set);
        call.line(|l| {
            let (kind, vector) = answer;
            l.vector(&vector).pointer(set.addr()).returning();
            l.enumeration(texts::DCM_scaling_direction_return(kind.0), kind.0);
        });
        answer
    }

    pub(crate) fn size_start_value(&self, g: AppPtr) -> f64 {
        self.unported("DCM_size_start_value");
        self.app.size_start_value(g)
    }

    pub(crate) fn equal_value_dimension_type(&self, d: AppPtr) -> ffi::DCM_d_type {
        self.unported("DCM_equal_value_dimension_type");
        self.app.equal_value_dimension_type(d)
    }

    /// The first part of `DCM2_application_frustum::conic_update` (0x545b10): the line `( %g [ BITS ] )`, with the
    /// names of `DCM_conic_data_mask`, the comment of the default, and the answer of the application. An answer is
    /// the call of `DCM_update_conic` of the application in the callback: the caller runs it with its journal lines
    /// (one level deeper, measured with `gdb` in the api seed 4847), then gives the journal call to
    /// [`Self::conic_update_end`] for the second line.
    pub(crate) fn conic_update_begin(&self, g: AppPtr, mask: u32) -> (Option<ConicUpdateAnswer>, Call) {
        let mut callback = self.frustum("DCM_conic_update");
        callback.line(|l| conic_update_tokens(l, g, mask));
        self.default_comment(&callback, "conic_update");
        (self.app.conic_update(g, mask), callback)
    }

    /// The two lines of `DCM2_application_frustum::conic_update` (0x545b10) with no work between them: the form of the
    /// callback trait. The solve calls [`Self::conic_update_begin`] and [`Self::conic_update_end`] around the work of
    /// the answer.
    pub(crate) fn conic_update(&self, g: AppPtr, mask: u32) -> Option<ConicUpdateAnswer> {
        let (answer, callback) = self.conic_update_begin(g, mask);
        Self::conic_update_end(callback, g, mask);
        answer
    }

    /// The second line of `DCM2_application_frustum::conic_update` (0x545b10): the line of
    /// [`Self::conic_update_begin`] again.
    pub(crate) fn conic_update_end(mut callback: Call, g: AppPtr, mask: u32) {
        callback.line(|l| conic_update_tokens(l, g, mask));
    }

    /// The result of the answer of `conic_update`: not a callback of the original, thus no journal line.
    pub(crate) fn conic_update_answered(&self, g: AppPtr, status: i32, bad_mask: u32) {
        self.app.conic_update_answered(g, status, bad_mask);
    }

    pub(crate) fn conic_changed(&self, g: AppPtr) {
        self.unported("DCM_conic_changed");
        self.app.conic_changed(g);
    }

    pub(crate) fn scale_transform(&self, value: f64, g: AppPtr) {
        self.unported("DCM_scale_transform");
        self.app.scale_transform(value, g);
    }

    pub(crate) fn bi_scale_transform(&self, value1: f64, value2: f64, g: AppPtr) {
        self.unported("DCM_bi_scale_transform");
        self.app.bi_scale_transform(value1, value2, g);
    }

    pub(crate) fn size_transform(&self, g: AppPtr, value: f64) {
        self.unported("DCM_size_transform");
        self.app.size_transform(g, value);
    }

    /// `DCM2_application_frustum::variable_angle_value` (0x5467d0): the line `v out` with the address of the output
    /// value, the comment of the default, and the line `v &value ) : status`. The caller
    /// (`DCM2_variable::update_angle_start_value`, 0xb7b790) gives the output value 0.0, and the default (0x540fc0)
    /// writes nothing and gives `DCM_VARIABLE_ANGLE_KEEP`.
    pub(crate) fn variable_angle_value(&self, v: AppPtr) -> (ffi::DCM_variable_angle_return, f64) {
        const NAME: &str = "DCM_variable_angle_value";
        let mut call = self.frustum(NAME);
        let out = 0.0_f64;
        call.line(|l| {
            l.pointer(v.addr()).pointer(std::ptr::from_ref(&out).addr());
        });
        self.default_comment(&call, &NAME[4..]);
        let (status, value) = self.app.variable_angle_value(v);
        call.line(|l| {
            l.pointer(v.addr()).contents_double(value).returning();
            l.enumeration(texts::DCM_variable_angle_return(status.0), status.0);
        });
        (status, value)
    }

    pub(crate) fn equation_p_node_derivative_value(
        &self,
        e: AppPtr,
        p: AppPtr,
        c: AppPtr,
    ) -> (ffi::DCM_equation_status, f64) {
        self.unported("DCM_equation_p_node_derivative_value");
        self.app.equation_p_node_derivative_value(e, p, c)
    }

    /// `DCM2_application_frustum::inequality_minimum(&value, ae)` (0x5475a0): the lines of [`Self::inequality_bound`].
    pub(crate) fn inequality_minimum(&self, e: AppPtr, value: &mut f64) -> i32 {
        self.inequality_bound("DCM_inequality_minimum", e, value, |value| {
            self.app.inequality_minimum(e, value)
        })
    }

    /// `DCM2_application_frustum::inequality_maximum(&value, ae)` (0x547780): the lines of [`Self::inequality_bound`].
    pub(crate) fn inequality_maximum(&self, e: AppPtr, value: &mut f64) -> i32 {
        self.inequality_bound("DCM_inequality_maximum", e, value, |value| {
            self.app.inequality_maximum(e, value)
        })
    }

    /// The two lines of `inequality_minimum` (0x5475a0) and `inequality_maximum` (0x547780) around `run`: the address
    /// of `value` and `ae`, then after the callback: for a result r that is not 0, `&value ae ) : r` with the value
    /// after the callback, else `address ae ) : FALSE`. `DCU_boolean` (0xb6d8d0) writes r as `TRUE` for 1, and as
    /// `%d` for a value other than 0 and 1. The functions write no comment for a default. The result is r.
    fn inequality_bound(
        &self,
        name: &'static str,
        e: AppPtr,
        value: &mut f64,
        run: impl FnOnce(&mut f64) -> i32,
    ) -> i32 {
        let mut call = self.frustum(name);
        let address = std::ptr::from_mut(value).addr();
        call.line(|l| {
            l.pointer(address).pointer(e.addr());
        });
        let result = run(value);
        let written = *value;
        call.line(|l| {
            if result == 0 {
                l.pointer(address).pointer(e.addr()).returning().boolean(0);
            } else {
                l.contents_double(written).pointer(e.addr()).returning().boolean(result);
            }
        });
        result
    }
}

/// The callbacks of [`ValueOutput`]. The core calls only `winding_angle_new_value`, in the output of the winding angles
/// of the arc length d nodes (`output_winding_angles`).
impl<F: Application> AppFrustum<F> {
    /// `DCM2_application_frustum::equal_distance_dimension_point_update(point, d, g1, g2)` (0x54d9c0): two equal lines
    /// `( &( x y ) %d %g1 %g2 )` (`vector2`), with the comment of the default between them.
    pub(crate) fn equal_distance_dimension_point_update(&self, d: AppPtr, g1: AppPtr, g2: AppPtr, point: [f64; 2]) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.vector(&point).pointer(d.addr()).pointer(g1.addr()).pointer(g2.addr());
        };
        self.same_lines("DCM_equal_distance_dimension_point_update", write, || {
            self.app.equal_distance_dimension_point_update(d, g1, g2, point);
        });
    }

    pub(crate) fn dimension_parameters_update(&self, d: AppPtr, values: [f64; 2]) {
        self.unported("DCM_dimension_parameters_update");
        self.app.dimension_parameters_update(d, values);
    }

    pub(crate) fn equal_distance_dimension_parameter_update(&self, value: f64, d: AppPtr, g1: AppPtr, g2: AppPtr) {
        self.unported("DCM_equal_distance_dimension_parameter_update");
        self.app.equal_distance_dimension_parameter_update(value, d, g1, g2);
    }

    /// `DCM2_application_frustum::winding_angle_new_value(value, ad)` (0x550130, frustum slot 98). The original calls
    /// it in `DCM2_arc_length_d_node::output_winding_angle` (0x283c30) after a solve, if the winding angle changed.
    ///
    /// The lines: two equal lines `( value %d )`, with the comment of the default between them.
    pub(crate) fn winding_angle_new_value(&self, value: f64, d: AppPtr) {
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.double(value).pointer(d.addr());
        };
        self.same_lines("DCM_winding_angle_new_value", write, || {
            self.app.winding_angle_new_value(value, d);
        });
    }
}

/// Implement each callback trait for the adapter: each trait method calls the method of the adapter with the same name.
macro_rules! forward {
    ($($trait:ident { $(fn $name:ident($($arg:ident: $ty:ty),*) $(-> $ret:ty)?;)* })*) => {$(
        impl<F: Application> $trait for AppFrustum<F> {
            $(fn $name(&self, $($arg: $ty),*) $(-> $ret)? {
                AppFrustum::$name(self, $($arg),*)
            })*
        }
    )*};
}

forward! {
    GeometryRead {
        fn g_identify(g: AppPtr) -> GType;
        fn point_point(g: AppPtr) -> [f64; 2];
        fn line_point(g: AppPtr) -> [f64; 2];
        fn line_direction(g: AppPtr) -> [f64; 2];
        fn circle_center(g: AppPtr) -> [f64; 2];
        fn circle_radius(g: AppPtr) -> f64;
    }
    DimensionRead {
        fn dimension_type(d: AppPtr) -> DType;
        fn dimension_value(d: AppPtr) -> f64;
        fn dimension_point(d: AppPtr, g: AppPtr) -> Option<[f64; 2]>;
        fn directed_distance(d: AppPtr) -> DirectedDistance;
        fn equal_distance_dimension_point(d: AppPtr, g1: AppPtr, g2: AppPtr) -> Option<[f64; 2]>;
        fn winding_angle_start_value(d: AppPtr) -> (i32, f64);
        fn dimension_parameters(d: AppPtr) -> [f64; 2];
        fn equal_distance_dimension_parameter(d: AppPtr, g1: AppPtr, g2: AppPtr)
            -> (ffi::DCM_equal_distance_parameter, f64);
        fn ellipse_dimension_parameter(d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64);
        fn equal_value_dimension_type(d: AppPtr) -> ffi::DCM_d_type;
    }
    Resolution {
        fn dd_alignment(d: AppPtr) -> ffi::DCM_alignment;
        fn dimension_alignment(d: AppPtr) -> ffi::DCM_alignment;
        fn symmetry_alignment(d: AppPtr) -> ffi::DCM_sym_alignment;
        fn tangent_alignment(d: AppPtr) -> ffi::DCM_tan_alignment;
        fn normal_alignment(d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment;
        fn dimension_rigid(d: AppPtr) -> ffi::DCM_d_rigidity;
        fn dimension_half_space(d: AppPtr, g1: AppPtr, g2: AppPtr, want: (bool, bool))
            -> (ffi::DCM_half_space, ffi::DCM_half_space);
        fn equal_derivative_alignment(d: AppPtr) -> ffi::DCM_ed_alignment;
        fn equal_distance_half_space(d: AppPtr, g1: AppPtr, g2: AppPtr, want: (bool, bool))
            -> (ffi::DCM_half_space, ffi::DCM_half_space);
        fn resolve_zero_diamond(g1: AppPtr, g2: AppPtr, g3: AppPtr, g4: AppPtr, diamond: ffi::DCM_diamond_type)
            -> ffi::DCM_diamond_type;
    }
    GeometryProperty {
        fn g_transform_bias(g: AppPtr) -> (ffi::DCM_transform_bias, f64);
        fn circle_allow_zero_radius(g: AppPtr) -> ffi::DCM_allow_zero_radius;
        fn circle_allow_inversion(g: AppPtr) -> ffi::DCM_allow_circle_inversion;
        fn v_transform_bias(v: AppPtr) -> (ffi::DCM_transform_bias, f64);
        fn relative_transform_transform(r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]);
        fn copy_transform(copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3];
        fn scaling_centre(set: AppPtr) -> (ffi::DCM_scaling_centre_return, AppPtr);
        fn scale_direction(set: AppPtr) -> (ffi::DCM_scaling_direction_return, [f64; 2]);
        fn size_start_value(g: AppPtr) -> f64;
    }
    GeometryOutput {
        fn transform(g: AppPtr, matrix: &[[f64; 3]; 3]);
        fn set_radius(g: AppPtr, radius: f64);
        fn update_copy_transform(copy: AppPtr, original: AppPtr, matrix: &[[f64; 3]; 3]);
        fn spline_changed(g: AppPtr);
        fn spline_update(g: AppPtr, mask: u32);
        fn conic_update(g: AppPtr, mask: u32) -> Option<ConicUpdateAnswer>;
        fn conic_update_answered(g: AppPtr, status: i32, bad_mask: u32);
        fn conic_changed(g: AppPtr);
        fn scale_transform(value: f64, g: AppPtr);
        fn bi_scale_transform(value1: f64, value2: f64, g: AppPtr);
        fn size_transform(g: AppPtr, value: f64);
    }
    ValueOutput {
        fn equal_distance_dimension_point_update(d: AppPtr, g1: AppPtr, g2: AppPtr, point: [f64; 2]);
        fn dimension_parameters_update(d: AppPtr, values: [f64; 2]);
        fn equal_distance_dimension_parameter_update(value: f64, d: AppPtr, g1: AppPtr, g2: AppPtr);
        fn winding_angle_new_value(value: f64, d: AppPtr);
    }
    Ellipses {
        fn ellipse_center(g: AppPtr) -> [f64; 2];
        fn ellipse_direction(g: AppPtr) -> [f64; 2];
        fn ellipse_major_radius(g: AppPtr) -> f64;
        fn ellipse_minor_radius(g: AppPtr) -> f64;
        fn set_major_radius(g: AppPtr, radius: f64);
        fn set_minor_radius(g: AppPtr, radius: f64);
    }
    HelpParameters {
        fn dimension_parameter(d: AppPtr, g: AppPtr) -> f64;
        fn dimension_point_update(d: AppPtr, g: AppPtr, point: [f64; 2]);
        fn dimension_parameter_update(value: f64, d: AppPtr, g: AppPtr);
    }
    StatusOutput {
        fn g_status(old: GNodeStatus, new: GNodeStatus, g: AppPtr);
        fn new_underdefined_status(old: i32, new: i32, g: AppPtr);
        fn v_status(old: GNodeStatus, new: GNodeStatus, v: AppPtr);
        fn p_status(old: GNodeStatus, new: GNodeStatus, p: AppPtr);
        fn d_status(old: DNodeStatus, new: DNodeStatus, d: AppPtr);
        fn e_status(old: DNodeStatus, new: DNodeStatus, e: AppPtr);
        fn d_satisfied_status(status: SatisfiedStatus, d: AppPtr);
        fn r_satisfied_status(status: SatisfiedStatus, r: AppPtr);
        fn e_satisfied_status(status: SatisfiedStatus, e: AppPtr);
        fn circle_inverted(g: AppPtr);
        fn circle_just_inverted(g: AppPtr);
        fn spline_status(g: AppPtr);
    }
    Control {
        fn abort_dcm(ds: AppPtr) -> bool;
        fn abort() -> bool;
        fn erased_node(kind: NodeType, node: AnyNode, app: AppPtr);
        fn run_multiple_tasks(ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome;
        fn integration_debug_message(ds: AppPtr, kind: DebugMessageType, text1: &CStr, text2: &CStr);
        fn debug_message(kind: DebugMessageType, text1: &CStr, text2: &CStr);
        fn registered_function(field: &str) -> usize;
        fn journal_node_pointer(node: AnyNode) -> usize;
    }
    Equations {
        fn variable_start_value(v: AppPtr) -> f64;
        fn variable_dist_start_sign(v: AppPtr) -> ffi::DCM_var_dist_sign;
        fn variable_new_value(value: f64, v: AppPtr);
        fn equation_type(e: AppPtr) -> ffi::DCM_e_type;
        fn equation_constant_value(e: AppPtr) -> f64;
        fn equation_coefficient_value(e: AppPtr, v: AppPtr, c: AppPtr) -> f64;
        fn equation_residual(e: AppPtr, values: &dyn VariableValues) -> (ffi::DCM_equation_status, f64);
        fn equation_derivative_value(e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64);
        fn variable_angle_value(v: AppPtr) -> (ffi::DCM_variable_angle_return, f64);
        fn equation_p_node_derivative_value(e: AppPtr, p: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64);
        fn inequality_minimum(e: AppPtr, value: &mut f64) -> i32;
        fn inequality_maximum(e: AppPtr, value: &mut f64) -> i32;
    }
    Patterns {
        fn pattern_multiplier(d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32;
        fn pattern_2d_multipliers(d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32);
        fn pattern_start_value(pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64);
        fn pattern_2d_start_value(pattern: AppPtr) -> (ffi::DCM_pattern_start_value_return, f64, f64);
        fn pattern_value_update(pattern: AppPtr, value: f64);
        fn pattern_2d_value_update(pattern: AppPtr, value1: f64, value2: f64);
        fn circular_pattern_alignment(pattern: AppPtr) -> ffi::DCM_circ_patt_alignment;
    }
    Parametrics {
        fn parametric_limits(g: AppPtr) -> Option<[f64; 2]>;
        fn parametric_period(g: AppPtr) -> f64;
        fn parametric_direction(g: AppPtr) -> [f64; 2];
        fn parametric_evaluator(g: AppPtr, t: f64, requested: [bool; 3]) -> CurveValues;
        fn parametric_n_discons(g: AppPtr) -> i32;
        fn parametric_discon_data(g: AppPtr, n: i32, side: ffi::DCM_discontinuity_side, requested: [bool; 4])
            -> (f64, CurveValues);
        fn p_node_discon_side(p: AppPtr) -> ffi::DCM_pn_discon_side;
        fn parametric_extension_data(g: AppPtr, end: ffi::DCM_para_ext_end) -> ExtensionData;
        fn parametric_extension_parameters(g: AppPtr, end: ffi::DCM_para_ext_end) -> [f64; 2];
        fn parametric_extension_evaluator(g: AppPtr, t: f64, end: ffi::DCM_para_ext_end, requested: [bool; 3])
            -> CurveValues;
        fn parametric_regenerate(g: AppPtr);
        fn parametric_undo_regenerate(g: AppPtr) -> bool;
    }
    Offsets {
        fn offset_orientation(offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side;
        fn offset_distance(offset: AppPtr, parent: AppPtr) -> f64;
        fn update_offset_data(offset: AppPtr, parent: AppPtr, side: ffi::DCM_offset_side, distance: f64, n: i32);
    }
}

#[cfg(test)]
mod tests {
    /// The callback traits that `Application` holds.
    const TRAITS: [&str; 14] = [
        "Parametrics",
        "Offsets",
        "GeometryRead",
        "GeometryProperty",
        "DimensionRead",
        "Resolution",
        "GeometryOutput",
        "ValueOutput",
        "StatusOutput",
        "Control",
        "Equations",
        "Patterns",
        "Ellipses",
        "HelpParameters",
    ];

    /// Each method of a callback trait has a method of the adapter and a line of `forward!`. A missing method makes the
    /// core call the application with no journal lines, or the default of the trait in place of the method of the
    /// application. O(n·m) in the lines of the two files.
    #[test]
    fn each_callback_of_the_traits_has_a_method_of_the_adapter() {
        let app = include_str!("../../dcm-frustum/src/app.rs");
        let adapter = include_str!("frustum_adapter.rs");
        let body = app.split("#[cfg(test)]").next().unwrap_or(app);
        let (mut inside, mut count, mut missing) = (false, 0, Vec::new());
        for line in body.lines() {
            if let Some(rest) = line.strip_prefix("pub trait ") {
                inside = TRAITS
                    .iter()
                    .any(|name| rest.split([' ', ':', '{']).next() == Some(name));
            } else if line == "}" {
                inside = false;
            } else if inside && let Some(rest) = line.strip_prefix("    fn ") {
                let name = rest.split(['(', '<']).next().unwrap_or(rest);
                count += 1;
                let method = adapter.contains(&format!("pub(crate) fn {name}("));
                let forward = adapter.contains(&format!("        fn {name}("));
                if !method || !forward {
                    missing.push(name);
                }
            }
        }
        assert!(
            count >= 76,
            "the scan found {count} callbacks, and the traits have 76 or more"
        );
        assert!(
            missing.is_empty(),
            "the adapter has no method or no forward for {missing:?}"
        );
    }

    /// A default of [`super::COUNTED_DEFAULTS`] takes its line number with no guess. A default outside the list keeps
    /// the guess, and each counted name is a frustum field with a default.
    #[test]
    fn a_counted_default_makes_no_guess() {
        use crate::system::test_app::TestApp;
        let adapter = super::AppFrustum::new(TestApp::default());
        adapter.unported("DCM_pattern_start_value");
        adapter.unported("DCM_spline_update");
        assert_eq!(
            adapter.journaller().last_line(),
            1,
            "two numbers after the start value -1"
        );
        assert_eq!(adapter.journaller().guessed(), None);
        adapter.unported("DCM_conic_changed");
        assert_eq!(adapter.journaller().guessed().as_deref(), Some("DCM_conic_changed"));
        for field in super::COUNTED_DEFAULTS {
            assert!(super::has_default(field), "{field} has no default");
        }
    }
}
