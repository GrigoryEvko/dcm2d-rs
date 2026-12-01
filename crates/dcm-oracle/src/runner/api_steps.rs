//! The steps of the API profile with no row in [`crate::calls::CALLS`] on a library: `autoconstrain2`,
//! `enquire_curve`, `other_system`, `thread`, `enquire_frustum`, `maths_frustum`, and `file_output` (task C.1el).
//!
//! Each function comes from [`crate::calls::STEP_FUNCTIONS`] by its C name. A library that does not export it gives an
//! error entry. A stub of `dcm-capi` stops the run before the call if the runner stops at stubs, as for a step `call`.

use std::ffi::{CString, c_char, c_int, c_void};
use std::path::Path;

use dcm_types::ffi;

use super::{Play, int, not_done, pointer_value};
use crate::calls::RawFn;
use crate::curves::{BsData, ConicData};
use crate::loader::Error;
use crate::log::Value;
use crate::scenario::EnumValue;

/// The mask of the scalar fields of the first call of `DCM_enquire_spline`: RIGIDITY, PERIODICITY, RATIONALITY,
/// DEGREE, and CP_N.
pub const SPLINE_SCALARS: u32 = 0x147;

/// The mask of the arrays of the second call of `DCM_enquire_spline`: KNOT_VECTOR and CP_VECTORS, and CP_WEIGHTS for a
/// rational spline.
pub const SPLINE_ARRAYS: u32 = 0x480;

/// The mask bit CP_WEIGHTS of `DCM_bs_data_mask`.
pub const SPLINE_WEIGHTS: u32 = 0x800;

/// The mask of the scalar fields of the first call of `DCM_enquire_conic`: TYPE, SHAPE, RIGIDITY, BEZIER_RHO, and CP_N.
pub const CONIC_SCALARS: u32 = 0x1f;

/// The mask of the second call of `DCM_enquire_conic`: CP_VECTORS, AXIS_DIRECTION, ECCENTRICITY, NEAR_VERTEX, and
/// NEAR_FOCUS.
pub const CONIC_ARRAYS: u32 = 0x7c0;

/// The largest number of control points that the second call of `DCM_enquire_spline` or `DCM_enquire_conic` asks for.
/// The splines and the conics of the generator have fewer.
pub const MAX_CONTROL_POINTS: usize = 64;

/// The number of fields of `DCM_frustum_functions`: 976 bytes of pointers.
pub const FRUSTUM_FIELDS: usize = 122;

/// The C struct `DCM_autocon_options`: 152 bytes (the layout of `DCM2_idimension_system::autoconstrain`, 0x2a22d0).
#[repr(C)]
#[derive(Debug)]
pub struct AutoconOptions {
    /// The `DCM_autocon_version` (offset 0)
    pub version: c_int,
    /// The linear tolerance (offset 8)
    pub linear: f64,
    /// The angular tolerance (offset 16)
    pub angular: f64,
    /// The mask of the types (offset 24)
    pub mask: c_int,
    /// The second mask, for `DCM_AUTOCON_VERSION_2` (offset 28)
    pub mask2: c_int,
    /// The first five lists and their counts (offsets 32 thru 104)
    pub lists: [ListField; 5],
    /// The sixth list (offset 112)
    pub last: *mut *mut ffi::g_node,
    /// The count of the sixth list (offset 120)
    pub last_count: c_int,
    /// The `DCM_solving_mode` (offset 124: the field after the count of the sixth list)
    pub mode: c_int,
    /// The `DCM_autocon_check_movement` (offset 128)
    pub check: c_int,
    /// The linear and the angular tolerance of the movement check (offsets 136 and 144)
    pub movement: [f64; 2],
}

/// One list of geometries of `DCM_autocon_options` and its count: 16 bytes with the padding.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct ListField {
    /// The array of g nodes, or null
    pub nodes: *mut *mut ffi::g_node,
    /// The number of g nodes
    pub count: c_int,
}

/// The type of `DCM_autoconstrain2`.
type Autoconstrain2 = unsafe extern "C" fn(*mut ffi::dimension_system, *mut AutoconOptions) -> c_int;

/// The type of `DCM_enquire_spline`.
type EnquireSpline = unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut BsData) -> c_int;

/// The type of `DCM_enquire_conic`.
type EnquireConic = unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::g_node, *mut ConicData) -> c_int;

/// Return the C `int` of an enum value, or the error of the scenario.
fn enum_int(value: &EnumValue, name: &str) -> Result<c_int, Error> {
    value.resolve_int(name)
}

/// Return the log value of a C `bool` as an `int`.
fn flag(value: bool) -> Value {
    Value::Int(value.into())
}

impl Play<'_> {
    /// Return the address of a function of [`crate::calls::STEP_FUNCTIONS`] as the function pointer type `F`, or
    /// record why the runner does not do the step `op`. A stub of `dcm-capi` stops the run if the runner stops at
    /// stubs, and then the result is `None`.
    ///
    /// # Safety
    ///
    /// `F` must be the function pointer type of the C function `name`.
    unsafe fn function<F: Copy>(&mut self, op: &str, name: &str) -> Option<F> {
        const { assert!(size_of::<F>() == size_of::<RawFn>()) };
        if self.stop_before_stub(op, name) {
            return None;
        }
        let Some(address) = self.calls.get(name) else {
            not_done(op, format!("the library of the runner does not export {name}"));
            return None;
        };
        // SAFETY: `F` has the size of a function pointer, and the caller guarantees that it is the type of `name`.
        Some(unsafe { std::mem::transmute_copy::<RawFn, F>(&address) })
    }

    /// Return the g nodes of a list of geometry ids, or record why the runner does not do the step `op`.
    fn g_nodes(&self, ids: &[u32], op: &str) -> Option<Vec<*mut ffi::g_node>> {
        ids.iter().map(|id| self.g_node(*id, op)).collect()
    }

    /// The step `autoconstrain2`: `DCM_autoconstrain2(ds, options)`.
    #[expect(clippy::too_many_arguments, reason = "the fields of one step of the scenario")]
    pub(super) fn autoconstrain2(
        &mut self,
        version: &EnumValue,
        tolerances: [f64; 2],
        masks: [i32; 2],
        lists: &[Vec<u32>; 6],
        mode: &EnumValue,
        check: &EnumValue,
        movement: [f64; 2],
    ) -> Result<(), Error> {
        const OP: &str = "autoconstrain2";
        const NAME: &str = "DCM_autoconstrain2";
        let mut arrays = Vec::with_capacity(6);
        for list in lists {
            let Some(nodes) = self.g_nodes(list, OP) else {
                return Ok(());
            };
            arrays.push(nodes);
        }
        let version = enum_int(version, "DCM_autocon_version")?;
        let mode = enum_int(mode, "DCM_solving_mode")?;
        let check = enum_int(check, "DCM_autocon_check_movement")?;
        // SAFETY: the type is the signature of `DCM_autoconstrain2` (spec/capi.json).
        let Some(function) = (unsafe { self.function::<Autoconstrain2>(OP, NAME) }) else {
            return Ok(());
        };
        let mut args = vec![
            int(version),
            Value::F64(tolerances[0].into()),
            Value::F64(tolerances[1].into()),
            int(masks[0]),
            int(masks[1]),
        ];
        let mut fields = [ListField {
            nodes: std::ptr::null_mut(),
            count: 0,
        }; 6];
        for (field, nodes) in fields.iter_mut().zip(arrays.iter_mut()) {
            args.extend(nodes.iter().map(|g| pointer_value(g.cast())));
            let count = c_int::try_from(nodes.len()).unwrap_or(c_int::MAX);
            args.push(int(count));
            if !nodes.is_empty() {
                *field = ListField {
                    nodes: nodes.as_mut_ptr(),
                    count,
                };
            }
        }
        args.extend([int(mode), int(check), Value::doubles(&movement)]);
        let [first, second, third, fourth, fifth, sixth] = fields;
        let mut options = AutoconOptions {
            version,
            linear: tolerances[0],
            angular: tolerances[1],
            mask: masks[0],
            mask2: masks[1],
            lists: [first, second, third, fourth, fifth],
            last: sixth.nodes,
            last_count: sixth.count,
            mode,
            check,
            movement,
        };
        let ds = self.ds;
        // SAFETY: `ds` is active, the options have the layout of the original, and each list points into `arrays`,
        // which lives until the return.
        let result = self.call(NAME, args, || unsafe { function(ds, &raw mut options) });
        self.finish_return(Some(int(result)), Vec::new());
        Ok(())
    }

    /// The step `enquire_curve`: two calls of `DCM_enquire_spline` or `DCM_enquire_conic`. The first call asks for
    /// the scalar fields, and the second for the arrays with the number of control points of the first call.
    pub(super) fn enquire_curve(&mut self, geometry: u32, conic: bool) {
        const OP: &str = "enquire_curve";
        let Some(g) = self.g_node(geometry, OP) else {
            return;
        };
        if conic {
            // SAFETY: the type is the signature of `DCM_enquire_conic`.
            if let Some(function) = unsafe { self.function::<EnquireConic>(OP, "DCM_enquire_conic") } {
                self.enquire_conic(function, g);
            }
        } else if let Some(function) = unsafe { self.function::<EnquireSpline>(OP, "DCM_enquire_spline") } {
            // SAFETY: (of the `function` call above) the type is the signature of `DCM_enquire_spline`.
            self.enquire_curve_spline(function, g);
        }
    }

    /// The two calls of `DCM_enquire_spline` of [`Self::enquire_curve`].
    fn enquire_curve_spline(&self, function: EnquireSpline, g: *mut ffi::g_node) {
        const NAME: &str = "DCM_enquire_spline";
        let ds = self.ds;
        // SAFETY: the struct of the original is plain data: zeros are null pointers and zero counts.
        let mut data: BsData = unsafe { std::mem::zeroed() };
        data.mask = SPLINE_SCALARS;
        let args = vec![
            pointer_value(g.cast()),
            int(c_int::try_from(SPLINE_SCALARS).unwrap_or(0)),
        ];
        // SAFETY: `ds` is active, `g` is an active node of it, and the struct has no array for the scalar mask.
        let status = self.call(NAME, args, || unsafe { function(ds, g, &raw mut data) });
        let scalars = vec![
            int(c_int::try_from(data.bad_mask).unwrap_or(-1)),
            int(data.rigidity),
            int(data.periodicity),
            int(data.rationality),
            int(data.degree),
            int(data.cp_n),
        ];
        self.finish_return(Some(int(status)), scalars);
        let Ok(count) = usize::try_from(data.cp_n) else {
            return;
        };
        let degree = usize::try_from(data.degree).unwrap_or(0);
        if count == 0 || count > MAX_CONTROL_POINTS || degree > MAX_CONTROL_POINTS {
            return;
        }
        let rational = data.rationality != 0;
        let knots_n = count + degree + 1;
        let mut knots = vec![f64::NAN; knots_n];
        let mut vectors = vec![f64::NAN; 2 * count];
        let mut weights = vec![f64::NAN; count];
        let mask = SPLINE_ARRAYS | if rational { SPLINE_WEIGHTS } else { 0 };
        // SAFETY: as above.
        let mut arrays: BsData = unsafe { std::mem::zeroed() };
        arrays.mask = mask;
        arrays.cp_n = data.cp_n;
        arrays.degree = data.degree;
        arrays.knots = knots.as_mut_ptr();
        arrays.cp_vectors = vectors.as_mut_ptr();
        if rational {
            arrays.cp_weights = weights.as_mut_ptr();
        }
        let args = vec![pointer_value(g.cast()), int(c_int::try_from(mask).unwrap_or(0))];
        // SAFETY: `ds` is active, `g` is an active node of it, and each array has the size of the count of the first
        // call: `cp_n + degree + 1` knots, two values for each control point, and one weight for each.
        let status = self.call(NAME, args, || unsafe { function(ds, g, &raw mut arrays) });
        let mut out = vec![
            int(c_int::try_from(arrays.bad_mask).unwrap_or(-1)),
            Value::doubles(&knots),
            Value::doubles(&vectors),
        ];
        if rational {
            out.push(Value::doubles(&weights));
        }
        self.finish_return(Some(int(status)), out);
    }

    /// The two calls of `DCM_enquire_conic` of [`Self::enquire_curve`].
    fn enquire_conic(&self, function: EnquireConic, g: *mut ffi::g_node) {
        const NAME: &str = "DCM_enquire_conic";
        let ds = self.ds;
        // SAFETY: the struct of the original is plain data: zeros are null pointers and zero counts.
        let mut data: ConicData = unsafe { std::mem::zeroed() };
        data.mask = CONIC_SCALARS;
        let args = vec![
            pointer_value(g.cast()),
            int(c_int::try_from(CONIC_SCALARS).unwrap_or(0)),
        ];
        // SAFETY: `ds` is active, `g` is an active node of it, and the scalar mask needs no array.
        let status = self.call(NAME, args, || unsafe { function(ds, g, &raw mut data) });
        let scalars = vec![
            int(c_int::try_from(data.bad_mask).unwrap_or(-1)),
            int(data.kind),
            int(data.shape),
            int(data.rigidity),
            Value::F64(data.rho.into()),
            int(data.cp_n),
        ];
        self.finish_return(Some(int(status)), scalars);
        let Ok(count) = usize::try_from(data.cp_n) else {
            return;
        };
        if count == 0 || count > MAX_CONTROL_POINTS {
            return;
        }
        let mut vectors = vec![f64::NAN; 2 * count];
        // SAFETY: as above.
        let mut arrays: ConicData = unsafe { std::mem::zeroed() };
        arrays.mask = CONIC_ARRAYS;
        arrays.cp_n = data.cp_n;
        arrays.cp_vectors = vectors.as_mut_ptr();
        let args = vec![pointer_value(g.cast()), int(c_int::try_from(CONIC_ARRAYS).unwrap_or(0))];
        // SAFETY: `ds` is active, `g` is an active node of it, and the array has two values for each control point.
        let status = self.call(NAME, args, || unsafe { function(ds, g, &raw mut arrays) });
        let out = vec![
            int(c_int::try_from(arrays.bad_mask).unwrap_or(-1)),
            Value::doubles(&vectors),
            Value::doubles(&arrays.axis_direction),
            Value::F64(arrays.eccentricity.into()),
            Value::doubles(&arrays.near_vertex),
            Value::doubles(&arrays.near_focus),
        ];
        self.finish_return(Some(int(status)), out);
    }

    /// The step `other_system`: a second system of the form `form`, `DCM_is_evaluated` of it, and its delete.
    pub(super) fn other_system(&mut self, form: i32) {
        const OP: &str = "other_system";
        type Plain = unsafe extern "C" fn() -> *mut ffi::dimension_system;
        type Two = unsafe extern "C" fn(f64, f64) -> *mut ffi::dimension_system;
        type Four = unsafe extern "C" fn(f64, f64, *mut c_void, *mut c_void) -> *mut ffi::dimension_system;
        let (linear, size) = (1e-8, 1000.0);
        let (name, args) = match form {
            0 => ("DCM_dimension_system", Vec::new()),
            2 => (
                "DCM_dimension_system2",
                vec![Value::F64(linear.into()), Value::F64(size.into())],
            ),
            _ => (
                "DCM_dimension_system4",
                vec![
                    Value::F64(linear.into()),
                    Value::F64(size.into()),
                    Value::App(0),
                    Value::Null,
                ],
            ),
        };
        // SAFETY: the type is the type of a function pointer. The call below gives it the signature of `name`.
        let Some(address) = (unsafe { self.function::<RawFn>(OP, name) }) else {
            return;
        };
        let app = crate::model::app_pointer(0);
        let other = self.call(name, args, || {
            // SAFETY: each type is the signature of its C function (spec/capi.json). The constructor needs no live
            // object, and the runner deletes the system below.
            unsafe {
                match form {
                    0 => std::mem::transmute::<RawFn, Plain>(address)(),
                    2 => std::mem::transmute::<RawFn, Two>(address)(linear, size),
                    _ => std::mem::transmute::<RawFn, Four>(address)(linear, size, app, std::ptr::null_mut()),
                }
            }
        });
        self.finish_return(Some(flag(!other.is_null())), Vec::new());
        if other.is_null() {
            return;
        }
        let (is_evaluated, delete) = (self.api.is_evaluated, self.api.delete_dimension_system);
        // SAFETY: `other` is a live system with no node and no registered callback.
        self.int_call("DCM_is_evaluated", Vec::new(), || unsafe { is_evaluated(other).0 });
        // SAFETY: `other` is a live system, and the runner does not use it after the delete.
        self.void_call("DCM_delete_dimension_system", Vec::new(), || unsafe { delete(other) });
    }

    /// The step `thread`: `DCM_register_thread()`, then `DCM_unregister_thread()`.
    pub(super) fn thread(&mut self) {
        for name in ["DCM_register_thread", "DCM_unregister_thread"] {
            // SAFETY: the two functions take no argument and give nothing.
            let Some(function) = (unsafe { self.function::<unsafe extern "C" fn()>("thread", name) }) else {
                return;
            };
            // SAFETY: the function has no body in 78.3.0.
            self.void_call(name, Vec::new(), || unsafe { function() });
        }
    }

    /// The step `enquire_frustum`: `DCM_enquire_frustum_functions(ds, table)`. The output gives the indexes of the
    /// fields that are not null, as a text, and the number of them that are not the registered function.
    pub(super) fn enquire_frustum(&mut self) {
        const NAME: &str = "DCM_enquire_frustum_functions";
        type Enquire = unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::DCM_frustum_functions);
        // SAFETY: the type is the signature of the C function.
        let Some(function) = (unsafe { self.function::<Enquire>("enquire_frustum", NAME) }) else {
            return;
        };
        let mut table = ffi::DCM_frustum_functions::default();
        let ds = self.ds;
        // SAFETY: `ds` is active, and the table has the 976 bytes of the original.
        self.call(NAME, Vec::new(), || unsafe { function(ds, &raw mut table) });
        let (indexes, different) = frustum_difference(&table, &self.table);
        self.finish_return(None, vec![Value::Text(indexes), int(different)]);
    }

    /// The step `maths_frustum`: `DCM_register_maths_frustum_functions` with a table of no function (`empty`) or of
    /// `dgels` only, then `DCM_enquire_maths_frustum_functions`. The output of the enquiry gives, for each of the four
    /// fields, 1 if it is not null.
    pub(super) fn maths_frustum(&mut self, empty: bool) {
        const OP: &str = "maths_frustum";
        type Register =
            unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::DCM_maths_frustum_functions) -> c_int;
        type Enquire = unsafe extern "C" fn(*mut ffi::dimension_system, *mut ffi::DCM_maths_frustum_functions);
        // SAFETY: each type is the signature of its C function.
        let Some(register) = (unsafe { self.function::<Register>(OP, "DCM_register_maths_frustum_functions") }) else {
            return;
        };
        let mut table = ffi::DCM_maths_frustum_functions::default();
        if !empty {
            table.dgels = Some(no_dgels);
        }
        let ds = self.ds;
        let args = maths_fields(&table);
        // SAFETY: `ds` is active, and the table has the 32 bytes of the original. The library rejects a table with
        // `dgels` only, thus it calls no function of it.
        let result = self.call("DCM_register_maths_frustum_functions", args, || unsafe {
            register(ds, &raw mut table)
        });
        self.finish_return(Some(int(result)), Vec::new());
        // SAFETY: as above.
        let Some(enquire) = (unsafe { self.function::<Enquire>(OP, "DCM_enquire_maths_frustum_functions") }) else {
            return;
        };
        let mut read = ffi::DCM_maths_frustum_functions::default();
        // SAFETY: `ds` is active, and the table has 32 writable bytes.
        self.call("DCM_enquire_maths_frustum_functions", Vec::new(), || unsafe {
            enquire(ds, &raw mut read)
        });
        self.finish_return(None, maths_fields(&read));
    }

    /// The step `file_output`: `DCM_journal`, `DCM_journal2`, `DCM_journal_by_ptr`, `DCM_debug_xmit`, or
    /// `DCM_debug_xmit_opts`. The file is in the directory of the journal files of the run.
    pub(super) fn file_output(&mut self, function: &str, n: i32) -> Result<(), Error> {
        const OP: &str = "file_output";
        type Plain = unsafe extern "C" fn(*mut ffi::dimension_system) -> c_int;
        type Named = unsafe extern "C" fn(*mut ffi::dimension_system, *const c_char) -> c_int;
        type NamedN = unsafe extern "C" fn(*mut ffi::dimension_system, *const c_char, c_int) -> c_int;
        type ByPtr = unsafe extern "C" fn(*mut ffi::dimension_system, *mut c_void, u32, c_int) -> c_int;
        let ds = self.ds;
        match function {
            "DCM_journal" | "DCM_debug_xmit" => {
                // SAFETY: the type is the signature of the two functions.
                let Some(call) = (unsafe { self.function::<Plain>(OP, function) }) else {
                    return Ok(());
                };
                let extension = if function == "DCM_journal" { "jou" } else { "xmt" };
                let path = self.journals.next_with(extension)?;
                let directory = path.parent().unwrap_or(Path::new("/")).to_path_buf();
                let fixed = if function == "DCM_journal" {
                    "dcm.jou"
                } else {
                    "dcmdebug.xmt"
                };
                let result = in_directory(&directory, || {
                    // SAFETY: `ds` is active. The function writes the fixed name in the current directory.
                    self.call(function, Vec::new(), || unsafe { call(ds) })
                })?;
                self.finish_return(Some(int(result)), Vec::new());
                // The fixed name gets the name of the step, thus the next step of the same function makes a new file.
                let _ = std::fs::rename(directory.join(fixed), &path);
            }
            "DCM_journal2" | "DCM_debug_xmit_opts" => {
                let extension = if function == "DCM_journal2" { "jou" } else { "xmt" };
                let path = self.journals.next_with(extension)?;
                let name = CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the path {} has a zero byte", path.display())))?;
                if function == "DCM_journal2" {
                    // SAFETY: the type is the signature of `DCM_journal2`.
                    let Some(call) = (unsafe { self.function::<Named>(OP, function) }) else {
                        return Ok(());
                    };
                    // SAFETY: `ds` is active, and `name` is a zero-terminated text that lives until the return.
                    self.int_call(function, Vec::new(), || unsafe { call(ds, name.as_ptr()) });
                } else {
                    // SAFETY: the type is the signature of `DCM_debug_xmit_opts`.
                    let Some(call) = (unsafe { self.function::<NamedN>(OP, function) }) else {
                        return Ok(());
                    };
                    // SAFETY: as above.
                    self.int_call(function, vec![int(n)], || unsafe { call(ds, name.as_ptr(), n) });
                }
            }
            "DCM_journal_by_ptr" => {
                // SAFETY: the type is the signature of `DCM_journal_by_ptr`.
                let Some(call) = (unsafe { self.function::<ByPtr>(OP, function) }) else {
                    return Ok(());
                };
                // The 24 bytes of a `DCM2_file` with a null `FILE *` at +0. The options 0 close the journal, thus the
                // library reads only the first field.
                let mut file = [0_u64; 3];
                // SAFETY: `ds` is active, and `file` has the 24 bytes that the library copies.
                self.int_call(function, vec![int(0), int(0)], || unsafe {
                    call(ds, file.as_mut_ptr().cast(), 0, 0)
                });
            }
            other => not_done(OP, format!("{other} is not a function of the step file_output")),
        }
        Ok(())
    }
}

/// The `dgels` of the table of the step `maths_frustum`. The library rejects a table with `dgels` only, thus it never
/// calls this function. A call stops the process, because the runner has no LAPACK code.
unsafe extern "C" fn no_dgels(
    _: *mut c_char,
    _: *mut c_int,
    _: *mut c_int,
    _: *mut c_int,
    _: *mut f64,
    _: *mut c_int,
    _: *mut f64,
    _: *mut c_int,
    _: *mut f64,
    _: *mut c_int,
    _: *mut c_int,
) {
    eprintln!("dcm-oracle: the library called the dgels of a maths frustum table that it rejects. The process stops.");
    std::process::abort();
}

/// Return the log values of the four fields of a maths frustum table: 1 for a field that is not null.
fn maths_fields(table: &ffi::DCM_maths_frustum_functions) -> Vec<Value> {
    vec![
        flag(table.dgels.is_some()),
        flag(table.dgesdd.is_some()),
        flag(table.dgesv.is_some()),
        flag(table.maths_get_version.is_some()),
    ]
}

/// Return the indexes of the fields of `table` that are not null, separated by spaces, and the number of them that
/// are not the field of `registered`. O(n) in the fields.
pub fn frustum_difference(
    table: &ffi::DCM_frustum_functions,
    registered: &ffi::DCM_frustum_functions,
) -> (String, i32) {
    // SAFETY: the table is 122 fields of 8 bytes, each an `Option` of a function pointer with the null value for
    // `None`, thus each field is one `usize`.
    let words = |table: &ffi::DCM_frustum_functions| unsafe {
        std::mem::transmute_copy::<ffi::DCM_frustum_functions, [usize; FRUSTUM_FIELDS]>(table)
    };
    let (read, known) = (words(table), words(registered));
    let indexes: Vec<String> = (0..FRUSTUM_FIELDS)
        .filter(|&k| read[k] != 0)
        .map(|k| k.to_string())
        .collect();
    let different = (0..FRUSTUM_FIELDS)
        .filter(|&k| read[k] != 0 && read[k] != known[k])
        .count();
    (indexes.join(" "), i32::try_from(different).unwrap_or(i32::MAX))
}

/// Run `work` with the current directory `directory`, then go back to the previous directory. The process has one
/// current directory, and the runner plays one scenario at a time in it.
pub(crate) fn in_directory<R>(directory: &Path, work: impl FnOnce() -> R) -> Result<R, Error> {
    let previous =
        std::env::current_dir().map_err(|error| Error::new(format!("cannot read the current directory: {error}")))?;
    std::env::set_current_dir(directory)
        .map_err(|error| Error::new(format!("cannot go to {}: {error}", directory.display())))?;
    let result = work();
    std::env::set_current_dir(&previous)
        .map_err(|error| Error::new(format!("cannot go back to {}: {error}", previous.display())))?;
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_option_struct_has_the_layout_of_the_original() {
        assert_eq!(size_of::<AutoconOptions>(), 152);
        assert_eq!(std::mem::offset_of!(AutoconOptions, mask2), 28);
        assert_eq!(std::mem::offset_of!(AutoconOptions, lists), 32);
        assert_eq!(std::mem::offset_of!(AutoconOptions, last), 112);
        assert_eq!(std::mem::offset_of!(AutoconOptions, last_count), 120);
        assert_eq!(std::mem::offset_of!(AutoconOptions, mode), 124);
        assert_eq!(std::mem::offset_of!(AutoconOptions, check), 128);
        assert_eq!(std::mem::offset_of!(AutoconOptions, movement), 136);
    }

    #[test]
    fn the_difference_of_two_tables_counts_the_other_functions() {
        let empty = ffi::DCM_frustum_functions::default();
        assert_eq!(frustum_difference(&empty, &empty), (String::new(), 0));
    }
}
