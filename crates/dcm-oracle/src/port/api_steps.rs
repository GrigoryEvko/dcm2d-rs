//! The steps of the API profile with no row in [`crate::calls::CALLS`] on the port (task C.1el). The entries are the
//! entries of the C runner (`runner/api_steps.rs`).
//!
//! The functions of `DCM_autoconstrain2` and `DCM_enquire_conic` are stubs of `dcm-capi`, thus the run stops before
//! them. The step `other_system` makes a second `System` of the core with its own application. The other steps have the work of `dcm-capi`: `enquire_curve` of a spline calls the core of `DCM_enquire_spline`, the
//! thread functions have no body, the maths frustum keeps a table with no LAPACK function only, the frustum enquiry
//! gives the registered table, and the journal functions call `dcm_core::journal`.

use std::ffi::CString;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::Path;

use dcm_core::journal;
use dcm_core::manager::Resolutions;
use dcm_core::system::System;
use dcm_core::system::autoconstrain::AutoconRequest;
use dcm_core::system::spline_enquiry::SplineEnquiry;
use dcm_types::ffi;

use super::{PortApp, PortPlay, PortPointer, StepOutcome, app_ptr, panic_text};
use crate::loader::Error;
use crate::log::{Entry, Value};
use crate::model::Model;
use crate::runner::{CONIC_ARRAYS, CONIC_SCALARS, MAX_CONTROL_POINTS, SPLINE_ARRAYS, SPLINE_SCALARS, SPLINE_WEIGHTS};
use crate::scenario::EnumValue;

impl PortPlay {
    /// Add a call entry and a return entry with no journal line: a function of the original that does not call a
    /// method of `dimension_system`.
    pub(super) fn plain_call(&self, name: &str, args: Vec<Value>, out: Vec<Value>, result: Option<Value>) {
        self.system.app.push(Entry::Call {
            name: name.to_owned(),
            args,
        });
        self.system.app.push(Entry::Return {
            name: name.to_owned(),
            out,
            result,
        });
    }

    /// The step `autoconstrain2`: the entries of the C runner, and `System::autoconstrain` of the core with the request
    /// of `DCM_autoconstrain2` (task C.1fe) in the journal lines of `journal::autoconstrain2`. The second mask is
    /// `min(mask2, 63)` for `DCM_AUTOCON_VERSION_2` (an unsigned minimum), else 63. O(n) in the listed nodes, plus the
    /// auto-constrain.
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
    ) -> StepOutcome {
        const OP: &str = "autoconstrain2";
        const NAME: &str = "DCM_autoconstrain2";
        let mut nodes: [Vec<_>; 6] = Default::default();
        for (out, list) in nodes.iter_mut().zip(lists) {
            for &id in list {
                let Some(g) = self.g_node(id, OP) else {
                    return Ok(());
                };
                out.push(g);
            }
        }
        let resolve = |value: &EnumValue, name: &str| value.resolve_int(name).map_err(|error| error.to_string());
        let version = resolve(version, "DCM_autocon_version")?;
        let mode = resolve(mode, "DCM_solving_mode")?;
        let check = resolve(check, "DCM_autocon_check_movement")?;
        let int = |value: i32| Value::Int(value.into());
        let mut args = vec![
            int(version),
            Value::F64(tolerances[0].into()),
            Value::F64(tolerances[1].into()),
            int(masks[0]),
            int(masks[1]),
        ];
        for list in &nodes {
            args.extend(list.iter().map(|&g| self.system.app.number(PortPointer::G(g))));
            args.push(int(i32::try_from(list.len()).unwrap_or(i32::MAX)));
        }
        args.extend([int(mode), int(check), Value::doubles(&movement)]);
        self.call(NAME, args);
        // `DCM_AUTOCON_VERSION_2` is 1, and the maximum of the second mask is the constant at 0xb8ef60.
        let mask2 = if version == 1 {
            i32::try_from(u32::from_ne_bytes(masks[1].to_ne_bytes()).min(63)).unwrap_or(63)
        } else {
            63
        };
        let request = AutoconRequest {
            linear: tolerances[0],
            angular: tolerances[1],
            mask: masks[0],
            mask2,
            lists: nodes,
            mode,
            check_movement: check == 1,
            movement,
        };
        let result = self.guarded(|system| {
            let pointers: Vec<Vec<usize>> = (request.lists.iter())
                .map(|list| {
                    (list.iter())
                        .map(|&g| super::journal_pointer(system, dcm_core::system::delete::g_handle(g)).addr())
                        .collect()
                })
                .collect();
            let args = journal::AutoconArguments {
                version,
                tolerances,
                mask: masks[0],
                mask2: masks[1],
                lists: core::array::from_fn(|k| pointers[k].as_slice()),
                mode,
                check,
                movement,
            };
            journal::autoconstrain2(system, &args, |system| {
                ffi::DCM_autocon_result::from(system.autoconstrain(&request)).0
            })
        })?;
        self.system.app.push(Entry::Return {
            name: NAME.to_owned(),
            out: Vec::new(),
            result: Some(int(result)),
        });
        Ok(())
    }

    /// The step `enquire_curve` of a spline: the two calls of `DCM_enquire_spline` of the C runner, on
    /// `System::enquire_spline` of the core (task C.1ek).
    ///
    /// The C runner gives a zeroed `DCM_bs_data`. The first call has the mask of the scalar fields and no array. The
    /// second call comes only for 1 thru [`MAX_CONTROL_POINTS`] control points and a degree of that limit or less. It
    /// has the knots, the control vectors, and (for a rational spline) the weights, each array with the size of the
    /// first call, filled with NaN. A field that the core does not write keeps its start value. O(n) in the control
    /// points.
    pub(super) fn enquire_curve_spline(&mut self, geometry: u32) -> StepOutcome {
        const NAME: &str = "DCM_enquire_spline";
        let Some(g) = self.g_node(geometry, "enquire_curve") else {
            return Ok(());
        };
        let int = |value: i32| Value::Int(value.into());
        let bad = |bits: u32| int(i32::try_from(bits).unwrap_or(-1));
        let status = |enquiry: &SplineEnquiry| int(ffi::DCM_bs_status::from(enquiry.status).0);
        let pointer = self.system.app.number(PortPointer::G(g));

        // The first call: no array, thus the core gets no array bit.
        self.push_call(NAME, vec![pointer.clone(), Value::Int(SPLINE_SCALARS.into())]);
        let (first, _, filled) =
            self.guarded(|system| journalled_enquiry(system, g, SPLINE_SCALARS, CurveArrays::default(), (0, 0)))?;
        filled?;
        let fields = &first.fields;
        let (rational, degree, cp_n) = (
            fields.rationality.unwrap_or(0),
            fields.degree.unwrap_or(0),
            fields.cp_n.unwrap_or(0),
        );
        let scalars = vec![
            bad(first.bad),
            int(fields.rigidity.unwrap_or(0)),
            int(fields.periodicity.unwrap_or(0)),
            int(rational),
            int(degree),
            int(cp_n),
        ];
        self.finish_with(NAME, scalars, Some(status(&first)));

        let Ok(count) = usize::try_from(cp_n) else {
            return Ok(());
        };
        let degree = usize::try_from(degree).unwrap_or(0);
        if count == 0 || count > MAX_CONTROL_POINTS || degree > MAX_CONTROL_POINTS {
            return Ok(());
        }
        let rational = rational != 0;
        let mask = SPLINE_ARRAYS | if rational { SPLINE_WEIGHTS } else { 0 };

        // The second call: each array of the mask is not null. The C runner also gives the degree and the number of
        // control points of the first call.
        self.push_call(NAME, vec![pointer, Value::Int(mask.into())]);
        let arrays = CurveArrays {
            knots: vec![f64::NAN; count + degree + 1],
            vectors: vec![[f64::NAN; 2]; count],
            weights: vec![f64::NAN; count],
        };
        let start = (fields.degree.unwrap_or(0), cp_n);
        let (second, arrays, filled) = self.guarded(|system| journalled_enquiry(system, g, mask, arrays, start))?;
        filled?;
        let mut out = vec![
            bad(second.bad),
            Value::doubles(&arrays.knots),
            Value::doubles(arrays.vectors.as_flattened()),
        ];
        if rational {
            out.push(Value::doubles(&arrays.weights));
        }
        self.finish_with(NAME, out, Some(status(&second)));
        Ok(())
    }

    /// The step `enquire_curve` of a conic: the two calls of `DCM_enquire_conic` of the C runner, on
    /// `System::enquire_conic` of the core (task C.1et).
    ///
    /// The C runner gives a zeroed `DCM_conic_data`. The first call has the mask of the scalar fields and no array. The
    /// second call comes only for 1 thru [`MAX_CONTROL_POINTS`] control points: the control vectors (filled with NaN)
    /// and the information fields. A field that the core does not write keeps its zero. O(n) in the control points.
    pub(super) fn enquire_curve_conic(&mut self, geometry: u32) -> StepOutcome {
        const NAME: &str = "DCM_enquire_conic";
        let Some(g) = self.g_node(geometry, "enquire_curve") else {
            return Ok(());
        };
        let int = |value: i32| Value::Int(value.into());
        let bad = |bits: u32| int(i32::try_from(bits).unwrap_or(-1));
        let pointer = self.system.app.number(PortPointer::G(g));

        self.call(NAME, vec![pointer.clone(), Value::Int(CONIC_SCALARS.into())]);
        let first = self.guarded(|system| system.enquire_conic(g, CONIC_SCALARS, 0))?;
        let cp_n = first.cp_n.unwrap_or(0);
        let scalars = vec![
            bad(first.bad_mask),
            int(first.kind.unwrap_or(0)),
            int(first.shape.unwrap_or(0)),
            int(first.rigidity.unwrap_or(0)),
            Value::F64(first.rho.unwrap_or(0.0).into()),
            int(cp_n),
        ];
        self.finish_with(NAME, scalars, Some(int(first.status)));

        let Ok(count) = usize::try_from(cp_n) else {
            return Ok(());
        };
        if count == 0 || count > MAX_CONTROL_POINTS {
            return Ok(());
        }
        // The second call: the array of the control vectors is not null, the array of the g nodes is null.
        self.call(NAME, vec![pointer, Value::Int(CONIC_ARRAYS.into())]);
        let second = self.guarded(|system| system.enquire_conic(g, CONIC_ARRAYS, CONIC_ARRAYS))?;
        let mut vectors = vec![f64::NAN; 2 * count];
        let written = second.cp_vectors.as_deref().unwrap_or_default().as_flattened();
        if written.len() > vectors.len() {
            return Err(format!(
                "the port writes {} values into an array of {} values of {NAME}",
                written.len(),
                vectors.len()
            ));
        }
        vectors[..written.len()].copy_from_slice(written);
        let out = vec![
            bad(second.bad_mask),
            Value::doubles(&vectors),
            Value::doubles(&second.axis_direction.unwrap_or_default()),
            Value::F64(second.eccentricity.unwrap_or(0.0).into()),
            Value::doubles(&second.near_vertex.unwrap_or_default()),
            Value::doubles(&second.near_focus.unwrap_or_default()),
        ];
        self.finish_with(NAME, out, Some(int(second.status)));
        Ok(())
    }

    /// The step `other_system`: a second system of the form `form` (0, 2, or 4), `DCM_is_evaluated` of it, and its
    /// delete, with the entries of the C runner.
    ///
    /// The C constructors (0x39a4d0, 0x39a550, 0x39a5f0) make a manager with its own journaller (0x5a6ba0), which is
    /// not open. Thus no call of the step writes a journal line of the first system. The second system has no
    /// registered callback and no node: its application records nothing, `DCM_is_evaluated` gives 2
    /// (`DCM_EVALUATED_NONE`), and the delete makes no `erased_node` callback. The constructor writes the global
    /// application pointer, which each API call of the first system sets again (`DCM2_app_ptr_handler`, 0x697fe0).
    ///
    /// The core keeps the writes of the Newton solvers in a log of the thread until a system reads its statuses, and
    /// `System::new` discards that log. The original writes them into the first system at once, thus the first
    /// system takes its writes before the constructor of the second.
    pub(super) fn other_system(&mut self, form: i32) -> StepOutcome {
        let (linear, size) = (Resolutions::DEFAULT_LINEAR, Resolutions::DEFAULT_SIZE);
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
        self.plain_call(name, args, Vec::new(), Some(Value::Int(1)));
        self.system.flush_solve_statuses();
        let mut other = System::new(PortApp::new(Model::default(), &[]), linear, size);
        if form == 4 {
            other.ds_app = app_ptr(0);
        }
        let outcome = catch_unwind(AssertUnwindSafe(move || {
            let evaluated = other.is_evaluated();
            drop(journal::delete(other, System::delete));
            evaluated
        }));
        let evaluated = outcome.map_err(|payload| format!("the port panicked: {}", panic_text(payload.as_ref())))?;
        self.plain_call(
            "DCM_is_evaluated",
            Vec::new(),
            Vec::new(),
            Some(Value::Int(evaluated.into())),
        );
        self.plain_call("DCM_delete_dimension_system", Vec::new(), Vec::new(), None);
        Ok(())
    }

    /// The step `thread`: `DCM_register_thread` and `DCM_unregister_thread` have no body (dcm-capi, 0x3306f0 and
    /// 0x330700).
    pub(super) fn thread(&mut self) -> StepOutcome {
        for name in ["DCM_register_thread", "DCM_unregister_thread"] {
            self.plain_call(name, Vec::new(), Vec::new(), None);
        }
        Ok(())
    }

    /// The step `enquire_frustum`: the original gives the registered table with null in each field of a default
    /// (`dimension_system::enquire_frustum_functions`, 0x3b1b30), thus the indexes of the registered fields, each the
    /// registered function.
    pub(super) fn enquire_frustum(&mut self) -> StepOutcome {
        const NAME: &str = "DCM_enquire_frustum_functions";
        self.call(NAME, Vec::new());
        self.guarded(|system| journal::enquire_frustum_functions(system, 1, |_| ()))?;
        let mut indexes: Vec<usize> = self
            .system
            .app
            .registered
            .iter()
            .filter_map(|name| dcm_frustum::FIELDS.iter().find(|field| field.name == name))
            .map(|field| field.offset / 8)
            .collect();
        indexes.sort_unstable();
        let text = indexes.iter().map(ToString::to_string).collect::<Vec<_>>().join(" ");
        self.finish_with(NAME, vec![Value::Text(text), Value::Int(0)], None);
        Ok(())
    }

    /// The step `maths_frustum`: `DCM_register_maths_frustum_functions` keeps a table whose three LAPACK fields are all
    /// null or all set (`CApp::register_maths` of dcm-capi, 0x3b18f0). The table with no function is the table of the
    /// constructor, thus each field of the enquiry is null after the two tables of the step.
    ///
    /// The journal lines: `register_maths_frustum_functions` (0x3b18f0) writes `contents` of the table (0x66aed0, the
    /// fields `dgesv`, `dgesdd`, `dgels`, and `maths_get_version` in this order, 0x66adc0) in the two lines, and the
    /// result as a Boolean. `enquire_maths_frustum_functions` (0x3b1cc0) writes the pointer of the output table, then
    /// `contents` of the table that it gives.
    pub(super) fn maths_frustum(&mut self, empty: bool) -> StepOutcome {
        const REGISTER: &str = "DCM_register_maths_frustum_functions";
        const ENQUIRE: &str = "DCM_enquire_maths_frustum_functions";
        /// The value behind the address of the `dgels` function of the C runner in the journal: the normal form writes
        /// each pointer of a frustum table as `%FN`, thus only a value that is not null counts.
        static DGELS: u8 = 0;
        /// The value behind the address of the output table of the enquiry.
        static TABLE: u8 = 0;
        let int = |value: bool| Value::Int(value.into());
        let args = vec![int(!empty), int(false), int(false), int(false)];
        let dgels = if empty { 0 } else { (&raw const DGELS).addr() };
        let table = move |l: &mut d3u::journal::Line<'_>, dgels: usize| {
            l.contents("{");
            for (name, pointer) in [("dgesv", 0), ("dgesdd", 0), ("dgels", dgels), ("maths_get_version", 0)] {
                l.token("{").quoted(Some(name.as_bytes())).pointer(pointer).token("}");
            }
            l.token("}");
        };
        self.system.app.push(Entry::Call {
            name: REGISTER.to_owned(),
            args,
        });
        // The original keeps a table whose three LAPACK fields are all null or all set: the result is `empty`.
        journal::api_call(
            &mut self.system,
            REGISTER,
            |l| table(l, dgels),
            |_| (),
            |l, ()| {
                table(l, dgels);
                l.returning().boolean(i32::from(empty));
            },
        );
        self.system.app.push(Entry::Return {
            name: REGISTER.to_owned(),
            out: Vec::new(),
            result: Some(int(empty)),
        });
        self.system.app.push(Entry::Call {
            name: ENQUIRE.to_owned(),
            args: Vec::new(),
        });
        let first = |l: &mut d3u::journal::Line<'_>| {
            l.pointer((&raw const TABLE).addr());
        };
        journal::api_call(&mut self.system, ENQUIRE, first, |_| (), |l, ()| table(l, 0));
        self.system.app.push(Entry::Return {
            name: ENQUIRE.to_owned(),
            out: vec![int(false); 4],
            result: None,
        });
        Ok(())
    }

    /// The step `file_output`: `DCM_journal`, `DCM_journal2`, `DCM_debug_xmit`, `DCM_debug_xmit_opts`, and
    /// `DCM_journal_by_ptr` with the journal of the core. The C runner gives `DCM_journal_by_ptr` a `DCM2_file` of
    /// zeros (a null `FILE *`) and the options 0, which close the journal.
    pub(super) fn file_output(&mut self, function: &str, n: i32) -> Result<StepOutcome, Error> {
        let int = |value: i32| Value::Int(value.into());
        Ok(match function {
            "DCM_journal" | "DCM_debug_xmit" => {
                let journal = function == "DCM_journal";
                let path = self.journals.next_with(if journal { "jou" } else { "xmt" })?;
                let directory = path.parent().unwrap_or(Path::new("/")).to_path_buf();
                let fixed: &std::ffi::CStr = if journal { c"dcm.jou" } else { c"dcmdebug.xmt" };
                self.call(function, Vec::new());
                let result = crate::runner::in_directory(&directory, || {
                    self.guarded(|system| {
                        if journal {
                            journal::journal(system, fixed)
                        } else {
                            journal::debug_xmit(system, fixed, 10, 1)
                        }
                    })
                })?;
                let _ = std::fs::rename(directory.join(fixed.to_string_lossy().as_ref()), &path);
                result.map(|on| self.finish_return(function, Some(int(i32::from(on)))))
            }
            "DCM_journal2" | "DCM_debug_xmit_opts" => {
                let journal = function == "DCM_journal2";
                let path = self.journals.next_with(if journal { "jou" } else { "xmt" })?;
                let name = CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| Error::new(format!("the path {} has a zero byte", path.display())))?;
                let args = if journal { Vec::new() } else { vec![int(n)] };
                self.call(function, args);
                let result = self.guarded(|system| {
                    if journal {
                        journal::journal(system, &name)
                    } else {
                        journal::debug_xmit(system, &name, n, 1)
                    }
                });
                result.map(|on| self.finish_return(function, Some(int(i32::from(on)))))
            }
            "DCM_journal_by_ptr" => {
                self.call(function, vec![int(0), int(0)]);
                let result = self.guarded(|system| journal::journal_by_ptr(system, 0, 0, 0));
                result.map(|on| self.finish_return(function, Some(int(i32::from(on)))))
            }
            other => Err(format!("{other} is not a function of the step file_output")),
        })
    }
}

/// The arrays of a call of `DCM_enquire_spline` of the step `enquire_curve`. The C runner fills each array with NaN
/// before the call. Each array of the first call is empty (a null pointer).
#[derive(Debug, Default)]
struct CurveArrays {
    /// The knots (`KNOT_VECTOR`)
    knots: Vec<f64>,
    /// The control vectors (`CP_VECTORS`)
    vectors: Vec<[f64; 2]>,
    /// The weights (`CP_WEIGHTS`)
    weights: Vec<f64>,
}

impl CurveArrays {
    /// Return the address of the array of the mask bit `bit`, for the first journal line. O(1).
    fn address(&self, bit: u32) -> usize {
        use dcm_core::system::spline::bits::{CP_VECTORS, CP_WEIGHTS, KNOT_VECTOR};
        match bit {
            KNOT_VECTOR => self.knots.as_ptr().addr(),
            CP_VECTORS => self.vectors.as_ptr().addr(),
            CP_WEIGHTS => self.weights.as_ptr().addr(),
            _ => 0,
        }
    }

    /// Copy the arrays that the library writes into the arrays. An array of the enquiry that is longer than the
    /// array of the C runner gives an error: the original writes after its end. O(n) in the control points.
    fn fill(&mut self, fields: &dcm_core::system::spline_enquiry::SplineFields) -> Result<(), String> {
        let vectors = self.vectors.as_flattened_mut();
        for (array, written) in [
            (&mut self.knots[..], fields.knots.as_slice()),
            (vectors, fields.cp_vectors.as_flattened()),
            (&mut self.weights[..], fields.cp_weights.as_slice()),
        ] {
            if written.len() > array.len() {
                return Err(format!(
                    "the port writes {} values into an array of {} values of DCM_enquire_spline",
                    written.len(),
                    array.len()
                ));
            }
            array[..written.len()].copy_from_slice(written);
        }
        Ok(())
    }
}

/// One call of `DCM_enquire_spline(ds, g, data)` of the step `enquire_curve` with its journal lines
/// (`dimension_system::enquire_spline`, 0x39db60). `mask` is the mask of the data, `arrays` the arrays of the C
/// runner (each array of `mask` is not null), and `start` the degree and the number of control points of the data
/// before the call. Return the enquiry, the arrays after the call, and the result of [`CurveArrays::fill`]. O(n + m)
/// in the control points and the conditions.
///
/// 1. The first line: the g node, the three numbers of [`System::enquiry_journal_counts`] (−1 three times for a g
///    node that is not a spline), and the data with the raw addresses of its arrays (refer to
///    `raw_spline_data_token`).
/// 2. The enquiry of the core.
/// 3. The second line: the g node, the data after the call with the second mask and the spline info of the node data
///    (slot 58, [`System::spline_info`] of the data), and the status (refer to `spline_data_token`). The tolerance is
///    the relative resolution (manager globals +104).
fn journalled_enquiry(
    system: &mut System<PortApp>,
    g: dcm_core::model::arena::Id<dcm_core::system::nodes::GNode>,
    mask: u32,
    mut arrays: CurveArrays,
    start: (i32, i32),
) -> (SplineEnquiry, CurveArrays, Result<(), String>) {
    use dcm_core::system::spline::bits::{CP_VECTORS, CP_WEIGHTS, KNOT_VECTOR};
    const NAME: &str = "DCM_enquire_spline";
    let pointer = super::journal_pointer(system, dcm_core::system::delete::g_handle(g)).addr();
    let counts = system.enquiry_journal_counts(g).unwrap_or([-1; 3]);
    let tol = system.globals.resolutions.relative;
    let addresses = [KNOT_VECTOR, CP_VECTORS, CP_WEIGHTS].map(|bit| (bit, arrays.address(bit)));
    let first = |l: &mut d3u::journal::Line<'_>| {
        l.pointer(pointer);
        for count in counts {
            l.int(count);
        }
        super::raw_spline_data_token(l, mask, |bit| {
            addresses
                .iter()
                .find(|&&(b, _)| b == bit)
                .map_or(0, |&(_, address)| address)
        });
    };
    let work = move |system: &mut System<PortApp>| {
        let given = mask & (KNOT_VECTOR | CP_VECTORS | CP_WEIGHTS);
        let enquiry = system.enquire_spline(g, mask, given);
        let filled = arrays.fill(&enquiry.fields);
        let info = system.spline_info(g, &enquiry_data(mask, start, &enquiry, &arrays));
        (enquiry, arrays, filled, info)
    };
    let (enquiry, arrays, filled, _) = journal::api_call(system, NAME, first, work, |l, (enquiry, arrays, _, info)| {
        l.pointer(pointer);
        let data = enquiry_data(mask, start, enquiry, arrays);
        super::spline_data_token(l, &data, &[], &[], Some(enquiry.bad), *info, tol);
        let status = ffi::DCM_bs_status::from(enquiry.status).0;
        l.returning()
            .enumeration(dcm_types::texts::DCM_bs_status(status), status);
    });
    (enquiry, arrays, filled)
}

/// The data of a call of [`journalled_enquiry`] after the call: the fields that the library writes, else the start
/// values of the C runner (0, and the degree and the number of control points of `start`), and the arrays. O(1).
fn enquiry_data<'a>(
    mask: u32,
    start: (i32, i32),
    enquiry: &SplineEnquiry,
    arrays: &'a CurveArrays,
) -> dcm_core::system::spline::SplineInput<'a> {
    use dcm_core::system::spline::bits::{CP_VECTORS, CP_WEIGHTS, KNOT_VECTOR};
    let f = &enquiry.fields;
    dcm_core::system::spline::SplineInput {
        mask,
        given: mask & (KNOT_VECTOR | CP_VECTORS | CP_WEIGHTS),
        rigidity: f.rigidity.unwrap_or(0),
        periodicity: f.periodicity.unwrap_or(0),
        rationality: f.rationality.unwrap_or(0),
        dependence: f.dependence.unwrap_or(0),
        solving_mode: f.solving_mode.unwrap_or(0),
        parameterisation: f.parameterisation.unwrap_or(0),
        degree: f.degree.unwrap_or(start.0),
        cp_n: f.cp_n.unwrap_or(start.1),
        interp_n: f.interp_n.unwrap_or(0),
        knots: &arrays.knots,
        cp_vectors: &arrays.vectors,
        cp_weights: &arrays.weights,
        ..Default::default()
    }
}
