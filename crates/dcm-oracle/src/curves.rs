//! The C data of the curves of the scenarios: the `DCM_bs_data` of a B-spline and the `DCM_conic_data` of a conic.
//!
//! `ffi::DCM_bs_data` is opaque. [`BsData`] gives the 184 bytes with the offsets of the journal writer (0x669930) and
//! of the COMSOL frame (notes, sections 8 and 123.1). `ffi::DCM_conic_data` is also opaque, and [`ConicData`] gives
//! its 112 bytes.

use std::ffi::{c_int, c_void};
use std::ptr;

use dcm_types::ffi;

use crate::calls::DOUBLE_SENTINEL;
use crate::loader::Error;
use crate::log::Value;
use crate::scenario::{ConicSpec, OUT_SENTINEL, SplineSpec};

/// The C struct `DCM_bs_data`: 184 bytes. The fields after `cp_freedoms` are the interpolation fields. For an
/// interpolating spline, the runner gives the g nodes, the v nodes, the vectors, the parameters, the types, and the
/// durations. The other pointers are null.
#[repr(C)]
#[derive(Debug)]
pub struct BsData {
    /// The `DCM_bs_data_mask` of the given fields (offset 0)
    pub mask: u32,
    /// An output of the library: the mask bits of the bad fields (offset 4)
    pub bad_mask: u32,
    /// The `DCM_bs_rigidity` (offset 8)
    pub rigidity: c_int,
    /// The `DCM_bs_periodicity` (offset 12)
    pub periodicity: c_int,
    /// The `DCM_bs_rationality` (offset 16)
    pub rationality: c_int,
    /// The `DCM_bs_dependence` (offset 20)
    pub dependence: c_int,
    /// The `DCM_bs_solving_mode` (offset 24)
    pub solving_mode: c_int,
    /// The `DCM_bs_parameterisation` (offset 28)
    pub parameterisation: c_int,
    /// The degree (offset 32)
    pub degree: c_int,
    /// The knot vector (offset 40)
    pub knots: *mut f64,
    /// The number of control points (offset 48)
    pub cp_n: c_int,
    /// The control points as g nodes (offset 56)
    pub cp_g_nodes: *mut *mut ffi::g_node,
    /// The control points as vectors, (x, y) for each point (offset 64)
    pub cp_vectors: *mut f64,
    /// The weights (offset 72)
    pub cp_weights: *mut f64,
    /// The `DCM_bs_cp_freedom` of each control point (offset 80)
    pub cp_freedoms: *mut c_int,
    /// The number of interpolation conditions (offset 88)
    pub interp_n: c_int,
    /// The interpolation pointers (offsets 96 thru 168), in the sequence of [`INTERP_FIELDS`]
    pub interp: [*mut c_void; 10],
    /// The scale direction (offset 176): null
    pub scale_direction: *mut c_void,
}

const _: () = assert!(size_of::<BsData>() == 184);

/// The C struct `DCM_conic_data`: 112 bytes, with the offsets of the journal writer (0x66a7b0, notes, section 8).
/// The fields after `cp_vectors` are outputs of `DCM_enquire_conic`: the runner gives zeros.
#[repr(C)]
#[derive(Debug)]
pub struct ConicData {
    /// The `DCM_conic_data_mask` of the given fields (offset 0)
    pub mask: u32,
    /// An output of the library: the mask bits of the bad fields (offset 4). `DCM2_idim_sys_manager::add_conic_g`
    /// (0x68df80) writes it
    pub bad_mask: u32,
    /// The `DCM_conic_type` (offset 8)
    pub kind: c_int,
    /// The `DCM_conic_shape` (offset 12)
    pub shape: c_int,
    /// The `DCM_conic_rigidity` (offset 16)
    pub rigidity: c_int,
    /// The rho of the Bezier form (offset 24)
    pub rho: f64,
    /// The number of control points (offset 32)
    pub cp_n: c_int,
    /// The control points as g nodes (offset 40)
    pub cp_g_nodes: *mut *mut ffi::g_node,
    /// The control points as vectors, (x, y) for each point (offset 48)
    pub cp_vectors: *mut f64,
    /// The direction of the axis (offset 56)
    pub axis_direction: [f64; 2],
    /// The eccentricity (offset 72)
    pub eccentricity: f64,
    /// The vertex near the control points (offset 80)
    pub near_vertex: [f64; 2],
    /// The focus near the control points (offset 96)
    pub near_focus: [f64; 2],
}

/// The mask bit BEZIER_RHO of `DCM_conic_data_mask`.
pub const BEZIER_RHO: u32 = 0x8;

impl ConicData {
    /// Return the data of a change of the rho only: the mask BEZIER_RHO, the rho, and zeros and null pointers in the
    /// other fields.
    #[must_use]
    pub const fn with_rho(rho: f64) -> Self {
        Self {
            mask: BEZIER_RHO,
            bad_mask: 0,
            kind: 0,
            shape: 0,
            rigidity: 0,
            rho,
            cp_n: 0,
            cp_g_nodes: ptr::null_mut(),
            cp_vectors: ptr::null_mut(),
            axis_direction: [0.0; 2],
            eccentricity: 0.0,
            near_vertex: [0.0; 2],
            near_focus: [0.0; 2],
        }
    }
}

const _: () = assert!(size_of::<ConicData>() == 112);
const _: () = assert!(std::mem::offset_of!(ConicData, rho) == 24);
const _: () = assert!(std::mem::offset_of!(ConicData, cp_g_nodes) == 40);

/// Return the log arguments of `DCM_add_conic_g`: the application pointer, the mask, the type, the shape, the
/// rigidity, the rho, the control points, and then the log values of the control g nodes. A field that the conic does
/// not give is −1 (an enum) or an empty list (the rho). O(n) in the control points.
///
/// # Errors
///
/// If an enum value of the data is not a member of its enum.
pub fn conic_args(id: u32, conic: &ConicSpec, nodes: Vec<Value>) -> Result<Vec<Value>, Error> {
    let shape = conic
        .shape
        .as_ref()
        .map_or(Ok(-1), |shape| shape.resolve_int("DCM_conic_shape"))?;
    let mut args = vec![
        Value::App(id),
        Value::Int(conic.mask().into()),
        Value::Int(conic.kind.resolve_int("DCM_conic_type")?.into()),
        Value::Int(shape.into()),
        Value::Int(conic.rigidity.resolve_int("DCM_conic_rigidity")?.into()),
        Value::doubles(conic.rho.as_slice()),
        Value::doubles(conic.control_points.as_flattened()),
    ];
    args.extend(nodes);
    Ok(args)
}

/// The arrays of one `DCM_conic_data`. The struct points into them, thus they must live while the library reads it.
#[derive(Debug)]
pub struct ConicArrays {
    /// The control points, (x, y) for each point
    vectors: Vec<f64>,
    /// The control g nodes
    nodes: Vec<*mut ffi::g_node>,
}

impl ConicArrays {
    /// Make the arrays of a conic. `nodes` gives the g nodes of the control nodes, in their sequence. O(n) in the
    /// control points.
    #[must_use]
    pub fn new(conic: &ConicSpec, nodes: Vec<*mut ffi::g_node>) -> Self {
        Self {
            vectors: conic.control_points.as_flattened().to_vec(),
            nodes,
        }
    }

    /// Write NaN into each value and null into each g node, as [`SplineArrays::poison`] does after the add. O(n) in
    /// the control points.
    pub fn poison(&mut self) {
        self.vectors.fill(f64::NAN);
        self.nodes.fill(ptr::null_mut());
    }

    /// Return the `DCM_conic_data` of the conic. The pointers of the result point into `self`. An empty array gives a
    /// null pointer. A shape or a rho that the conic does not give is 0.
    ///
    /// # Errors
    ///
    /// If an enum value of the data is not a member of its enum, or if the count is not a C `int`.
    pub fn data(&mut self, conic: &ConicSpec) -> Result<ConicData, Error> {
        fn pointer<T>(values: &mut [T]) -> *mut T {
            if values.is_empty() {
                ptr::null_mut()
            } else {
                values.as_mut_ptr()
            }
        }
        let cp_n = c_int::try_from(conic.control_count())
            .map_err(|_| Error::new("the conic has more control points than a C int can count"))?;
        let shape = conic
            .shape
            .as_ref()
            .map_or(Ok(0), |shape| shape.resolve_int("DCM_conic_shape"))?;
        Ok(ConicData {
            mask: conic.mask(),
            bad_mask: 0,
            kind: conic.kind.resolve_int("DCM_conic_type")?,
            shape,
            rigidity: conic.rigidity.resolve_int("DCM_conic_rigidity")?,
            rho: conic.rho.unwrap_or(0.0),
            cp_n,
            cp_g_nodes: pointer(&mut self.nodes),
            cp_vectors: pointer(&mut self.vectors),
            axis_direction: [0.0; 2],
            eccentricity: 0.0,
            near_vertex: [0.0; 2],
            near_focus: [0.0; 2],
        })
    }
}

/// The names of the pointers of [`BsData::interp`], in their sequence (notes, section 8).
pub const INTERP_FIELDS: [&str; 10] = [
    "interp_g_nodes",
    "interp_v_nodes",
    "interp_vectors",
    "interp_parameters",
    "interp_types",
    "interp_weights",
    "interp_durations",
    "interp_statuses",
    "con_bal",
    "d_statuses",
];

/// Return the number of values that `DCM_spline_evaluator` writes for `n` derivatives: 2 (n + 1), with n limited
/// to 0 thru 2. COMSOL gives a buffer of six values (`BasicCGHandler::evalSpline`, BCH 0x45150).
#[must_use]
pub fn spline_values(n: c_int) -> usize {
    2 * (usize::try_from(n.clamp(0, 2)).unwrap_or(0) + 1)
}

/// Return the log arguments of `DCM_add_spline_g`: the application pointer, the mask, the rigidity, the degree, the
/// knots, the control points, the weights, and then the log values of the control g nodes. O(n) in the control
/// points.
///
/// # Errors
///
/// If the rigidity is not a `DCM_bs_rigidity` member.
pub fn add_spline_args(id: u32, spline: &SplineSpec, nodes: Vec<Value>) -> Result<Vec<Value>, Error> {
    spline_args(Value::App(id), spline, nodes)
}

/// Return the log arguments of a call with a `DCM_bs_data`: `first` (the application pointer of an add, or the g node
/// of `DCM_replace_spline` and `DCM_update_spline`), then the values of [`add_spline_args`]. O(n) in the control
/// points and the conditions.
///
/// An interpolating spline also gets these values before `nodes`:
///
/// - The dependence and the parameterisation (−1 for a field that is not given)
/// - The number of conditions
/// - The vectors and the parameters of the conditions (and the end of the period, refer to
///   [`SplineSpec::period_end`])
/// - The types and the durations of the conditions.
///
/// Then `nodes` gives the control g nodes and the g nodes of the conditions. A spline of control points gets none of
/// these values. Thus its log is the same as before the interpolating form.
///
/// # Errors
///
/// If an enum value of the data is not a member of its enum.
pub fn spline_args(first: Value, spline: &SplineSpec, nodes: Vec<Value>) -> Result<Vec<Value>, Error> {
    let mut args = vec![
        first,
        Value::Int(spline.mask().into()),
        Value::Int(spline.rigidity.resolve_int("DCM_bs_rigidity")?.into()),
        Value::Int(spline.degree.into()),
        Value::doubles(&spline.knots),
        Value::doubles(spline.control_points.as_flattened()),
        Value::doubles(&spline.weights),
    ];
    if !spline.interpolation.is_empty() {
        let (dependence, parameterisation) = choices(spline)?;
        let (types, durations) = condition_enums(spline)?;
        let vectors: Vec<f64> = spline.interpolation.iter().flat_map(|c| c.vector).collect();
        let parameters = spline.interp_parameters();
        args.extend([
            Value::Int(dependence.into()),
            Value::Int(parameterisation.into()),
            Value::Int(i64::try_from(spline.interpolation.len()).unwrap_or(i64::MAX)),
            Value::doubles(&vectors),
            Value::doubles(&parameters),
        ]);
        args.extend(types.into_iter().chain(durations).map(|value| Value::Int(value.into())));
    }
    args.extend(nodes);
    Ok(args)
}

/// Return the dependence and the parameterisation of the data, with −1 for a field that is not given. The struct
/// gets 0 for such a field.
///
/// # Errors
///
/// If a value is not a member of its enum.
pub fn choices(spline: &SplineSpec) -> Result<(c_int, c_int), Error> {
    let resolve = |value: &Option<crate::scenario::EnumValue>, name: &str| {
        value.as_ref().map_or(Ok(-1), |value| value.resolve_int(name))
    };
    Ok((
        resolve(&spline.dependence, "DCM_bs_dependence")?,
        resolve(&spline.parameterisation, "DCM_bs_parameterisation")?,
    ))
}

/// Return the `DCM_bs_itype` and the `DCM_bs_iduration` values of the conditions, in their sequence. O(n) in the
/// conditions.
///
/// # Errors
///
/// If a value is not a member of its enum.
pub fn condition_enums(spline: &SplineSpec) -> Result<(Vec<c_int>, Vec<c_int>), Error> {
    let types = spline.interpolation.iter().map(|c| c.kind.resolve_int("DCM_bs_itype"));
    let durations = spline
        .interpolation
        .iter()
        .map(|c| c.duration.resolve_int("DCM_bs_iduration"));
    Ok((types.collect::<Result<_, _>>()?, durations.collect::<Result<_, _>>()?))
}

/// The number of entries of each array of the data of a step `enquire_spline`: more than the control points, the knots,
/// and the conditions of each generated spline.
pub const ENQUIRY_ROOM: usize = 64;

/// The number of entries after the room of each array of an enquiry. They hold the sentinel. An enquiry that writes one
/// of them gives an error entry.
const ENQUIRY_GUARD: usize = 8;

/// The pointer that each pointer entry of an enquiry holds at the start: a value that is not a node and not null.
fn sentinel_pointer() -> *mut c_void {
    ptr::without_provenance_mut(usize::MAX - 6)
}

/// The `int` value of the slot 8 of the interpolation pointers at the start of an enquiry: the slot holds
/// `INTERP_CON_BAL`, an `int` at offset 160, not a pointer.
fn sentinel_slot() -> *mut c_void {
    ptr::without_provenance_mut(OUT_SENTINEL as u32 as usize)
}

/// The arrays of the data of a step `enquire_spline` (`DCM_enquire_spline`). Each array has room for [`ENQUIRY_ROOM`]
/// entries (two for the v nodes of a condition) and a guard, and each entry holds a sentinel at the start. The data
/// points into the arrays, thus they must live while the library writes them.
#[derive(Debug)]
pub struct EnquiryArrays {
    /// The knots
    knots: Vec<f64>,
    /// The g nodes of the control points
    cp_g_nodes: Vec<*mut c_void>,
    /// The vectors of the control points, (x, y) for each point
    cp_vectors: Vec<f64>,
    /// The weights
    cp_weights: Vec<f64>,
    /// The `DCM_bs_cp_freedom` of each control point
    cp_freedoms: Vec<c_int>,
    /// The g nodes of the conditions
    interp_g_nodes: Vec<*mut c_void>,
    /// The two v nodes of each condition
    interp_v_nodes: Vec<*mut c_void>,
    /// The vectors of the conditions, (x, y) for each condition
    interp_vectors: Vec<f64>,
    /// The parameters of the conditions
    interp_parameters: Vec<f64>,
    /// The `DCM_bs_itype` of each condition
    interp_types: Vec<c_int>,
    /// The weights of the conditions
    interp_weights: Vec<f64>,
    /// The `DCM_bs_iduration` of each condition
    interp_durations: Vec<c_int>,
    /// The `DCM_bs_istatus` of each condition
    interp_statuses: Vec<c_int>,
    /// The `d_node_status` of each condition
    interp_d_statuses: Vec<c_int>,
    /// The scale direction (x, y)
    scale_direction: Vec<f64>,
}

impl Default for EnquiryArrays {
    fn default() -> Self {
        Self::new()
    }
}

/// One array of an enquiry for the log: its mask bit and its entries as log values.
type LoggedArray = (u32, Vec<Value>);

impl EnquiryArrays {
    /// Make the arrays, each with its sentinels. O([`ENQUIRY_ROOM`]).
    #[must_use]
    pub fn new() -> Self {
        let size = ENQUIRY_ROOM + ENQUIRY_GUARD;
        let doubles = |k: usize| vec![DOUBLE_SENTINEL; k * size];
        let ints = || vec![OUT_SENTINEL; size];
        let pointers = |k: usize| vec![sentinel_pointer(); k * size];
        Self {
            knots: doubles(1),
            cp_g_nodes: pointers(1),
            cp_vectors: doubles(2),
            cp_weights: doubles(1),
            cp_freedoms: ints(),
            interp_g_nodes: pointers(1),
            interp_v_nodes: pointers(2),
            interp_vectors: doubles(2),
            interp_parameters: doubles(1),
            interp_types: ints(),
            interp_weights: doubles(1),
            interp_durations: ints(),
            interp_statuses: ints(),
            interp_d_statuses: ints(),
            scale_direction: doubles(1),
        }
    }

    /// Return the `DCM_bs_data` of an enquiry with the mask `mask`: each scalar field holds [`OUT_SENTINEL`], and each
    /// pointer points into `self`. The slot of `INTERP_CON_BAL` holds the sentinel as an `int`.
    #[must_use]
    pub fn data(&mut self, mask: u32) -> BsData {
        let mut interp = [
            self.interp_g_nodes.as_mut_ptr().cast(),
            self.interp_v_nodes.as_mut_ptr().cast(),
            self.interp_vectors.as_mut_ptr().cast(),
            self.interp_parameters.as_mut_ptr().cast(),
            self.interp_types.as_mut_ptr().cast(),
            self.interp_weights.as_mut_ptr().cast(),
            self.interp_durations.as_mut_ptr().cast(),
            self.interp_statuses.as_mut_ptr().cast(),
            ptr::null_mut(),
            self.interp_d_statuses.as_mut_ptr().cast(),
        ];
        interp[8] = sentinel_slot();
        BsData {
            mask,
            bad_mask: OUT_SENTINEL as u32,
            rigidity: OUT_SENTINEL,
            periodicity: OUT_SENTINEL,
            rationality: OUT_SENTINEL,
            dependence: OUT_SENTINEL,
            solving_mode: OUT_SENTINEL,
            parameterisation: OUT_SENTINEL,
            degree: OUT_SENTINEL,
            knots: self.knots.as_mut_ptr(),
            cp_n: OUT_SENTINEL,
            cp_g_nodes: self.cp_g_nodes.as_mut_ptr().cast(),
            cp_vectors: self.cp_vectors.as_mut_ptr(),
            cp_weights: self.cp_weights.as_mut_ptr(),
            cp_freedoms: self.cp_freedoms.as_mut_ptr(),
            interp_n: OUT_SENTINEL,
            interp,
            scale_direction: self.scale_direction.as_mut_ptr().cast(),
        }
    }

    /// Write the fields of the core of the port into the data and the arrays, as `dcm_capi::curves::DCM_enquire_spline`
    /// writes them. `pointer` gives the pointer of a g node. O(n + m) in the control points and the conditions.
    ///
    /// # Errors
    ///
    /// If an entry is outside the room of its array.
    pub fn fill(
        &mut self,
        data: &mut BsData,
        f: &dcm_core::system::spline_enquiry::SplineFields,
        pointer: impl Fn(Option<dcm_core::model::arena::Id<dcm_core::system::nodes::GNode>>) -> *mut c_void,
    ) -> Result<(), String> {
        let room = |i: usize| {
            if i < ENQUIRY_ROOM {
                Ok(i)
            } else {
                Err(format!(
                    "the enquiry writes the entry {i}, outside the room {ENQUIRY_ROOM}"
                ))
            }
        };
        let scalars = [
            (&mut data.rigidity, f.rigidity),
            (&mut data.periodicity, f.periodicity),
            (&mut data.rationality, f.rationality),
            (&mut data.dependence, f.dependence),
            (&mut data.solving_mode, f.solving_mode),
            (&mut data.parameterisation, f.parameterisation),
            (&mut data.degree, f.degree),
            (&mut data.cp_n, f.cp_n),
            (&mut data.interp_n, f.interp_n),
        ];
        for (field, value) in scalars {
            if let Some(value) = value {
                *field = value;
            }
        }
        for (i, &g) in f.cp_g_nodes.iter().enumerate() {
            self.cp_g_nodes[room(i)?] = pointer(g);
        }
        for (i, &[x, y]) in f.cp_vectors.iter().enumerate() {
            let i = room(i)?;
            self.cp_vectors[2 * i] = x;
            self.cp_vectors[2 * i + 1] = y;
        }
        for (i, &w) in f.cp_weights.iter().enumerate() {
            self.cp_weights[room(i)?] = w;
        }
        for (i, &freedom) in f.cp_freedoms.iter().enumerate() {
            self.cp_freedoms[room(i)?] = freedom;
        }
        for (i, &k) in f.knots.iter().enumerate() {
            self.knots[room(i)?] = k;
        }
        for &(i, g) in &f.interp_g_nodes {
            self.interp_g_nodes[room(i)?] = pointer(g);
        }
        for &i in &f.interp_v_nodes {
            let i = room(i)?;
            self.interp_v_nodes[2 * i] = ptr::null_mut();
            self.interp_v_nodes[2 * i + 1] = ptr::null_mut();
        }
        for &(i, [x, y]) in &f.interp_vectors {
            let i = room(i)?;
            self.interp_vectors[2 * i] = x;
            self.interp_vectors[2 * i + 1] = y;
        }
        for &(i, t) in &f.interp_parameters {
            self.interp_parameters[room(i)?] = t;
        }
        for &(i, kind) in &f.interp_types {
            self.interp_types[room(i)?] = kind;
        }
        for &(i, w) in &f.interp_weights {
            self.interp_weights[room(i)?] = w;
        }
        for &(i, d) in &f.interp_durations {
            self.interp_durations[room(i)?] = d;
        }
        for &(i, s) in &f.interp_statuses {
            self.interp_statuses[room(i)?] = s;
        }
        for &(i, s) in &f.interp_d_statuses {
            self.interp_d_statuses[room(i)?] = s;
        }
        if let Some(balance) = f.con_bal {
            data.interp[8] = ptr::without_provenance_mut(balance as u32 as usize);
        }
        Ok(())
    }

    /// Return the log values of an enquiry: the second mask, the nine scalar fields (from the rigidity to the number of
    /// conditions), the `int` of `INTERP_CON_BAL`, and then each array of a bit of `mask`, in the sequence of the fields
    /// of the data, as its mask bit, its number of entries, and the entries. An array ends at its last entry that is
    /// not a sentinel. A double array gives one list of doubles, an `int` array gives a list of doubles of its values,
    /// and a pointer array gives a value for each entry: `pointer` of a node, null, or [`OUT_SENTINEL`]. O(n) in the
    /// room.
    ///
    /// # Errors
    ///
    /// If an entry of a guard is not a sentinel: the library wrote outside the room.
    pub fn values(
        &self,
        data: &BsData,
        mask: u32,
        pointer: impl Fn(*mut c_void) -> Value,
    ) -> Result<Vec<Value>, String> {
        let slot = i64::from(data.interp[8].addr() as u32 as i32);
        let mut out: Vec<Value> = [
            data.bad_mask as i32,
            data.rigidity,
            data.periodicity,
            data.rationality,
            data.dependence,
            data.solving_mode,
            data.parameterisation,
            data.degree,
            data.cp_n,
            data.interp_n,
        ]
        .into_iter()
        .map(|v| Value::Int(v.into()))
        .collect();
        out.push(Value::Int(slot));
        let doubles = |bit: u32, values: &[f64], k: usize| -> Result<LoggedArray, String> {
            if values[k * ENQUIRY_ROOM..]
                .iter()
                .any(|v| v.to_bits() != DOUBLE_SENTINEL.to_bits())
            {
                return Err(format!(
                    "the enquiry wrote after the room of the array of the bit {bit:#x}"
                ));
            }
            let end = values[..k * ENQUIRY_ROOM]
                .iter()
                .rposition(|v| v.to_bits() != DOUBLE_SENTINEL.to_bits())
                .map_or(0, |i| i + 1);
            Ok((bit, vec![Value::doubles(&values[..end])]))
        };
        let ints = |bit: u32, values: &[c_int]| -> Result<LoggedArray, String> {
            if values[ENQUIRY_ROOM..].iter().any(|&v| v != OUT_SENTINEL) {
                return Err(format!(
                    "the enquiry wrote after the room of the array of the bit {bit:#x}"
                ));
            }
            let end = values[..ENQUIRY_ROOM]
                .iter()
                .rposition(|&v| v != OUT_SENTINEL)
                .map_or(0, |i| i + 1);
            let as_doubles: Vec<f64> = values[..end].iter().map(|&v| f64::from(v)).collect();
            Ok((bit, vec![Value::doubles(&as_doubles)]))
        };
        let pointers = |bit: u32, values: &[*mut c_void], k: usize| -> Result<LoggedArray, String> {
            if values[k * ENQUIRY_ROOM..].iter().any(|&v| v != sentinel_pointer()) {
                return Err(format!(
                    "the enquiry wrote after the room of the array of the bit {bit:#x}"
                ));
            }
            let end = values[..k * ENQUIRY_ROOM]
                .iter()
                .rposition(|&v| v != sentinel_pointer())
                .map_or(0, |i| i + 1);
            let logged = values[..end]
                .iter()
                .map(|&v| {
                    if v == sentinel_pointer() {
                        Value::Int(OUT_SENTINEL.into())
                    } else if v.is_null() {
                        Value::Null
                    } else {
                        pointer(v)
                    }
                })
                .collect();
            Ok((bit, logged))
        };
        let arrays = [
            doubles(0x80, &self.knots, 1)?,
            pointers(0x200, &self.cp_g_nodes, 1)?,
            doubles(0x400, &self.cp_vectors, 2)?,
            doubles(0x800, &self.cp_weights, 1)?,
            ints(0x1000, &self.cp_freedoms)?,
            pointers(0x4000, &self.interp_g_nodes, 1)?,
            pointers(0x8000, &self.interp_v_nodes, 2)?,
            doubles(0x1_0000, &self.interp_vectors, 2)?,
            doubles(0x2_0000, &self.interp_parameters, 1)?,
            ints(0x4_0000, &self.interp_types)?,
            doubles(0x8_0000, &self.interp_weights, 1)?,
            ints(0x10_0000, &self.interp_durations)?,
            ints(0x20_0000, &self.interp_statuses)?,
            ints(0x80_0000, &self.interp_d_statuses)?,
            doubles(0x100_0000, &self.scale_direction, 1)?,
        ];
        for (bit, entries) in arrays {
            if mask & bit == 0 {
                continue;
            }
            out.push(Value::Int(bit.into()));
            out.push(Value::Int(i64::try_from(entries.len()).unwrap_or(i64::MAX)));
            out.extend(entries);
        }
        Ok(out)
    }
}

/// The arrays of one `DCM_bs_data`. The struct points into them, thus they must live while the library reads it.
#[derive(Debug)]
pub struct SplineArrays {
    /// The knot vector
    knots: Vec<f64>,
    /// The control points, (x, y) for each point
    vectors: Vec<f64>,
    /// The control g nodes
    nodes: Vec<*mut ffi::g_node>,
    /// The weights
    weights: Vec<f64>,
    /// The g nodes of the interpolation conditions
    interp_nodes: Vec<*mut ffi::g_node>,
    /// The v nodes of the conditions: two null pointers for each condition
    interp_v_nodes: Vec<*mut c_void>,
    /// The vectors of the conditions, (x, y) for each condition
    interp_vectors: Vec<f64>,
    /// The parameters of the conditions, and then the end of the period if the spline has it
    interp_parameters: Vec<f64>,
    /// The `DCM_bs_itype` of each condition
    interp_types: Vec<c_int>,
    /// The `DCM_bs_iduration` of each condition
    interp_durations: Vec<c_int>,
}

impl SplineArrays {
    /// Make the arrays of a spline. `nodes` gives the g nodes of the control nodes, and `interp_nodes` gives the g
    /// nodes of the conditions (null for a condition with no node), in their sequence. O(n) in the control points and
    /// the conditions.
    #[must_use]
    pub fn new(spline: &SplineSpec, nodes: Vec<*mut ffi::g_node>, interp_nodes: Vec<*mut ffi::g_node>) -> Self {
        let conditions = &spline.interpolation;
        Self {
            knots: spline.knots.clone(),
            vectors: spline.control_points.as_flattened().to_vec(),
            nodes,
            weights: spline.weights.clone(),
            interp_nodes,
            interp_v_nodes: vec![ptr::null_mut(); 2 * conditions.len()],
            interp_vectors: conditions.iter().flat_map(|c| c.vector).collect(),
            interp_parameters: spline.interp_parameters(),
            interp_types: Vec::new(),
            interp_durations: Vec::new(),
        }
    }

    /// Write NaN into each value, −1 into each enum value, and null into each g node of the arrays. O(n) in the
    /// control points and the conditions.
    ///
    /// The runner calls this function after `DCM_add_spline_g` returns. Thus a library that keeps the pointers of the
    /// caller reads these values after the add, and its log does not agree with the records. The original copies the
    /// arrays during the add: `gdb` finds no pointer of the caller in the node data (`DCM2_spline_g_node_data`, 0x228
    /// bytes) or in the `DCM2_spline` of `b3_comsol_spline`. Only the `DCM2_spline_data` on the stack of the call keeps
    /// the pointer. After the add, the read watchpoints on the freed arrays fire only in the allocator and in the
    /// constructors of new library objects that use the same memory again.
    pub fn poison(&mut self) {
        let values = self.knots.iter_mut().chain(&mut self.vectors).chain(&mut self.weights);
        for value in values
            .chain(&mut self.interp_vectors)
            .chain(&mut self.interp_parameters)
        {
            *value = f64::NAN;
        }
        self.interp_types.fill(-1);
        self.interp_durations.fill(-1);
        self.nodes.fill(ptr::null_mut());
        self.interp_nodes.fill(ptr::null_mut());
    }

    /// Return the `DCM_bs_data` of the spline. The pointers of the result point into `self`. An empty array gives a
    /// null pointer. A dependence or a parameterisation that the spline does not give is 0.
    ///
    /// # Errors
    ///
    /// If an enum value of the data is not a member of its enum, or if a count is not a C `int`.
    pub fn data(&mut self, spline: &SplineSpec) -> Result<BsData, Error> {
        fn pointer<T>(values: &mut [T]) -> *mut T {
            if values.is_empty() {
                ptr::null_mut()
            } else {
                values.as_mut_ptr()
            }
        }
        let count = |n: usize, what: &str| {
            c_int::try_from(n).map_err(|_| Error::new(format!("the spline has more {what} than a C int can count")))
        };
        let cp_n = count(spline.control_count(), "control points")?;
        let interp_n = count(spline.interpolation.len(), "interpolation conditions")?;
        let (dependence, parameterisation) = choices(spline)?;
        (self.interp_types, self.interp_durations) = condition_enums(spline)?;
        let mut interp = [ptr::null_mut(); 10];
        if interp_n > 0 {
            interp[0] = pointer(&mut self.interp_nodes).cast();
            interp[1] = pointer(&mut self.interp_v_nodes).cast();
            interp[2] = pointer(&mut self.interp_vectors).cast();
            interp[3] = pointer(&mut self.interp_parameters).cast();
            interp[4] = pointer(&mut self.interp_types).cast();
            interp[6] = pointer(&mut self.interp_durations).cast();
        }
        Ok(BsData {
            mask: spline.mask(),
            bad_mask: 0,
            rigidity: spline.rigidity.resolve_int("DCM_bs_rigidity")?,
            periodicity: c_int::from(spline.periodic),
            rationality: c_int::from(!spline.weights.is_empty()),
            dependence: dependence.max(0),
            solving_mode: 0,
            parameterisation: parameterisation.max(0),
            degree: spline.degree,
            knots: pointer(&mut self.knots),
            cp_n,
            cp_g_nodes: pointer(&mut self.nodes),
            cp_vectors: pointer(&mut self.vectors),
            cp_weights: pointer(&mut self.weights),
            cp_freedoms: ptr::null_mut(),
            interp_n,
            interp,
            scale_direction: ptr::null_mut(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_poison_writes_nan_into_each_value_and_null_into_each_node() {
        let mut arrays = SplineArrays {
            knots: vec![0.0, 1.0],
            vectors: vec![1.0, 2.0],
            nodes: vec![ptr::NonNull::dangling().as_ptr(); 2],
            weights: vec![1.0],
            interp_nodes: vec![ptr::NonNull::dangling().as_ptr(); 1],
            interp_v_nodes: vec![ptr::null_mut(); 2],
            interp_vectors: vec![0.0, 0.0],
            interp_parameters: vec![0.5],
            interp_types: vec![1],
            interp_durations: vec![1],
        };
        arrays.poison();
        let values = arrays.knots.iter().chain(&arrays.vectors).chain(&arrays.weights);
        assert!(
            values
                .chain(&arrays.interp_vectors)
                .chain(&arrays.interp_parameters)
                .all(|v| v.is_nan())
        );
        assert!(
            arrays
                .nodes
                .iter()
                .chain(&arrays.interp_nodes)
                .all(|node| node.is_null())
        );
        assert_eq!((arrays.interp_types[0], arrays.interp_durations[0]), (-1, -1));
    }

    #[test]
    fn the_data_of_a_conic_has_its_mask_and_its_arrays() {
        let text = r#"{ "rigidity": "DCM_CONIC_RIGIDITY_FLEXIBLE", "rho": 0.5,
            "control_points": [[0, 0], [1, 1], [2, 0]] }"#;
        let conic: ConicSpec = serde_json::from_str(text).unwrap();
        let mut arrays = ConicArrays::new(&conic, Vec::new());
        let data = arrays.data(&conic).unwrap();
        assert_eq!((data.mask, data.kind, data.rigidity, data.cp_n), (0x5d, 0, 2, 3));
        assert!(data.cp_g_nodes.is_null() && !data.cp_vectors.is_null());
        assert_eq!(data.rho.to_bits(), 0.5_f64.to_bits());
        let args = conic_args(10, &conic, Vec::new()).unwrap();
        assert_eq!(args[3], Value::Int(-1), "no shape");
        arrays.poison();
        assert!(arrays.vectors.iter().all(|v| v.is_nan()));
        let update = ConicData::with_rho(0.3);
        assert_eq!((update.mask, update.cp_n), (BEZIER_RHO, 0));
    }

    /// An interpolating spline of two conditions, as COMSOL gives it for an `InterpolationCurve`.
    fn interpolating() -> SplineSpec {
        let text = r#"{ "rigidity": "DCM_BS_RIGIDITY_FLEXIBLE", "degree": 3, "dependence": "DCM_BS_DEPENDENCE_INTERP",
            "parameterisation": "DCM_BS_PARAMETERISATION_CHORD_LENGTH", "interpolation": [
            { "node": 1, "parameter": 0, "type": "DCM_BS_ITYPE_G_COI", "duration": "DCM_BS_IDURATION_ALWAYS" },
            { "node": 2, "parameter": 1, "type": "DCM_BS_ITYPE_G_COI", "duration": "DCM_BS_IDURATION_ALWAYS" } ] }"#;
        serde_json::from_str(text).unwrap()
    }

    #[test]
    fn the_data_of_an_interpolating_spline_has_its_arrays_and_counts() {
        let spline = interpolating();
        let node = ptr::NonNull::dangling().as_ptr();
        let mut arrays = SplineArrays::new(&spline, Vec::new(), vec![node, node]);
        let data = arrays.data(&spline).unwrap();
        assert_eq!((data.mask, data.interp_n, data.cp_n, data.degree), (0x17_e06f, 2, 0, 3));
        assert_eq!((data.rigidity, data.dependence, data.parameterisation), (3, 1, 2));
        assert!(data.knots.is_null() && data.cp_g_nodes.is_null() && data.scale_direction.is_null());
        let given: Vec<bool> = data.interp.iter().map(|p| !p.is_null()).collect();
        assert_eq!(given, [true, true, true, true, true, false, true, false, false, false]);
        assert_eq!(arrays.interp_v_nodes.len(), 4);
        assert_eq!(
            (arrays.interp_types.clone(), arrays.interp_durations.clone()),
            (vec![1, 1], vec![1, 1])
        );
        let args = spline_args(Value::App(9), &spline, vec![Value::Null, Value::Null]).unwrap();
        assert_eq!(args.len(), 7 + 5 + 4 + 2);
        assert_eq!(args[7], Value::Int(1));
        assert_eq!(args[9], Value::Int(2));
    }
}
