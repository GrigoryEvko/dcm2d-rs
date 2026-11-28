//! The C data of the curves of the scenarios: the `DCM_bs_data` of a B-spline and the `DCM_conic_data` of a conic.
//!
//! `ffi::DCM_bs_data` is opaque. [`BsData`] gives the 184 bytes with the offsets of the journal writer (0x669930) and
//! of the COMSOL frame (notes, sections 8 and 123.1). `ffi::DCM_conic_data` is also opaque, and [`ConicData`] gives
//! its 112 bytes.

use std::ffi::{c_int, c_void};
use std::ptr;

use dcm_types::ffi;

use crate::loader::Error;
use crate::log::Value;
use crate::scenario::{ConicSpec, SplineSpec};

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
/// - The vectors and the parameters of the conditions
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
        let parameters: Vec<f64> = spline.interpolation.iter().map(|c| c.parameter).collect();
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
    /// The parameters of the conditions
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
            interp_parameters: conditions.iter().map(|c| c.parameter).collect(),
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
