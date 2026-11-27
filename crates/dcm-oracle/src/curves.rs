//! The C data of the curves of the scenarios: the `DCM_bs_data` of a B-spline.
//!
//! `ffi::DCM_bs_data` is opaque. [`BsData`] gives the 184 bytes with the offsets of the journal writer (0x669930) and
//! of the COMSOL frame (notes, sections 8 and 123.1).

use std::ffi::{c_int, c_void};
use std::ptr;

use dcm_types::ffi;

use crate::loader::Error;
use crate::log::Value;
use crate::scenario::SplineSpec;

/// The C struct `DCM_bs_data`: 184 bytes. The fields after `cp_freedoms` are the interpolation fields, which the
/// scenarios do not use.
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
    /// The interpolation fields, offsets 88 thru 176: null
    pub interpolation: [*mut c_void; 12],
}

const _: () = assert!(size_of::<BsData>() == 184);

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
/// points.
///
/// # Errors
///
/// If the rigidity is not a `DCM_bs_rigidity` member.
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
    args.extend(nodes);
    Ok(args)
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
}

impl SplineArrays {
    /// Make the arrays of a spline. `nodes` gives the g nodes of the control nodes, in their sequence. O(n) in the
    /// control points.
    #[must_use]
    pub fn new(spline: &SplineSpec, nodes: Vec<*mut ffi::g_node>) -> Self {
        Self {
            knots: spline.knots.clone(),
            vectors: spline.control_points.as_flattened().to_vec(),
            nodes,
            weights: spline.weights.clone(),
        }
    }

    /// Write NaN into each value and null into each g node of the arrays. O(n) in the control points.
    ///
    /// The runner calls this function after `DCM_add_spline_g` returns. Thus a library that keeps the pointers of the
    /// caller reads these values after the add, and its log does not agree with the records. The original copies the
    /// arrays during the add: `gdb` finds no pointer of the caller in the node data (`DCM2_spline_g_node_data`, 0x228
    /// bytes) or in the `DCM2_spline` of `b3_comsol_spline`. Only the `DCM2_spline_data` on the stack of the call keeps
    /// the pointer. After the add, the read watchpoints on the freed arrays fire only in the allocator and in the
    /// constructors of new library objects that use the same memory again.
    pub fn poison(&mut self) {
        for value in self.knots.iter_mut().chain(&mut self.vectors).chain(&mut self.weights) {
            *value = f64::NAN;
        }
        self.nodes.fill(ptr::null_mut());
    }

    /// Return the `DCM_bs_data` of the spline. The pointers of the result point into `self`.
    ///
    /// # Errors
    ///
    /// If the rigidity is not a `DCM_bs_rigidity` member, or if a count is not a C `int`.
    pub fn data(&mut self, spline: &SplineSpec) -> Result<BsData, Error> {
        let pointer = |values: &mut Vec<f64>| {
            if values.is_empty() {
                ptr::null_mut()
            } else {
                values.as_mut_ptr()
            }
        };
        let cp_n = c_int::try_from(spline.control_count())
            .map_err(|_| Error::new("the spline has more control points than a C int can count"))?;
        Ok(BsData {
            mask: spline.mask(),
            bad_mask: 0,
            rigidity: spline.rigidity.resolve_int("DCM_bs_rigidity")?,
            periodicity: c_int::from(spline.periodic),
            rationality: c_int::from(!spline.weights.is_empty()),
            dependence: 0,
            solving_mode: 0,
            parameterisation: 0,
            degree: spline.degree,
            knots: pointer(&mut self.knots),
            cp_n,
            cp_g_nodes: if self.nodes.is_empty() {
                ptr::null_mut()
            } else {
                self.nodes.as_mut_ptr()
            },
            cp_vectors: pointer(&mut self.vectors),
            cp_weights: pointer(&mut self.weights),
            cp_freedoms: ptr::null_mut(),
            interpolation: [ptr::null_mut(); 12],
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
        };
        arrays.poison();
        let values = arrays.knots.iter().chain(&arrays.vectors).chain(&arrays.weights);
        assert!(values.into_iter().all(|v| v.is_nan()));
        assert!(arrays.nodes.iter().all(|node| node.is_null()));
    }
}
