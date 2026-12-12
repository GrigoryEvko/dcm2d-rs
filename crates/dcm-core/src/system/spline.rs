//! The splines: `DCM_add_spline_g` with the checks of its `DCM_bs_data`, the copy of the data into the spline
//! geometry, and `DCM_spline_evaluator` (notes section 123).
//!
//! The C++ method of `add_spline_g` (0x39cf90) makes a `DCM2_spline_data` on the stack, which keeps the pointer to the
//! `DCM_bs_data` of the application. The manager (0x68c7b0) and the partition (0x99f8d0) read the data through it.
//! The constructor of the node data (`DCM2_spline_g_node_data`, 0x99f730) copies the values with `update_spline`
//! (0x99c9f0). Thus the library keeps no pointer of the caller after the call. `gdb` measured this in
//! `b3_comsol_spline`: the node data (0x228 bytes) and the `DCM2_spline` hold no pointer to the data, the knots, or
//! the control g nodes of the caller. Only the `DCM2_spline_data` on the stack keeps the pointer during the call. The
//! read watchpoints on the freed arrays fire only where new objects use the same memory again. The oracle runner
//! writes NaN into the arrays after the add (`SplineArrays::poison`), and the logs agree with the records. The port
//! gives the data as [`SplineInput`], a view of borrowed slices that lives only during the call.
//!
//! The port has the control point forms of the data (the mask bit `CP_N`), with control vectors or control g nodes.
//! The interpolation form, `cp_freedoms`, and a scalable spline stop with a named panic. A periodic spline has the
//! curve of its knots and control points, and its evaluators map a parameter into the period.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::BsStatus;

use super::nodes::{FixedState, GNode, Geometry, VNode};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::geometry::GeometryValue;
use crate::model::help_parameter::ParametricLimits;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::model::spline::{BsCurve, Side};

/// The bits of `DCM_bs_data_mask` (notes section 123.1).
pub mod bits {
    /// `DCM_BS_RIGIDITY`
    pub const RIGIDITY: u32 = 0x1;
    /// `DCM_BS_PERIODICITY`
    pub const PERIODICITY: u32 = 0x2;
    /// `DCM_BS_RATIONALITY`
    pub const RATIONALITY: u32 = 0x4;
    /// `DCM_BS_DEPENDENCE`
    pub const DEPENDENCE: u32 = 0x8;
    /// `DCM_BS_SOLVING_MODE`
    pub const SOLVING_MODE: u32 = 0x10;
    /// `DCM_BS_PARAMETERISATION`
    pub const PARAMETERISATION: u32 = 0x20;
    /// `DCM_BS_DEGREE`
    pub const DEGREE: u32 = 0x40;
    /// `DCM_BS_KNOT_VECTOR`
    pub const KNOT_VECTOR: u32 = 0x80;
    /// `DCM_BS_CP_N`
    pub const CP_N: u32 = 0x100;
    /// `DCM_BS_CP_G_NODES`
    pub const CP_G_NODES: u32 = 0x200;
    /// `DCM_BS_CP_VECTORS`
    pub const CP_VECTORS: u32 = 0x400;
    /// `DCM_BS_CP_WEIGHTS`
    pub const CP_WEIGHTS: u32 = 0x800;
    /// `DCM_BS_CP_FREEDOMS`
    pub const CP_FREEDOMS: u32 = 0x1000;
    /// `DCM_BS_INTERP_N`
    pub const INTERP_N: u32 = 0x2000;
    /// `DCM_BS_INTERP_G_NODES`
    pub const INTERP_G_NODES: u32 = 0x4000;
    /// `DCM_BS_INTERP_V_NODES`
    pub const INTERP_V_NODES: u32 = 0x8000;
    /// `DCM_BS_INTERP_VECTORS`
    pub const INTERP_VECTORS: u32 = 0x1_0000;
    /// `DCM_BS_INTERP_PARAMETERS`
    pub const INTERP_PARAMETERS: u32 = 0x2_0000;
    /// `DCM_BS_INTERP_TYPES`
    pub const INTERP_TYPES: u32 = 0x4_0000;
    /// `DCM_BS_INTERP_WEIGHTS`
    pub const INTERP_WEIGHTS: u32 = 0x8_0000;
    /// `DCM_BS_INTERP_DURATIONS`
    pub const INTERP_DURATIONS: u32 = 0x10_0000;
    /// `DCM_BS_INTERP_STATUSES`
    pub const INTERP_STATUSES: u32 = 0x20_0000;
    /// `DCM_BS_INTERP_D_STATUSES`
    pub const INTERP_D_STATUSES: u32 = 0x80_0000;
    /// `DCM_BS_SCALE_DIRECTION`
    pub const SCALE_DIRECTION: u32 = 0x100_0000;
}

use bits::*;

/// The pointer fields that `is_spline` (0x99a040) tests for null first: the field must not be null if its bit is in
/// the mask.
const POINTER_FIELDS: [u32; 12] = [
    CP_VECTORS,
    CP_G_NODES,
    CP_WEIGHTS,
    KNOT_VECTOR,
    INTERP_VECTORS,
    INTERP_PARAMETERS,
    INTERP_TYPES,
    INTERP_WEIGHTS,
    INTERP_DURATIONS,
    CP_FREEDOMS,
    INTERP_G_NODES,
    INTERP_V_NODES,
];

/// The rigidities of `DCM_bs_rigidity` that need a scale direction: `UNI_SCALABLE` (2) and `BI_SCALABLE` (4).
const NEEDS_SCALE_DIRECTION: [i32; 2] = [2, 4];

/// The key of option 10000 (`FCACHEING`).
const CACHEING: i32 = 10000;

/// The key of option 17701 (`FV77_CP_VECTORS`, 1 by default): the refresh of a spline makes the update mask of
/// `spline_update_int`.
const CP_VECTOR_RULES: i32 = 17701;

/// The data of a `DCM_bs_data` during one call: the scalar fields, and borrowed views of the arrays.
///
/// The lifetime rule: the library reads the arrays of the caller only during the call of `DCM_add_spline_g`, and
/// keeps a copy. The C library makes the slices from the pointers of the caller with the counts of the data, and drops
/// them at the end of the call.
#[derive(Clone, Copy, Debug, Default)]
pub struct SplineInput<'a> {
    /// The `DCM_bs_data_mask` of the given fields (offset 0)
    pub mask: u32,
    /// The mask bits of the pointer fields that are not null. The bits are the bits of `POINTER_FIELDS`,
    /// `INTERP_STATUSES`, `INTERP_D_STATUSES`, and `SCALE_DIRECTION`.
    pub given: u32,
    /// The `DCM_bs_rigidity` (offset 8)
    pub rigidity: i32,
    /// The `DCM_bs_periodicity` (offset 12)
    pub periodicity: i32,
    /// The `DCM_bs_rationality` (offset 16)
    pub rationality: i32,
    /// The `DCM_bs_dependence` (offset 20)
    pub dependence: i32,
    /// The `DCM_bs_solving_mode` (offset 24)
    pub solving_mode: i32,
    /// The `DCM_bs_parameterisation` (offset 28)
    pub parameterisation: i32,
    /// The degree (offset 32)
    pub degree: i32,
    /// The number of control points (offset 48)
    pub cp_n: i32,
    /// The number of interpolation conditions (offset 88)
    pub interp_n: i32,
    /// The knot vector (offset 40): `cp_n + degree + 1` values
    pub knots: &'a [f64],
    /// The control g nodes (offset 56): `cp_n` values, `None` for a null pointer
    pub cp_g_nodes: &'a [Option<Id<GNode>>],
    /// The control vectors (offset 64): `cp_n` (x, y) pairs
    pub cp_vectors: &'a [[f64; 2]],
    /// The weights (offset 72): `cp_n` values
    pub cp_weights: &'a [f64],
    /// The arrays of the interpolation conditions (offsets 96 thru 144)
    pub interp: InterpInput<'a>,
}

/// The arrays of the interpolation conditions of a `DCM_bs_data` (offsets 96 thru 144), as borrowed views. The lifetime
/// rule is the rule of [`SplineInput`]. An array that the mask does not give, or that has a null pointer, is empty.
#[derive(Clone, Copy, Debug, Default)]
pub struct InterpInput<'a> {
    /// The g node of each condition (offset 96): `interp_n` values, `None` for a null pointer
    pub g_nodes: &'a [Option<Id<GNode>>],
    /// The two v nodes of each condition (offset 104): `2 interp_n` values, `true` for a pointer that is not null
    pub v_nodes: &'a [bool],
    /// The vector of each condition (offset 112): `interp_n` (x, y) pairs
    pub vectors: &'a [[f64; 2]],
    /// The parameter of each condition (offset 120): `interp_n` values
    pub parameters: &'a [f64],
    /// The `DCM_bs_itype` of each condition (offset 128): `interp_n` values
    pub types: &'a [i32],
    /// The weight of each condition (offset 136): `interp_n` values
    pub weights: &'a [f64],
    /// The `DCM_bs_iduration` of each condition (offset 144): `interp_n` values
    pub durations: &'a [i32],
}

/// The arguments of `check_data` (0x989e40) other than the data and the tolerance.
#[derive(Clone, Copy, Debug)]
pub(crate) struct CheckData {
    /// The interpolation form (the first argument): the freedoms of the conditions, else the control points
    pub interp: bool,
    /// The spline is periodic
    pub periodic: bool,
    /// The degree
    pub degree: i32,
    /// The number of control points
    pub cp_n: i32,
    /// The number of interpolation conditions
    pub interp_n: i32,
    /// The spline of the node data (the last argument), `None` for a null node data
    pub node: Option<Id<GNode>>,
}

impl SplineInput<'_> {
    /// Return `true` if the field of `bit` is in the mask, but its pointer is null.
    pub(crate) const fn missing(&self, bit: u32) -> bool {
        self.mask & bit != 0 && self.given & bit == 0
    }
}

/// The result of [`System::add_spline_g`]: the outputs of `DCM_add_spline_g`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SplineAdd {
    /// The new g node, or `None`
    pub node: Option<Id<GNode>>,
    /// The `DCM_bs_status` that the library writes into the status pointer
    pub status: BsStatus,
    /// `false` if the original writes the status with no null test of the pointer (the masks 0x100, 0x2000, and
    /// 0x20000 of the manager, 0x68c7b0). A caller must give a status pointer on these paths.
    pub status_checked: bool,
    /// The second mask of the data (offset 4) after the call: the manager writes 0, then the bit of each bad field
    pub bad_mask: u32,
}

impl SplineAdd {
    /// A failure with `BAD_DATA` and the status test of the original.
    const fn bad(bad_mask: u32, status_checked: bool) -> Self {
        Self {
            node: None,
            status: BsStatus::BadData,
            status_checked,
            bad_mask,
        }
    }
}

/// The result of [`System::replace_spline`] and [`System::update_spline`]: the outputs of `DCM_replace_spline` and
/// `DCM_update_spline`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct SplineChange {
    /// The `DCM_bs_status` result
    pub status: BsStatus,
    /// The second mask of the data (offset 4) after the call: the manager writes 0, then the bit of each bad field.
    /// `None` if the manager does not write it (a g node that is not a spline, or no data).
    pub bad_mask: Option<u32>,
}

/// The data of a spline geometry: the parts of `DCM2_spline` (0x5dd720) and of its `DCM2_spline_g_node_data`
/// (vtable 0xE17478, constructor 0x99f730) that the port reads.
#[derive(Clone, PartialEq, Debug)]
pub struct SplineGeometry {
    /// The curve of the application spline: the `DCM2_spl_2d` "app-spl" (+520), its curve at +536
    pub curve: BsCurve,
    /// The periodic flag (byte +216 of the "app-spl")
    pub periodic: bool,
    /// The rational flag of slot 139 (`spline_rational`, 0x5daf40): the byte +217 of the "app-spl" (+737 of the spline).
    /// `DCM2_spl_2d::define_from` (0x984de0) writes the argument `rational` of `update_spline_geometry`: the copy of
    /// the data gives the rationality of the data with the bit `RATIONALITY`, else the old flag. Thus a spline with the
    /// rationality `RAT` and each weight 1 has the flag, but its curve is not rational ([`BsCurve::rational`])
    pub rational: bool,
    /// The parametric limits (+408, +416, and the byte +424): `update_dcm_spline_geometry` (0x5db6f0) writes the knots
    /// p and n − p − 1, and `limited` = not periodic
    pub limits: ParametricLimits,
    /// The mask of the data (node data +32): the constructor writes the mask, and `update_spline` adds its bits
    pub mask: u32,
    /// The `DCM_bs_rigidity` (node data +36, 3 from the constructor)
    pub rigidity: i32,
    /// The `DCM_bs_dependence` (node data +40)
    pub dependence: i32,
    /// The `DCM_bs_solving_mode` (node data +44)
    pub solving_mode: i32,
    /// The `DCM_bs_parameterisation` (node data +48, 1 from the constructor)
    pub parameterisation: i32,
    /// The scalability of `DCM2_spline::set_scalability` (0x5dd440): 0 for `RIGID` and `FLEXIBLE`, 1, 2, and 3 for
    /// `SCALABLE`, `UNI_SCALABLE`, and `BI_SCALABLE`
    pub scalability: i32,
    /// The code of the scaling centre (node data +64) that `update_scaling_centre_cache` (slot 38, 0x989660) writes
    /// for a scalable spline: the result of `get_scaling_centre` (0x560ed0), 0 before the first write
    pub scaling_centre: i32,
    /// The geometry of the scaling centre (node data +56): the answer of the application for the code 2, else null
    pub scaling_centre_geometry: AppPtr,
    /// The g node that `DCM2_non_rigid_set::deduce_scaling_centre` (0x734a70) of the internal scalable set of the
    /// spline writes into the node data +56. `update_scaling_centre_cache` (0x989660) writes +56 again, thus it
    /// clears this field. The port keeps the two kinds of value of +56 in two fields
    pub deduced_centre: Option<Id<GNode>>,
    /// The control g nodes: the g node of each control point info (node data +320, 24 bytes each, +0), `None` for a
    /// control vector. `update_spline` also links each node and the spline with slot 154 (+1232) of the two g nodes:
    /// the solve of a spline with control g nodes reads this list (task B.3).
    pub control_nodes: Vec<Option<Id<GNode>>>,
    /// The curve of the `DCM2_spl_2d` "previous" (+2816): `previous_eq_current` (0x5dd2f0) copies the current curve
    /// into it
    pub previous: BsCurve,
    /// The curve of the `DCM2_spl_2d` "inter" (+2104): `inter_eq_current` (0x5dd300) copies the current curve into it
    pub inter: BsCurve,
    /// The bond (+8) of each control point info: the first bond (on the spline) of the DEPENDENCE that
    /// `process_spline` (0x9a07a0) makes, else `None`. `control_point(i)` (0x987ec0) gives the g node of the other
    /// bond. Refer to [`super::spline_process`].
    pub control_bonds: Vec<Option<Id<super::nodes::Bond>>>,
    /// The interpolation conditions: the `DCM2_ic_node` objects of the list +344, in the sequence of the list. Refer
    /// to [`super::spline_interp`].
    pub conditions: Vec<super::spline_interp::InterpCondition>,
    /// The end of the period of a periodic interpolating spline (node data +368): the constructor (0x99f730) writes
    /// 0, the chord length parameterisation (0x9a5a50) writes its last result, and `update_interpolation_conditions`
    /// (0x98e670) writes the parameter `interp_n` of the data. The knots (0x98a7f0), the first control points
    /// (0x98d060), and `load_spline_data` (0x9a48a0) read it
    pub period: f64,
    /// The array +360: the indices of the conditions in the sequence of their types, from
    /// `order_interpolation_conditions` (0x98c950, refer to [`super::spline_interp::interpolation_order`]). The node
    /// data `clean_up` (0x988910) deletes it
    pub condition_order: Vec<usize>,
    /// The fast spline solver (+384) of `create_fast_spline_solver` (0x98f360), refer to [`super::spline_fast`]
    pub fast_solver: Option<super::spline_fast::FastSplineSolver>,
    /// The three curves of the `DCM2_spl_2d` "computed" copies: +3528 (index 0), +4240 for the states of the
    /// transform slot 2 (index 1), and +4952 for the states 7, 8, and 9 (index 2). `store_computed` (0x5dd350)
    /// copies the current curve into the copy of the apply state. Refer to [`super::spline_regenerate`].
    pub computed: [BsCurve; 3],
}

impl SplineGeometry {
    /// The node data of the constructor `DCM2_spline_g_node_data(g, data, status)` (0x99f730) before
    /// `update_spline`: the mask of the data, the rigidity 3, the dependence 0, the solving mode 0, and the
    /// parameterisation 1. The spline has no control point.
    pub(crate) fn new(mask: u32) -> Self {
        Self {
            curve: BsCurve::new(0, Vec::new(), Vec::new()),
            periodic: false,
            rational: false,
            limits: ParametricLimits {
                limited: true,
                hi: 0.0,
                lo: 0.0,
            },
            mask,
            rigidity: 3,
            dependence: 0,
            solving_mode: 0,
            parameterisation: 1,
            scalability: 0,
            scaling_centre: 0,
            scaling_centre_geometry: AppPtr::NULL,
            deduced_centre: None,
            control_nodes: Vec::new(),
            previous: BsCurve::new(0, Vec::new(), Vec::new()),
            inter: BsCurve::new(0, Vec::new(), Vec::new()),
            control_bonds: Vec::new(),
            conditions: Vec::new(),
            period: 0.0,
            condition_order: Vec::new(),
            fast_solver: None,
            computed: std::array::from_fn(|_| BsCurve::new(0, Vec::new(), Vec::new())),
        }
    }

    /// `DCM2_spline::update_spline_geometry(periodic, rational, order, n, points, weights, knots, scale, reload)`
    /// (0x5dbd20): `DCM2_spl_2d::define_from` (0x984de0) writes the periodic flag (+216) and makes the curve with the
    /// control points (w x, w y, w), and `update_dcm_spline_geometry(reload)` (0x5db6f0) writes the limits
    /// ([`Self::update_limits`]). The curve of a periodic spline is the curve of the same knots and control points:
    /// only the evaluators map a parameter into the period. `reload` copies the curve into "previous", "inter", and
    /// the three "computed" copies (`DCM2_spl_2d::reload` of +2816, +2104, +3528, +4240, and +4952). The original also
    /// reloads +1392, which the port does not keep. `gdb` measured each reload of the add in the state 0 or 1, with the identity transform of a new
    /// spline, thus the copy is the curve. O(n) in the control points.
    pub(crate) fn update_spline_geometry(
        &mut self,
        periodic: bool,
        degree: usize,
        knots: Vec<f64>,
        vectors: &[[f64; 2]],
        weights: &[f64],
        reload: bool,
    ) {
        self.periodic = periodic;
        let points = vectors
            .iter()
            .zip(weights)
            .map(|([x, y], &w)| [w * x, w * y, w])
            .collect();
        self.curve = BsCurve::new(degree, knots, points);
        self.update_limits();
        if reload {
            self.previous = self.curve.clone();
            self.inter = self.curve.clone();
            self.computed = std::array::from_fn(|_| self.curve.clone());
        }
    }

    /// The limits of `update_dcm_spline_geometry` (0x5db6f0) from the curve: +408 is the knot n − p − 1, +416 the knot
    /// p, and the byte +424 is "not periodic". O(1).
    pub(crate) fn update_limits(&mut self) {
        let degree = self.curve.degree;
        let k = &self.curve.knots;
        self.limits = ParametricLimits {
            limited: !self.periodic,
            hi: k[k.len() - degree - 1],
            lo: k[degree],
        };
    }
}

/// The parameter of the spline evaluators (`DCM2_spline::parametric_evaluator`, 0x5dc540, and
/// `external_parametric_evaluator`, 0x5dc7b0) for a spline with no extension. O(1).
///
/// Slot 66 (`parametric_limits`) of a spline with limits gives `true`: t > hi gives hi (`comisd` with `ja`), else
/// `maxsd(lo, t)`. A periodic spline gives `false`: `DCM2_g_misc::map_to_period(t, E, hi, lo)` with the relative
/// resolution E (manager globals +104) and the knots p (lo) and n − p − 1 (hi) of the curve.
#[must_use]
pub fn clamp_or_map_to_period(limits: ParametricLimits, t: f64, relative: f64) -> f64 {
    if !limits.limited {
        return crate::model::help_parameter::map_to_period(t, relative, limits.hi, limits.lo);
    }
    if t > limits.hi {
        limits.hi
    } else if limits.lo > t {
        limits.lo
    } else {
        t
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::add_spline_g(ap, data, status)` (0x68c7b0): add a spline. O(n) in the control points.
    ///
    /// The manager writes 0 into the second mask. If the mask has `CP_G_NODES` and the array is not null, `CP_N` is
    /// necessary and `cp_n` must not be negative: else the bit of the bad field goes into the second mask, and the
    /// status is `BAD_DATA` with no null test. The partition of the spline is the merge of the partitions of the
    /// control g nodes, in the sequence of the array, or the main partition. `allowed_to_add_g` (slot 6) is true in
    /// the port. Then the partition add (`add_spline_to_partition`, 0x99f8d0), and the manager deletes the two
    /// checkers. The base `new_g_node` (slot 29) does nothing.
    ///
    /// # Panics
    ///
    /// These parts come with task B.3: the stops of the interpolation form (`write_interp_spline_data` of
    /// [`super::spline_interp`], for example a solve that is not `SOLVED`), control g nodes with no `CP_N`, a v node of a
    /// condition that is not null, `CP_FREEDOMS`, a null control g node, control g nodes with control
    /// vectors, an internal control point, and a scalable spline (the scaling centre). The interpolation g nodes merge
    /// their partitions (`merge_interp_partitions`).
    pub fn add_spline_g(&mut self, ap: AppPtr, data: &SplineInput<'_>) -> SplineAdd {
        // The byte +249 of the manager globals (`DCM2_set_splines_450`), decompiled line 116.
        self.assert_backdoor_defaults("DCM2_idim_sys_manager::add_spline_g (0x68c7b0)");
        let mask = data.mask;
        let mut target: Option<Id<Partition>> = None;
        if mask & CP_G_NODES != 0 && data.given & CP_G_NODES != 0 {
            if mask & CP_N == 0 {
                if mask & INTERP_N == 0 {
                    return SplineAdd::bad(INTERP_N, false);
                }
                if mask & INTERP_PARAMETERS == 0 {
                    return SplineAdd::bad(INTERP_PARAMETERS, false);
                }
                panic!("the interpolation form of DCM_add_spline_g (0x68c7b0) comes with task B.3");
            }
            if data.cp_n < 0 {
                return SplineAdd::bad(CP_N, false);
            }
            for &g in data.cp_g_nodes.iter().flatten() {
                let p = self.partition_of(g);
                target = Some(target.map_or(p, |t| self.merge(t, p)));
            }
        }
        self.merge_interp_partitions(data, &mut target);
        let p = target.unwrap_or(self.main);
        let result = self.add_spline_to_partition(p, ap, data);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// `DCM2_idimension_system::add_spline_g(ap, data, status)` (0x99f8d0): the part of [`Self::add_spline_g`] in the
    /// partition `p`. O(n) in the control points.
    ///
    /// `is_spline` with the manager globals +104 decides if the data is a spline: if not, the status is `BAD_DATA`.
    /// Else the status is `OK`, and the partition makes a g node of the type 5 (`DCM2_g_node`, 0x210 bytes) in the list
    /// of the unknown nodes, and its node data. Then slot 45 (`update_cache(1, 1, 1, 0)`, no callback for a spline),
    /// slot 47 (`update_scaling_centre_cache`, [`Self::update_spline_scaling_centre_cache`]), and `reset(0, 0, 1, 0)`.
    /// Slot 320 and the positioner have no effect in the port, as in `add_g`.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::is_spline`] and [`Self::copy_spline_data`].
    fn add_spline_to_partition(&mut self, p: Id<Partition>, ap: AppPtr, data: &SplineInput<'_>) -> SplineAdd {
        let mut bad = 0;
        if !self.is_spline(data, &mut bad) {
            return SplineAdd::bad(bad, true);
        }
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::new());
        let mut geometry = Geometry::new(GeometryKind::SPLINE, ap, caching);
        geometry.spline = Some(Box::new(SplineGeometry::new(data.mask)));
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        self.copy_spline_data(node, data);
        self.update_g_cache(node, true, 0);
        self.update_spline_scaling_centre_cache(node);
        self.reset(p, true);
        SplineAdd {
            node: Some(node),
            status: BsStatus::Ok,
            status_checked: true,
            bad_mask: bad,
        }
    }

    /// `DCM2_spline_g_node_data::update_scaling_centre_cache()` (slot 38, 0x989660) of the spline g node `g`. O(1).
    ///
    /// Only a scalable spline acts: the rigidity (+36) 1 (`scalable`, slot 26), 2, or 4 (`bi_scalable`, slot 27).
    /// Then `DCM2_frustum_wrapper::get_scaling_centre` (0x560ed0) asks the application (`DCM_scaling_centre`, because
    /// slot 55, `system(false)`, of an application node is `false`). +64 gets the code, and +56 the geometry for the
    /// code 2, else null.
    pub(crate) fn update_spline_scaling_centre_cache(&mut self, g: Id<GNode>) {
        if !matches!(self.spline(g).rigidity, 1 | 2 | 4) {
            return;
        }
        let ag = self.geometry(g).app;
        let (code, centre) = self.app.scaling_centre(ag);
        let code = code.0;
        let spline = self.spline_mut(g);
        spline.scaling_centre = code;
        spline.scaling_centre_geometry = if code == 2 { centre } else { AppPtr::NULL };
        spline.deduced_centre = None;
    }

    /// Return the spline data of the g node `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not a spline.
    #[must_use]
    pub fn spline(&self, g: Id<GNode>) -> &SplineGeometry {
        self.geometry(g)
            .spline
            .as_deref()
            .expect("the g node is a spline (type 5)")
    }

    /// The spline data of the g node `g` for a change.
    ///
    /// # Panics
    ///
    /// If `g` is not a spline.
    pub(crate) fn spline_mut(&mut self, g: Id<GNode>) -> &mut SplineGeometry {
        self.geometry_mut(g)
            .spline
            .as_deref_mut()
            .expect("the g node is a spline (type 5)")
    }

    /// `is_spline(data, splines_450, tol)` (0x99a040): `true` if the data gives a spline. Each bad field writes its bit
    /// into `bad`. O(n) in the control points.
    ///
    /// The order of the original: the pointer of each field in the mask, then the statuses and the scale direction,
    /// then `RIGIDITY`, `PERIODICITY`, and `DEGREE`. Then the control points: `CP_N` needs `RATIONALITY`, the knots,
    /// and the weights of a rational spline. Then `check_data` (0x989e40) and the scale direction of a scalable
    /// spline. The tolerance (manager globals +104) and `splines_450` are only for the interpolation form.
    ///
    /// # Panics
    ///
    /// For a mask with interpolation conditions (`INTERP_G_NODES` or `INTERP_VECTORS`), and for the dependence
    /// `INTERP` with `INTERP_N`: the checks of the interpolation form come with task B.3.
    pub(crate) fn is_spline(&self, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let m = data.mask;
        let mut ok = true;
        for bit in POINTER_FIELDS {
            if data.missing(bit) {
                ok = false;
                *bad |= bit;
            }
        }
        if !self.statuses_given(data, bad, &mut ok) || !ok {
            return false;
        }
        for bit in [RIGIDITY, PERIODICITY, DEGREE] {
            if m & bit == 0 {
                *bad |= bit;
                return false;
            }
        }
        if m & CP_N == 0 {
            if m & INTERP_N == 0 {
                *bad |= INTERP_N | CP_N;
                return false;
            }
            return self.is_interp_spline(data, bad);
        }
        let interp = m & (INTERP_G_NODES | INTERP_VECTORS);
        if m & (CP_G_NODES | CP_VECTORS) != 0 {
            if m & CP_G_NODES != 0 && data.given & CP_G_NODES == 0 {
                *bad |= CP_G_NODES;
                return false;
            }
            if (m & CP_G_NODES == 0 || m & CP_VECTORS != 0) && data.given & CP_VECTORS == 0 {
                *bad |= CP_VECTORS;
                return false;
            }
        } else if interp == 0 {
            *bad |= CP_G_NODES | CP_VECTORS;
            return false;
        }
        for bit in [INTERP_G_NODES, INTERP_V_NODES, INTERP_VECTORS] {
            if data.missing(bit) {
                *bad |= bit;
                return false;
            }
        }
        if m & RATIONALITY == 0 {
            *bad |= RATIONALITY;
            return false;
        }
        if m & KNOT_VECTOR == 0 || data.given & KNOT_VECTOR == 0 {
            *bad |= KNOT_VECTOR;
            return false;
        }
        if data.rationality == 1 && (m & CP_WEIGHTS == 0 || data.given & CP_WEIGHTS == 0) {
            *bad |= CP_WEIGHTS;
            return false;
        }
        if m & PARAMETERISATION != 0 && data.parameterisation as u32 > 4 {
            *bad |= PARAMETERISATION;
            return false;
        }
        assert!(
            interp == 0,
            "is_spline (0x99a040) with interpolation conditions comes with task B.3"
        );
        if m & INTERP_PARAMETERS != 0 {
            *bad |= INTERP_PARAMETERS | INTERP_N;
            return false;
        }
        if m & DEPENDENCE != 0 && data.dependence == 1 {
            assert!(
                m & INTERP_N == 0,
                "is_spline (0x99a040) of the dependence INTERP with INTERP_N comes with task B.3"
            );
            *bad |= DEPENDENCE | CP_N;
            return false;
        }
        if m & PARAMETERISATION != 0 && matches!(data.parameterisation, 2..=4) {
            // The original writes the second mask here, with no OR.
            *bad = INTERP_G_NODES | INTERP_VECTORS | PARAMETERISATION;
            return false;
        }
        let check = CheckData {
            interp: false,
            periodic: data.periodicity == 1,
            degree: data.degree,
            cp_n: data.cp_n,
            interp_n: if m & INTERP_N != 0 { data.interp_n } else { 0 },
            node: None,
        };
        if !self.check_data(&check, data, bad) {
            return false;
        }
        if m & SCALE_DIRECTION == 0 && NEEDS_SCALE_DIRECTION.contains(&data.rigidity) {
            *bad |= SCALE_DIRECTION;
            return false;
        }
        true
    }

    /// The tests of the statuses and of the scale direction in `is_spline` (0x99a040, the decompiled lines 107 thru
    /// 139). Return `false` if `is_spline` gives `false` at once. A null `interp_statuses` clears `ok`, but only if the
    /// mask also has `INTERP_D_STATUSES`.
    fn statuses_given(&self, data: &SplineInput<'_>, bad: &mut u32, ok: &mut bool) -> bool {
        let m = data.mask;
        let d_statuses = m & INTERP_D_STATUSES != 0;
        let scale_missing = data.missing(SCALE_DIRECTION);
        if data.missing(INTERP_STATUSES) {
            *bad |= INTERP_STATUSES;
            if !d_statuses {
                if scale_missing {
                    *bad |= SCALE_DIRECTION;
                }
                return false;
            }
            *ok = false;
        }
        if d_statuses && data.given & INTERP_D_STATUSES == 0 {
            *bad |= INTERP_D_STATUSES;
            if scale_missing {
                *bad |= SCALE_DIRECTION;
            }
            return false;
        }
        if scale_missing {
            *bad |= SCALE_DIRECTION;
            return false;
        }
        true
    }

    /// `check_data(interp, periodic, degree, cp_n, interp_n, data, tol, node)` (0x989e40), with the tolerance of the
    /// manager globals +104. Each bad field writes its bit into `bad`. O(n + m) in the control points and the m
    /// conditions.
    ///
    /// 1. The degree must be positive (else `DEGREE`).
    /// 2. The interpolation form needs `interp_n` > 0 and freedoms of at least 2 degree + 2, or 4 for a periodic
    ///    spline (else `INTERP_N`). A type 0 thru 4 counts 2 freedoms, 5 and 6 count 1, and the others 0. The types
    ///    come from the data with `INTERP_TYPES`, else from the conditions of the node data if it has `INTERP_TYPES`
    ///    and the condition, else a condition counts 2. The control point form needs `cp_n` of at least 2 for a
    ///    periodic spline, else degree + 1 (else `CP_N`).
    /// 3. With `CP_G_NODES`, each of the `cp_n` control g nodes that is not null must be a point (else
    ///    `CP_G_NODES`).
    /// 4. With `INTERP_G_NODES` and `INTERP_TYPES`, the g node of each `G_COI` condition must be a point (else
    ///    `INTERP_G_NODES`).
    /// 5. With `INTERP_PARAMETERS`, the `interp_n` parameters (one more for a periodic spline) must not decrease by
    ///    more than (|t| + 1) tol (else `INTERP_PARAMETERS`).
    ///
    /// # Panics
    ///
    /// For a periodic spline whose data has no parameter after the last condition: the original reads after the
    /// array (task B.3).
    pub(crate) fn check_data(&self, args: &CheckData, data: &SplineInput<'_>, bad: &mut u32) -> bool {
        let m = data.mask;
        if args.degree <= 0 {
            *bad |= DEGREE;
            return false;
        }
        let n = usize::try_from(args.interp_n).unwrap_or(0);
        if args.interp {
            let need = if args.periodic { 4 } else { 2 * args.degree + 2 };
            if args.interp_n <= 0 {
                *bad |= INTERP_N;
                return false;
            }
            let node = args
                .node
                .filter(|&g| self.spline(g).mask & INTERP_TYPES != 0)
                .map(|g| self.split_original(g));
            let freedoms: i32 = (0..n)
                .map(|i| {
                    let kind = if m & INTERP_TYPES != 0 {
                        Some(data.interp.types[i])
                    } else {
                        node.filter(|&g| i < self.spline(g).conditions.len())
                            .map(|g| self.ic_node(g, i).kind)
                    };
                    match kind {
                        Some(kind) if kind > 4 => i32::from(kind - 5 < 2),
                        _ => 2,
                    }
                })
                .sum();
            if freedoms < need {
                *bad |= INTERP_N;
                return false;
            }
        } else {
            let need = if args.periodic { 2 } else { args.degree + 1 };
            if need > args.cp_n {
                *bad |= CP_N;
                return false;
            }
        }
        let not_point = |g: Id<GNode>| self.geometry(g).kind != GeometryKind::POINT;
        let cp_n = usize::try_from(args.cp_n).unwrap_or(0);
        if m & CP_G_NODES != 0 && data.cp_g_nodes.iter().take(cp_n).flatten().any(|&g| not_point(g)) {
            *bad |= CP_G_NODES;
            return false;
        }
        if m & INTERP_G_NODES != 0 && m & INTERP_TYPES != 0 && !data.interp.types.is_empty() {
            let bad_node = (0..n).any(|i| {
                data.interp.types[i] == super::spline_interp::G_COI && data.interp.g_nodes[i].is_none_or(not_point)
            });
            if bad_node {
                *bad |= INTERP_G_NODES;
                return false;
            }
        }
        if m & INTERP_PARAMETERS != 0 {
            let count = n + usize::from(args.periodic);
            let params = data.interp.parameters;
            assert!(
                count <= 1 || params.len() >= count,
                "check_data (0x989e40) of a periodic spline reads the parameter after the last condition (task B.3)"
            );
            let tol = self.globals.resolutions.relative;
            if count > 1
                && params[..count]
                    .windows(2)
                    .any(|w| w[0] > (w[1].abs() + 1.0) * tol + w[1])
            {
                *bad |= INTERP_PARAMETERS;
                return false;
            }
        }
        true
    }

    /// The constructor `DCM2_spline_g_node_data(g, data, status)` (0x99f730) and
    /// `DCM2_spline_g_node_data::update_spline(data, a2)` (0x99c9f0) for the control point form of a new node: copy
    /// the data into the spline geometry of `g`. O(n) in the control points.
    ///
    /// 1. The fields: the rigidity (with the scalability), the periodicity, the rationality, the dependence, the
    ///    solving mode, and the order (degree + 1). A field that is not in the mask keeps the value of the new spline.
    /// 2. `update_interpolation_conditions` does nothing: the mask has no `INTERP_N`, and the new node has no list of
    ///    interpolation conditions (read).
    /// 3. The weights are 1.0, or the weights of the data. The freedom of each control point is 0 (`FREE`).
    /// 4. The knots of the data.
    /// 5. The control points: the control vectors, or for each control g node in the sequence of the array, slot 45
    ///    (`update_cache(0, 1, 1, 0)`, which calls `point_point`), the two links (slot 154,
    ///    [`Self::add_application_g_node`]: the spline gets the control point, then the control point gets the spline),
    ///    and the cached position (slot 50 of the geometry). The links keep the spline and its control points in one
    ///    group of `partition()`. `get_control_point_vectors` (0x98b260) makes no change: the new spline has no
    ///    control point, and no control g node is null (interpretation).
    /// 6. The mask goes into the node data, `solve_interp_conditions` with no condition gives `OK`, and
    ///    `update_spline_geometry` (0x5dbd20, `DCM2_spl_2d::define_from` 0x984de0 and `update_dcm_spline_geometry`
    ///    0x5db6f0) makes the curve with the control points (w x, w y, w) and the limits. The add reloads "previous"
    ///    and "inter" with the new curve.
    ///
    /// The steps are the steps of [`Self::write_spline_data`] for a new node data.
    ///
    /// # Panics
    ///
    /// For `CP_FREEDOMS`, for a null control g node, for control g nodes with control vectors, and for a control g
    /// node of a system (slot 55): these paths come with task B.3. Also for a knot array that is too short.
    fn copy_spline_data(&mut self, g: Id<GNode>, data: &SplineInput<'_>) {
        if data.mask & CP_N == 0 {
            // `is_spline` gives true for a mask with no `CP_N` only with `INTERP_N`.
            self.write_interp_spline_data(g, data);
        } else {
            self.write_spline_data(g, data, super::spline_replace::DataChange::Add);
        }
    }

    /// The parameter of a dimension end on a parametric curve `g` (slot 84 is true) in
    /// `DCM2_dimension_data::frustum_dimension_parameter` (0x386860): the callback `dimension_parameter(ad, g)`, with
    /// the parametric limits of the curve (slot 66) for the map of the help parameter. O(r) in the deferred reads.
    ///
    /// The value reads of the geometries with no cache come before the callback in the original, thus the port sends
    /// them first ([`Self::send_frustum_reads`]).
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::curve_limits`].
    pub(crate) fn curve_dimension_parameter(&mut self, ad: AppPtr, g: Id<GNode>) -> (f64, ParametricLimits) {
        let app = self.geometry(g).app;
        let limits = self.curve_limits(g);
        self.send_frustum_reads();
        (self.app.dimension_parameter(ad, app), limits)
    }

    /// `DCM2_dimension_data::update_hp_cache(end, a2)` (0x386960) for the help parameter end `i` of `v` on the
    /// parametric curve `g` (slot 84 is true): `System::update_hp_cache` calls it after its first tests. The parameter
    /// comes from [`Self::curve_dimension_parameter`]. Then `a2` = `true` writes `set_value(map_to_parametric_limits(t))`
    /// (slots 15 and 30), and `a2` = `false` writes `new_parameter(t)` (slot 8). O(1).
    ///
    /// # Panics
    ///
    /// For the PGM frustum (data +120 bit 0x20, task B.3), and for the stops of [`Self::curve_dimension_parameter`].
    pub(crate) fn update_curve_hp_cache(&mut self, v: VNode, i: usize, g: Id<GNode>, a2: bool) {
        assert!(
            self.data(v).flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0,
            "the PGM frustum of dimension_parameter in update_hp_cache (0x386960) comes with task B.3"
        );
        let ad = match v {
            VNode::D(d) => self.d_nodes[d].app,
            VNode::R(r) => self.r_nodes[r].app,
        };
        let (t, limits) = self.curve_dimension_parameter(ad, g);
        let tol = self.globals.resolutions.relative;
        let state = self.globals.apply_state;
        let Some(end) = self.data_mut(v).parameters[i].as_mut() else {
            unreachable!("update_hp_cache gives an end with a help parameter")
        };
        if a2 {
            let t = end.help.map_to_parametric_limits(t, limits, tol);
            end.help.set_value(state, t);
        } else {
            end.help.new_parameter(t, limits, tol);
        }
    }

    /// `DCM2_spline_g_node_data::initialise()` (slot 45 of the node data, 0x999790) in `DCM2_g_node::initialise` of
    /// the spline `g`. O(n) in the control points.
    ///
    /// 1. If option 17701 (`FV77_CP_VECTORS`) is off, `will_call_application_spline_update(0)` can call the
    ///    application (`spline_update_int`).
    /// 2. A spline that is not a split child (slot 62, `original`) copies its current curve into "previous" and
    ///    "inter" (`previous_eq_current`, `inter_eq_current`). `DCM2_spl_2d::reload` (0x985b40) calls `init(spline,
    ///    1)` (0x9856d0), which reads the curve through the getters of the spline. The port copies the curve.
    /// 3. `DCM2_ic_node::initialise` of each interpolation condition, in the sequence of the list
    ///    ([`super::spline_interp::InterpCondition::initialise`]).
    /// 4. The base `DCM2_g_node_data::initialise` (0x5de470) writes the node data +16 and +24, which the port does not
    ///    keep.
    ///
    /// # Panics
    ///
    /// If option 17701 is off (task B.3).
    pub(crate) fn initialise_spline(&mut self, g: Id<GNode>) {
        assert!(
            self.globals.options.flag(CP_VECTOR_RULES),
            "DCM2_spline_g_node_data::initialise (0x999790) with the option FV77_CP_VECTORS off comes with task B.3"
        );
        let split = self.split_nodes.parent.contains_key(&g);
        let (iteration, last_command) = (self.solve_iteration, self.partitions[self.partition_of(g)].last_command);
        let spline = self
            .geometry_mut(g)
            .spline
            .as_deref_mut()
            .expect("the g node is a spline");
        if !split {
            spline.previous = spline.curve.clone();
            spline.inter = spline.curve.clone();
        }
        for c in &mut spline.conditions {
            c.initialise(iteration, last_command);
        }
    }

    /// The case 5 of `DCM2_gm_box(geometry, box, true)` (0x5bf330): add five points of the spline `g` to the box. O(p²)
    /// in the degree.
    ///
    /// The limits come from slot 66 (`parametric_limits`, the first output is hi). The slot 67 of a geometry that is
    /// not a loop (`loop_gnode_exterior_parametric_limits`, 0x76f230) changes nothing. The step d is (`mapped_parameter`
    /// of hi − lo) × 0.25. The loop starts at lo and adds d after each point (`addsd`). Each point is
    /// `unmapped_parameter` of t, then [`Self::spline_point`]. The discontinuity map (+448) of a spline holds no
    /// discontinuity (its `refresh`, 0x3c07b0, writes the count 0 for the type 5), thus the two maps give their
    /// parameter. Measured in `b3_comsol_spline`: the parameters 0, 0.25, 0.5, 0.75, and 1 with the points of the curve.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::spline_point`].
    pub(crate) fn box_spline(&self, g: Id<GNode>, b: &mut super::prepare::Box2) {
        // Slot 66 writes the limits also for a periodic spline, and the box ignores its result.
        let limits = self.spline(g).limits;
        let d = (limits.hi - limits.lo) * 0.25;
        let mut t = limits.lo;
        for _ in 0..5 {
            b.add(self.spline_point(g, t));
            t += d;
        }
    }

    /// The point of the spline `g` at `t` in the apply state: `DCM2_spline::parametric_evaluator(t, P, null, null,
    /// null, true, DCM_PN_DEFAULT, false)` (0x5dc540) and `smooth_evaluator` (slot 62, 0x5dc1f0). O(p²) in the degree.
    ///
    /// The extensions (+472, +480) are null for an application spline. The limits clamp t, or a periodic spline maps
    /// t into its period ([`clamp_or_map_to_period`]). `DCM_PN_DEFAULT` calls the smooth evaluator with the span −1,
    /// thus the span comes from `span_index` with [`Side::Lower`]. The curve is the curve of the "app-spl" (+520): the
    /// pointer +1384 to a different `DCM2_spl_2d` is null in the measured boxes of `b3_comsol_spline`, and the port does
    /// not keep it. In an apply state that is not 0, the transform of the geometry applies if
    /// `DCM2_transform_2d::am_i_identity(E, Lg)` is false: `apply(&P, E)` (0xb18cd0).
    ///
    /// # Panics
    ///
    /// For the stops of [`BsCurve::evaluate`].
    pub(crate) fn spline_point(&self, g: Id<GNode>, t: f64) -> d3u::geom::Vec2 {
        let spline = self.spline(g);
        let t = clamp_or_map_to_period(spline.limits, t, self.globals.resolutions.relative);
        let curve = &spline.curve;
        let s = curve.span_index(t, Side::Lower);
        let [x, y] = curve.evaluate(s, t, 0)[0];
        let point = d3u::geom::Vec2::new(x, y);
        let state = self.globals.apply_state;
        if state.0 == 0 {
            return point;
        }
        let r = &self.globals.resolutions;
        let tr = self.geometry(g).slots.read(state, r.angular, r.relative);
        if tr.am_i_identity(r.relative, self.globals.linear_accuracy) {
            point
        } else {
            tr.apply_with_tolerance(point, r.relative)
        }
    }

    /// `DCM2_g_node::add_application_g_node(b)` (slot 154, 0x5e7270) and `DCM2_g_node_origins::add_application_g_node`
    /// (0x279150): put `b` at the end of the application g list of `a` (the origins at +240), unless the list holds
    /// it. O(n) in the list.
    ///
    /// The flood fill of `partition()` follows this list (`DCM2_g_node_data::associated`, 0x6a8cc0, the base slot 8 of
    /// the spline node data). Thus a spline and its control g nodes are in one group.
    pub(crate) fn add_application_g_node(&mut self, a: Id<GNode>, b: Id<GNode>) {
        let list = &mut self.g_nodes[a].app_g_nodes;
        if !list.contains(&b) {
            list.push(b);
        }
    }

    /// `DCM2_spline_g_node_data::update_cache(all, opts)` (slot 39 of the node data, 0x999e80): the refresh of the
    /// spline `g` after the read of its geometry, before its resolving bias. O(n) in the control points.
    ///
    /// 1. Without the bit 1 of `opts`, nothing occurs. The add gives the options 0, and the manager refresh gives 3.
    /// 2. With the flag 0x20 of g node +488 (`move_and_evaluate`), `will_call_application_spline_update(1)`
    ///    (0x999410) is `true` for a spline that is not a system node (slot 55) and whose shape is rigid
    ///    (`shape_is_rigid`). Then only step 4 occurs.
    /// 3. With option 17701 (`FV77_CP_VECTORS`, 1 by default), the geometry +32 not 8 (the port writes only 0 and 1),
    ///    and a spline that is not a system node, the function makes the update mask of `spline_update_int`
    ///    (0x997ff0). A spline that is not rigid (`shape_is_rigid`) adds the bits of
    ///    [`super::spline_interp::interp_conditions_update`] (0x9995c0), and 0x800 if it is rational (slot 139,
    ///    `spline_rational`).
    ///    `cp_vectors_update` (0x999950) adds 0x400 if the mask has `CP_VECTORS` and a control point is null or a
    ///    system node. The original does not read the result of [`Self::spline_update_int`].
    /// 4. [`Self::synchronise_control_points`].
    ///
    /// Measured in `b3_comsol_spline`: the refresh of `re_evaluate` gives the options 3, the flag +488 is 0, and the
    /// mask is 0. Measured in `b3_spline_point` (a fixed spline of four control vectors with no g node): the mask is
    /// 0x400.
    ///
    /// # Panics
    ///
    /// The partition object +3280 is not read: the port assumes that it is null. And as
    /// [`Self::synchronise_control_points`].
    pub(crate) fn update_spline_cache(&mut self, g: Id<GNode>, all: bool, opts: u32) {
        if opts & 1 == 0 {
            return;
        }
        // `will_call_application_spline_update(1)` (0x999410): false for a system node (slot 55), else
        // `shape_is_rigid`. The partition object +3280 is null.
        if self.g_nodes[g].flags & 0x20 != 0 && !self.system_node(g) && self.spline_shape_is_rigid(g) {
            self.synchronise_control_points(g, all, opts);
            return;
        }
        if self.globals.options.flag(CP_VECTOR_RULES) && !self.system_node(g) {
            let mut update = 0;
            if !self.spline_shape_is_rigid(g) {
                assert!(
                    self.spline(g).conditions.is_empty() || !self.split_nodes.parent.contains_key(&g),
                    "DCM2_split_child_data::n_interp_conditions in interppolation_conditions_update (0x9995c0) comes \
                     with task B.3"
                );
                update |= super::spline_interp::interp_conditions_update(&self.spline(g).conditions);
                // Slot 139 (`spline_rational`, 0x5daf40) reads the flag of the data, not the weights of the curve:
                // measured with `gdb` in the api seed 1954, a spline with five weights of 1 gets the mask 0x800.
                if self.spline(g).rational {
                    update |= 0x800;
                }
            }
            let spline = self.spline(g);
            if spline.mask & CP_VECTORS != 0
                && spline
                    .control_nodes
                    .iter()
                    .any(|cp| cp.is_none_or(|cp| self.system_node(cp)))
            {
                update |= 0x400;
            }
            let _ = self.spline_update_int(g, update, all);
        }
        self.synchronise_control_points(g, all, opts);
    }

    /// `DCM2_spline_g_node_data::spline_update_int(change, apply, mask, all)` (0x997ff0) with `change` and `apply`
    /// false, as `update_cache` (0x999e80) calls it. The result is `callback_made`. O(1).
    ///
    /// 1. A mask of 0 gives `false` with no other step.
    /// 2. With no shape changer (the node data +392), the application callout: `DCM2_making_spline_callout` (0x9878a0)
    ///    gives the system (+2728) a descriptor with the function 1, the reason 3, `all`, and `callback_made` (+32)
    ///    equal to 0. Then slot 54 of the frustum, `DCM_spline_update(ag, mask)` (0x545960), with the application
    ///    pointer of the spline (slot 10, `app_frustum_pointer`). The result is `callback_made` (0x9876c0). The
    ///    destructor (0x987950) gives the system its last descriptor again.
    ///
    /// Measured in `b3_spline_point`: the mask 0x400, slot 54 at 0x545960, and the result 0.
    ///
    /// Only a call of `DCM_update_spline` from the callback sets `callback_made`. The port does not let the
    /// application call the system from its callback (the busy flag of `dcm-capi`), thus the result is `false`, and
    /// the descriptor is not necessary. The port has no shape changer yet (`DCM2_spline_shape_changer`, task B.3):
    /// the node data +392 is null.
    fn spline_update_int(&mut self, g: Id<GNode>, mask: u32, all: bool) -> bool {
        if mask == 0 {
            return false;
        }
        // `all` goes into the descriptor, which only a call from the callback reads.
        let _ = all;
        let app = self.geometry(g).app;
        self.app.spline_update(app, mask);
        false
    }

    /// `DCM2_spline_update_rules::shape_is_rigid` (0x999340) for the spline `g`: `true` for a fixed spline, a `RIGID`
    /// spline, a spline with a `DCM_LOCK_WHOLE` ([`Self::has_lock_whole_rnode`]), and a `FLEXIBLE` spline in a rigid
    /// set or with a split child. O(b) in the radius bonds of the spline.
    fn spline_shape_is_rigid(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        let rigidity = self.spline(g).rigidity;
        if node.fixed == FixedState::FIXED || rigidity == 0 || self.has_lock_whole_rnode(g) {
            return true;
        }
        // The port has no rigid set (task B.5): `in_rigid_set` is false. `DCM2_g_node::child(0)` (0x9b2eb0) reads the
        // split parent data (+112, `DCM2_split_parent_data::add_child`, 0x9ae2e0): the first split child. Measured
        // with `gdb` in the `ineq` session of the seed 1730: after the split of a flexible spline, its update mask is 0.
        rigidity == 3
            && self
                .split_nodes
                .children
                .get(&g)
                .is_some_and(|children| !children.is_empty())
    }

    /// `DCM2_spline_g_node_data::synchronise_control_point_data(all, opts)` (0x997a50): refresh each control g node of
    /// the spline `g` in the sequence of the array, and copy its position into the curve. O(n) in the control points.
    ///
    /// A spline that is a system node, and a spline with the dependence `INTERP` (slot 52), change nothing. In the
    /// apply state 0 (`DCM2_apply_transforms`), each control g node that is not null and not a system node gets slot
    /// 45 (`update_cache(1, 1, all, opts)`), then its cached point (slot 50, `value(false)`) goes into the curve
    /// ([`Self::spline_update_control_point`]). The cache optimiser of the manager refresh reads each control point
    /// only one time: `b3_comsol_spline` gives `point_point` of 2 and 3 in the refresh of the spline.
    ///
    /// # Panics
    ///
    /// For a control g node that is a split child: `DCM2_g_node::original` (slot 62, 0x5eef90) comes with task B.3.
    fn synchronise_control_points(&mut self, g: Id<GNode>, all: bool, opts: u32) {
        if self.system_node(g) || self.spline(g).dependence == 1 {
            return;
        }
        let state = std::mem::take(&mut self.globals.apply_state);
        let nodes = self.spline(g).control_nodes.clone();
        for (i, cp) in nodes.into_iter().enumerate() {
            let Some(cp) = cp else { continue };
            assert!(
                !self.split_nodes.parent.contains_key(&cp),
                "DCM2_g_node::original (0x5eef90) of a split control point comes with task B.3"
            );
            if self.system_node(cp) {
                continue;
            }
            self.update_g_cache(cp, all, opts);
            let position = self.control_point_position(cp);
            self.spline_update_control_point(g, i, position);
        }
        self.globals.apply_state = state;
    }

    /// The split family of `g`: the root of its split parents (`DCM2_g_node::parent`, slot 48), then the descendants
    /// of the root, each level after the level above it. A node that is not split gives only itself. O(n) in the
    /// family.
    pub(crate) fn split_family(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut root = g;
        while let Some(&parent) = self.split_nodes.parent.get(&root) {
            root = parent;
        }
        let mut family = vec![root];
        let mut k = 0;
        while k < family.len() {
            family.extend(self.split_nodes.children.get(&family[k]).into_iter().flatten().copied());
            k += 1;
        }
        family
    }

    /// Copy the curve of the spline `original` into each other node of its split family. The geometry of a split child
    /// is a `DCM2_copy_geometry`, which reads the curve of its original, but the port keeps a copy of the curve in each
    /// node of the family. Call this after a change of the whole curve of the original. O(f·n) in the family and the
    /// control points.
    pub(crate) fn copy_curve_to_split_family(&mut self, original: Id<GNode>) {
        let family = self.split_family(original);
        if family.len() <= 1 {
            return;
        }
        let curve = self.spline(original).curve.clone();
        for node in family {
            if node == original {
                continue;
            }
            if let Some(spline) = self.geometry_mut(node).spline.as_deref_mut() {
                spline.curve = curve.clone();
            }
        }
    }

    /// `DCM2_spline::spline_update_control_point(i, v)` (slot 145, 0x5db0f0) and `DCM2_spl_2d::update_control_point`
    /// (0x985eb0) on the "app-spl" (+520): the control point `i` of the curve becomes (w x, w y, w), with the weight w
    /// of the point. O(n) in the split family of `g`.
    ///
    /// The original also writes v into the list of the plain control points (+224) and clears the byte +218. The port
    /// does not have these two fields.
    pub(crate) fn spline_update_control_point(&mut self, g: Id<GNode>, i: usize, [x, y]: [f64; 2]) {
        // The geometry of a split child is a `DCM2_copy_geometry`, whose slot 145 (0x5dd6c0) writes the curve of its
        // original. The port keeps a copy of the curve in each node of the split family, thus each copy gets the
        // write.
        for node in self.split_family(g) {
            let Some(spline) = self.geometry_mut(node).spline.as_deref_mut() else {
                continue;
            };
            let point = &mut spline.curve.points[i];
            let w = point[2];
            *point = [w * x, w * y, w];
        }
    }

    /// The spline or conic arm of the list walks of `splines_and_conics_*` (for example 0x72c980): `g` for a spline
    /// or a conic that is its own original (slot 62, the conic arm reads slot 63, which is the same function), or
    /// `None` for each other node. The caller tells a spline from a conic by the type. O(1).
    ///
    /// A split child and each other node read their member list (slot 26), which only a set has: refer to
    /// [`Self::incremental_splines_of`].
    ///
    /// # Panics
    ///
    /// For a relative transform node (the port keeps no member list for it, task B.5).
    pub(super) fn incremental_spline(&self, g: Id<GNode>, step: &str) -> Option<Id<GNode>> {
        let geometry = self.geometry(g);
        let original = self.split_original(g) == g;
        if matches!(geometry.kind, GeometryKind::SPLINE | GeometryKind::CONIC) && original {
            return Some(g);
        }
        assert!(
            geometry.type_bit & 0x400_0380 == 0 || self.is_app_set(g),
            "{step} of the members of a relative transform node in the incremental prepare (0x6413f0) comes with \
             task B.5"
        );
        None
    }

    /// The splines and the conics of the list walks `splines_and_conics_*` (for example 0x72c980) on `list`, from the
    /// head: [`Self::incremental_spline`] of each node, and the same walk on the member list of a set. O(n) in the
    /// nodes and the members.
    pub(super) fn incremental_splines_of(&self, list: Id<NodeList<GNode>>, step: &str) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
            if let Some(s) = self.incremental_spline(g, step) {
                out.push(s);
            } else if let Some(members) = self.g_nodes[g].app_set.as_deref().map(|d| d.members) {
                out.extend(self.incremental_splines_of(members, step));
            }
        }
        out
    }

    /// `DCM2_g_node_list::splines_and_conics_undo_control_points(false)` (0x72cc20) of the list `list`:
    /// `DCM2_spline::undo` (0x5ddf80) on each spline that is its own original, and `DCM2_conic::undo` (0x307310,
    /// [`Self::conic_undo`]) on each such conic, from the head. O(n) in the nodes.
    ///
    /// `DCM2_spline::undo` exchanges the curve "app-spl" (+520) and the curve "previous" (+2816), then
    /// `update_dcm_spline_geometry(false)` (0x5db6f0) writes the limits of the new curve, as in
    /// [`Self::spline_invert_transform`]. `gdb` measured no call in `x2_comsol_spline`, `b3_comsol_spline`, and the
    /// CAD model of the seed 11651: only an undone partition (`e_status` 2) calls it.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::incremental_spline`].
    pub(crate) fn splines_undo_control_points(&mut self, list: Id<NodeList<GNode>>) {
        for g in self.incremental_splines_of(list, "splines_and_conics_undo_control_points") {
            if self.geometry(g).kind == GeometryKind::CONIC {
                self.conic_undo(g, super::conic::PREVIOUS);
                continue;
            }
            let spline = self.spline_mut(g);
            std::mem::swap(&mut spline.curve, &mut spline.previous);
            spline.update_limits();
            self.copy_curve_to_split_family(g);
        }
    }

    /// The spline parts of `inter_eq_current` (node data slot 49, 0x9894e0) and of `re_initialise` (node data slot 44,
    /// 0x999690) of each spline of the list `list`, which the incremental prepare calls through
    /// `DCM2_g_node::inter_eq_current` (0x277210) and `DCM2_g_node::re_initialise` (0x5e5700). O(n) in the nodes.
    ///
    /// From reading: a spline with no condition list (+344) adds nothing to the base functions of the node data, and
    /// `re_initialise` calls `spline_update_int` only with option 17701 off. The port does the base functions in
    /// `g_inter_eq_current` and `re_initialise`. `g_inter_eq_current` also does `DCM2_ic_node::inter_eq_current` of
    /// each condition.
    ///
    /// Then `re_initialise` gives `DCM2_ic_node::update_internal_geometry` (0x620dd0) to each condition of the list
    /// +344, from the head. That function acts only for the type `COI` (+64 is 0) with a bond at +144 (the constraint
    /// of an internal point, `DCM2_ic_node::make_constraint`, 0x621b70): it writes the vector of the condition (or the
    /// value of its g node) into the internal point. `gdb` measured the 260 calls of the CAD models of the seeds 2, 29,
    /// 58, and 71: each condition has the type `G_COI` and no bond at +144, thus each call returns at its first test.
    ///
    /// # Panics
    ///
    /// For a condition of the type `COI` (`update_internal_geometry` with a bond at +144, no scenario reaches it), and
    /// for option 17701 off (`spline_update_int` in `re_initialise`): task B.3.
    pub(crate) fn check_incremental_splines(&self, list: Id<NodeList<GNode>>) {
        for g in self.g_list_tree(list) {
            let Some(spline) = self.geometry(g).spline.as_deref() else {
                continue;
            };
            assert!(
                spline.conditions.iter().all(|c| c.kind != super::spline_interp::COI),
                "DCM2_ic_node::update_internal_geometry (0x620dd0) of a COI condition in re_initialise (0x999690) of \
                 the incremental prepare (0x6413f0) comes with task B.3"
            );
            assert!(
                self.globals.options.flag(CP_VECTOR_RULES),
                "spline_update_int in re_initialise (0x999690) with the option FV77_CP_VECTORS off comes with task B.3"
            );
        }
    }

    /// `DCM2_g_node_list::splines_and_conics_inter_eq_current()` (0x72c980) of the list `list`:
    /// `DCM2_spline::inter_eq_current` (0x5dd300, the reload of the curve "inter" from the current curve) on each
    /// spline that is its own original, from the head. A conic gets `DCM2_conic::inter_eq_current` (0x306b50): the
    /// reload of its copy "inter" ([`Self::reload_con_2d`]). O(n) in the nodes, plus the control points of the curves.
    ///
    /// `gdb` measured the four incremental prepares of `x2_comsol_spline` with the spline count 1: the walks of the
    /// unknown, the resolved, and the unresolved list, and one `inter_eq_current` of the spline in the resolved list.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::incremental_spline`].
    pub(crate) fn splines_inter_eq_current(&mut self, list: Id<NodeList<GNode>>) {
        for g in self.incremental_splines_of(list, "splines_and_conics_inter_eq_current") {
            if self.geometry(g).kind == GeometryKind::CONIC {
                self.conic_reload_copy(g, super::conic::INTER);
            } else {
                let spline = self.spline_mut(g);
                spline.inter = spline.curve.clone();
            }
        }
    }

    /// The position of a control g node: slot 50 (`value(1)`) of its geometry, the cached point.
    ///
    /// A `DCM2_copy_geometry` (a split copy of a point) reads the point of its original: `point_value` (0x5b73e0) and
    /// `value` (0x5b7520) call slot 50 or slot 169 of the original (+392) with `false`. The caller applies the
    /// transform of the copy. Thus the result is the cache of the root geometry ([`Self::cached_value`]).
    ///
    /// An internal point (a `DCM2_point`, for example the point of a control vector in the copy of
    /// `DCM2_dependee_solver::copy_spline`, 0x354730) has the same reader: `DCM2_point::value(true)` (0x5b7a20) reads
    /// the cached point +392. `update_spline` (0x99c9f0) writes the vector of the curve into it
    /// ([`Self::write_spline_data`]).
    ///
    /// # Panics
    ///
    /// If the cache of the node is not a point (`check_data` gives a point).
    pub(crate) fn control_point_position(&self, cp: Id<GNode>) -> [f64; 2] {
        match self.cached_value(cp) {
            Some(GeometryValue::Point { position }) => [position.x, position.y],
            other => panic!("the control g node of a spline has the cache {other:?}, not a point"),
        }
    }

    /// `DCM2_idimension_system::spline_evaluator(g, t, n, side, out)` (0x98ba80): the point and its first `n`
    /// derivatives of the spline `g` at `t`, as (x, y) pairs. O(n p) in the derivatives and the degree.
    ///
    /// A g node that is not a spline gives `NOT_A_SPLINE`. Else `DCM2_spline::external_parametric_evaluator(t, n,
    /// out, side)` (0x5dc7b0) on the spline of slot 51 of the node data. A negative `n` gives `BAD_DATA` with no
    /// value. Else the result has n + 1 pairs, and the pairs after the degree are zero. The limits clamp `t`, or a
    /// periodic spline maps `t` into its period ([`clamp_or_map_to_period`]). The span comes from `span_index` with
    /// the side of `side`. The C function gives `BAD_DATA` for a null g node or a null output.
    ///
    /// # Panics
    ///
    /// For the stops of [`BsCurve::evaluate`].
    #[must_use]
    pub fn spline_evaluator(&self, g: Id<GNode>, t: f64, n: i32, side: i32) -> (BsStatus, Vec<[f64; 2]>) {
        if self.geometry(g).kind != GeometryKind::SPLINE {
            return (BsStatus::NotASpline, Vec::new());
        }
        let Ok(n) = usize::try_from(n) else {
            return (BsStatus::BadData, Vec::new());
        };
        let spline = self.spline(g);
        let curve = &spline.curve;
        // The extensions (+472, +480) are null for an application spline.
        let value = clamp_or_map_to_period(spline.limits, t, self.globals.resolutions.relative);
        let s = curve.span_index(value, Side::of_discontinuity_side(side));
        let mut pairs = curve.evaluate(s, value, n.min(curve.degree));
        pairs.resize(n + 1, [0.0, 0.0]);
        (BsStatus::Ok, pairs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    const KNOTS: [f64; 7] = [0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0];
    const VECTORS: [[f64; 2]; 4] = [[0.0, 0.0], [1.0, 2.0], [3.0, 2.0], [4.0, 0.0]];

    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        for (i, p) in VECTORS.iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(*p));
        }
        System::new(app, 1.0e-8, 1000.0)
    }

    /// The data of `b3_spline_point`: the mask 0x5c7 and four control vectors.
    fn vectors() -> SplineInput<'static> {
        SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            degree: 2,
            cp_n: 4,
            knots: &KNOTS,
            cp_vectors: &VECTORS,
            ..SplineInput::default()
        }
    }

    #[test]
    fn the_refresh_of_a_spline_of_control_vectors_asks_the_application_for_the_vectors() {
        let mut s = system();
        let g = s.add_spline_g(AppPtr::from_addr(9), &vectors()).node.expect("a spline");
        s.app.take_log();
        // The options 0 of the add do nothing, and a mask of 0 gives no callout.
        s.update_spline_cache(g, true, 0);
        assert!(!s.spline_update_int(g, 0, true));
        assert!(s.app.take_log().is_empty());
        // The refresh of `re_evaluate` gives the options 3. The four control points are null, thus the mask is 0x400.
        s.update_spline_cache(g, true, 3);
        assert_eq!(s.app.take_log(), ["spline_update(9, 0x400)"]);
        assert!(!s.spline_update_int(g, 0x400, true));
        // A spline of control g nodes has no mask bit 0x400, thus its refresh reads the points with no callout.
        let (mut s, g, _) = linked();
        s.app.take_log();
        s.update_spline_cache(g, true, 3);
        let log = s.app.take_log();
        assert!(
            !log.is_empty() && log.iter().all(|line| !line.starts_with("spline_update")),
            "{log:?}"
        );
    }

    #[test]
    fn the_vector_form_calls_no_callback_and_evaluates_the_curve() {
        let mut s = system();
        let added = s.add_spline_g(AppPtr::from_addr(9), &vectors());
        assert_eq!((added.status, added.bad_mask), (BsStatus::Ok, 0));
        assert!(s.app.take_log().is_empty());
        let g = added.node.expect("a spline");
        assert_eq!(s.geometry(g).cached, Some(GeometryValue::Spline));
        let spline = s.spline(g);
        assert_eq!((spline.limits.lo, spline.limits.hi), (0.0, 1.0));
        assert_eq!(spline.control_nodes, [None; 4]);
        let (status, values) = s.spline_evaluator(g, 0.25, 2, 0);
        assert_eq!(status, BsStatus::Ok);
        assert_eq!(values, [[1.0, 1.5], [4.0, 4.0], [0.0, -16.0]]);
        // The derivatives after the degree are zero, a parameter outside the limits goes to the limit, and a negative
        // count gives BAD_DATA.
        let (_, values) = s.spline_evaluator(g, 2.0, 3, 1);
        assert_eq!(values, [[4.0, 0.0], [4.0, -8.0], [0.0, -16.0], [0.0, 0.0]]);
        assert_eq!(s.spline_evaluator(g, 0.5, -1, 0), (BsStatus::BadData, Vec::new()));
    }

    #[test]
    fn the_g_node_form_reads_each_control_point_in_the_sequence_of_the_array() {
        let mut s = system();
        let nodes: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.app.take_log();
        let cp: Vec<_> = [nodes[0], nodes[2], nodes[1], nodes[3]].map(Some).to_vec();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 2,
            cp_n: 4,
            knots: &KNOTS,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let added = s.add_spline_g(AppPtr::from_addr(9), &data);
        assert_eq!(added.status, BsStatus::Ok);
        assert_eq!(
            s.app.take_log(),
            ["point_point(1)", "point_point(3)", "point_point(2)", "point_point(4)"]
        );
        let g = added.node.expect("a spline");
        assert_eq!(s.spline(g).control_nodes, cp);
        assert_eq!(s.spline(g).curve.points[1], [3.0, 2.0, 1.0]);
        assert_eq!(s.spline_evaluator(nodes[0], 0.5, 0, 0).0, BsStatus::NotASpline);
        // A control g node that is not a point is bad data.
        let not_points = [Some(g); 4];
        let data = SplineInput {
            cp_g_nodes: &not_points,
            ..data
        };
        let added = s.add_spline_g(AppPtr::from_addr(10), &data);
        assert_eq!((added.node, added.bad_mask), (None, CP_G_NODES));
    }

    #[test]
    fn bad_data_gives_the_bits_of_the_bad_fields() {
        let mut s = system();
        let check = |s: &mut System<TestApp>, data: SplineInput<'_>| {
            let added = s.add_spline_g(AppPtr::from_addr(9), &data);
            assert_eq!((added.node, added.status), (None, BsStatus::BadData));
            (added.bad_mask, added.status_checked)
        };
        // A null knot vector, the degree 0, and too few control points.
        let data = SplineInput {
            given: CP_VECTORS,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (KNOT_VECTOR, true));
        let data = SplineInput { degree: 0, ..vectors() };
        assert_eq!(check(&mut s, data), (DEGREE, true));
        let data = SplineInput { cp_n: 2, ..vectors() };
        assert_eq!(check(&mut s, data), (CP_N, true));
        // No RIGIDITY, and a scalable spline with no scale direction.
        let data = SplineInput {
            mask: 0x5c6,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (RIGIDITY, true));
        let data = SplineInput {
            rigidity: 2,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (SCALE_DIRECTION, true));
        // The manager writes the status of a negative cp_n with no null test.
        let nodes = [None; 1];
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            cp_n: -1,
            cp_g_nodes: &nodes,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (CP_N, false));
        let data = SplineInput {
            mask: 0x2c7,
            given: CP_G_NODES,
            cp_g_nodes: &nodes,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (INTERP_N, false));
        // A spline with no control point field.
        let data = SplineInput {
            mask: 0x1c7,
            ..vectors()
        };
        assert_eq!(check(&mut s, data), (CP_G_NODES | CP_VECTORS, true));
    }

    #[test]
    fn a_spline_end_gives_its_help_parameter_with_the_limits_of_the_spline() {
        use crate::model::kinds::ConstraintKind;
        let mut s = system();
        let p = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let g = s.add_spline_g(AppPtr::from_addr(9), &vectors()).node.expect("a spline");
        s.app.take_log();
        // The encode gives the bit of the spline end with no callback.
        let code = s.encode_help_points(AppPtr::from_addr(10), ConstraintKind::COINCIDENT, p, g);
        assert_eq!(code, 2);
        assert!(s.app.take_log().is_empty());
        // The refresh asks dimension_parameter, and the limits of the spline map 1.5 to 1.0.
        s.app.help_parameters.borrow_mut().insert((10, 9), 1.5);
        let d = s.new_d_node(s.main, AppPtr::from_addr(10), p, g, ConstraintKind::COINCIDENT);
        assert_eq!(s.d_nodes[d].data.help_points, [false, true]);
        s.app.take_log();
        s.initialise_dimension_ends(VNode::D(d), false);
        assert_eq!(s.app.take_log(), ["dimension_parameter(10, 9)"]);
        let end = s.d_nodes[d].data.parameters[1].expect("a help parameter");
        assert_eq!(end.help.base, 1.0);
    }

    #[test]
    fn the_statuses_and_the_parameterisation_give_their_bits() {
        let mut s = system();
        let mut check = |data: SplineInput<'_>| s.add_spline_g(AppPtr::from_addr(9), &data).bad_mask;
        // A null interp_statuses with no d statuses stops at once, and a missing scale direction adds its bit.
        let data = SplineInput {
            mask: 0x5c7 | INTERP_STATUSES | SCALE_DIRECTION,
            ..vectors()
        };
        assert_eq!(check(data), INTERP_STATUSES | SCALE_DIRECTION);
        // With d statuses, a null interp_statuses only clears the result, and the null d statuses stop.
        let data = SplineInput {
            mask: 0x5c7 | INTERP_STATUSES | INTERP_D_STATUSES,
            ..vectors()
        };
        assert_eq!(check(data), INTERP_STATUSES | INTERP_D_STATUSES);
        let data = SplineInput {
            mask: 0x5c7 | INTERP_STATUSES | INTERP_D_STATUSES,
            given: KNOT_VECTOR | CP_VECTORS | INTERP_D_STATUSES,
            ..vectors()
        };
        assert_eq!(check(data), INTERP_STATUSES);
        // The chord length parameterisation with no interpolation conditions: the original writes 0x14020.
        let data = SplineInput {
            mask: 0x5c7 | PARAMETERISATION,
            parameterisation: 2,
            ..vectors()
        };
        assert_eq!(check(data), 0x1_4020);
        let data = SplineInput {
            mask: 0x5c7 | PARAMETERISATION,
            parameterisation: 5,
            ..vectors()
        };
        assert_eq!(check(data), PARAMETERISATION);
    }

    #[test]
    fn a_weight_that_is_not_one_makes_the_curve_rational() {
        let mut s = system();
        let weights = [1.0, 2.0, 1.0, 1.0];
        let data = SplineInput {
            mask: 0x5c7 | CP_WEIGHTS,
            given: KNOT_VECTOR | CP_VECTORS | CP_WEIGHTS,
            rationality: 1,
            cp_weights: &weights,
            ..vectors()
        };
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        let curve = &s.spline(g).curve;
        assert!(curve.rational);
        assert_eq!(curve.points[1], [2.0, 4.0, 2.0]);
        assert!(!BsCurve::new(1, vec![0.0; 4], vec![[0.0, 0.0, 1.0]; 2]).rational);
    }

    /// The knots and the control vectors of the periodic cubic spline of the hand session of the `feat` seed 4: five
    /// points, the first three again at the end, and the knots −0.6 thru 1.6 in steps of 0.2.
    fn periodic_data() -> (Vec<f64>, Vec<[f64; 2]>) {
        let bits = |b: u64| f64::from_bits(b);
        let knots = [
            0xbfe3_3333_3333_3333,
            0xbfd9_9999_9999_999a,
            0xbfc9_9999_9999_999a,
            0x0,
            0x3fc9_9999_9999_999a,
            0x3fd9_9999_9999_999a,
            0x3fe3_3333_3333_3333,
            0x3fe9_9999_9999_999a,
            0x3ff0_0000_0000_0000,
            0x3ff3_3333_3333_3333,
            0x3ff6_6666_6666_6666,
            0x3ff9_9999_9999_999a,
        ]
        .map(bits)
        .to_vec();
        let five = [
            [0x4068_6e6e_978d_4fdf, 0xc02f_0f5c_28f5_c290],
            [0x4068_4f4b_c6a7_ef9e, 0xc02c_374b_c6a7_ef9e],
            [0x4068_1a2d_0e56_0419, 0xc02d_51eb_851e_b852],
            [0x4068_1c28_f5c2_8f5c, 0xc030_4c49_ba5e_3540],
            [0x4068_4e7e_f9db_22d1, 0xc030_d645_a1ca_c083],
        ]
        .map(|p| p.map(bits));
        let vectors = five.iter().chain(&five[..3]).copied().collect();
        (knots, vectors)
    }

    #[test]
    fn a_periodic_spline_maps_the_parameter_into_its_period() {
        let mut s = system();
        let (knots, vectors) = periodic_data();
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            rigidity: 3,
            periodicity: 1,
            degree: 3,
            cp_n: 8,
            knots: &knots,
            cp_vectors: &vectors,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        let spline = s.spline(g);
        assert!(spline.periodic);
        assert_eq!(
            spline.limits,
            ParametricLimits {
                limited: false,
                hi: 1.0,
                lo: 0.0
            }
        );
        // `gdb` in the original: `DCM2_spline::parametric_evaluator` of the hand session at 0.25 and at a parameter
        // before the start of the period.
        let bits = |t: f64| {
            let p = s.spline_point(g, t);
            [p.x.to_bits(), p.y.to_bits()]
        };
        assert_eq!(bits(0.25), [0x4068_1eac_237f_a89f, 0xc02e_4936_f465_08e0]);
        assert_eq!(
            bits(f64::from_bits(0xbfd2_241a_0091_4fb2)),
            [0x4068_5ecd_9f1e_7495, 0xc030_0c99_e56d_70e6]
        );
        // The evaluator of the application gives the same point, and the end of the period gives the start.
        let (_, pairs) = s.spline_evaluator(g, f64::from_bits(0xbfd2_241a_0091_4fb2), 0, 0);
        assert_eq!(pairs[0][0].to_bits(), 0x4068_5ecd_9f1e_7495);
        assert_eq!(s.spline_point(g, 1.0), s.spline_point(g, 0.0));
    }

    #[test]
    fn the_period_map_and_the_clamp_of_the_parameter() {
        let limited = ParametricLimits {
            limited: true,
            hi: 1.0,
            lo: 0.0,
        };
        assert_eq!(clamp_or_map_to_period(limited, 1.5, 1.0e-10), 1.0);
        assert_eq!(clamp_or_map_to_period(limited, -0.5, 1.0e-10), 0.0);
        let periodic = ParametricLimits {
            limited: false,
            ..limited
        };
        assert_eq!(clamp_or_map_to_period(periodic, 1.25, 1.0e-10), 0.25);
        assert_eq!(clamp_or_map_to_period(periodic, -0.25, 1.0e-10), 0.75);
        assert_eq!(clamp_or_map_to_period(periodic, 1.0, 1.0e-10), 0.0);
    }

    #[test]
    #[should_panic(expected = "the knot vector of the data has 6 values, but the spline needs cp_n + degree + 1 = 9")]
    fn a_periodic_spline_with_the_knots_of_one_period_stops() {
        let mut s = system();
        let (_, vectors) = periodic_data();
        let knots = [0.0, 0.2, 0.4, 0.6, 0.8, 1.0];
        let data = SplineInput {
            mask: 0x5c7,
            given: KNOT_VECTOR | CP_VECTORS,
            rigidity: 3,
            periodicity: 1,
            degree: 3,
            cp_n: 5,
            knots: &knots,
            cp_vectors: &vectors[..5],
            ..SplineInput::default()
        };
        let _ = s.add_spline_g(AppPtr::from_addr(9), &data);
    }

    #[test]
    #[should_panic(expected = "DCM2_bs2_curve::evaluate of a rational curve (0x2c7e30)")]
    fn the_rational_evaluation_stops() {
        let mut s = system();
        let weights = [1.0, 2.0, 1.0, 1.0];
        let data = SplineInput {
            mask: 0x5c7 | CP_WEIGHTS,
            given: KNOT_VECTOR | CP_VECTORS | CP_WEIGHTS,
            rationality: 1,
            cp_weights: &weights,
            ..vectors()
        };
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        let _ = s.spline_evaluator(g, 0.5, 0, 0);
    }

    /// A system with the four points and a spline with the control g nodes 1 thru 4.
    fn linked() -> (System<TestApp>, Id<GNode>, Id<GNode>) {
        let mut s = system();
        let cp: Vec<_> = (1..=4)
            .map(|i| Some(s.add_g(AppPtr::from_addr(i)).expect("a point")))
            .collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 2,
            cp_n: 4,
            knots: &KNOTS,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(9), &data).node.expect("a spline");
        let first = cp[0].expect("a point");
        (s, g, first)
    }

    /// The model of `b3_comsol_spline`: the points 1 thru 4 with 1 and 4 fixed, and a spline with the control g nodes
    /// 1 thru 4. Return the system, the spline, and the four points.
    fn comsol() -> (System<TestApp>, Id<GNode>, Vec<Id<GNode>>) {
        let mut s = system();
        let points: Vec<_> = (1..=4)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        s.fix(points[0]);
        s.fix(points[3]);
        let cp: Vec<_> = points.iter().copied().map(Some).collect();
        let data = SplineInput {
            mask: 0x3c7,
            given: KNOT_VECTOR | CP_G_NODES,
            rigidity: 3,
            degree: 2,
            cp_n: 4,
            knots: &KNOTS,
            cp_g_nodes: &cp,
            ..SplineInput::default()
        };
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        s.app.take_log();
        (s, g, points)
    }

    #[test]
    fn the_links_keep_a_spline_and_its_control_points_in_one_partition() {
        use crate::model::list::nodes_of;
        let (mut s, g, p) = comsol();
        assert_eq!(s.g_nodes[g].app_g_nodes, p);
        assert!(p.iter().all(|&cp| s.g_nodes[cp].app_g_nodes == [g]));
        // A second link of the same pair adds nothing.
        s.add_application_g_node(g, p[0]);
        assert_eq!(s.g_nodes[g].app_g_nodes.len(), 4);
        assert!(s.partition());
        let q = s.partition_of(g);
        assert_ne!(q, s.main);
        // `add_identicals` puts the fixed points first: the order of the refresh in `b3_comsol_spline`.
        let unknown = nodes_of(&s.g_nodes, &s.g_lists, s.partitions[q].unknown);
        assert_eq!(unknown, [p[3], p[0], g, p[2], p[1]]);
    }

    #[test]
    fn the_refresh_of_a_spline_reads_its_control_points_and_moves_the_curve() {
        use crate::system::refresh::ManagerCall;
        let (mut s, g, _) = comsol();
        assert!(s.partition());
        let q = s.partition_of(g);
        s.app.shapes.insert(3, Shape::Point([3.5, 2.0]));
        s.refresh_partition(q, ManagerCall::RE_EVALUATE, 1);
        // The spline reads the free points 2 and 3. The fixed points come first in the list.
        assert_eq!(
            s.app.take_log(),
            ["point_point(4)", "point_point(1)", "point_point(2)", "point_point(3)"]
        );
        assert_eq!(s.spline(g).curve.points[2], [3.5, 2.0, 1.0]);
        let (_, values) = s.spline_evaluator(g, 0.5, 0, 0);
        // At the knot 0.5, the quadratic curve gives (P1 + P2) / 2.
        assert_eq!(values, [[2.25, 2.0]]);
        // The add gives the options 0: no refresh of the control points.
        s.app.shapes.insert(2, Shape::Point([1.0, 3.0]));
        s.update_spline_cache(g, true, 0);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.spline(g).curve.points[1], [1.0, 2.0, 1.0]);
    }

    #[test]
    fn the_box_of_a_spline_holds_five_points_of_the_curve() {
        use crate::system::prepare::Box2;
        let (s, g, _) = comsol();
        // The limits clamp the parameter.
        let point = |t: f64| {
            let p = s.spline_point(g, t);
            [p.x, p.y]
        };
        assert_eq!(point(-1.0), [0.0, 0.0]);
        assert_eq!(point(0.5), [2.0, 2.0]);
        assert_eq!(point(2.0), [4.0, 0.0]);
        // The points at 0.25 and 0.75 have y = 1.75, thus the box is (0, 4) by (0, 2).
        let mut b = Box2::UNSET;
        s.box_spline(g, &mut b);
        assert_eq!([b.xmin, b.xmax, b.ymin, b.ymax], [0.0, 4.0, 0.0, 2.0]);
    }

    #[test]
    fn the_points_of_the_cubic_spline_agree_with_the_measured_box() {
        // The cubic of `b3_comsol_spline`: gdb measured these points in the two boxes of the first `re_evaluate`.
        let knots = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let data = SplineInput {
            degree: 3,
            knots: &knots,
            ..vectors()
        };
        let mut s = system();
        let g = s.add_spline_g(AppPtr::from_addr(5), &data).node.expect("a spline");
        let point = |s: &System<TestApp>, t: f64| {
            let p = s.spline_point(g, t);
            [p.x.to_bits(), p.y.to_bits()]
        };
        let bits = |x: f64, y: f64| [x.to_bits(), y.to_bits()];
        assert_eq!(point(&s, 0.25), bits(0.906_25, 1.125));
        assert_eq!(point(&s, 0.5), bits(2.0, 1.5));
        assert_eq!(point(&s, 0.75), bits(3.093_75, 1.125));
        s.spline_update_control_point(g, 2, [3.5, 2.0]);
        assert_eq!(point(&s, 0.25), bits(0.976_562_5, 1.125));
        assert_eq!(point(&s, 0.5), bits(2.1875, 1.5));
        assert_eq!(point(&s, 0.75), bits(3.304_687_5, 1.125));
    }

    #[test]
    fn a_fixed_or_rigid_spline_has_a_rigid_shape() {
        let (mut s, g, _) = comsol();
        assert!(!s.spline_shape_is_rigid(g));
        s.fix(g);
        assert!(s.spline_shape_is_rigid(g));
        let (mut s, g, _) = comsol();
        s.geometry_mut(g).spline.as_deref_mut().expect("a spline").rigidity = 0;
        assert!(s.spline_shape_is_rigid(g));
        // A spline that is not FLEXIBLE and not RIGID gives false.
        s.geometry_mut(g).spline.as_deref_mut().expect("a spline").rigidity = 1;
        assert!(!s.spline_shape_is_rigid(g));
    }

    #[test]
    fn the_initialise_copies_the_curve_into_previous_and_inter() {
        let (mut s, g, _) = comsol();
        s.spline_update_control_point(g, 1, [9.0, 9.0]);
        assert_ne!(s.spline(g).previous, s.spline(g).curve);
        s.initialise_spline(g);
        let spline = s.spline(g);
        assert_eq!((&spline.previous, &spline.inter), (&spline.curve, &spline.curve));
    }

    #[test]
    fn the_weight_multiplies_the_new_control_point() {
        let (mut s, g, _) = comsol();
        let spline = s.geometry_mut(g).spline.as_deref_mut().expect("a spline");
        spline.curve.points[1][2] = 2.0;
        s.spline_update_control_point(g, 1, [0.5, -1.5]);
        assert_eq!(s.spline(g).curve.points[1], [1.0, -3.0, 2.0]);
    }

    /// With the flag of `move_and_evaluate`, a rigid spline only gets the refresh of its control points, and a spline
    /// that is not rigid gets the same refresh as with no flag.
    #[test]
    fn the_flag_of_move_and_evaluate_skips_the_update_of_a_rigid_spline() {
        let refresh = |flag: bool, rigidity: i32| {
            let (mut s, g, _) = comsol();
            s.spline_mut(g).rigidity = rigidity;
            if flag {
                s.g_nodes[g].flags |= 0x20;
            }
            s.app.take_log();
            s.update_spline_cache(g, true, 3);
            (s.app.take_log(), s.spline(g).curve.clone())
        };
        // The rigidity 3 (`FLEXIBLE`) with no part child is not rigid, and the rigidity 0 (`RIGID`) is rigid.
        assert_eq!(refresh(true, 3), refresh(false, 3));
        let (log, _) = refresh(true, 0);
        assert!(log.iter().all(|line| !line.starts_with("spline_update")), "{log:?}");
    }

    /// `DCM2_spline_g_node_data::on_erase` (0x98cd00) in the origins step of the erase of a control point: the spline
    /// loses its links (`clear_arrays`) and goes first, then the point sends its `erased_node`.
    #[test]
    fn the_erase_of_a_control_point_erases_its_spline() {
        let (mut s, g, first) = linked();
        let others: Vec<_> = (1..4)
            .map(|i| s.control_point(g, i).expect("a control g node"))
            .collect();
        s.app.take_log();
        s.erase_g(first);
        assert_eq!(s.app.take_log(), ["erased_node(0, 9)", "erased_node(0, 1)"]);
        assert!(!s.g_nodes.contains(g) && !s.g_nodes.contains(first));
        assert!(others.iter().all(|&cp| s.g_nodes[cp].app_g_nodes.is_empty()));
    }

    #[test]
    fn the_erase_of_a_spline_removes_its_links_and_keeps_its_control_points() {
        let (mut s, g, p) = comsol();
        s.erase_g(g);
        assert_eq!(s.app.take_log(), ["erased_node(0, 5)"]);
        assert!(!s.g_nodes.contains(g));
        assert!(
            p.iter()
                .all(|&cp| s.g_nodes[cp].app_g_nodes.is_empty() && s.isolated(cp))
        );
        // The points stay in the system, and the next erase of a point has no spline to erase.
        s.erase_g(p[1]);
        assert_eq!(s.app.take_log(), ["erased_node(0, 2)"]);
    }

    /// A spline of control vectors in its partition. Return the system, the spline, and the unknown list.
    fn listed() -> (System<TestApp>, Id<GNode>, Id<NodeList<GNode>>) {
        let mut s = system();
        let g = s.add_spline_g(AppPtr::from_addr(9), &vectors()).node.expect("a spline");
        assert!(s.partition());
        let p = s.partition_of(g);
        let list = s.partitions[p].unknown;
        (s, g, list)
    }

    #[test]
    fn the_inter_curve_copies_the_current_curve() {
        let (mut s, g, list) = listed();
        s.spline_mut(g).curve.knots[3] = 0.75;
        assert_ne!(s.spline(g).inter, s.spline(g).curve);
        s.splines_inter_eq_current(list);
        assert_eq!(s.spline(g).inter, s.spline(g).curve);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_undo_of_a_spline_exchanges_the_curve_and_the_previous_curve() {
        let (mut s, g, list) = listed();
        s.spline_mut(g).previous.points[1] = [5.0, 6.0, 1.0];
        let (curve, previous) = (s.spline(g).curve.clone(), s.spline(g).previous.clone());
        s.splines_undo_control_points(list);
        assert_eq!(s.spline(g).curve, previous);
        assert_eq!(s.spline(g).previous, curve);
    }

    #[test]
    fn the_undo_of_a_flexible_spline_exchanges_its_curves() {
        let (mut s, g, _) = linked();
        assert!(s.partition());
        let p = s.partition_of(g);
        s.spline_mut(g).curve.points[1] = [5.0, 6.0, 1.0];
        s.spline_mut(g).inter.points[2] = [7.0, 8.0, 1.0];
        let (curve, previous, inter) = {
            let spline = s.spline(g);
            (spline.curve.clone(), spline.previous.clone(), spline.inter.clone())
        };
        // The undo to the initial state takes the curve "previous", and the undo to the previous state the curve
        // "inter".
        let list = s.partitions[p].unknown;
        s.globals.apply_state = crate::model::view::ApplyState(1);
        s.invert_transforms(list);
        assert_eq!((&s.spline(g).curve, &s.spline(g).previous), (&previous, &curve));
        s.globals.apply_state = crate::model::view::ApplyState(4);
        s.invert_transforms_last_step(list);
        assert_eq!((&s.spline(g).curve, &s.spline(g).inter), (&inter, &previous));
        // A rigid spline is not a regenerated parametric, thus its curve stays.
        s.spline_mut(g).rigidity = 0;
        s.invert_transforms(list);
        assert_eq!(s.spline(g).curve, inter);
    }

    #[test]
    fn the_undo_of_a_condition_restores_the_data_of_its_add() {
        let mut c = super::super::spline_interp::InterpCondition::new(0, super::super::spline_interp::COI);
        (c.original_parameter, c.original_vector) = (0.25, [1.0, 2.0]);
        (c.parameter, c.vector) = (0.5, [3.0, 4.0]);
        c.restore_data_to_previous();
        assert_eq!((c.parameter, c.vector), (0.25, [1.0, 2.0]));
        // A duration of more than 3 (also a negative duration) keeps the data.
        (c.parameter, c.duration) = (0.5, -1);
        c.restore_data_to_previous();
        assert_eq!(c.parameter, 0.5);
    }
}
