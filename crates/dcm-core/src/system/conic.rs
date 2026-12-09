//! The conics: `DCM_add_conic_g`, `DCM_update_conic`, `DCM_enquire_conic`, `DCM_conic_evaluator`, and
//! `DCM_transform_conic`, with the conic geometry `DCM2_conic` and its node data `DCM2_conic_g_node_data`.
//!
//! A conic of the library is a rational quadratic Bezier curve: three control points and the Bezier rho
//! (`DCM2_cc_curve`, refer to [`crate::model::conic`]). `DCM2_conic` (0x6F8 bytes, constructor 0x306f40) is a
//! `DCM2_parametric` with eight conic caches `DCM2_con_2d` (0xB0 bytes each): "app-con" (+544), "start" (+728), "inter"
//! (+904), "previous" (+1080), "computed" (+1256), "jiggled" (+1432), "jiggled_2" (+1608), and the start shape (+512,
//! from `initialise_start_shape`, 0x305960). The pointer +720 selects the cache that the shape getters read: null for
//! "app-con", or the start shape after `change_shape(false)` (0x3059d0).
//!
//! The node data (0x58 bytes, vtable 0xDA7A88, constructor 0x30b4e0) keeps the mask of the data (+32), the rigidity
//! (+36), the variable g node of the rho (+40), the control g nodes (+48), the scaling centre (+56, +64), the shape
//! changer (+72), and the byte +80 of the update callout. The C function copies the data into the node data and into the
//! "app-con" with `update_conic` (0x30ae40). The library keeps no pointer of the caller after the call.
//!
//! The port keeps the data of a conic in [`Geometry::conic`](super::nodes::Geometry::conic) as a [`ConicGeometry`].
//! The value of the geometry is only the mark
//! [`GeometryValue::Conic`](crate::model::geometry::GeometryValue::Conic).

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;
use dcm_types::enums::ConicStatus;

use super::nodes::{FixedState, GNode, Geometry};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::conic::CcCurve;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, move_to_list};
use crate::model::transform::Transform2d;

/// The bits of `DCM_conic_data_mask` (the enum of the library, `dcu2d_enums.json`).
pub mod bits {
    /// `DCM_CONIC_TYPE`
    pub const TYPE: u32 = 0x1;
    /// `DCM_CONIC_SHAPE`
    pub const SHAPE: u32 = 0x2;
    /// `DCM_CONIC_RIGIDITY`
    pub const RIGIDITY: u32 = 0x4;
    /// `DCM_CONIC_BEZIER_RHO`
    pub const BEZIER_RHO: u32 = 0x8;
    /// `DCM_CONIC_CP_N`
    pub const CP_N: u32 = 0x10;
    /// `DCM_CONIC_CP_G_NODES`
    pub const CP_G_NODES: u32 = 0x20;
    /// `DCM_CONIC_CP_VECTORS`
    pub const CP_VECTORS: u32 = 0x40;
    /// `DCM_CONIC_AXIS_DIRECTION`
    pub const AXIS_DIRECTION: u32 = 0x80;
    /// `DCM_CONIC_ECCENTRICITY`
    pub const ECCENTRICITY: u32 = 0x100;
    /// `DCM_CONIC_NEAR_VERTEX`
    pub const NEAR_VERTEX: u32 = 0x200;
    /// `DCM_CONIC_NEAR_FOCUS`
    pub const NEAR_FOCUS: u32 = 0x400;
}

use bits::*;

/// `DCM_CONIC_TYPE_FIXED_SHAPE_BEZIER`: the application gives the shape, and the rho is fixed by the shape.
pub(super) const FIXED_SHAPE_BEZIER: i32 = 1;
/// `DCM_CONIC_TYPE_FIXED_RHO_BEZIER`
pub(super) const FIXED_RHO_BEZIER: i32 = 2;
/// `DCM_CONIC_SHAPE_PARABOLA`
pub(super) const PARABOLA: i32 = 1;
/// `DCM_CONIC_SHAPE_HYPERBOLA`
const HYPERBOLA: i32 = 2;
/// `DCM_CONIC_SHAPE_ELLIPSE`
const ELLIPSE: i32 = 0;
/// `DCM_CONIC_RIGIDITY_RIGID`
pub(super) const RIGID: i32 = 0;
/// `DCM_CONIC_RIGIDITY_SCALABLE`
pub(super) const SCALABLE: i32 = 1;
/// The option 17701 (`FV77_CP_VECTORS`, 1 by default): the rules of the control vectors of the version 77.
const CP_VECTOR_RULES: i32 = 17701;
/// The option 10000 (caching).
const CACHEING: i32 = 10000;

/// The reason of a conic update callout: `DCM2_conic_update_reason` (the enum has no member names in the library).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ConicUpdateReason {
    /// 0: the refresh of a conic that is not rigid
    Refresh = 0,
    /// 1: a shape change (`allowed_mask` 0x30e4b0 gives the rho and the control vectors)
    ShapeChange = 1,
    /// 2: the cache refresh of `update_cache` (0x30f160)
    Cache = 2,
}

/// The data of a `DCM_conic_data` for the add and the update of a conic. The slices live only during the call.
#[derive(Clone, Copy, Debug, Default)]
pub struct ConicInput<'a> {
    /// The `DCM_conic_data_mask` of the given fields (offset 0)
    pub mask: u32,
    /// The `DCM_conic_type` (offset 8)
    pub kind: i32,
    /// The `DCM_conic_shape` (offset 12)
    pub shape: i32,
    /// The `DCM_conic_rigidity` (offset 16)
    pub rigidity: i32,
    /// The Bezier rho (offset 24)
    pub rho: f64,
    /// The number of control points (offset 32)
    pub cp_n: i32,
    /// The control g nodes (offset 40): `None` for a null array, else one entry for each control point (`None` for a
    /// null g node)
    pub cp_g_nodes: Option<&'a [Option<Id<GNode>>]>,
    /// The control vectors (offset 48): `None` for a null array, else one (x, y) for each control point
    pub cp_vectors: Option<&'a [[f64; 2]]>,
}

/// The result of [`System::add_conic_g`]: the outputs of `DCM_add_conic_g`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ConicAdd {
    /// The new g node, or `None`
    pub node: Option<Id<GNode>>,
    /// The `DCM_conic_status` that the library writes into a status pointer that is not null
    pub status: ConicStatus,
    /// The second mask of the data (offset 4) after the call: the manager writes 0, then the bits of the bad fields
    pub bad_mask: u32,
}

/// The result of [`System::update_conic`]: the outputs of `DCM_update_conic`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ConicChange {
    /// The `DCM_conic_status` result
    pub status: ConicStatus,
    /// The second mask of the data (offset 4) after the call, or `None` if the library does not write it (no data)
    pub bad_mask: Option<u32>,
}

/// The outputs of [`System::enquire_conic`]: the fields of a `DCM_conic_data` that the library writes.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct ConicEnquiry {
    /// The `DCM_conic_status` result
    pub status: i32,
    /// The second mask (offset 4): the bits of the fields that the library cannot give
    pub bad_mask: u32,
    /// The type (offset 8), if the mask asks for it
    pub kind: Option<i32>,
    /// The shape (offset 12)
    pub shape: Option<i32>,
    /// The rigidity (offset 16)
    pub rigidity: Option<i32>,
    /// The Bezier rho (offset 24)
    pub rho: Option<f64>,
    /// The number of control points (offset 32)
    pub cp_n: Option<i32>,
    /// The control g nodes (offset 40): the original of each control g node that is not a system node, else `None`
    pub cp_g_nodes: Option<Vec<Option<Id<GNode>>>>,
    /// The control vectors (offset 48)
    pub cp_vectors: Option<Vec<[f64; 2]>>,
    /// The axis direction (offset 56)
    pub axis_direction: Option<[f64; 2]>,
    /// The eccentricity (offset 72)
    pub eccentricity: Option<f64>,
    /// The near vertex (offset 80)
    pub near_vertex: Option<[f64; 2]>,
    /// The near focus (offset 96)
    pub near_focus: Option<[f64; 2]>,
}

/// One conic cache: `DCM2_con_2d` (0xB0 bytes, constructor 0x2febf0).
#[derive(Clone, PartialEq, Debug)]
pub struct Con2d {
    /// The curve (+16)
    pub curve: CcCurve,
    /// The `DCM_conic_type` (+72): 0 from the constructor
    pub kind: i32,
    /// The `DCM_conic_shape` (+76): 1 from the constructor
    pub shape: i32,
    /// The axis direction (+80)
    pub axis_direction: Vec2,
    /// The eccentricity (+96): 1.0 from the constructor
    pub eccentricity: f64,
    /// The near vertex (+104)
    pub near_vertex: Vec2,
    /// The near focus (+120)
    pub near_focus: Vec2,
    /// The mask of the valid information (+136): 0x80 for the axis direction, and the bits of `conic_information`
    pub valid: u32,
    /// The point of the `DCM2_vec_2d` at +144 (+160): the constructor `DCM2_con_2d(conic, name)` (0x2fecf0) writes slot
    /// 169 (`value(true)`) of the conic
    pub value: Vec2,
}

impl Con2d {
    /// `DCM2_con_2d(mg, name)` (0x2febf0): an empty cache with the accuracies of the manager globals (`set_accuracies`
    /// with +104, +88, and +96: the relative, the linear, and the angular resolution).
    #[must_use]
    pub fn new(relative: f64, linear: f64, angular: f64) -> Self {
        let mut curve = CcCurve::new();
        curve.set_accuracies(relative, linear, angular);
        Self {
            curve,
            kind: 0,
            shape: 1,
            axis_direction: Vec2::ZERO,
            eccentricity: 1.0,
            near_vertex: Vec2::ZERO,
            near_focus: Vec2::ZERO,
            valid: 0,
            value: Vec2::ZERO,
        }
    }

    /// `DCM2_con_2d::set_type` (0x2fef10): the type, and the byte "bezier" of the curve for the types 0 thru 2.
    pub fn set_type(&mut self, kind: i32) {
        self.kind = kind;
        // `setbe` of an unsigned compare: a negative type is not a Bezier type.
        self.curve.bezier = (kind as u32) <= FIXED_RHO_BEZIER as u32;
    }

    /// `DCM2_con_2d::set_rho(mg, rho)` (0x2ffb50): the rho of the curve, then the shape for a type other than
    /// `FIXED_SHAPE_BEZIER`. A rho more than 0.5 + E is a hyperbola, a rho less than 0.5 − E or a circular curve an
    /// ellipse, else a parabola (E is the relative resolution). The first compare is `jbe`, thus a NaN rho keeps the
    /// other two tests.
    pub fn set_rho(&mut self, rho: f64, relative: f64) {
        self.curve.set_bezier_rho(rho);
        if self.kind == FIXED_SHAPE_BEZIER {
            return;
        }
        let rho = self.curve.rho;
        self.shape = if !jbe(rho, relative + 0.5) {
            HYPERBOLA
        } else if (0.5 - relative) > rho || self.curve.circular {
            ELLIPSE
        } else {
            PARABOLA
        };
    }

    /// `DCM2_con_2d::update_other_caches` (0x2ff9e0): the axis direction and the information of the curve.
    ///
    /// The valid mask becomes 0. If `DCM2_cc_curve::direction` gives a direction, the mask gets 0x80 and the
    /// direction, and `conic_information` adds its bits and writes the near vertex, the near focus, and the
    /// eccentricity.
    pub fn update_other_caches(&mut self) {
        self.valid = 0;
        let (found, direction) = self.curve.direction();
        if found {
            self.valid = 0x80;
            self.axis_direction = direction;
            let (bits, vertex, focus, eccentricity) =
                self.curve
                    .conic_information(direction, self.near_vertex, self.near_focus, self.eccentricity);
            self.near_vertex = vertex;
            self.near_focus = focus;
            self.eccentricity = eccentricity;
            self.valid |= bits;
        }
    }

    /// `DCM2_con_2d::operator=` (0x2ffa60): the curve (`DCM2_cc_curve::operator=`), the axis direction, the near vertex,
    /// the near focus, and the valid mask of `other`. The type, the shape, the eccentricity, and the point +160 do not
    /// change. O(n) in the control points.
    pub fn assign_from(&mut self, other: &Self) {
        self.curve = other.curve.clone();
        self.axis_direction = other.axis_direction;
        self.near_vertex = other.near_vertex;
        self.near_focus = other.near_focus;
        self.valid = other.valid;
    }

    /// `DCM2_con_2d::apply(T)` (0x2fdf70): move the cache with the transform `t`.
    ///
    /// The curve gets the matrix of `DCM2_transform_2d::output` and the scale λ1 (`DCM2_cc_curve::transform` and
    /// `scale`). The point +160 gets `apply`. The axis direction turns with the packed instructions of the original:
    /// (s·y + c·x, c·y + (−s)·x). The near vertex (bit 0x200) and the near focus (bit 0x400) get `apply`.
    pub fn apply(&mut self, t: &Transform2d) {
        // The tolerances of `output` act only on its flags, which this function does not read.
        let (m, _, _, _, l1, _) = t.output(0.0, 0.0);
        self.curve.transform(&d3u::geom::Transform2(m));
        self.curve.scale(l1);
        self.value = t.apply(self.value);
        let d = self.axis_direction;
        self.axis_direction = Vec2::new((t.s * d.y) + (t.c * d.x), (t.c * d.y) + ((-t.s) * d.x));
        if self.valid & 0x200 != 0 {
            self.near_vertex = t.apply(self.near_vertex);
        }
        if self.valid & 0x400 != 0 {
            self.near_focus = t.apply(self.near_focus);
        }
    }
}

/// The data of a conic geometry: the parts of `DCM2_conic` (0x306f40) and of its `DCM2_conic_g_node_data` (0x30b4e0)
/// that the port reads.
#[derive(Clone, PartialEq, Debug)]
pub struct ConicGeometry {
    /// The limits of the rho (+528, +536): the angular resolution and 1 minus it, or the limits of a fixed shape
    /// (`set_bezier_rho_limits`, 0x3067c0 and 0x3067f0)
    pub rho_limits: (f64, f64),
    /// The cache "app-con" (+544): the conic of the application
    pub app: Con2d,
    /// The start shape (+512), from `initialise_start_shape` (0x305960)
    pub start_shape: Option<Box<Con2d>>,
    /// `true` if the pointer +720 selects the start shape (`change_shape(false)`, 0x3059d0)
    pub use_start_shape: bool,
    /// The caches "start" (+728), "inter" (+904), "previous" (+1080), "computed" (+1256), "jiggled" (+1432), and
    /// "jiggled_2" (+1608), in this sequence
    pub copies: [Con2d; 6],
    /// The mask of the data (node data +32): the constructor writes the mask, and `update_conic` changes the bits
    /// 0x8, 0x20, and 0x40
    pub mask: u32,
    /// The `DCM_conic_rigidity` (node data +36, 0 from the constructor)
    pub rigidity: i32,
    /// The variable g node of the rho (node data +40), else `None`
    pub rho_variable: Option<Id<GNode>>,
    /// The control g nodes (node data +48): one entry for each control point, `None` for a control vector. Empty
    /// before the first copy of the control points.
    pub control_nodes: Vec<Option<Id<GNode>>>,
    /// The scaling centre (node data +56) of a scalable conic
    pub scaling_centre: Option<Id<GNode>>,
    /// The code of the scaling centre (node data +64): 1 from the constructor
    pub scaling_code: i32,
    /// The byte +80: 1 during the callout of `conic_update` (0x30e6d0). `update_conic` clears it, thus the callout
    /// knows that the application answered.
    pub in_update: bool,
}

/// The index of the copy "computed" in [`ConicGeometry::copies`].
pub const COMPUTED: usize = 3;
/// The index of the copy "previous" in [`ConicGeometry::copies`].
pub const PREVIOUS: usize = 2;
/// The index of the copy "inter" in [`ConicGeometry::copies`].
pub const INTER: usize = 1;

impl ConicGeometry {
    /// The conic of the constructors `DCM2_conic(ap, g2, mg)` (0x306f40) and `DCM2_conic_g_node_data(g, data,
    /// status)` (0x30b4e0) before `update_conic`. The limits of the rho are the angular resolution and 1 minus it.
    #[must_use]
    pub fn new(mask: u32, relative: f64, linear: f64, angular: f64) -> Self {
        let cache = Con2d::new(relative, linear, angular);
        Self {
            rho_limits: (angular, 1.0 - angular),
            app: cache.clone(),
            start_shape: None,
            use_start_shape: false,
            copies: std::array::from_fn(|_| cache.clone()),
            mask,
            rigidity: 0,
            rho_variable: None,
            control_nodes: Vec::new(),
            scaling_centre: None,
            scaling_code: 1,
            in_update: false,
        }
    }

    /// The cache that the shape getters read: the pointer +720, or "app-con" if it is null.
    #[must_use]
    pub fn active(&self) -> &Con2d {
        match (&self.start_shape, self.use_start_shape) {
            (Some(shape), true) => shape,
            _ => &self.app,
        }
    }

    /// The cache of [`Self::active`] for a change.
    pub fn active_mut(&mut self) -> &mut Con2d {
        match (&mut self.start_shape, self.use_start_shape) {
            (Some(shape), true) => shape,
            _ => &mut self.app,
        }
    }

    /// `DCM2_conic::conic_type` (slot 151, 0x2ffe40): the type of "app-con" (+616).
    #[must_use]
    pub const fn kind(&self) -> i32 {
        self.app.kind
    }

    /// `DCM2_conic::conic_shape` (slot 153, 0x2ffe50): the shape of "app-con" (+620).
    #[must_use]
    pub const fn shape(&self) -> i32 {
        self.app.shape
    }

    /// `DCM2_conic::bezier_rho` (slot 156, 0x2ffe70): the rho of the active cache.
    #[must_use]
    pub fn rho(&self) -> f64 {
        self.active().curve.rho
    }

    /// `DCM2_conic::conic_n_points` (slot 158, 0x305680): the number of control points of the active cache.
    #[must_use]
    pub fn n_points(&self) -> usize {
        self.active().curve.points.len()
    }

    /// `DCM2_conic::set_bezier_rho_limits()` (0x3067c0): the angular resolution and 1 minus it.
    fn set_rho_limits(&mut self, angular: f64) {
        self.rho_limits = (angular, 1.0 - angular);
    }

    /// `DCM2_conic::set_bezier_rho_limits(shape, a)` (0x3067f0) with `a` the angular resolution: (0.5, 0.5) for a
    /// parabola, (0.5 + a, 1 − a) for a hyperbola, and (a, 0.5 − a) for an ellipse. Other shapes keep the limits.
    fn set_shape_rho_limits(&mut self, shape: i32, angular: f64) {
        match shape {
            PARABOLA => self.rho_limits = (0.5, 0.5),
            HYPERBOLA => self.rho_limits = (angular + 0.5, 1.0 - angular),
            ELLIPSE => self.rho_limits = (angular, 0.5 - angular),
            _ => {}
        }
    }

    /// `DCM2_conic::set_bezier_rho(rho)` (slot 155, 0x3056e0): clamp the rho to the limits and give it to the active
    /// cache (`DCM2_con_2d::set_rho`). The disassembly: `comisd rho, hi` with `ja` gives hi, else `maxsd(lo, rho)`.
    pub fn set_bezier_rho(&mut self, rho: f64, relative: f64) {
        let (lo, hi) = self.rho_limits;
        let value = if rho > hi {
            hi
        } else if lo > rho {
            lo
        } else {
            rho
        };
        self.active_mut().set_rho(value, relative);
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::add_conic_g(ap, data, status)` (0x68df80): add a conic. O(n) in the control points.
    ///
    /// The manager writes 0 into the second mask, and then checks the data in this sequence:
    ///
    /// 1. The mask must have `TYPE`, `RIGIDITY`, and `CP_N`: else the bits 0x15 and `MISSING_DATA`.
    /// 2. A `FIXED_SHAPE_BEZIER` needs `SHAPE` (else 0x2), and an ellipse or a hyperbola of that type needs
    ///    `BEZIER_RHO`. The types 0 and 2 need `BEZIER_RHO` (else 0x8). These give `MISSING_DATA`.
    /// 3. `cp_n` must be 3: else 0x10 and `BAD_DATA`.
    /// 4. One of `CP_G_NODES` and `CP_VECTORS`: else 0x60 and `MISSING_DATA`. The two give 0x60 and
    ///    `INCOMPATIBLE_DATA`.
    /// 5. The control g nodes must be in the array (else 0x20 and `BAD_DATA`), each must be a point (the type 0), and no
    ///    node can be two times in the array. The partition is the merge of the partitions of the three nodes.
    /// 6. The control vectors must be in the array: else 0x40 and `BAD_DATA`. The partition is the main partition.
    ///
    /// Then the partition add (`add_conic_to_partition`), and the manager deletes the two checkers. The base
    /// `new_g_node` (slot 29) does nothing.
    ///
    /// # Panics
    ///
    /// For the stops of `add_conic_to_partition` (a scalable conic).
    pub fn add_conic_g(&mut self, ap: AppPtr, data: &ConicInput<'_>) -> ConicAdd {
        let bad = |bad_mask, status| ConicAdd {
            node: None,
            status,
            bad_mask,
        };
        let mask = data.mask;
        if mask & 0x15 != 0x15 {
            return bad(0x15, ConicStatus::MissingData);
        }
        let check_rho = if data.kind == FIXED_SHAPE_BEZIER {
            if mask & SHAPE == 0 {
                return bad(SHAPE, ConicStatus::MissingData);
            }
            data.shape & !2 == 0
        } else {
            data.kind & !2 == 0
        };
        if check_rho && mask & BEZIER_RHO == 0 {
            return bad(BEZIER_RHO, ConicStatus::MissingData);
        }
        if data.cp_n != 3 {
            return bad(CP_N, ConicStatus::BadData);
        }
        let (nodes, vectors) = (mask & CP_G_NODES != 0, mask & CP_VECTORS != 0);
        if !nodes && !vectors {
            return bad(CP_G_NODES | CP_VECTORS, ConicStatus::MissingData);
        }
        if nodes && vectors {
            return bad(CP_G_NODES | CP_VECTORS, ConicStatus::IncompatibleData);
        }
        let p = if nodes {
            let Some(cp) = data.cp_g_nodes else {
                return bad(CP_G_NODES, ConicStatus::BadData);
            };
            let mut points = Vec::with_capacity(cp.len());
            for (i, &node) in cp.iter().enumerate().take(3) {
                let Some(g) = node else {
                    return bad(CP_G_NODES, ConicStatus::BadData);
                };
                if self.geometry(g).kind != GeometryKind::POINT || cp[i + 1..3].contains(&Some(g)) {
                    return bad(CP_G_NODES, ConicStatus::BadData);
                }
                points.push(g);
            }
            let mut target = self.partition_of(points[0]);
            for &g in &points[1..] {
                let q = self.partition_of(g);
                target = self.merge(target, q);
            }
            target
        } else {
            if data.cp_vectors.is_none() {
                return bad(CP_VECTORS, ConicStatus::BadData);
            }
            self.main
        };
        let added = self.add_conic_to_partition(p, ap, data);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        added
    }

    /// `DCM2_idimension_system::add_conic_g(ap, data, status)` (0x30bb70): the part of [`Self::add_conic_g`] in the
    /// partition `p`. O(n) in the control points.
    ///
    /// The partition makes a g node of the type 6 (`DCM2_g_node`, 0x210 bytes, with a `DCM2_conic`) in the list of the
    /// unknown nodes, and its node data with the mask of the data. `update_conic` copies the data
    /// ([`Self::update_conic_data`]); its status is always `OK`. Then slot 45 (`update_cache(1, 1, 1, 0)`, no callback
    /// for a conic: the node data refresh needs the option bit 1), slot 47 (`update_scaling_centre_cache`), and
    /// `reset(0, 0, 1, 0)`.
    ///
    /// # Panics
    ///
    /// For a scalable conic: slot 47 (0x3085c0) asks the application for the scaling centre (task C.1et).
    fn add_conic_to_partition(&mut self, p: Id<Partition>, ap: AppPtr, data: &ConicInput<'_>) -> ConicAdd {
        let caching = self.globals.options.flag(CACHEING);
        let bonds = self.bond_lists.insert(NodeList::new());
        let r = self.globals.resolutions;
        let mut geometry = Geometry::new(GeometryKind::CONIC, ap, caching);
        geometry.conic = Some(Box::new(ConicGeometry::new(data.mask, r.relative, r.linear, r.angular)));
        let node = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, node, Some(unknown), None);
        self.set_creation_number(node);
        let status = self.update_conic_data(node, Some(data));
        self.update_g_cache(node, true, 0);
        assert!(
            self.conic(node).rigidity != SCALABLE,
            "update_scaling_centre_cache (0x3085c0) of a scalable conic asks for the scaling centre: task C.1et"
        );
        self.reset(p, true);
        ConicAdd {
            node: Some(node),
            status,
            bad_mask: 0,
        }
    }

    /// Return the conic data of the g node `g`.
    ///
    /// # Panics
    ///
    /// If `g` is not a conic.
    #[must_use]
    pub fn conic(&self, g: Id<GNode>) -> &ConicGeometry {
        self.geometry(g)
            .conic
            .as_deref()
            .expect("the g node is a conic (type 6)")
    }

    /// The conic data of the g node `g` for a change.
    ///
    /// # Panics
    ///
    /// If `g` is not a conic.
    pub(crate) fn conic_mut(&mut self, g: Id<GNode>) -> &mut ConicGeometry {
        self.geometry_mut(g)
            .conic
            .as_deref_mut()
            .expect("the g node is a conic (type 6)")
    }

    /// `DCM2_conic_g_node_data::update_conic(data)` (0x30ae40): copy the data into the conic `g`. The result is always
    /// `OK`. O(n) in the control points.
    ///
    /// 1. The byte +80 clears. The type, the shape, the rigidity, and the rho of the data replace the present values
    ///    for each bit of the mask.
    /// 2. The type goes into "app-con" (`set_type`). A type other than `FIXED_SHAPE_BEZIER` gets the limits of the
    ///    angular resolution, and the mask of the node data gets `BEZIER_RHO`. A fixed shape gets the shape and its
    ///    limits; a parabola clears `BEZIER_RHO`, an ellipse or a hyperbola sets it.
    /// 3. With `CP_G_NODES` or `CP_VECTORS`: the mask of the node data loses the two bits, and each old control g node
    ///    loses its two application links (slot 155). The active cache gets the number of the data. With
    ///    `CP_G_NODES`, each g node gets the two application links (slot 154), slot 45 (`update_cache(0, 1, 1, 0)`),
    ///    and its position (slot 50, `point_value(true)`). Else each point is a control vector.
    ///    Without the two bits, each control g node that is not a system node gets slot 45 and its position into the
    ///    curve.
    /// 4. Slot 155 (`set_bezier_rho`), the value of the rho variable (node data +40), slot 161
    ///    (`update_conic_geometry`), and with new control points `initialise_caches` (0x3068d0).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::control_point_position`].
    pub(crate) fn update_conic_data(&mut self, g: Id<GNode>, data: Option<&ConicInput<'_>>) -> ConicStatus {
        let r = self.globals.resolutions;
        let conic = self.conic_mut(g);
        conic.in_update = false;
        let mask = data.map_or(0, |d| d.mask);
        let (mut kind, mut shape, mut rigidity, mut rho) = (conic.kind(), conic.shape(), conic.rigidity, conic.rho());
        if let Some(d) = data {
            if mask & TYPE != 0 {
                kind = d.kind;
            }
            if mask & SHAPE != 0 {
                shape = d.shape;
            }
            if mask & RIGIDITY != 0 {
                rigidity = d.rigidity;
            }
            if mask & BEZIER_RHO != 0 {
                rho = d.rho;
            }
        }
        conic.app.set_type(kind);
        if kind == FIXED_SHAPE_BEZIER {
            conic.app.shape = shape;
            conic.set_shape_rho_limits(shape, r.angular);
            if shape == PARABOLA {
                conic.mask &= !BEZIER_RHO;
            } else if shape & !2 == 0 {
                conic.mask |= BEZIER_RHO;
            }
        } else {
            conic.set_rho_limits(r.angular);
            conic.mask |= BEZIER_RHO;
        }
        conic.rigidity = rigidity;
        let new_points = mask & (CP_G_NODES | CP_VECTORS) != 0;
        if let (true, Some(d)) = (new_points, data) {
            self.copy_conic_control_points(g, d);
        } else {
            let nodes = self.conic(g).control_nodes.clone();
            for (i, cp) in nodes.into_iter().enumerate() {
                let Some(cp) = cp else { continue };
                if self.system_node(cp) {
                    continue;
                }
                self.update_g_cache(cp, true, 0);
                let [x, y] = self.control_point_position(cp);
                self.conic_mut(g)
                    .active_mut()
                    .curve
                    .set_control_point(i, Vec2::new(x, y));
            }
        }
        self.conic_mut(g).set_bezier_rho(rho, r.relative);
        if let Some(v) = self.conic(g).rho_variable {
            // `DCM2_variable::initialise_value(&rho)`: the start value of the scalar freedom.
            let value = self.conic(g).rho();
            if let Some(rho) = self.g_nodes[v].rho_variable.as_deref_mut() {
                rho.start = value;
            }
        }
        self.update_conic_geometry(g);
        if new_points {
            self.initialise_conic_caches(g);
        }
        ConicStatus::Ok
    }

    /// Step 3 of [`Self::update_conic_data`] with `CP_G_NODES` or `CP_VECTORS` in the mask of `data`. O(n) in the
    /// control points.
    ///
    /// # Panics
    ///
    /// If the data has fewer entries than `cp_n` (the original reads after its arrays), and for the stops of
    /// [`Self::control_point_position`].
    fn copy_conic_control_points(&mut self, g: Id<GNode>, data: &ConicInput<'_>) {
        let conic = self.conic_mut(g);
        conic.mask &= !(CP_G_NODES | CP_VECTORS);
        let old = std::mem::take(&mut conic.control_nodes);
        for cp in old.into_iter().flatten() {
            self.remove_application_g_node(g, cp);
            self.remove_application_g_node(cp, g);
        }
        let n = usize::try_from(data.cp_n).unwrap_or(0);
        self.conic_mut(g).active_mut().curve.set_n_control_points(n);
        let mut positions = vec![Vec2::ZERO; n];
        let mut nodes = vec![None; n];
        if data.mask & CP_G_NODES != 0 {
            self.conic_mut(g).mask |= CP_G_NODES;
            let cp_nodes = data
                .cp_g_nodes
                .expect("the manager checks the array of the control g nodes");
            for i in 0..n {
                let cp = cp_nodes[i].expect("the manager checks each control g node");
                nodes[i] = Some(cp);
                self.add_application_g_node(g, cp);
                self.add_application_g_node(cp, g);
                self.update_g_cache(cp, true, 0);
                let [x, y] = self.control_point_position(cp);
                positions[i] = Vec2::new(x, y);
            }
        } else {
            self.conic_mut(g).mask |= CP_VECTORS;
            let vectors = data
                .cp_vectors
                .expect("the manager checks the array of the control vectors");
            for (position, &[x, y]) in positions.iter_mut().zip(vectors) {
                *position = Vec2::new(x, y);
            }
        }
        let conic = self.conic_mut(g);
        conic.control_nodes = nodes;
        conic.active_mut().curve.update_control_point_positions(&positions);
    }

    /// `DCM2_conic::update_conic_geometry` (slot 161, 0x305b70): slot 188 (`update_parametric_accuracy`), slot 200
    /// (`update_bounds`), and slot 112 (`update_extensions_parameters`) of `DCM2_parametric`, then
    /// `DCM2_con_2d::update_other_caches` of "app-con" ([`Con2d::update_other_caches`]).
    ///
    /// The port keeps no parameter accuracy, no bounds, and no extensions of a conic: they have no callback, and the
    /// task that reads them adds them.
    pub(crate) fn update_conic_geometry(&mut self, g: Id<GNode>) {
        self.conic_mut(g).app.update_other_caches();
    }

    /// `DCM2_conic::initialise_caches` (0x3068d0): `DCM2_con_2d::reload(conic)` (0x2ff300) of the six copies "start",
    /// "inter", "previous", "computed", "jiggled", and "jiggled_2". O(n) in the control points.
    pub(crate) fn initialise_conic_caches(&mut self, g: Id<GNode>) {
        for i in 0..6 {
            self.conic_reload_copy(g, i);
        }
    }

    /// `DCM2_con_2d::reload(conic)` (0x2ff300) of the copy `i` of [`ConicGeometry::copies`] of the conic `g`, refer to
    /// [`Self::reload_con_2d`]. `DCM2_conic::inter_eq_current` (0x306b50) and `previous_eq_current` (0x306b40) are this
    /// function for "inter" and "previous". O(n) in the control points.
    pub(crate) fn conic_reload_copy(&mut self, g: Id<GNode>, i: usize) {
        let mut copy = self.conic(g).copies[i].clone();
        self.reload_con_2d(g, &mut copy);
        self.conic_mut(g).copies[i] = copy;
    }

    /// `DCM2_conic::undo` (0x307310) with `other` = [`PREVIOUS`], and `DCM2_conic::undo_last_step` (0x307370) with
    /// `other` = [`INTER`], of the conic `g`: a copy T of the cache `other` (the copy constructor 0x2fee20), then
    /// `other` = "app-con" and "app-con" = T with `DCM2_con_2d::operator=` ([`Con2d::assign_from`]). Thus the two
    /// caches exchange the fields of `operator=`. O(n) in the control points.
    pub(crate) fn conic_undo(&mut self, g: Id<GNode>, other: usize) {
        let conic = self.conic_mut(g);
        let saved = conic.copies[other].clone();
        conic.copies[other].assign_from(&conic.app);
        conic.app.assign_from(&saved);
    }

    /// `DCM2_conic::swap_previous_inter` (0x3072b0) of the conic `g`: a copy T of "previous", then "previous" =
    /// "inter" and "inter" = T with `DCM2_con_2d::operator=` ([`Con2d::assign_from`]). O(n) in the control points.
    pub(crate) fn conic_swap_previous_inter(&mut self, g: Id<GNode>) {
        let conic = self.conic_mut(g);
        let saved = conic.copies[PREVIOUS].clone();
        let inter = conic.copies[INTER].clone();
        conic.copies[PREVIOUS].assign_from(&inter);
        conic.copies[INTER].assign_from(&saved);
    }

    /// `DCM2_conic_g_node_data::initialise()` (slot 45 of the node data, 0x30e840) in `DCM2_g_node::initialise` of the
    /// conic `g`. O(n) in the control points.
    ///
    /// 1. If option 17701 (`FV77_CP_VECTORS`) is off, the callout `conic_update(0, false)` ([`Self::conic_update_callout`]).
    /// 2. A conic that is its own original (slot 62) reloads its copies "previous" (`previous_eq_current`, 0x306b40)
    ///    and "inter" (`inter_eq_current`, 0x306b50) with [`Self::reload_con_2d`], in this sequence.
    /// 3. The base `DCM2_g_node_data::initialise` (0x5de470) writes the node data +16 and +24, which the port does not
    ///    keep.
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::conic_update_callout`].
    pub(crate) fn initialise_conic(&mut self, g: Id<GNode>) {
        if !self.globals.options.flag(CP_VECTOR_RULES) {
            let _ = self.conic_update_callout(g, ConicUpdateReason::Refresh, false);
        }
        if self.split_original(g) != g {
            return;
        }
        self.conic_reload_copy(g, PREVIOUS);
        self.conic_reload_copy(g, INTER);
    }

    /// `DCM2_conic::store_computed` (0x306b80): the reload ([`Self::reload_con_2d`]) of the "computed" copy of the
    /// apply state: "jiggled" (+1432) for the states 2, 5, 6, 12, and 13 (the table `CSWTCH.63` at 0xb8a060, read with
    /// `gdb`), "jiggled_2" (+1608) for the states 7, 8, and 9, else "computed" (+1256). O(n) in the control points.
    pub(crate) fn conic_store_computed(&mut self, g: Id<GNode>) {
        let i = COMPUTED + super::spline_regenerate::computed_index(self.globals.apply_state);
        self.conic_reload_copy(g, i);
    }

    /// `DCM2_conic::set_from_computed` (0x306be0): "app-con" gets the "computed" copy of the apply state with
    /// `DCM2_con_2d::operator=` ([`Con2d::assign_from`]). O(n) in the control points.
    pub(crate) fn conic_set_from_computed(&mut self, g: Id<GNode>) {
        let i = COMPUTED + super::spline_regenerate::computed_index(self.globals.apply_state);
        let conic = self.conic_mut(g);
        let copy = conic.copies[i].clone();
        conic.app.assign_from(&copy);
    }

    /// `DCM2_con_2d::init(conic, true)` (the `constprop` form 0x2fe060 that `reload` calls) of the cache `cache` from
    /// the conic `g`, in the apply state of the system. O(n) in the control points.
    ///
    /// The cache gets the rho (slot 156), the type with the byte "bezier", the shape, the byte "circular" of the active
    /// cache, the control points with the transform of the state (slot 159, `conic_control_point(i, true)`), the axis
    /// direction (slot 172, `direction(true, true)`: turned and normalised), the near vertex and the near focus with
    /// the transform (slots 163 and 164), the eccentricity and the valid mask of "app-con", and the accuracies of the
    /// manager globals. The point +160 does not change.
    pub(crate) fn reload_con_2d(&self, g: Id<GNode>, cache: &mut Con2d) {
        let conic = self.conic(g);
        let active = conic.active();
        let r = &self.globals.resolutions;
        cache.curve.set_bezier_rho(active.curve.rho);
        cache.set_type(conic.kind());
        cache.shape = conic.shape();
        cache.curve.set_circular(active.curve.circular);
        let n = active.curve.points.len();
        cache.curve.set_n_control_points(n);
        for i in 0..n {
            let p = self.transformed_position(g, active.curve.conic_control_point(i));
            cache.curve.set_control_point(i, p);
        }
        cache.axis_direction = self.line_direction(g, active.axis_direction);
        cache.near_vertex = self.transformed_position(g, active.near_vertex);
        cache.near_focus = self.transformed_position(g, active.near_focus);
        cache.eccentricity = conic.app.eccentricity;
        cache.valid = conic.app.valid;
        cache.curve.set_accuracies(r.relative, r.linear, r.angular);
    }

    /// `DCM2_conic_g_node_data::update_cache(all, opts)` (slot 39 of the node data, 0x30f160): the refresh of the conic
    /// `g` after the read of its geometry. O(n) in the control points.
    ///
    /// 1. Without the bit 1 of `opts`, nothing occurs. The add gives the options 0, and the manager refresh gives 3.
    /// 2. The flag 0x20 of g node +488 (`move_and_evaluate`) asks slot 55 and the partition object +3280.
    /// 3. With option 17701 (`FV77_CP_VECTORS`), the callout `conic_update(2, false)` (0x30e6d0, refer to
    ///    [`Self::conic_update_callout`]).
    /// 4. `synchronise_control_point_data(all, opts)` (0x30efc0, [`Self::synchronise_conic_control_points`]).
    ///
    /// # Panics
    ///
    /// For the flag 0x20 of g node +488 (task C.1et).
    pub(crate) fn update_conic_cache(&mut self, g: Id<GNode>, all: bool, opts: u32) {
        if opts & 1 == 0 {
            return;
        }
        assert!(
            self.g_nodes[g].flags & 0x20 == 0,
            "the flag 0x20 of g node +488 in DCM2_conic_g_node_data::update_cache (0x30f160) comes with task C.1et"
        );
        if self.globals.options.flag(CP_VECTOR_RULES) {
            let _ = self.conic_update_callout(g, ConicUpdateReason::Cache, false);
        }
        self.synchronise_conic_control_points(g, all, opts);
    }

    /// `DCM2_conic_g_node_data::synchronise_control_point_data(all, opts)` (0x30efc0): refresh each control g node of
    /// the conic `g` in the sequence of the array, and copy its position into the curve. O(n) in the control points.
    ///
    /// A conic that is a system node changes nothing. In the apply state 0 (`DCM2_apply_transforms`), each control g
    /// node that is not null gets its original (slot 62). If the original is not a system node, it gets slot 45
    /// (`update_cache(1, 1, all, opts)`), and its value (slot 169, `value(false)`) goes into the curve (slot 160).
    /// Then slot 161 ([`Self::update_conic_geometry`]).
    ///
    /// # Panics
    ///
    /// For the stops of [`Self::control_point_position`].
    fn synchronise_conic_control_points(&mut self, g: Id<GNode>, all: bool, opts: u32) {
        if self.system_node(g) {
            return;
        }
        let state = std::mem::take(&mut self.globals.apply_state);
        let nodes = self.conic(g).control_nodes.clone();
        for (i, cp) in nodes.into_iter().enumerate() {
            let Some(cp) = cp else { continue };
            let original = self.split_original(cp);
            if self.system_node(original) {
                continue;
            }
            self.update_g_cache(original, all, opts);
            let [x, y] = self.control_point_position(original);
            self.conic_mut(g)
                .active_mut()
                .curve
                .set_control_point(i, Vec2::new(x, y));
        }
        self.update_conic_geometry(g);
        self.globals.apply_state = state;
    }

    /// `DCM2_conic_g_node_data::will_call_application_conic_update(reason)` (0x30e5e0) of the conic `g`. O(1).
    ///
    /// A system node gives `false`. A reason other than 0 gives `true` (the partition object +3280 is null in the
    /// port). The reason 0 gives `false` for a fixed conic (+140 is 0), a rigid conic (`rigid`, the rigidity 0), a
    /// scalable conic (`scalable`, the rigidity 1), and a partition (slot 28) with the last command 8 or 9 (+2800, an
    /// unsigned compare of the command minus 8 with 1); else `true`.
    fn will_call_application_conic_update(&self, g: Id<GNode>, reason: ConicUpdateReason) -> bool {
        if self.system_node(g) {
            return false;
        }
        if reason != ConicUpdateReason::Refresh {
            return true;
        }
        let rigidity = self.conic(g).rigidity;
        !(self.g_nodes[g].fixed == FixedState::FIXED
            || rigidity == RIGID
            || rigidity == SCALABLE
            || matches!(self.partitions[self.partition_of(g)].last_command, 8 | 9))
    }

    /// `DCM2_conic_g_node_data::allowed_mask(reason)` (0x30e4b0) of the conic `g`: the bits of the data that the
    /// application can give in its answer. O(1).
    ///
    /// The reason 1 gives `BEZIER_RHO` for a conic with a free rho (the type 0 or 2, or a fixed ellipse or hyperbola),
    /// plus `CP_N | CP_VECTORS` (0x50) if the node data has `CP_VECTORS`. The reasons 0 and 2 give `BEZIER_RHO` for a
    /// free rho, plus `CP_VECTORS` if option 17701 is on and the node data has `CP_VECTORS`. Other reasons give 0.
    fn allowed_conic_mask(&self, g: Id<GNode>, reason: ConicUpdateReason) -> u32 {
        let conic = self.conic(g);
        let mut kind = conic.kind();
        if kind == FIXED_SHAPE_BEZIER {
            kind = conic.shape();
        }
        let rho = if kind & !2 == 0 { BEZIER_RHO } else { 0 };
        let vectors = conic.mask & CP_VECTORS != 0;
        match reason {
            ConicUpdateReason::ShapeChange => rho | if vectors { CP_N | CP_VECTORS } else { 0 },
            _ => {
                if self.globals.options.flag(CP_VECTOR_RULES) && vectors {
                    rho | CP_VECTORS
                } else {
                    rho
                }
            }
        }
    }

    /// `DCM2_conic_g_node_data::conic_update(reason, apply)` (0x30e6d0): ask the application for the new data of the
    /// conic `g`. The result is `true` if the callout ran and the application did not answer. O(n) in the control
    /// points of an answer.
    ///
    /// With [`Self::will_call_application_conic_update`] and a nonzero [`Self::allowed_conic_mask`], and with no shape
    /// changer (node data +72), the system gets the descriptor (+2736) of the conic and the reason, the byte +80 is 1,
    /// and slot 55 of the frustum calls `DCM_conic_update(ag, mask)`. An answer of the application
    /// (`DCM_update_conic` in the callback, refer to [`Application::conic_update`]) goes to
    /// `frustum_response_update_conic` ([`Self::conic_frustum_response`]), which clears the byte. Else the result is
    /// `false`.
    ///
    /// # Panics
    ///
    /// For the reason 1 (the shape changer of `initialise_shape_changer`, task C.1et).
    pub(crate) fn conic_update_callout(&mut self, g: Id<GNode>, reason: ConicUpdateReason, apply: bool) -> bool {
        let _ = apply;
        if !self.will_call_application_conic_update(g, reason) {
            return false;
        }
        let mask = self.allowed_conic_mask(g, reason);
        if mask == 0 {
            return false;
        }
        assert!(
            reason != ConicUpdateReason::ShapeChange,
            "the shape changer of conic_update (0x30e6d0) with the reason 1 comes with task C.1et"
        );
        self.conic_mut(g).in_update = true;
        let app = self.geometry(g).app;
        let (answer, callback) = self.app.conic_update_begin(app, mask);
        if let Some(answer) = answer {
            let input = ConicInput {
                mask: answer.mask,
                rho: answer.rho,
                ..ConicInput::default()
            };
            // The lines of `dimension_system::update_conic` (0x39ec50) in the callback: `( %g DATA )`, the work, then
            // `( %g DATA ) : DCM_conic_status` (`DCM2_journal_conic_data`, 0x66a7b0).
            let pointer = self.app.journal_node_pointer(super::delete::g_handle(g));
            let (data_mask, rho) = (answer.mask, answer.rho);
            let change = crate::journal::api_call(
                self,
                "DCM_update_conic",
                |l| {
                    l.pointer(pointer);
                    journal_conic_data(l, data_mask, rho, None);
                },
                |s| s.update_conic(Some(g), Some(&input), Some(reason)),
                |l, change| {
                    l.pointer(pointer);
                    journal_conic_data(l, data_mask, rho, Some(change.bad_mask.unwrap_or(0)));
                    l.returning();
                    let status = ffi_status(change.status);
                    l.enumeration(dcm_types::texts::DCM_conic_status(status), status);
                },
            );
            self.app
                .conic_update_answered(app, ffi_status(change.status), change.bad_mask.unwrap_or(0));
        }
        crate::frustum_adapter::AppFrustum::<F>::conic_update_end(callback, app, mask);
        let conic = self.conic_mut(g);
        let in_update = conic.in_update;
        conic.in_update = false;
        !in_update
    }

    /// `DCM_update_conic(ds, g, data)` (0x39a760): the manager (0x68e2f0), the partition (0x30ba60), and the node data.
    /// `descriptor` is the reason of the callout of the conic `g` during the call (system +2736), or `None` outside a
    /// callout. O(n) in the control points.
    ///
    /// The manager writes 0 into the second mask of the data. A null g node gives `BAD_DATA`, and a g node that is not
    /// a conic `NOT_A_CONIC`. The checks of the manager: `SHAPE` needs a `FIXED_SHAPE_BEZIER` (else 0x2 and
    /// `WRONG_CONIC_TYPE`), and a fixed parabola has no rho (0x3, `WRONG_CONIC_TYPE`). `CP_N` needs `CP_G_NODES` or
    /// `CP_VECTORS` (0x60, `MISSING_DATA`). `CP_G_NODES` needs `CP_N` (0x10, `MISSING_DATA`), no `CP_VECTORS` (0x60,
    /// `INCOMPATIBLE_DATA`), and three distinct point g nodes (0x20, `BAD_DATA`), and it merges their partitions.
    /// `CP_VECTORS` needs `CP_N` or the descriptor of the reason 2 (else 0x10, `MISSING_DATA`), and the array (0x40,
    /// `BAD_DATA`). Then the partition: in a callout of this conic, `frustum_response_update_conic`; else a mask with
    /// a bit other than `BEZIER_RHO` resets the partition, and `update_conic` copies the data. The manager deletes the
    /// two checkers.
    ///
    /// # Panics
    ///
    /// For the stops of `update_conic_data` (0x30ae40) and of `frustum_response_update_conic` (0x30b550).
    pub fn update_conic(
        &mut self,
        g: Option<Id<GNode>>,
        data: Option<&ConicInput<'_>>,
        descriptor: Option<ConicUpdateReason>,
    ) -> ConicChange {
        let Some(g) = g else {
            return ConicChange {
                status: ConicStatus::BadData,
                bad_mask: data.map(|_| 0),
            };
        };
        if self.geometry(g).kind != GeometryKind::CONIC {
            return ConicChange {
                status: ConicStatus::NotAConic,
                bad_mask: data.map(|_| 0),
            };
        }
        // The manager also writes the status into its dword +2512, which no ported function reads.
        let mut bad = 0;
        let status = self.check_conic_update(g, data, descriptor, &mut bad);
        ConicChange {
            status,
            bad_mask: data.map(|_| bad),
        }
    }

    /// The checks of `DCM2_idim_sys_manager::update_conic` (0x68e2f0) and the work of the partition, for
    /// [`Self::update_conic`]. Each bad field writes its bits into `bad`.
    ///
    /// # Panics
    ///
    /// For a null data with a mask (the original reads through the pointer), and for the stops of the partition.
    fn check_conic_update(
        &mut self,
        g: Id<GNode>,
        data: Option<&ConicInput<'_>>,
        descriptor: Option<ConicUpdateReason>,
        bad: &mut u32,
    ) -> ConicStatus {
        let mask = data.map_or(0, |d| d.mask);
        let conic = self.conic(g);
        let mut kind = conic.kind();
        let mut shape = conic.shape();
        if let Some(d) = data {
            if mask & TYPE != 0 {
                kind = d.kind;
            }
            if mask & SHAPE != 0 {
                if kind != FIXED_SHAPE_BEZIER {
                    *bad |= SHAPE;
                    return ConicStatus::WrongConicType;
                }
                shape = d.shape;
            }
        }
        if mask & BEZIER_RHO != 0 && kind == FIXED_SHAPE_BEZIER && shape == PARABOLA {
            *bad |= 3;
            return ConicStatus::WrongConicType;
        }
        let (n, nodes, vectors) = (mask & CP_N != 0, mask & CP_G_NODES != 0, mask & CP_VECTORS != 0);
        if n && !nodes && !vectors {
            *bad |= CP_G_NODES | CP_VECTORS;
            return ConicStatus::MissingData;
        }
        let mut p = self.partition_of(g);
        if nodes {
            if !n {
                *bad |= CP_N;
                return ConicStatus::MissingData;
            }
            if vectors {
                *bad |= CP_G_NODES | CP_VECTORS;
                return ConicStatus::IncompatibleData;
            }
            let d = data.expect("a mask comes from the data");
            let Some(cp) = d.cp_g_nodes else {
                *bad = CP_G_NODES;
                return ConicStatus::BadData;
            };
            let count = usize::try_from(d.cp_n).unwrap_or(0);
            for i in 0..count {
                let valid = cp[i].is_some_and(|node| {
                    self.geometry(node).kind == GeometryKind::POINT && !cp[i + 1..count].contains(&Some(node))
                });
                if !valid {
                    *bad = CP_G_NODES;
                    return ConicStatus::BadData;
                }
            }
            for node in cp[..count].iter().flatten() {
                let q = self.partition_of(*node);
                p = self.merge(p, q);
            }
        }
        if vectors {
            if descriptor != Some(ConicUpdateReason::Cache) && !n {
                *bad |= CP_N;
                return ConicStatus::MissingData;
            }
            if nodes {
                *bad |= CP_G_NODES | CP_VECTORS;
                return ConicStatus::IncompatibleData;
            }
            if data.and_then(|d| d.cp_vectors).is_none() {
                *bad = CP_VECTORS;
                return ConicStatus::BadData;
            }
        }
        let status = match descriptor {
            Some(reason) => self.conic_frustum_response(g, data, reason, bad),
            None => {
                if data.is_some() && mask & !BEZIER_RHO != 0 {
                    self.reset(p, true);
                }
                self.update_conic_data(g, data)
            }
        };
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        status
    }

    /// `DCM2_conic_g_node_data::frustum_response_update_conic(data, descriptor)` (0x30b550): the answer of the
    /// application in the callout of the reason `reason` of the conic `g`. O(n) in the control points.
    ///
    /// No data gives `BAD_DATA`. The reason 1 accepts only the bits of [`Self::allowed_conic_mask`], then
    /// `update_conic`. The reasons 0 and 2 accept only the bits of the allowed mask (else `BAD_DATA`); a reason more
    /// than 2 gives `NOT_SOLVED`. The byte +80 clears. An empty mask gives `OK`. A bit that is not in the mask of the
    /// node data goes into the second mask with `BAD_DATA`, and `CP_VECTORS` needs the array. The rho goes into the
    /// conic (slot 155). Then slot 161 ([`Self::update_conic_geometry`]) and `OK`.
    ///
    /// # Panics
    ///
    /// For an answer with control vectors (task C.1et).
    fn conic_frustum_response(
        &mut self,
        g: Id<GNode>,
        data: Option<&ConicInput<'_>>,
        reason: ConicUpdateReason,
        bad: &mut u32,
    ) -> ConicStatus {
        let Some(d) = data else {
            return ConicStatus::BadData;
        };
        let allowed = self.allowed_conic_mask(g, reason);
        if d.mask & !allowed != 0 {
            return ConicStatus::BadData;
        }
        if reason == ConicUpdateReason::ShapeChange {
            return self.update_conic_data(g, data);
        }
        let conic = self.conic_mut(g);
        conic.in_update = false;
        if d.mask == 0 {
            return ConicStatus::Ok;
        }
        if conic.mask | d.mask != conic.mask {
            *bad = d.mask & !conic.mask;
            return ConicStatus::BadData;
        }
        if d.mask & CP_VECTORS != 0 && d.cp_vectors.is_none() {
            *bad |= CP_VECTORS;
            return ConicStatus::BadData;
        }
        let relative = self.globals.resolutions.relative;
        if d.mask & BEZIER_RHO != 0 {
            self.conic_mut(g).set_bezier_rho(d.rho, relative);
            if let Some(v) = self.conic(g).rho_variable {
                // `DCM2_variable::initialise_value(&rho)`: the start value of the scalar freedom.
                let value = self.conic(g).rho();
                if let Some(rho) = self.g_nodes[v].rho_variable.as_deref_mut() {
                    rho.start = value;
                }
            }
        }
        assert!(
            !(self.globals.options.flag(CP_VECTOR_RULES) && d.mask & CP_VECTORS != 0),
            "the control vectors of frustum_response_update_conic (0x30b550) come with task C.1et"
        );
        self.update_conic_geometry(g);
        ConicStatus::Ok
    }

    /// `DCM_enquire_conic(ds, g, data)` (0x39a770): the manager (0x68e6b0), the partition (0x30c270), and
    /// `DCM2_conic_g_node_data::enquire_conic(data)` (0x30bd20). `given` gives the bits of the arrays that are not null
    /// (`CP_G_NODES` and `CP_VECTORS`). O(n) in the control points.
    ///
    /// A g node that is not a conic gives `NOT_A_CONIC` with no write. The second mask becomes 0, and a mask of 0 gives
    /// `OK`. Each bit of the mask writes its field. A null array of `CP_G_NODES` or `CP_VECTORS` adds its bit to the
    /// second mask and gives `BAD_DATA`, with the fields of the lower bits written. The axis direction, the
    /// eccentricity, the near vertex, and the near focus need their bits in the valid mask of "app-con": else the
    /// field gets (1, 0), −1, or (0, 0), its bit goes into the second mask, and the result is `NOT_SOLVED`.
    #[must_use]
    pub fn enquire_conic(&self, g: Id<GNode>, mask: u32, given: u32) -> ConicEnquiry {
        let mut out = ConicEnquiry::default();
        if self.geometry(g).kind != GeometryKind::CONIC {
            out.status = ConicStatus::NotAConic as i32;
            return out;
        }
        if mask == 0 {
            return out;
        }
        let conic = self.conic(g);
        let active = conic.active();
        if mask & TYPE != 0 {
            out.kind = Some(conic.kind());
        }
        if mask & SHAPE != 0 {
            out.shape = Some(conic.shape());
        }
        if mask & RIGIDITY != 0 {
            out.rigidity = Some(conic.rigidity);
        }
        if mask & BEZIER_RHO != 0 {
            out.rho = Some(conic.rho());
        }
        let n = conic.n_points();
        if mask & CP_N != 0 {
            out.cp_n = Some(i32::try_from(n).unwrap_or(i32::MAX));
        }
        if mask & CP_G_NODES != 0 {
            if given & CP_G_NODES == 0 {
                out.bad_mask |= CP_G_NODES;
                out.status = ConicStatus::BadData as i32;
                return out;
            }
            let nodes = (0..n)
                .map(|i| {
                    conic.control_nodes.get(i).copied().flatten().and_then(|cp| {
                        let original = self.split_original(cp);
                        (!self.system_node(original)).then_some(original)
                    })
                })
                .collect();
            out.cp_g_nodes = Some(nodes);
        }
        if mask & CP_VECTORS != 0 {
            if given & CP_VECTORS == 0 {
                out.bad_mask |= CP_VECTORS;
                out.status = ConicStatus::BadData as i32;
                return out;
            }
            let vectors = (0..n)
                .map(|i| {
                    let p = self.transformed_position(g, active.curve.conic_control_point(i));
                    [p.x, p.y]
                })
                .collect();
            out.cp_vectors = Some(vectors);
        }
        let valid = conic.app.valid;
        let mut status = ConicStatus::Ok as i32;
        if mask & AXIS_DIRECTION != 0 {
            if valid & AXIS_DIRECTION == 0 {
                out.bad_mask |= AXIS_DIRECTION;
                out.axis_direction = Some([1.0, 0.0]);
                status = ConicStatus::NotSolved as i32;
            } else {
                let d = self.line_direction(g, active.axis_direction);
                out.axis_direction = Some([d.x, d.y]);
                status = ConicStatus::Ok as i32;
            }
        }
        if mask & ECCENTRICITY != 0 {
            if valid & ECCENTRICITY == 0 {
                out.bad_mask |= ECCENTRICITY;
                out.eccentricity = Some(-1.0);
                status = ConicStatus::NotSolved as i32;
            } else {
                out.eccentricity = Some(conic.app.eccentricity);
            }
        }
        if mask & NEAR_VERTEX != 0 {
            if valid & NEAR_VERTEX == 0 {
                out.bad_mask |= NEAR_VERTEX;
                out.near_vertex = Some([0.0, 0.0]);
                status = ConicStatus::NotSolved as i32;
            } else {
                out.near_vertex = Some([active.near_vertex.x, active.near_vertex.y]);
            }
        }
        if mask & NEAR_FOCUS != 0 {
            if valid & NEAR_FOCUS == 0 {
                out.bad_mask |= NEAR_FOCUS;
                out.near_focus = Some([0.0, 0.0]);
                status = ConicStatus::NotSolved as i32;
            } else {
                out.near_focus = Some([active.near_focus.x, active.near_focus.y]);
            }
        }
        out.status = status;
        out
    }

    /// `DCM_conic_evaluator(ds, g, t, n, values)` (0x39a790): the manager (0x68e7b0), the partition (0x309dc0), and
    /// `DCM2_conic::external_parametric_evaluator(t, n, out)` (0x306930). Return the status and the (x, y) pairs that
    /// the library writes. O(1).
    ///
    /// A g node that is not a conic gives `NOT_A_CONIC`, and a negative `n` gives `BAD_DATA` with no write. An `n` more
    /// than 3 writes zeros into the pairs 4 thru n, and the evaluation then uses 3. The limits (slot 66: 0 and 1, the
    /// port has no extension) clamp `t`: `comisd t, hi` with `jbe` gives `maxsd(lo, t)`, else hi. The evaluation is
    /// slot 62 (`parametric_evaluator(t, ..., false, 0, false)`, 0x306290): `DCM2_cc_curve::evaluate` of the active
    /// cache with no transform. The first n + 1 pairs are the point and the derivatives.
    #[must_use]
    pub fn conic_evaluator(&self, g: Id<GNode>, t: f64, n: i32) -> (ConicStatus, Vec<[f64; 2]>) {
        if self.geometry(g).kind != GeometryKind::CONIC {
            return (ConicStatus::NotAConic, Vec::new());
        }
        let Ok(count) = usize::try_from(n) else {
            return (ConicStatus::BadData, Vec::new());
        };
        let (lo, hi) = (0.0, 1.0);
        let t = if jbe(t, hi) { if lo > t { lo } else { t } } else { hi };
        let (_, p, d1, d2, d3) = self.conic(g).active().curve.evaluate(t);
        let values = [p, d1, d2, d3];
        let mut out = vec![[0.0, 0.0]; count + 1];
        for (slot, v) in out.iter_mut().zip(values.iter().take(count.min(3) + 1)) {
            *slot = [v.x, v.y];
        }
        (ConicStatus::Ok, out)
    }

    /// `DCM2_conic_g_node_data::on_erase_g_node()` (slot 67 of the node data, 0x30ec90) of the g node `g`: nothing for
    /// a g node that is not a conic. O(n) in the control points, times the lengths of the application g lists.
    ///
    /// The shape changer (+72) goes (the port has none), then `clear_arrays(null)` ([`Self::clear_conic_arrays`]), and
    /// the array of the control g nodes (+48) goes.
    pub(crate) fn conic_on_erase_g_node(&mut self, g: Id<GNode>) {
        if self.geometry(g).conic.is_none() {
            return;
        }
        self.clear_conic_arrays(g, None);
        self.conic_mut(g).control_nodes.clear();
    }

    /// `DCM2_conic_g_node_data::clear_arrays(a1)` (0x30eae0) of the conic `g`. O(n) in the control points, times the
    /// lengths of the application g lists.
    ///
    /// For each control point (the count of the active cache), the conic loses the g node of the entry (slot 155),
    /// and then the g node loses the conic, unless it is `a1`. The original has no null test: a control vector gives
    /// null, which no list holds, and null is `a1` in the erase of the conic.
    pub(crate) fn clear_conic_arrays(&mut self, g: Id<GNode>, a1: Option<Id<GNode>>) {
        let nodes: Vec<Id<GNode>> = self.conic(g).control_nodes.iter().flatten().copied().collect();
        for point in nodes {
            super::erase::remove_first(&mut self.g_nodes[g].app_g_nodes, &point);
            if Some(point) != a1 {
                super::erase::remove_first(&mut self.g_nodes[point].app_g_nodes, &g);
            }
        }
    }

    /// Return `true` if `point` is a control g node of the conic `i`: the loop of `DCM2_conic_g_node_data::on_erase`
    /// (slot 42 of the node data, 0x30ebb0). O(n) in the control points.
    pub(crate) fn conic_has_control_point(&self, i: Id<GNode>, point: Id<GNode>) -> bool {
        self.conic(i).control_nodes.contains(&Some(point))
    }

    /// The point of the conic `g` at `t` in the apply state: `DCM2_conic::parametric_evaluator(t, P, null, null, null,
    /// true, 2, false)` (0x306290). O(1).
    ///
    /// The extensions (+472, +480) are null for an application conic, thus slot 62 (`smooth_evaluator`) gives
    /// `DCM2_cc_curve::evaluate` of the active cache, with no clamp of `t`. In an apply state that is not 0, the
    /// transform of the geometry applies if `DCM2_transform_2d::am_i_identity(E, Lg)` is false: `apply(&P, E)`
    /// (0xb18cd0), as for a spline.
    pub(crate) fn conic_point(&self, g: Id<GNode>, t: f64) -> Vec2 {
        let point = self.conic(g).active().curve.evaluate(t).1;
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

    /// `DCM2_gm_box` (0x5bf330) of a conic (the case 6, as for the types 4, 5, and 18 thru 21): five points of the
    /// curve, from the low limit with the step (hi − lo) × 0.25. The limits of a conic are 0 and 1 (slot 66, no
    /// extension), and the parameter maps (slots 225 and 226) give their parameter. O(1).
    pub(crate) fn box_conic(&self, g: Id<GNode>, b: &mut super::prepare::Box2) {
        let (lo, hi) = (0.0_f64, 1.0_f64);
        let d = (hi - lo) * 0.25;
        let mut t = lo;
        for _ in 0..5 {
            b.add(self.conic_point(g, t));
            t += d;
        }
    }

    /// `DCM_transform_conic(ds, g, mat)` (0x39a780): the manager (0x68e730), the partition (0x30c340), and
    /// `DCM2_conic_g_node_data::transform_conic(mat)` (0x30c2d0). O(1).
    ///
    /// A null matrix gives `BAD_DATA`, and a g node that is not a conic `NOT_A_CONIC`. Else the constructor
    /// `DCM2_transform_2d(mat, E, null, null, null)` (0xb169f0) with E the relative resolution, and
    /// `DCM2_conic::transform_curve` (0x307940): `DCM2_con_2d::apply` of "app-con" ([`Con2d::apply`]). The other caches
    /// do not change, and the partition gets no reset.
    pub fn transform_conic(&mut self, g: Id<GNode>, matrix: Option<&[[f64; 3]; 3]>) -> ConicStatus {
        let Some(m) = matrix else {
            return ConicStatus::BadData;
        };
        if self.geometry(g).kind != GeometryKind::CONIC {
            return ConicStatus::NotAConic;
        }
        let r = self.globals.resolutions;
        let mut t = Transform2d::IDENTITY;
        t.set_transform(Some(m), f64::INFINITY, r.relative, None, None, None);
        self.conic_mut(g).app.apply(&t);
        ConicStatus::Ok
    }
}

/// The `DCM_conic_status` value of a status, for the callback of the answer.
const fn ffi_status(status: ConicStatus) -> i32 {
    status as i32
}

/// `DCM2_journal_conic_data(j, data, true, output, E)` (0x66a7b0) of the data of an answer of `conic_update`: `&(`,
/// the names of the set bits 0 thru 10 of the mask in `[ ]`, with `output` the second mask (+4) in `[ ]`, then the
/// fields of the set bits, and `)`. The answer of the port gives only the Bezier rho (the bit 8, the double +24).
///
/// # Panics
///
/// For a mask with a bit other than `DCM_CONIC_BEZIER_RHO`: the fields of the other bits have no port (task B.7, part
/// a).
fn journal_conic_data(l: &mut d3u::journal::Line<'_>, mask: u32, rho: f64, output: Option<u32>) {
    /// The bits that the writer reads: 0 thru 10.
    const MASK_BITS: u32 = 0x7FF;
    /// `DCM_CONIC_BEZIER_RHO`
    const BEZIER_RHO: u32 = 8;
    assert!(
        mask & MASK_BITS & !BEZIER_RHO == 0,
        "DCM2_journal_conic_data (0x66a7b0) of the mask {mask:#x}: the fields other than the Bezier rho have no port \
         (task B.7, part a)"
    );
    l.token("&(")
        .bits(mask & MASK_BITS, dcm_types::texts::DCM_conic_data_mask);
    if let Some(second) = output {
        l.bits(second & MASK_BITS, dcm_types::texts::DCM_conic_data_mask);
    }
    if mask & BEZIER_RHO != 0 {
        l.double(rho);
    }
    l.token(")");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::geometry::GeometryValue;
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the points 1 thru 3 at (0, 0), (1, 1), and (2, 0).
    fn three_points() -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (i, p) in [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]].into_iter().enumerate() {
            app.shapes.insert(i + 1, Shape::Point(p));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let points = (1..=3)
            .map(|i| s.add_g(AppPtr::from_addr(i)).expect("a point"))
            .collect();
        (s, points)
    }

    /// The data of the generator of the api profile: a flexible Bezier conic with the rho 0.35.
    fn data<'a>(nodes: Option<&'a [Option<Id<GNode>>]>, vectors: Option<&'a [[f64; 2]]>) -> ConicInput<'a> {
        let mut mask = TYPE | RIGIDITY | BEZIER_RHO | CP_N;
        if nodes.is_some() {
            mask |= CP_G_NODES;
        }
        if vectors.is_some() {
            mask |= CP_VECTORS;
        }
        ConicInput {
            mask,
            kind: 0,
            shape: 0,
            rigidity: 2,
            rho: 0.35,
            cp_n: 3,
            cp_g_nodes: nodes,
            cp_vectors: vectors,
        }
    }

    #[test]
    fn the_manager_refuses_bad_data_with_the_bits_of_the_bad_fields() {
        let (mut s, points) = three_points();
        let nodes: Vec<_> = points.iter().copied().map(Some).collect();
        let vectors = [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]];
        let ap = AppPtr::from_addr(9);
        let missing = ConicInput {
            mask: TYPE | CP_N,
            ..data(Some(&nodes), None)
        };
        assert_eq!(
            s.add_conic_g(ap, &missing),
            ConicAdd {
                node: None,
                status: ConicStatus::MissingData,
                bad_mask: 0x15
            }
        );
        let two = ConicInput {
            cp_n: 2,
            ..data(Some(&nodes), None)
        };
        let added = s.add_conic_g(ap, &two);
        assert_eq!((added.status, added.bad_mask), (ConicStatus::BadData, CP_N));
        let both = s.add_conic_g(ap, &data(Some(&nodes), Some(&vectors)));
        assert_eq!((both.status, both.bad_mask), (ConicStatus::IncompatibleData, 0x60));
        let twice = [nodes[0], nodes[1], nodes[0]];
        let repeated = s.add_conic_g(ap, &data(Some(&twice), None));
        assert_eq!((repeated.status, repeated.bad_mask), (ConicStatus::BadData, CP_G_NODES));
        let no_rho = ConicInput {
            mask: TYPE | RIGIDITY | CP_N | CP_VECTORS,
            ..data(None, Some(&vectors))
        };
        let added = s.add_conic_g(ap, &no_rho);
        assert_eq!((added.status, added.bad_mask), (ConicStatus::MissingData, BEZIER_RHO));
    }

    /// `add_r` of a `DCM_CONIC_CIRCULAR` asks only `dimension_type` (as the original in the `feat` session of the seed
    /// 8) and makes a `DCM2_conic_circular_r_node`. `pre_process_circular` of a rigid conic sets the circular flag of
    /// "app-con", makes no internal node, passifies the radius bond, and gives the r node the status 14. The clean up
    /// clears the flag. A conic of a type that is not 0 gives the status 2 to the r node and to the conic.
    #[test]
    fn a_conic_circular_r_node_of_a_rigid_conic() {
        let (mut s, points) = three_points();
        let nodes: Vec<_> = points.iter().copied().map(Some).collect();
        let rigid = ConicInput {
            rigidity: 0,
            ..data(Some(&nodes), None)
        };
        let g = s.add_conic_g(AppPtr::from_addr(9), &rigid).node.expect("a conic");
        s.app
            .dimensions
            .insert(20, (dcm_types::enums::DType::ConicCircular, 0.0));
        s.app.take_log();
        let r = s.add_r(AppPtr::from_addr(20), g).expect("a conic circular r node");
        assert_eq!(s.app.take_log(), ["dimension_type(20)"]);
        assert_eq!(
            s.r_nodes[r].conic_circular,
            Some(crate::system::nodes::ConicCircular::default())
        );
        let p = s.partition_of(g);
        s.process_conic_circular(p);
        assert!(s.conic(g).app.curve.circular);
        assert!(s.radius_bonds[s.r_nodes[r].bond].passive);
        let k = crate::system::edit::status_slot(s.globals.apply_state.0);
        assert_eq!(s.r_nodes[r].s_status[k], 14);
        s.clean_up_conic_circular_r_node(r);
        assert!(!s.conic(g).app.curve.circular);
        // A conic of the type 1 cannot be a circle.
        s.conic_mut(g).app.kind = 1;
        s.radius_bonds[s.r_nodes[r].bond].passive = false;
        s.process_conic_circular(p);
        assert_eq!(s.r_nodes[r].s_status[k], 2);
        assert_eq!(s.g_nodes[g].s_status[k], 2);
    }

    #[test]
    fn an_added_conic_links_its_control_points_and_reads_them() {
        let (mut s, points) = three_points();
        let nodes: Vec<_> = points.iter().copied().map(Some).collect();
        let added = s.add_conic_g(AppPtr::from_addr(9), &data(Some(&nodes), None));
        assert_eq!((added.status, added.bad_mask), (ConicStatus::Ok, 0));
        let g = added.node.expect("a conic");
        assert_eq!(s.geometry(g).cached, Some(GeometryValue::Conic));
        assert_eq!(s.g_nodes[g].app_g_nodes, points);
        for &p in &points {
            assert_eq!(s.g_nodes[p].app_g_nodes, vec![g]);
        }
        let conic = s.conic(g);
        assert_eq!(conic.mask, TYPE | RIGIDITY | BEZIER_RHO | CP_N | CP_G_NODES);
        assert_eq!(conic.rigidity, 2);
        assert_eq!(conic.rho(), 0.35);
        assert_eq!(conic.shape(), ELLIPSE);
        assert_eq!(
            conic.app.curve.points,
            vec![Vec2::new(0.0, 0.0), Vec2::new(1.0, 1.0), Vec2::new(2.0, 0.0)]
        );
        assert_eq!(conic.copies[COMPUTED].curve.points, conic.app.curve.points);
        let enquiry = s.enquire_conic(g, TYPE | SHAPE | RIGIDITY | BEZIER_RHO | CP_N | CP_G_NODES, CP_G_NODES);
        assert_eq!(enquiry.status, 0);
        assert_eq!(enquiry.cp_n, Some(3));
        assert_eq!(enquiry.rigidity, Some(2));
        assert_eq!(enquiry.cp_g_nodes, Some(nodes));
        let refused = s.enquire_conic(g, CP_VECTORS, 0);
        assert_eq!(
            (refused.status, refused.bad_mask),
            (ConicStatus::BadData as i32, CP_VECTORS)
        );
    }

    #[test]
    fn the_rho_takes_the_limits_and_the_shape() {
        let (mut s, _) = three_points();
        let vectors = [[0.0, 0.0], [1.0, 1.0], [2.0, 0.0]];
        let g = s
            .add_conic_g(AppPtr::from_addr(9), &data(None, Some(&vectors)))
            .node
            .expect("a conic");
        let rho = |rho| ConicInput {
            mask: BEZIER_RHO,
            rho,
            ..ConicInput::default()
        };
        assert_eq!(s.update_conic(Some(g), Some(&rho(0.5)), None).status, ConicStatus::Ok);
        assert_eq!((s.conic(g).rho(), s.conic(g).shape()), (0.5, PARABOLA));
        assert_eq!(s.update_conic(Some(g), Some(&rho(2.0)), None).status, ConicStatus::Ok);
        let angular = s.globals.resolutions.angular;
        assert_eq!((s.conic(g).rho(), s.conic(g).shape()), (1.0 - angular, HYPERBOLA));
        let shape = ConicInput {
            mask: SHAPE,
            ..ConicInput::default()
        };
        let refused = s.update_conic(Some(g), Some(&shape), None);
        assert_eq!(
            refused,
            ConicChange {
                status: ConicStatus::WrongConicType,
                bad_mask: Some(SHAPE)
            }
        );
        assert_eq!(s.update_conic(None, None, None).status, ConicStatus::BadData);
    }

    /// A flexible conic on the points of [`three_points`], with the rho 0.35.
    fn flexible() -> (System<TestApp>, Id<GNode>) {
        let (mut s, points) = three_points();
        let nodes: Vec<_> = points.iter().copied().map(Some).collect();
        let g = s
            .add_conic_g(AppPtr::from_addr(9), &data(Some(&nodes), None))
            .node
            .expect("a conic");
        (s, g)
    }

    #[test]
    fn the_undo_and_the_swap_exchange_the_caches() {
        let (mut s, g) = flexible();
        s.conic_mut(g).app.curve.set_control_point(1, Vec2::new(1.0, 2.0));
        s.conic_undo(g, PREVIOUS);
        assert_eq!(s.conic(g).app.curve.conic_control_point(1), Vec2::new(1.0, 1.0));
        assert_eq!(
            s.conic(g).copies[PREVIOUS].curve.conic_control_point(1),
            Vec2::new(1.0, 2.0)
        );
        s.conic_swap_previous_inter(g);
        assert_eq!(
            s.conic(g).copies[INTER].curve.conic_control_point(1),
            Vec2::new(1.0, 2.0)
        );
        assert_eq!(
            s.conic(g).copies[PREVIOUS].curve.conic_control_point(1),
            Vec2::new(1.0, 1.0)
        );
        s.conic_undo(g, INTER);
        assert_eq!(s.conic(g).app.curve.conic_control_point(1), Vec2::new(1.0, 2.0));
        s.conic_reload_copy(g, INTER);
        assert_eq!(s.conic(g).copies[INTER].curve, s.conic(g).app.curve);
    }

    #[test]
    fn the_refresh_callout_needs_a_free_flexible_conic() {
        let (mut s, g) = flexible();
        assert!(s.will_call_application_conic_update(g, ConicUpdateReason::Refresh));
        assert!(s.will_call_application_conic_update(g, ConicUpdateReason::Cache));
        s.conic_mut(g).rigidity = SCALABLE;
        assert!(!s.will_call_application_conic_update(g, ConicUpdateReason::Refresh));
        s.conic_mut(g).rigidity = RIGID;
        assert!(!s.will_call_application_conic_update(g, ConicUpdateReason::Refresh));
        assert!(s.will_call_application_conic_update(g, ConicUpdateReason::Cache));
        s.conic_mut(g).rigidity = 2;
        let p = s.partition_of(g);
        s.partitions[p].last_command = 9;
        assert!(!s.will_call_application_conic_update(g, ConicUpdateReason::Refresh));
        s.partitions[p].last_command = 0;
        s.g_nodes[g].fixed = FixedState::FIXED;
        assert!(!s.will_call_application_conic_update(g, ConicUpdateReason::Refresh));
    }

    #[test]
    fn identical_caches_need_the_same_points_and_rho() {
        let (s, g) = flexible();
        let r = s.globals.resolutions;
        let lg = s.globals.linear_accuracy;
        let a = s.conic(g).app.clone();
        let mut b = a.clone();
        assert!(a.identical_to_acc(&b, r.relative, lg));
        b.curve.set_control_point(2, Vec2::new(2.0, 2.0 * lg));
        assert!(!a.identical_to_acc(&b, r.relative, lg));
        let mut c = a.clone();
        c.curve.set_bezier_rho(0.5);
        assert!(!a.identical_to_acc(&c, r.relative, lg));
    }
}
