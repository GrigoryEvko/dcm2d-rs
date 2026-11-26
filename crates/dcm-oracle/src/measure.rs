//! Call the measure functions of the original on objects that the constructors of the original make.
//!
//! The objects:
//!
//! - **Geometry.** `DCM2_point(vec, g2, globals)` (0x5bd080), `DCM2_line(point, direction, g2, globals)` (0x5c9c10),
//!   and `DCM2_circle(centre, radius, g2, globals)` (0x5c9720) make internal geometries: the byte +32 is 0, thus no
//!   method calls the frustum. The base constructor (0x5b3e20) writes the g2 globals (+8), the manager globals
//!   (+16), the type (+24), and the type bit (+28).
//! - **The g2 globals** are a zero buffer of this module. The dword at +0 is the apply-transforms state, and with 0
//!   the value methods (slots 51, 52, 54, and 169) apply no transform. Thus each method gives the constructor value.
//!   Slot 52 with `(true, true)` normalises the direction with `D3U_normalise`.
//! - **The manager globals** are the globals of an active system of the original: the resolutions are at +88
//!   (linear), +96 (angular), and +104 (10ε). [`MeasureLab::set_resolutions`] changes them, and the drop of the lab
//!   sets the first values again.
//! - **Dimension data.** The constructor (0x383d00) with no application pointer and no `DCM2_dimension`. Then the
//!   lab writes the fields that the port reads: the value (+48), the roots (+100, +104), the offset (+112), and the
//!   flag word (+120).
//! - **Numeric geometry.** The constructor `(geometry, L, A)` (0x74f4d0). Then the lab writes the reference point
//!   (+8), the angle scale (+40), and the reversed byte (+120). The derivatives are a vector with its size at +92
//!   and its data at +96, and the step limits have their size at +108 and their data at +112.
//! - **`DCM2_derivatives`** is one pointer to a `DCM2_derivative_scales` (0x361270), with the angle scale at +8.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use crate::internal::Locator;
use crate::loader::{Error, Oracle};

/// The bytes of a buffer for one object of the original. Each object of this module has fewer bytes.
const OBJECT_BYTES: usize = 1024;

/// A 16-byte aligned buffer for one object of the original. The constructors store 16-byte vectors.
#[repr(C, align(16))]
struct Memory([u8; OBJECT_BYTES]);

impl Memory {
    /// Return a zero buffer in a box, thus at a fixed address.
    fn boxed() -> Box<Self> {
        Box::new(Self([0; OBJECT_BYTES]))
    }

    /// Return the address of the buffer.
    fn as_mut_ptr(&mut self) -> *mut u8 {
        self.0.as_mut_ptr()
    }

    /// Return the address of the buffer.
    fn as_ptr(&self) -> *const u8 {
        self.0.as_ptr()
    }
}

/// A two-value vector of the original: `D3U_vec2` (16 bytes).
type Vec2Raw = [f64; 2];
/// A method that writes a vector through a result pointer: `(result, this, bool)`.
type VectorSlot = unsafe extern "C" fn(*mut Vec2Raw, *const u8, u8) -> *mut Vec2Raw;
/// A method that writes a vector through a result pointer: `(result, this, bool, bool)`.
type DirectionSlot = unsafe extern "C" fn(*mut Vec2Raw, *const u8, u8, u8) -> *mut Vec2Raw;
/// A method that returns a `double`: `(this, bool)`.
type DoubleSlot = unsafe extern "C" fn(*const u8, u8) -> f64;

/// The mangled names of the wrapped functions.
mod names {
    /// `DCM2_point::DCM2_point(DCM2_vec_2d const&, DCM2_g2_globals*, DCM2_manager_globals*)`
    pub const POINT_NEW: &str = "_ZN10DCM2_pointC1ERK11DCM2_vec_2dP15DCM2_g2_globalsP20DCM2_manager_globals";
    /// `DCM2_point::~DCM2_point()`
    pub const POINT_DROP: &str = "_ZN10DCM2_pointD1Ev";
    /// `DCM2_line::DCM2_line(DCM2_vec_2d const&, DCM2_vec_2d const&, DCM2_g2_globals*, DCM2_manager_globals*)`
    pub const LINE_NEW: &str = "_ZN9DCM2_lineC1ERK11DCM2_vec_2dS2_P15DCM2_g2_globalsP20DCM2_manager_globals";
    /// `DCM2_line::~DCM2_line()`
    pub const LINE_DROP: &str = "_ZN9DCM2_lineD1Ev";
    /// `DCM2_circle::DCM2_circle(DCM2_vec_2d const&, double, DCM2_g2_globals*, DCM2_manager_globals*)`
    pub const CIRCLE_NEW: &str = "_ZN11DCM2_circleC1ERK11DCM2_vec_2ddP15DCM2_g2_globalsP20DCM2_manager_globals";
    /// `DCM2_circle::~DCM2_circle()`
    pub const CIRCLE_DROP: &str = "_ZN11DCM2_circleD1Ev";
    /// `DCM2_dimension_data::DCM2_dimension_data(globals, app, DCM2_dimension*, type, g1, g2, int)`
    pub const DATA_NEW: &str = "_ZN19DCM2_dimension_dataC1EP20DCM2_manager_globalsPvP14DCM2_dimension19DCM2_dimension_typeP13DCM2_geometryS7_i";
    /// `DCM2_dimension_data::~DCM2_dimension_data()`
    pub const DATA_DROP: &str = "_ZN19DCM2_dimension_dataD1Ev";
    /// `DCM2_numeric_geometry::DCM2_numeric_geometry(DCM2_geometry*, double, double)`
    pub const NUMERIC_NEW: &str = "_ZN21DCM2_numeric_geometryC1EP13DCM2_geometrydd";
    /// `DCM2_numeric_geometry::~DCM2_numeric_geometry()`
    pub const NUMERIC_DROP: &str = "_ZN21DCM2_numeric_geometryD1Ev";
    /// `DCM2_derivative_scales::DCM2_derivative_scales()`
    pub const SCALES_NEW: &str = "_ZN22DCM2_derivative_scalesC1Ev";
    /// `DCM2_dm_effective_value(DCM2_dimension_type*, double*, int, DCM2_geometry*, DCM2_geometry*, DCM2_dimension_data*)`
    pub const EFFECTIVE: &str =
        "_Z23DCM2_dm_effective_valueP19DCM2_dimension_typePdiP13DCM2_geometryS3_P19DCM2_dimension_data";
    /// `DCM2_derivatives::dm_residual(DCM2_geometry*, DCM2_geometry*, DCM2_dimension_data*, int)`
    pub const RESIDUAL: &str = "_ZN16DCM2_derivatives11dm_residualEP13DCM2_geometryS1_P19DCM2_dimension_datai";
    /// `DCM2_derivatives::dm_minimum_residual(DCM2_geometry*, DCM2_geometry*)`
    pub const MINIMUM_RESIDUAL: &str = "_ZN16DCM2_derivatives19dm_minimum_residualEP13DCM2_geometryS1_";
    /// `DCM2_dm_measured_value(DCM2_dimension_type, double*, DCM2_geometry*, DCM2_geometry*)`
    pub const MEASURED: &str = "_Z22DCM2_dm_measured_value19DCM2_dimension_typePdP13DCM2_geometryS2_";
    /// `DCM2_derivatives::dm_derivatives(ng1, ng2, data, int, int, bool, bool, bool)`
    pub const DERIVATIVES: &str =
        "_ZN16DCM2_derivatives14dm_derivativesEP21DCM2_numeric_geometryS1_P19DCM2_dimension_dataiibbb";
    /// `DCM2_derivatives::dm_minimum_derivatives(ng1, ng2)`
    pub const MINIMUM_DERIVATIVES: &str = "_ZN16DCM2_derivatives22dm_minimum_derivativesEP21DCM2_numeric_geometryS1_";
    /// `DCM2_dm_line_line_root(DCM2_geometry*, DCM2_geometry*)`
    pub const LINE_LINE_ROOT: &str = "_Z22DCM2_dm_line_line_rootP13DCM2_geometryS0_";
    /// `DCM2_dm_lines_root(DCM2_geometry*, DCM2_geometry*)`
    pub const LINES_ROOT: &str = "_Z18DCM2_dm_lines_rootP13DCM2_geometryS0_";
    /// `DCM2_dm_half_spaces(int, int, DCM2_geometry_type, DCM2_geometry_type, DCM_half_space*, DCM_half_space*, bool)`
    pub const HALF_SPACES: &str = "_Z19DCM2_dm_half_spacesii18DCM2_geometry_typeS_P14DCM_half_spaceS1_b";
    /// `D3U_normalise(D3U_vec2 const&)`
    pub const NORMALISE: &str = "_Z13D3U_normaliseRK8D3U_vec2";
    /// `DCM2_dimension_data::measured_circle_root(DCM2_geometry*, DCM2_geometry*, bool) const`
    pub const CIRCLE_ROOT: &str = "_ZNK19DCM2_dimension_data20measured_circle_rootEP13DCM2_geometryS1_b";
    /// `DCM2_dm_measured_radius(DCM2_dimension_type, double*, DCM2_geometry*)`
    pub const MEASURED_RADIUS: &str = "_Z23DCM2_dm_measured_radius19DCM2_dimension_typePdP13DCM2_geometry";
    /// `DCM2_r_node::residual(DCM2_subdiagram*)`
    pub const R_RESIDUAL: &str = "_ZN11DCM2_r_node8residualEP15DCM2_subdiagram";
    /// `DCM2_g_node::dcm_order_criterion_calc(DCM2_node*)`
    pub const G_CRITERION: &str = "_ZN11DCM2_g_node24dcm_order_criterion_calcEP9DCM2_node";
    /// `DCM2_bond_data::DCM2_bond_data(DCM2_geometry*, DCM2_geometry*, DCM2_dimension_data*, bool, double, DCM2_geometry*)`
    pub const BOND_NEW: &str = "_ZN14DCM2_bond_dataC1EP13DCM2_geometryS1_P19DCM2_dimension_databdS1_";
    /// `DCM2_bond_data::~DCM2_bond_data()`
    pub const BOND_DROP: &str = "_ZN14DCM2_bond_dataD1Ev";
    /// The root functions of one bond with one argument, in the order of [`super::RootFunction`]
    pub const ROOTS: [&str; 4] = [
        "_Z10DCM2_r_p_pP14DCM2_bond_data",
        "_Z10DCM2_r_l_pP14DCM2_bond_data",
        "_Z12DCM2_r_l_l_aP14DCM2_bond_data",
        "_Z12DCM2_r_l_l_dP14DCM2_bond_data",
    ];
    /// `DCM2_r_p_l(DCM2_bond_data*, bool*)`
    pub const R_P_L: &str = "_Z10DCM2_r_p_lP14DCM2_bond_dataPb";
    /// The constructions of one bond with two arguments, in the order of [`super::Construction`]
    pub const CONSTRUCTIONS: [&str; 3] = [
        "_Z10DCM2_t_p_pP14DCM2_bond_dataP17DCM2_transform_2d",
        "_Z10DCM2_t_p_lP14DCM2_bond_dataP17DCM2_transform_2d",
        "_Z10DCM2_t_l_pP14DCM2_bond_dataP17DCM2_transform_2d",
    ];
    /// `DCM2_t_l_l_a(DCM2_bond_data*, DCM2_transform_2d*, DCM2_vec_2d*)`
    pub const T_L_L_A: &str = "_Z12DCM2_t_l_l_aP14DCM2_bond_dataP17DCM2_transform_2dP11DCM2_vec_2d";
}

/// A root function of one bond with one argument.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RootFunction {
    /// `DCM2_r_p_p`
    PointPoint,
    /// `DCM2_r_l_p`
    LinePoint,
    /// `DCM2_r_l_l_a`
    LineLineAngle,
    /// `DCM2_r_l_l_d`
    LineLineDistance,
}

/// A construction of one bond with two arguments.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Construction {
    /// `DCM2_t_p_p`
    PointPoint,
    /// `DCM2_t_p_l`
    PointLine,
    /// `DCM2_t_l_p`
    LinePoint,
}

/// The kind of a geometry of the lab, with its values.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Shape {
    /// A point
    Point([f64; 2]),
    /// A line through a point, with a direction that the original normalises in slot 52
    Line([f64; 2], [f64; 2]),
    /// A circle with a centre and a radius
    Circle([f64; 2], f64),
}

/// The values of the dimension data that the measure functions read.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DataFields {
    /// The constraint type (+8)
    pub kind: i32,
    /// The value (+48)
    pub value: f64,
    /// The two roots (+100, +104)
    pub roots: [i32; 2],
    /// The offset (+112)
    pub offset: f64,
    /// The flag word (+120)
    pub flags: u32,
}

/// The values of a numeric geometry that the derivatives read, after its constructor.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct NumericFields {
    /// The reference point (+8)
    pub reference: [f64; 2],
    /// The angle scale (+40)
    pub angle_scale: f64,
    /// The reversed byte (+120)
    pub reversed: bool,
}

/// The derivatives and the step limits that a derivative function writes into a numeric geometry.
#[derive(Clone, PartialEq, Debug)]
pub struct Written {
    /// The derivatives (+92 size, +96 data)
    pub values: Vec<f64>,
    /// The step limits (+108 size, +112 data)
    pub step_limits: Vec<f64>,
}

/// The measure functions of the original.
#[derive(Clone, Copy, Debug)]
pub struct MeasureFunctions {
    /// [`names::POINT_NEW`]
    point_new: unsafe extern "C" fn(*mut u8, *const Vec2Raw, *mut u8, *mut u8),
    /// [`names::POINT_DROP`]
    point_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::LINE_NEW`]
    line_new: unsafe extern "C" fn(*mut u8, *const Vec2Raw, *const Vec2Raw, *mut u8, *mut u8),
    /// [`names::LINE_DROP`]
    line_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::CIRCLE_NEW`]
    circle_new: unsafe extern "C" fn(*mut u8, *const Vec2Raw, f64, *mut u8, *mut u8),
    /// [`names::CIRCLE_DROP`]
    circle_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::DATA_NEW`]
    data_new: unsafe extern "C" fn(*mut u8, *mut u8, *mut c_void, *mut c_void, c_int, *mut u8, *mut u8, c_int),
    /// [`names::DATA_DROP`]
    data_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::NUMERIC_NEW`]
    numeric_new: unsafe extern "C" fn(*mut u8, *mut u8, f64, f64),
    /// [`names::NUMERIC_DROP`]
    numeric_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::SCALES_NEW`]
    scales_new: unsafe extern "C" fn(*mut u8),
    /// [`names::EFFECTIVE`]
    effective: unsafe extern "C" fn(*mut c_int, *mut f64, c_int, *mut u8, *mut u8, *mut u8) -> u8,
    /// [`names::RESIDUAL`]
    residual: unsafe extern "C" fn(*const *mut u8, *mut u8, *mut u8, *mut u8, c_int) -> f64,
    /// [`names::MINIMUM_RESIDUAL`]
    minimum_residual: unsafe extern "C" fn(*const *mut u8, *mut u8, *mut u8) -> f64,
    /// [`names::MEASURED`]
    measured: unsafe extern "C" fn(c_int, *mut f64, *mut u8, *mut u8) -> u8,
    /// [`names::DERIVATIVES`]
    derivatives: unsafe extern "C" fn(*const *mut u8, *mut u8, *mut u8, *mut u8, c_int, c_int, bool, bool, bool),
    /// [`names::MINIMUM_DERIVATIVES`]
    minimum_derivatives: unsafe extern "C" fn(*const *mut u8, *mut u8, *mut u8) -> *mut f64,
    /// [`names::LINE_LINE_ROOT`]
    line_line_root: unsafe extern "C" fn(*mut u8, *mut u8) -> c_int,
    /// [`names::LINES_ROOT`]
    lines_root: unsafe extern "C" fn(*mut u8, *mut u8) -> c_int,
    /// [`names::HALF_SPACES`]
    half_spaces: unsafe extern "C" fn(c_int, c_int, c_int, c_int, *mut c_int, *mut c_int, bool) -> u8,
    /// [`names::NORMALISE`]
    normalise: unsafe extern "C" fn(*mut Vec2Raw, *const Vec2Raw) -> *mut Vec2Raw,
    /// [`names::CIRCLE_ROOT`]
    circle_root: unsafe extern "C" fn(*mut u8, *mut u8, *mut u8, bool) -> c_int,
    /// [`names::MEASURED_RADIUS`]
    measured_radius: unsafe extern "C" fn(c_int, *mut f64, *mut u8) -> u8,
    /// [`names::R_RESIDUAL`]
    r_residual: unsafe extern "C" fn(*mut c_void, *mut u8) -> f64,
    /// [`names::G_CRITERION`]
    g_criterion: unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int,
    /// [`names::BOND_NEW`]
    bond_new: unsafe extern "C" fn(*mut u8, *mut u8, *mut u8, *mut u8, bool, f64, *mut u8),
    /// [`names::BOND_DROP`]
    bond_drop: unsafe extern "C" fn(*mut u8),
    /// [`names::ROOTS`]
    roots: [unsafe extern "C" fn(*mut u8) -> c_int; 4],
    /// [`names::R_P_L`]
    r_p_l: unsafe extern "C" fn(*mut u8, *mut bool) -> c_int,
    /// [`names::CONSTRUCTIONS`]
    constructions: [unsafe extern "C" fn(*mut u8, *mut c_void) -> c_int; 3],
    /// [`names::T_L_L_A`]
    t_l_l_a: unsafe extern "C" fn(*mut u8, *mut c_void, *mut Vec2Raw) -> c_int,
}

impl MeasureFunctions {
    /// Find the functions in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If a symbol is missing, or if the `.symtab` does not agree with the loaded code.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY: each signature comes from the decompiled code and the mangled name of the function.
        unsafe {
            Ok(Self {
                point_new: l.function(names::POINT_NEW)?,
                point_drop: l.function(names::POINT_DROP)?,
                line_new: l.function(names::LINE_NEW)?,
                line_drop: l.function(names::LINE_DROP)?,
                circle_new: l.function(names::CIRCLE_NEW)?,
                circle_drop: l.function(names::CIRCLE_DROP)?,
                data_new: l.function(names::DATA_NEW)?,
                data_drop: l.function(names::DATA_DROP)?,
                numeric_new: l.function(names::NUMERIC_NEW)?,
                numeric_drop: l.function(names::NUMERIC_DROP)?,
                scales_new: l.function(names::SCALES_NEW)?,
                effective: l.function(names::EFFECTIVE)?,
                residual: l.function(names::RESIDUAL)?,
                minimum_residual: l.function(names::MINIMUM_RESIDUAL)?,
                measured: l.function(names::MEASURED)?,
                derivatives: l.function(names::DERIVATIVES)?,
                minimum_derivatives: l.function(names::MINIMUM_DERIVATIVES)?,
                line_line_root: l.function(names::LINE_LINE_ROOT)?,
                lines_root: l.function(names::LINES_ROOT)?,
                half_spaces: l.function(names::HALF_SPACES)?,
                normalise: l.function(names::NORMALISE)?,
                circle_root: l.function(names::CIRCLE_ROOT)?,
                measured_radius: l.function(names::MEASURED_RADIUS)?,
                r_residual: l.function(names::R_RESIDUAL)?,
                g_criterion: l.function(names::G_CRITERION)?,
                bond_new: l.function(names::BOND_NEW)?,
                bond_drop: l.function(names::BOND_DROP)?,
                roots: [
                    l.function(names::ROOTS[0])?,
                    l.function(names::ROOTS[1])?,
                    l.function(names::ROOTS[2])?,
                    l.function(names::ROOTS[3])?,
                ],
                r_p_l: l.function(names::R_P_L)?,
                constructions: [
                    l.function(names::CONSTRUCTIONS[0])?,
                    l.function(names::CONSTRUCTIONS[1])?,
                    l.function(names::CONSTRUCTIONS[2])?,
                ],
                t_l_l_a: l.function(names::T_L_L_A)?,
            })
        }
    }
}

/// A geometry object of the original. The drop calls its destructor.
pub struct Geometry {
    /// The object
    memory: Box<Memory>,
    /// The destructor of the class
    drop: unsafe extern "C" fn(*mut u8),
}

impl std::fmt::Debug for Geometry {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Geometry")
            .field("address", &self.memory.as_ptr())
            .finish_non_exhaustive()
    }
}

impl Geometry {
    /// Return the address of the object.
    fn as_mut_ptr(&mut self) -> *mut u8 {
        self.memory.as_mut_ptr()
    }

    /// Return the view of the object.
    #[must_use]
    pub fn view(&self) -> GeometryView<'_> {
        GeometryView {
            object: self.memory.as_ptr(),
            _owner: std::marker::PhantomData,
        }
    }

    /// Return `value(true)` (slot 169). Refer to [`GeometryView::value`].
    #[must_use]
    pub fn value(&self) -> [f64; 2] {
        self.view().value()
    }

    /// Return `line_base_point(true)` (slot 51).
    #[must_use]
    pub fn line_base_point(&self) -> [f64; 2] {
        self.view().line_base_point()
    }

    /// Return `line_direction(true, true)` (slot 52).
    #[must_use]
    pub fn line_direction(&self) -> [f64; 2] {
        self.view().line_direction()
    }

    /// Return `circle_radius(true)` (slot 54).
    #[must_use]
    pub fn circle_radius(&self) -> f64 {
        self.view().circle_radius()
    }

    /// Return the type at +24.
    #[must_use]
    pub fn kind(&self) -> i32 {
        self.view().kind()
    }
}

/// A geometry of the original that a lab object or an active node holds: the methods that read its values.
#[derive(Clone, Copy, Debug)]
pub struct GeometryView<'a> {
    /// The object
    object: *const u8,
    /// The owner of the object
    _owner: std::marker::PhantomData<&'a ()>,
}

impl GeometryView<'_> {
    /// Return the virtual function of slot `slot`.
    ///
    /// # Safety
    ///
    /// `F` must be the signature of the slot.
    unsafe fn slot<F: Copy>(&self, slot: usize) -> F {
        // SAFETY: a constructor wrote the vtable pointer at +0, and the vtable of each geometry class has more than
        // 169 slots. The caller gives the signature.
        unsafe {
            let vtable = self.object.cast::<*const usize>().read();
            std::mem::transmute_copy(&vtable.add(slot).read())
        }
    }

    /// Return `value(true)` (slot 169): the position of a point, the base point of a line, or the centre of a
    /// circle.
    #[must_use]
    pub fn value(&self) -> [f64; 2] {
        let mut out = [0.0; 2];
        // SAFETY: slot 169 is `value(bool) const` with a result pointer.
        unsafe { self.slot::<VectorSlot>(169)(&raw mut out, self.object, 1) };
        out
    }

    /// Return `line_base_point(true)` (slot 51).
    #[must_use]
    pub fn line_base_point(&self) -> [f64; 2] {
        let mut out = [0.0; 2];
        // SAFETY: slot 51 is `line_base_point(bool) const` with a result pointer.
        unsafe { self.slot::<VectorSlot>(51)(&raw mut out, self.object, 1) };
        out
    }

    /// Return `line_direction(true, true)` (slot 52): the normalised direction.
    #[must_use]
    pub fn line_direction(&self) -> [f64; 2] {
        let mut out = [0.0; 2];
        // SAFETY: slot 52 is `line_direction(bool, bool) const` with a result pointer.
        unsafe { self.slot::<DirectionSlot>(52)(&raw mut out, self.object, 1, 1) };
        out
    }

    /// Return `circle_radius(true)` (slot 54).
    #[must_use]
    pub fn circle_radius(&self) -> f64 {
        // SAFETY: slot 54 is `circle_radius(bool) const`.
        unsafe { self.slot::<DoubleSlot>(54)(self.object, 1) }
    }

    /// Return the type at +24.
    #[must_use]
    pub fn kind(&self) -> i32 {
        // SAFETY: the base constructor wrote the type at +24.
        unsafe { self.object.add(24).cast::<c_int>().read() }
    }

    /// Return the type bit at +28.
    #[must_use]
    pub fn type_bit(&self) -> u32 {
        // SAFETY: the base constructor wrote the type bit at +28.
        unsafe { self.object.add(28).cast::<u32>().read() }
    }
}

/// The facts of a g node that the order criterion reads (notes section 103).
#[derive(Clone, Copy, Debug)]
pub struct GNodeFacts<'a> {
    /// The fixed state (+140): 0 fixed, 1 frozen, 2 free
    pub fixed_state: i32,
    /// The count at +20 of the bond list (+168)
    pub bond_count: i32,
    /// The count at +20 of the list at +176, or `None` for a null list
    pub second_bond_count: Option<i32>,
    /// `true` if slot 310 gives a variable node
    pub variable: bool,
    /// The geometry (+208)
    pub geometry: GeometryView<'a>,
}

/// Read the facts of a g node.
///
/// # Safety
///
/// `g` must be an active g node of the original. The facts stay correct while the node does not change.
#[must_use]
pub unsafe fn g_node_facts<'a>(g: *mut c_void) -> GNodeFacts<'a> {
    let base = g.cast::<u8>();
    // SAFETY: the offsets are members of a g node (0x5f49b0 reads them), and slot 310 is a predicate with no
    // argument.
    unsafe {
        let list_count = |at: usize| {
            let list = base.add(at).cast::<*const u8>().read();
            (!list.is_null()).then(|| list.add(20).cast::<c_int>().read())
        };
        let vtable = base.cast::<*const usize>().read();
        let variable: unsafe extern "C" fn(*mut c_void) -> *mut c_void = std::mem::transmute(vtable.add(310).read());
        GNodeFacts {
            fixed_state: base.add(140).cast::<c_int>().read(),
            bond_count: list_count(168).unwrap_or_default(),
            second_bond_count: list_count(176),
            variable: !variable(g).is_null(),
            geometry: GeometryView {
                object: base.add(208).cast::<*const u8>().read(),
                _owner: std::marker::PhantomData,
            },
        }
    }
}

/// The parts of an r node that its residual reads.
#[derive(Clone, Copy, Debug)]
pub struct RNodeParts<'a> {
    /// The type (+236)
    pub kind: i32,
    /// The fields of its dimension data (slot 40)
    pub data: DataFields,
    /// The g node of its bond (+120, then +8, then +24)
    pub g_node: *mut c_void,
    /// The index of the g node in a subdiagram (g node +296, then +60), or `None` for a null record
    pub solver_index: Option<i32>,
    /// The geometry of the g node
    pub geometry: GeometryView<'a>,
    /// The address in slot 84 (+672) of the vtable. `residual(subdiagram)` (0x93ff90) uses its own code only if the
    /// slot holds `DCM2_r_node::residual(double*, DCM2_subdiagram*)` (0x93f930).
    pub residual_slot: usize,
}

/// Read the parts of an r node.
///
/// # Safety
///
/// `r` must be an active r node of the original with one bond.
#[must_use]
pub unsafe fn r_node_parts<'a>(r: *mut c_void) -> RNodeParts<'a> {
    let base = r.cast::<u8>();
    // SAFETY: the offsets are the reads of `DCM2_r_node::residual` (0x93ff90) and `use_gnode` (0xab0460). Slot 40
    // gives the dimension data (`effective_value`, 0x93e070).
    unsafe {
        let vtable = base.cast::<*const usize>().read();
        let data_of: unsafe extern "C" fn(*mut c_void) -> *const u8 = std::mem::transmute(vtable.add(40).read());
        let data = data_of(r);
        let bonds = base.add(120).cast::<*const u8>().read();
        let g_node = bonds
            .add(8)
            .cast::<*const u8>()
            .read()
            .add(24)
            .cast::<*mut c_void>()
            .read();
        let record = g_node.cast::<u8>().add(296).cast::<*const u8>().read();
        RNodeParts {
            kind: base.add(236).cast::<c_int>().read(),
            data: DataFields {
                kind: data.add(8).cast::<c_int>().read(),
                value: data.add(48).cast::<f64>().read(),
                roots: [
                    data.add(100).cast::<c_int>().read(),
                    data.add(104).cast::<c_int>().read(),
                ],
                offset: data.add(112).cast::<f64>().read(),
                flags: data.add(120).cast::<u32>().read(),
            },
            g_node,
            solver_index: (!record.is_null()).then(|| record.add(60).cast::<c_int>().read()),
            geometry: GeometryView {
                object: g_node.cast::<u8>().add(208).cast::<*const u8>().read(),
                _owner: std::marker::PhantomData,
            },
            residual_slot: vtable.add(84).read(),
        }
    }
}

/// A bond of the original: `DCM2_bond_data` (328 bytes). The drop calls its destructor.
pub struct Bond {
    /// The object
    memory: Box<Memory>,
    /// The destructor
    drop: unsafe extern "C" fn(*mut u8),
}

impl std::fmt::Debug for Bond {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Bond")
            .field("address", &self.memory.as_ptr())
            .finish_non_exhaustive()
    }
}

impl Bond {
    /// Return the local root (+56).
    #[must_use]
    pub fn local_root(&self) -> i32 {
        // SAFETY: the constructor wrote the 328 bytes of the bond.
        unsafe { self.memory.as_ptr().add(56).cast::<c_int>().read() }
    }

    /// Return the alignment byte (+240).
    #[must_use]
    pub fn alignment(&self) -> bool {
        self.memory.0[240] != 0
    }

    /// Return the sign byte (+120).
    #[must_use]
    pub fn positive(&self) -> bool {
        self.memory.0[120] != 0
    }

    /// Return the type (+92).
    #[must_use]
    pub fn kind(&self) -> i32 {
        // SAFETY: the constructor wrote the 328 bytes of the bond.
        unsafe { self.memory.as_ptr().add(92).cast::<c_int>().read() }
    }
}

impl Drop for Bond {
    fn drop(&mut self) {
        // SAFETY: the constructor made the object, and no other value uses it.
        unsafe { (self.drop)(self.memory.as_mut_ptr()) };
    }
}

impl Data {
    /// Return the fields that the measure and the construction functions read and write.
    #[must_use]
    pub fn fields(&self) -> DataFields {
        let base = self.memory.as_ptr();
        // SAFETY: the constructor wrote the members at these offsets.
        unsafe {
            DataFields {
                kind: base.add(8).cast::<c_int>().read(),
                value: base.add(48).cast::<f64>().read(),
                roots: [
                    base.add(100).cast::<c_int>().read(),
                    base.add(104).cast::<c_int>().read(),
                ],
                offset: base.add(112).cast::<f64>().read(),
                flags: base.add(120).cast::<u32>().read(),
            }
        }
    }
}

impl Drop for Geometry {
    fn drop(&mut self) {
        // SAFETY: the constructor of the class made the object, and no other value uses it.
        unsafe { (self.drop)(self.memory.as_mut_ptr()) };
    }
}

/// A dimension data object of the original. The drop calls its destructor.
pub struct Data {
    /// The object
    memory: Box<Memory>,
    /// The destructor
    drop: unsafe extern "C" fn(*mut u8),
}

impl std::fmt::Debug for Data {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Data")
            .field("address", &self.memory.as_ptr())
            .finish_non_exhaustive()
    }
}

impl Drop for Data {
    fn drop(&mut self) {
        // SAFETY: the constructor made the object, and no other value uses it.
        unsafe { (self.drop)(self.memory.as_mut_ptr()) };
    }
}

/// A numeric geometry of the original. The drop calls its destructor.
pub struct Numeric {
    /// The object
    memory: Box<Memory>,
    /// The destructor
    drop: unsafe extern "C" fn(*mut u8),
}

impl std::fmt::Debug for Numeric {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Numeric")
            .field("address", &self.memory.as_ptr())
            .finish_non_exhaustive()
    }
}

impl Numeric {
    /// Return the derivatives and the step limits.
    #[must_use]
    pub fn written(&self) -> Written {
        // SAFETY: the two vectors of the object have their size at +92 and +108, and their data at +96 and +112.
        // The functions of the original keep the data pointer correct for the size.
        unsafe {
            let base = self.memory.as_ptr();
            let read = |size_at: usize, data_at: usize| {
                let size = usize::try_from(base.add(size_at).cast::<c_int>().read()).unwrap_or_default();
                let data = base.add(data_at).cast::<*const f64>().read();
                if size == 0 || data.is_null() {
                    Vec::new()
                } else {
                    std::slice::from_raw_parts(data, size).to_vec()
                }
            };
            Written {
                values: read(92, 96),
                step_limits: read(108, 112),
            }
        }
    }
}

impl Drop for Numeric {
    fn drop(&mut self) {
        // SAFETY: the constructor made the object, and no other value uses it.
        unsafe { (self.drop)(self.memory.as_mut_ptr()) };
    }
}

/// The objects and the globals of the measure tests.
pub struct MeasureLab {
    /// The functions
    functions: MeasureFunctions,
    /// The manager globals of an active system
    globals: *mut u8,
    /// The first resolutions of the globals: linear (+88), angular (+96), and 10ε (+104)
    saved: [f64; 3],
    /// The g2 globals: a zero buffer
    g2: Box<Memory>,
    /// The derivative scales, with the angle scale at +8
    scales: Box<Memory>,
    /// The `DCM2_derivatives` object: one pointer to the scales
    derivatives: Box<*mut u8>,
}

impl std::fmt::Debug for MeasureLab {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MeasureLab")
            .field("globals", &self.globals)
            .finish_non_exhaustive()
    }
}

impl MeasureLab {
    /// Make a lab with the manager globals of the active system `ds`.
    ///
    /// # Safety
    ///
    /// `ds` must be an active system of the original, and it must stay active while the lab is active. The
    /// `.symtab` must agree with the loaded code (refer to [`Locator::get`]).
    pub unsafe fn new(functions: MeasureFunctions, ds: *mut ffi::dimension_system) -> Self {
        // SAFETY: the system is active, thus its manager (+0) and its globals (manager +48) are active objects.
        let globals = unsafe { ds.cast::<*mut u8>().read().add(48).cast::<*mut u8>().read() };
        // SAFETY: the three resolutions are `double` members of the globals.
        let saved = unsafe { [88, 96, 104].map(|at| globals.add(at).cast::<f64>().read()) };
        let mut scales = Memory::boxed();
        // SAFETY: the constructor writes 48 bytes.
        unsafe { (functions.scales_new)(scales.as_mut_ptr()) };
        let derivatives = Box::new(scales.as_mut_ptr());
        Self {
            functions,
            globals,
            saved,
            g2: Memory::boxed(),
            scales,
            derivatives,
        }
    }

    /// Return the three resolutions of the globals: linear, angular, and 10ε.
    #[must_use]
    pub fn resolutions(&self) -> [f64; 3] {
        // SAFETY: the three resolutions are `double` members of the active globals.
        unsafe { [88, 96, 104].map(|at| self.globals.add(at).cast::<f64>().read()) }
    }

    /// Write the three resolutions of the globals: linear (+88), angular (+96), and 10ε (+104).
    pub fn set_resolutions(&mut self, values: [f64; 3]) {
        for (at, value) in [88, 96, 104].into_iter().zip(values) {
            // SAFETY: the three resolutions are `double` members of the active globals.
            unsafe { self.globals.add(at).cast::<f64>().write(value) };
        }
    }

    /// Write the byte +104 of the g2 globals, which `dm_derivatives` reads.
    pub fn set_g2_byte_104(&mut self, value: bool) {
        self.g2.0[104] = u8::from(value);
    }

    /// Write a `double` of the g2 globals, for example the linear accuracy at +88.
    ///
    /// # Panics
    ///
    /// If the 8 bytes at `offset` are outside the buffer.
    pub fn set_g2_f64(&mut self, offset: usize, value: f64) {
        self.g2.0[offset..offset + 8].copy_from_slice(&value.to_ne_bytes());
    }

    /// Write a byte of the g2 globals, for example the root writes at +138.
    ///
    /// # Panics
    ///
    /// If `offset` is outside the buffer.
    pub fn set_g2_byte(&mut self, offset: usize, value: bool) {
        self.g2.0[offset] = u8::from(value);
    }

    /// Make a bond of the original: `DCM2_bond_data(g, f, d, order, v, null)` (0x2bbcb0).
    ///
    /// This constructor writes 0 into the dimension end (+24). The library makes a bond with dimension data through
    /// the constructors of a dimension end (0x2bb550 and 0x2bba30), which keep the end e at +24 and set the order to
    /// `first_dim_end(e)`. Thus, for a bond with data, the lab writes the end of the order into +24: the first end
    /// (data +32) if `order` is set, else the second end (data +40). `DCM2_bond_data::dimension_point` (0x2bdc60)
    /// reads that end, and a null end stops the original.
    #[must_use]
    pub fn bond(
        &mut self,
        g: &mut Geometry,
        f: &mut Geometry,
        data: Option<&mut Data>,
        order: bool,
        value: f64,
    ) -> Bond {
        let mut memory = Memory::boxed();
        let data = data.map_or(std::ptr::null_mut(), |d| d.memory.as_mut_ptr());
        // SAFETY: the constructor writes 328 bytes and keeps the pointers to the objects, which stay active while the
        // test uses the bond. A data pointer that is not null points to a `DCM2_dimension_data` of `Self::data`, whose
        // constructor wrote the two end pointers at +32 and +40. The bond memory has more than 32 bytes.
        unsafe {
            (self.functions.bond_new)(
                memory.as_mut_ptr(),
                g.as_mut_ptr(),
                f.as_mut_ptr(),
                data,
                order,
                value,
                std::ptr::null_mut(),
            );
            if !data.is_null() {
                let end = data.add(if order { 32 } else { 40 }).cast::<*mut u8>().read();
                assert!(
                    !end.is_null(),
                    "the dimension data of the original has no dimension end"
                );
                memory.as_mut_ptr().add(24).cast::<*mut u8>().write(end);
            }
        };
        Bond {
            memory,
            drop: self.functions.bond_drop,
        }
    }

    /// Call a root function with one argument.
    #[must_use]
    pub fn root(&self, function: RootFunction, bond: &mut Bond) -> i32 {
        // SAFETY: the function reads the bond and its objects, and writes the bond and the dimension data.
        unsafe { (self.functions.roots[function as usize])(bond.memory.as_mut_ptr()) }
    }

    /// Call `DCM2_r_p_l(bond, flag)`. The flag starts as `true` when the caller gives it.
    #[must_use]
    pub fn root_point_line(&self, bond: &mut Bond, with_flag: bool) -> (i32, Option<bool>) {
        let mut flag = true;
        let pointer: *mut bool = if with_flag { &raw mut flag } else { std::ptr::null_mut() };
        // SAFETY: as in `root`, and the function writes the flag only through a pointer that is not null.
        let root = unsafe { (self.functions.r_p_l)(bond.memory.as_mut_ptr(), pointer) };
        (root, with_flag.then_some(flag))
    }

    /// Call a construction with two arguments on the transform `t`. The result is the `TStatus`.
    ///
    /// # Safety
    ///
    /// `t` must point to an active `DCM2_transform_2d` of the original.
    #[must_use]
    pub unsafe fn construct(&self, function: Construction, bond: &mut Bond, t: *mut c_void) -> i32 {
        // SAFETY: as the caller makes sure. The function reads the bond and writes the transform.
        unsafe { (self.functions.constructions[function as usize])(bond.memory.as_mut_ptr(), t) }
    }

    /// Call `DCM2_t_l_l_a(bond, t, centre)`, with a null centre for `None`.
    ///
    /// # Safety
    ///
    /// As [`MeasureLab::construct`].
    #[must_use]
    pub unsafe fn construct_line_line_angle(&self, bond: &mut Bond, t: *mut c_void, centre: Option<[f64; 2]>) -> i32 {
        let mut centre_value = centre.unwrap_or_default();
        let pointer: *mut Vec2Raw = if centre.is_some() {
            &raw mut centre_value
        } else {
            std::ptr::null_mut()
        };
        // SAFETY: as the caller makes sure. The function reads the centre only through a pointer that is not null.
        unsafe { (self.functions.t_l_l_a)(bond.memory.as_mut_ptr(), t, pointer) }
    }

    /// Write the angle scale of the derivative scales (+8).
    pub fn set_angle_scale(&mut self, value: f64) {
        self.scales.0[8..16].copy_from_slice(&value.to_ne_bytes());
    }

    /// Make a geometry of the original.
    #[must_use]
    pub fn geometry(&mut self, shape: Shape) -> Geometry {
        let mut memory = Memory::boxed();
        let (g2, globals, f) = (self.g2.as_mut_ptr(), self.globals, self.functions);
        // SAFETY: each constructor writes fewer than 1024 bytes into the buffer, which stays at this address. It reads
        // the vectors and stores the two globals.
        let drop = unsafe {
            match shape {
                Shape::Point(p) => {
                    (f.point_new)(memory.as_mut_ptr(), &raw const p, g2, globals);
                    f.point_drop
                }
                Shape::Line(p, d) => {
                    (f.line_new)(memory.as_mut_ptr(), &raw const p, &raw const d, g2, globals);
                    f.line_drop
                }
                Shape::Circle(c, r) => {
                    (f.circle_new)(memory.as_mut_ptr(), &raw const c, r, g2, globals);
                    f.circle_drop
                }
            }
        };
        Geometry { memory, drop }
    }

    /// Make dimension data of the original on two geometries, and write the fields.
    #[must_use]
    pub fn data(&mut self, fields: DataFields, g1: &mut Geometry, g2: &mut Geometry) -> Data {
        let mut memory = Memory::boxed();
        // SAFETY: the constructor writes fewer than 1024 bytes, and it allocates the two dimension ends. The lab then
        // writes the fields at their offsets.
        unsafe {
            (self.functions.data_new)(
                memory.as_mut_ptr(),
                self.globals,
                std::ptr::null_mut(),
                std::ptr::null_mut(),
                fields.kind,
                g1.as_mut_ptr(),
                g2.as_mut_ptr(),
                0,
            );
            let base = memory.as_mut_ptr();
            base.add(48).cast::<f64>().write(fields.value);
            base.add(100).cast::<c_int>().write(fields.roots[0]);
            base.add(104).cast::<c_int>().write(fields.roots[1]);
            base.add(112).cast::<f64>().write(fields.offset);
            base.add(120).cast::<u32>().write(fields.flags);
        }
        Data {
            memory,
            drop: self.functions.data_drop,
        }
    }

    /// Make a numeric geometry of the original on a geometry, and write the fields.
    #[must_use]
    pub fn numeric(&mut self, geometry: &mut Geometry, fields: NumericFields) -> Numeric {
        let mut memory = Memory::boxed();
        let [linear, angular, _] = self.resolutions();
        // SAFETY: the constructor writes 136 bytes and allocates the two vectors. The lab then writes the fields.
        unsafe {
            (self.functions.numeric_new)(memory.as_mut_ptr(), geometry.as_mut_ptr(), linear, angular);
            let base = memory.as_mut_ptr();
            base.add(8).cast::<Vec2Raw>().write_unaligned(fields.reference);
            base.add(40).cast::<f64>().write(fields.angle_scale);
            base.add(120).write(u8::from(fields.reversed));
        }
        Numeric {
            memory,
            drop: self.functions.numeric_drop,
        }
    }

    /// `DCM2_dm_effective_value(&type, &t, root, g1, g2, data)`: the type, the target, and the return value.
    #[must_use]
    pub fn effective_value(
        &self,
        root: i32,
        g1: &mut Geometry,
        g2: &mut Geometry,
        data: &mut Data,
    ) -> (i32, f64, bool) {
        let (mut kind, mut value) = (-1, f64::NAN);
        // SAFETY: the function writes the two outputs and reads the objects.
        let valid = unsafe {
            (self.functions.effective)(
                &raw mut kind,
                &raw mut value,
                root,
                g1.as_mut_ptr(),
                g2.as_mut_ptr(),
                data.memory.as_mut_ptr(),
            )
        };
        (kind, value, valid != 0)
    }

    /// `DCM2_derivatives::dm_residual(g1, g2, data, k)`.
    #[must_use]
    pub fn residual(&self, g1: &mut Geometry, g2: &mut Geometry, data: &mut Data, k: i32) -> f64 {
        // SAFETY: the function reads the objects. `this` points to the pointer to the scales.
        unsafe {
            (self.functions.residual)(
                &raw const *self.derivatives,
                g1.as_mut_ptr(),
                g2.as_mut_ptr(),
                data.memory.as_mut_ptr(),
                k,
            )
        }
    }

    /// `DCM2_derivatives::dm_minimum_residual(g1, g2)`.
    #[must_use]
    pub fn minimum_residual(&self, g1: &mut Geometry, g2: &mut Geometry) -> f64 {
        // SAFETY: the function reads the two geometries.
        unsafe { (self.functions.minimum_residual)(&raw const *self.derivatives, g1.as_mut_ptr(), g2.as_mut_ptr()) }
    }

    /// `DCM2_dm_measured_value(T, &m, g1, g2)`: the return value and the measure. The measure starts as NaN.
    #[must_use]
    pub fn measured_value(&self, kind: i32, g1: &mut Geometry, g2: &mut Geometry) -> (bool, f64) {
        let mut m = f64::NAN;
        // SAFETY: the function writes the measure and reads the two geometries.
        let valid = unsafe { (self.functions.measured)(kind, &raw mut m, g1.as_mut_ptr(), g2.as_mut_ptr()) };
        (valid != 0, m)
    }

    /// `DCM2_derivatives::dm_derivatives(ng1, ng2, data, ρ, k, shared, concentric, equal)`: the derivatives of the two
    /// numeric geometries after the call.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub fn derivatives(
        &self,
        ng1: &mut Numeric,
        ng2: &mut Numeric,
        data: &mut Data,
        circle_root: i32,
        k: i32,
        flags: [bool; 3],
    ) -> [Written; 2] {
        // SAFETY: the function writes the vectors of the two numeric geometries and reads the data.
        unsafe {
            (self.functions.derivatives)(
                &raw const *self.derivatives,
                ng1.memory.as_mut_ptr(),
                ng2.memory.as_mut_ptr(),
                data.memory.as_mut_ptr(),
                circle_root,
                k,
                flags[0],
                flags[1],
                flags[2],
            );
        }
        [ng1.written(), ng2.written()]
    }

    /// `DCM2_derivatives::dm_minimum_derivatives(ng1, ng2)`.
    #[must_use]
    pub fn minimum_derivatives(&self, ng1: &mut Numeric, ng2: &mut Numeric) -> [Written; 2] {
        // SAFETY: the function writes the vectors of the two numeric geometries.
        unsafe {
            (self.functions.minimum_derivatives)(
                &raw const *self.derivatives,
                ng1.memory.as_mut_ptr(),
                ng2.memory.as_mut_ptr(),
            );
        }
        [ng1.written(), ng2.written()]
    }

    /// `DCM2_dm_line_line_root(g1, g2)`.
    #[must_use]
    pub fn line_line_root(&self, g1: &mut Geometry, g2: &mut Geometry) -> i32 {
        // SAFETY: the function reads the two geometries.
        unsafe { (self.functions.line_line_root)(g1.as_mut_ptr(), g2.as_mut_ptr()) }
    }

    /// `DCM2_dm_lines_root(g1, g2)`.
    #[must_use]
    pub fn lines_root(&self, g1: &mut Geometry, g2: &mut Geometry) -> i32 {
        // SAFETY: the function reads the two geometries.
        unsafe { (self.functions.lines_root)(g1.as_mut_ptr(), g2.as_mut_ptr()) }
    }

    /// `DCM2_dm_half_spaces(r1, r2, t1, t2, h1, h2, fixed)`: the return value and the two outputs. An output with
    /// `want` false gets a null pointer. An output starts as −7, a value that the function does not write.
    #[must_use]
    pub fn half_spaces(&self, r1: i32, r2: i32, types: [i32; 2], want: (bool, bool), fixed: bool) -> (bool, [i32; 2]) {
        let (mut h1, mut h2) = (-7, -7);
        let p1: *mut c_int = if want.0 { &raw mut h1 } else { std::ptr::null_mut() };
        let p2: *mut c_int = if want.1 { &raw mut h2 } else { std::ptr::null_mut() };
        // SAFETY: the function writes only the outputs with a pointer.
        let result = unsafe { (self.functions.half_spaces)(r1, r2, types[0], types[1], p1, p2, fixed) };
        (result != 0, [h1, h2])
    }

    /// `D3U_normalise(v)`.
    #[must_use]
    pub fn normalise(&self, v: [f64; 2]) -> [f64; 2] {
        let mut out = [0.0; 2];
        // SAFETY: the function reads one vector and writes one vector.
        unsafe { (self.functions.normalise)(&raw mut out, &raw const v) };
        out
    }

    /// `data.measured_circle_root(g1, g2, swap)`. With no help point, the function compares the distance of the
    /// centres with the radii `ra` of g1 and `rb` of g2.
    #[must_use]
    pub fn measured_circle_root(&self, data: &mut Data, g1: &mut Geometry, g2: &mut Geometry, swap: bool) -> i32 {
        // SAFETY: the function reads the objects. The dimension ends of the data have no help point.
        unsafe { (self.functions.circle_root)(data.memory.as_mut_ptr(), g1.as_mut_ptr(), g2.as_mut_ptr(), swap) }
    }

    /// `DCM2_dm_measured_radius(T, &m, g)`: the return value and the measure. The measure starts as NaN.
    ///
    /// The type 3 calls slot 54 of each geometry, and the types 10, 11, 27, 35, and 61 call slots of an ellipse,
    /// a pattern, or a set. Give these five types only a geometry of their class.
    #[must_use]
    pub fn measured_radius(&self, kind: i32, g: &mut Geometry) -> (bool, f64) {
        let mut m = f64::NAN;
        // SAFETY: the function writes the measure and calls one method of the geometry, or no method.
        let valid = unsafe { (self.functions.measured_radius)(kind, &raw mut m, g.as_mut_ptr()) };
        (valid != 0, m)
    }

    /// `DCM2_r_node::residual(subdiagram)` with a zero subdiagram that has the angle scale at +400.
    ///
    /// For the types 3, 10, 11, 35, and 39, the original calls `use_gnode` (0xab0460), which reads the solver record
    /// of the g node (+296, then +60). A g node before its first solve has no record. Then the lab gives the g node a
    /// zero record during the call, thus `use_gnode` gives the node itself, and the lab sets the null pointer again
    /// after the call. A record with an index that is not 0 makes `use_gnode` read the subdiagram, thus the function
    /// returns `None` with no call.
    ///
    /// # Safety
    ///
    /// `r` must be an active r node of the original with one bond, which the caller does not use during the call.
    #[must_use]
    pub unsafe fn r_node_residual(&self, r: *mut c_void, angle_scale: f64) -> Option<f64> {
        let mut subdiagram = Memory::boxed();
        subdiagram.0[400..408].copy_from_slice(&angle_scale.to_ne_bytes());
        let mut record = Memory::boxed();
        // SAFETY: the r node is active (the caller makes sure), thus its g node and the member +296 are active. The
        // zero record has more than 64 bytes, and the function reads only its +60. The pointer goes back after the
        // call. The function reads only +400 of the subdiagram for these g nodes.
        unsafe {
            let parts = r_node_parts(r);
            if parts.solver_index.is_some_and(|index| index != 0) {
                return None;
            }
            let member = parts.g_node.cast::<u8>().add(296).cast::<*mut u8>();
            let saved = member.read();
            if saved.is_null() {
                member.write(record.as_mut_ptr());
            }
            let residual = (self.functions.r_residual)(r, subdiagram.as_mut_ptr());
            member.write(saved);
            Some(residual)
        }
    }

    /// `DCM2_g_node::dcm_order_criterion_calc(b)` on `a`.
    ///
    /// # Safety
    ///
    /// `a` and `b` must be active g nodes of the original.
    #[must_use]
    pub unsafe fn g_node_criterion(&self, a: *mut c_void, b: *mut c_void) -> i32 {
        // SAFETY: as the caller makes sure.
        unsafe { (self.functions.g_criterion)(a, b) }
    }
}

impl Drop for MeasureLab {
    fn drop(&mut self) {
        self.set_resolutions(self.saved);
    }
}
