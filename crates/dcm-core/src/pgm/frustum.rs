//! The PGM frustum: the frustum functions that the profile manager answers for the nodes that the PGM interface adds.
//!
//! # The original
//!
//! The slots 8 thru 10 (`add_d`), 21 (`add_e`), and 27 (`add_g`) of the interface add a node with the PGM flag.
//! `DCM2_frustum_wrapper` (0x55cdd0 thru 0x560f50) takes that flag as its last `bool`: with the flag, it calls the
//! profile manager of the application (manager globals +344, the object of slot 2 of the interface) in place of the
//! application frustum (manager globals +208), with the same arguments. Thus the PGM frustum is not a second object:
//! it is a part of the virtual table of `DCM2_pgm_itf`. Each node keeps its flag:
//!
//! - A geometry (`DCM2_geometry_freedom`): the word +32 has the bit 0 (`app_frustum`), the bit 1 (`pgm_frustum`), and
//!   the bit 2 (`pgm_managed`). +40 is the application frustum pointer and +48 the PGM frustum pointer. The add of
//!   slot 27 makes the geometry with `make_geometry_data(…, pgm)` (0x5e4750), whose end calls `switch_to_pgm_frustum`
//!   (0x5b39d0: +48 gets +40, +40 gets null, and the word gets the bit 1 in place of the bit 0) and
//!   `set_pgm_managed(true)` (0x5b3a10). A reader of the geometry (for example `DCM2_point::update_cached_value`,
//!   0x5b8040) asks the application frustum with +40 when the bit 0 is set, else the PGM frustum with +48 when the bit
//!   1 is set, else nothing. `DCM2_geometry_freedom::internal` (0x5b06f0 for the base) is the test `+32 == 0`.
//! - An equation: the bit 2 of the flag word of `DCM2_linear_equation` (+20). The type is 0 with no callback, and the
//!   wrapper sends no status, no satisfied status, and no residual.
//! - A dimension: the bit 0x20 of the flag word of `DCM2_dimension_data` (+120).
//!
//! # The port
//!
//! [`PgmFrustum`] is the trait of these slots of the profile manager, as `dcm_frustum::app::Application` is the trait
//! of the application frustum. [`super::ProfileManager`] has it as a supertrait, thus the profile manager that slot 2
//! registers ([`super::Pgm::register`]) is also the PGM frustum, as in the original: the core has no global state and
//! no second registration. [`PgmBits`] holds the PGM part of the word +32 and the pointer +48 of a geometry
//! ([`crate::system::nodes::Geometry::pgm`]). The bit 0 stays [`crate::system::nodes::Geometry::internal`] (`true`
//! for a clear bit 0). A method is in the trait only when a path of the port calls its slot.

use dcm_types::AppPtr;
use dcm_types::handles::AnyNode;

/// The PGM part of the frustum word +32 and the PGM frustum pointer +48 of a geometry (`DCM2_geometry_freedom`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PgmBits {
    /// The PGM frustum pointer (+48): `switch_to_pgm_frustum` and `register_geometry` (slot 31) write it
    pub pointer: AppPtr,
    /// The bit 1 of +32 (`pgm_frustum`): a reader asks the PGM frustum when the bit 0 is clear
    pub frustum: bool,
    /// The bit 2 of +32 (`pgm_managed`)
    pub managed: bool,
}

impl Default for PgmBits {
    /// The bits of a geometry with no PGM frustum: the constructor of `DCM2_geometry_freedom` (0x5b38e0) writes +48
    /// = null, and the word +32 gets only the bit 0 (or 0 for an internal geometry).
    fn default() -> Self {
        Self {
            pointer: AppPtr::NULL,
            frustum: false,
            managed: false,
        }
    }
}

impl PgmBits {
    /// The bits of `switch_to_pgm_frustum` (0x5b39d0) and `set_pgm_managed(true)` (0x5b3a10) of the add of slot 27:
    /// the PGM frustum pointer `pointer`, the bit 1, and the bit 2.
    #[must_use]
    pub const fn added(pointer: AppPtr) -> Self {
        Self {
            pointer,
            frustum: true,
            managed: true,
        }
    }

    /// Return `true` if the bits 1 and 2 are clear: with a clear bit 0, the word +32 is 0
    /// (`DCM2_geometry_freedom::internal`).
    #[must_use]
    pub const fn is_clear(&self) -> bool {
        !self.frustum && !self.managed
    }
}

/// The slots of the profile manager that `DCM2_frustum_wrapper` calls with the PGM flag. Each method names its slot
/// and the function of the wrapper. `frustum` is the PGM frustum pointer of the node.
pub trait PgmFrustum {
    /// Slot 53: `DCM2_frustum_wrapper::g_identify` (0x55cdd0), the `DCM_g_type` of a geometry as a C `int`.
    fn pgm_g_identify(&self, frustum: AppPtr) -> i32;

    /// Slot 54: `DCM2_frustum_wrapper::point_point` (0x55ce10), the position of a point.
    fn pgm_point_point(&self, frustum: AppPtr) -> [f64; 2];

    /// Slot 55: `DCM2_frustum_wrapper::line_point` (0x55ce50), a point of a line.
    fn pgm_line_point(&self, frustum: AppPtr) -> [f64; 2];

    /// Slot 56: `DCM2_frustum_wrapper::line_direction` (0x55ce90), the direction of a line.
    fn pgm_line_direction(&self, frustum: AppPtr) -> [f64; 2];

    /// Slot 57: `DCM2_frustum_wrapper::circle_centre` (0x55ced0), the center of a circle.
    fn pgm_circle_centre(&self, frustum: AppPtr) -> [f64; 2];

    /// Slot 58: `DCM2_frustum_wrapper::circle_radius` (0x55cf10), the radius of a circle.
    fn pgm_circle_radius(&self, frustum: AppPtr) -> f64;

    /// Slot 31: `DCM2_frustum_wrapper::transform` (0x55e2c0), the output transform of a geometry, as the rows of the
    /// `DCM2_transform_2d` of the library.
    fn pgm_transform(&self, matrix: &[[f64; 3]; 3], frustum: AppPtr);

    /// Slot 63: the transform bias of a geometry (`pgm_g_transform_bias` 0x55df20, `g_transform_bias_handled_by_pgm`
    /// 0x55de70, and `g_transform_bias` 0x55dfb0 with the flag): 1 for `DCM_TRANSFORM_BIAS_CHANGE`, 2 for
    /// `DCM_TRANSFORM_BIAS_DONT_CHANGE`, and each other value for no answer.
    fn pgm_g_transform_bias(&self, frustum: AppPtr) -> i32;

    /// Slot 67: `DCM2_frustum_wrapper::dimension_type` (0x55e350), the `DCM_d_type` of a dimension as a C `int`.
    fn pgm_dimension_type(&self, frustum: AppPtr) -> i32;

    /// Slot 69: `DCM2_frustum_wrapper::dimension_value` (0x55e390), the status (0 for success) and the value.
    fn pgm_dimension_value(&self, frustum: AppPtr) -> (i32, f64);

    /// Slot 70: `DCM2_frustum_wrapper::dimension_rigid` (0x55e8a0). The wrapper gives the slot a buffer with 0 and
    /// returns the buffer: the result is the value that the slot writes, or `None` for no write.
    fn pgm_dimension_rigid(&self, frustum: AppPtr) -> Option<i32>;

    /// Slot 83: `DCM2_frustum_wrapper::tangent_alignment` (0x55d400), the `DCM_tan_alignment` as a C `int`.
    fn pgm_tangent_alignment(&self, frustum: AppPtr) -> i32;

    /// The slots 85 (a dimension), 86 (a SYMMETRIC), and 87 (a circular pattern) of
    /// `DCM2_frustum_wrapper::dimension_alignment` (0x55d590): the answer as a C `int`, before the filters of the
    /// wrapper.
    fn pgm_dimension_alignment(&self, slot: usize, frustum: AppPtr) -> i32;

    /// The slots 88 (an EQUAL_DISTANCE, the type 13) and 89 (each other type) of
    /// `DCM2_frustum_wrapper::dimension_half_space` (0x560f50), with the PGM frustum pointers of the two geometries.
    /// The wrapper gives two buffers with `DCM_HALF_SPACE_NOT_SPECIFIED` (0): the result is the two values that the
    /// slot writes, or `None` for no write.
    fn pgm_dimension_half_space(
        &self,
        slot: usize,
        frustum: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (Option<i32>, Option<i32>);

    /// Slot 25: `DCM2_high_frustum_wrapper::erased_node` (0x61d530 for a g node, 0x61d6e0 for a d node), with the
    /// `DCM_node_type` value `kind`, the node, and its frustum pointer.
    fn pgm_erased_node(&self, kind: i32, node: AnyNode, frustum: AppPtr);
}
