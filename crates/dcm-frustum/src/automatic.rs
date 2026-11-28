//! The callbacks of auto-constrain, auto-dimension, and deduce: group [`crate::groups::Group::Automatic`].
//!
//! The functions `DCM_autoconstrain`, `DCM_autodimension`, and `DCM_deduce_constraints0` thru `4` ask the application
//! for the weights of the candidates, and tell it the constraints, the dimensions, and the classes that they find. The
//! application then adds what it wants with the add functions. The core has no port of these functions yet: `dcm-capi`
//! gives them as stubs. Thus [`crate::app::Application`] does not include [`Automatic`], as for
//! [`crate::app::ValueOutput`]. The task that ports the first caller adds it.
//!
//! # The arguments (measured)
//!
//! The callers give the g nodes of the library first, then the application pointers of the same geometries
//! (`DCM2_autocon_output_equiv_class`, 0x298ee0, and `DCM2_dimension::autocon_weight`, 0x380c70). The two weights of
//! auto-dimension get the application pointers only (`DCM2_dimension::autodim_weight`, 0x380af0). A g node of a
//! method is `None` for a null pointer, and a missing geometry has the null application pointer. Each help point is
//! `None` for a null pointer: the method of `DCM2_application_frustum` copies two values from it into a local buffer
//! (for example `automatic_constraint`, 0x54bdf0). The library does not read a value back from these buffers.
//!
//! # The answers
//!
//! The eight fields with no default return `()` in C, and the library does not read the result (notes, section 13.2).
//! Their methods return [`Unregistered`] for an application with no function, which is the default body: then the
//! original sends "unregistered frustum function" and calls the null field (notes, section 12.3). The four weight
//! fields have a default of the original that returns 0.0. `DCM2_idimension_system::check_and_add_constraint`
//! (0x29b690) keeps a candidate constraint only if its weight is not less than minus the value at manager globals
//! +96.

use dcm_types::AppPtr;
use dcm_types::enums::DType;
use dcm_types::ffi;
use dcm_types::handles::GNode;

/// A help point or a direction of a call: two values, or `None` for a null pointer.
pub type Vector = Option<[f64; 2]>;

/// The answer of a method of [`Automatic`] for a field with no function. The original has no default for the field:
/// it sends "unregistered frustum function" to the message callbacks and then calls the null field (notes, section
/// 12.3).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Unregistered;

/// The library asks for the weights of the candidates of auto-constrain and auto-dimension, and tells the application
/// the results of auto-constrain, auto-dimension, and deduce. Refer to the module documentation.
pub trait Automatic {
    /// Return the weight of a candidate dimension: the type, the value, the application pointers of the two
    /// geometries, two help points, and two values. Field `autodim_weight` (104), method 0x549e00, default 0x541080
    /// (0.0). `DCM2_dimension::autodim_weight` (0x380af0) gives no help point and the values 0.0.
    fn autodim_weight(
        &self,
        d_type: DType,
        value: f64,
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let _ = (d_type, value, apps, points, values);
        0.0
    }

    /// Return the weight of a candidate directed dimension: the `DCM_directed_type`, the value, the application
    /// pointers of the two geometries, the direction, the application pointer of the line of the direction
    /// (`DCM2_directed_dimension::ext_g_pointer`), two help points, and two values. Field `autodim_dir_weight` (105),
    /// method 0x54a0e0, default 0x541090 (0.0).
    #[expect(clippy::too_many_arguments, reason = "the arguments of the C field")]
    fn autodim_dir_weight(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        apps: [AppPtr; 2],
        direction: Vector,
        line: AppPtr,
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let _ = (kind, value, apps, direction, line, points, values);
        0.0
    }

    /// Receive a dimension that the auto-dimension proposes: the type, the value, the g nodes and the application
    /// pointers of the two geometries, two help points, and two values. A radius has no second geometry. Field
    /// `automatic_dimension` (106), method 0x54c0f0, no default. `DCM2_dimension::output_auto_dimension` (0x380ba0)
    /// makes the call.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn automatic_dimension(
        &self,
        d_type: DType,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let _ = (d_type, value, nodes, apps, points, values);
        Err(Unregistered)
    }

    /// Receive a directed dimension that the auto-dimension proposes: the `DCM_directed_type`, the value, the g nodes
    /// and the application pointers of the two geometries, the direction, the g node and the application pointer of
    /// the line of the direction (`ext_gnode_pointer` and `ext_g_pointer` of `DCM2_directed_dimension`, 0x381720), two
    /// help points, and two values. Field `automatic_dir_dimension` (107), method 0x54c420, no default.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    #[expect(clippy::too_many_arguments, reason = "the arguments of the C field")]
    fn automatic_dir_dimension(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        direction: Vector,
        line: (Option<GNode>, AppPtr),
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let _ = (kind, value, nodes, apps, direction, line, points, values);
        Err(Unregistered)
    }

    /// Return the weight of a candidate constraint on two geometries: the type, the g nodes and the application
    /// pointers, two help points, and two values. Field `autocon_weight` (108), method 0x54ba60, default 0x5410a0
    /// (0.0). The library asks for the types `COINCIDENT` (on two geometries of different types), `TANGENT`, and
    /// `NORMAL` (`check_and_add_constraint`, 0x29b690).
    fn autocon_weight(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let _ = (d_type, nodes, apps, points, values);
        0.0
    }

    /// Return the weight of a candidate constraint on three geometries, for example a `SYMMETRIC` constraint with its
    /// axis last: the type, the g nodes, and the application pointers. Field `autocon_weight3` (109), method 0x54a410,
    /// default 0x5410b0 (0.0).
    fn autocon_weight3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
        let _ = (d_type, nodes, apps);
        0.0
    }

    /// Receive a class of geometries that the auto-constrain gives one constraint type, for example a set of parallel
    /// lines: the type, the g nodes, and the application pointers, one of each for each geometry. Field
    /// `automatic_class` (110), method 0x54a6b0, no default. `DCM2_autocon_output_equiv_class` (0x298ee0) makes the
    /// call.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn automatic_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps);
        Err(Unregistered)
    }

    /// Receive a constraint that the auto-constrain proposes on two geometries, with the arguments of
    /// [`Self::autocon_weight`]. Field `automatic_constraint` (111), method 0x54bdf0, no default.
    /// `DCM2_dimension::output_auto_constraint` (0x380d40) makes the call.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn automatic_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps, points, values);
        Err(Unregistered)
    }

    /// Receive a constraint that the auto-constrain proposes on three geometries, with the arguments of
    /// [`Self::autocon_weight3`]. Field `automatic_constraint3` (112), method 0x54a8a0, no default.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn automatic_constraint3(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
    ) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps);
        Err(Unregistered)
    }

    /// Receive a class of geometries that the deduce finds, as for [`Self::automatic_class`]. Field `deduced_class`
    /// (113), method 0x54aae0, no default. `DCM2_deduce::output_equivalence_classes` (0x34d660) makes the call.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn deduced_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps);
        Err(Unregistered)
    }

    /// Receive a constraint that the deduce finds on two or three geometries: the type, the g nodes and the
    /// application pointers (a symmetric constraint has its axis last, and a missing third geometry is `None` and
    /// null), two help points, and two values. Field `deduced_constraint` (114), method 0x54acd0, no default.
    /// `DCM2_deduce::output_deduced_constraint` (0x34d970) makes the call.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn deduced_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps, points, values);
        Err(Unregistered)
    }

    /// Receive a constraint that the deduce finds on four geometries, for example an `EQUAL_DISTANCE`: the type, the
    /// g nodes, and the application pointers. Field `deduced_constraint4` (115), method 0x54af90, no default.
    ///
    /// # Errors
    ///
    /// [`Unregistered`] if the application has no function for the field: the default.
    fn deduced_constraint4(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 4],
        apps: [AppPtr; 4],
    ) -> Result<(), Unregistered> {
        let _ = (d_type, nodes, apps);
        Err(Unregistered)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An application with no function for the twelve fields.
    struct Empty;
    impl Automatic for Empty {}

    #[test]
    fn the_defaults_are_the_weight_zero_and_no_registration() {
        let null = [AppPtr::NULL; 2];
        let d = DType::Coincident;
        assert_eq!(
            Empty
                .autodim_weight(DType::Distance, 1.0, null, [None; 2], [0.0; 2])
                .to_bits(),
            0
        );
        let kind = ffi::DCM_directed_type(1);
        let direction = Some([1.0, 0.0]);
        assert_eq!(
            Empty
                .autodim_dir_weight(kind, 1.0, null, direction, AppPtr::NULL, [None; 2], [0.0; 2])
                .to_bits(),
            0
        );
        assert_eq!(
            Empty.autocon_weight(d, [None; 2], null, [None; 2], [0.0; 2]).to_bits(),
            0
        );
        assert_eq!(Empty.autocon_weight3(d, [None; 3], [AppPtr::NULL; 3]).to_bits(), 0);
        let answers = [
            Empty.automatic_dimension(DType::Distance, 1.0, [None; 2], null, [None; 2], [0.0; 2]),
            Empty.automatic_dir_dimension(
                kind,
                1.0,
                [None; 2],
                null,
                None,
                (None, AppPtr::NULL),
                [None; 2],
                [0.0; 2],
            ),
            Empty.automatic_class(d, &[], &[]),
            Empty.automatic_constraint(d, [None; 2], null, [None; 2], [0.0; 2]),
            Empty.automatic_constraint3(d, [None; 3], [AppPtr::NULL; 3]),
            Empty.deduced_class(d, &[], &[]),
            Empty.deduced_constraint(d, [None; 3], [AppPtr::NULL; 3], [None; 2], [0.0; 2]),
            Empty.deduced_constraint4(d, [None; 4], [AppPtr::NULL; 4]),
        ];
        assert_eq!(answers, [Err(Unregistered); 8]);
    }

    #[test]
    fn an_application_with_a_function_answers_for_it() {
        /// An application with a class callback and a weight.
        struct Classes;
        impl Automatic for Classes {
            fn automatic_class(&self, _: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
                assert_eq!(nodes.len(), apps.len());
                Ok(())
            }
            fn autocon_weight3(&self, _: DType, _: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
                if apps.iter().any(|app| app.is_null()) {
                    -1.0
                } else {
                    2.0
                }
            }
        }
        let g = GNode::new(1).expect("1 is not 0");
        assert_eq!(
            Classes.automatic_class(DType::Parallel, &[g], &[AppPtr::from_addr(8)]),
            Ok(())
        );
        assert_eq!(
            Classes.deduced_class(DType::Parallel, &[g], &[AppPtr::from_addr(8)]),
            Err(Unregistered)
        );
        let apps = [AppPtr::from_addr(8), AppPtr::from_addr(16), AppPtr::NULL];
        assert_eq!(
            Classes.autocon_weight3(DType::Symmetric, [Some(g); 3], apps).to_bits(),
            (-1.0_f64).to_bits()
        );
    }
}
