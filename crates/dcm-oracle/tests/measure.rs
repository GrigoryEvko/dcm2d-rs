//! Compare the measure layer of `dcm-core` with the original, bit for bit: the residuals, the derivatives, the
//! roots, and the half spaces.
//!
//! The objects of the original come from its constructors (refer to `dcm_oracle::measure`). The port gets the values
//! that the methods of the original give for the same objects.

use d3u::geom::Vec2;
use dcm_core::measure::residual::{dm_effective_value, dm_measured_value, dm_minimum_residual, dm_residual};
use dcm_core::measure::roots::CircleRoot;
use dcm_core::model::dimension::DimensionData;
use dcm_core::model::geometry::GeometryValue;
use dcm_core::model::kinds::ConstraintKind;
use dcm_oracle::measure::{DataFields, Geometry, MeasureFunctions, MeasureLab, Shape};
use dcm_oracle::model::app_pointer;
use dcm_oracle::{Oracle, acquire};
use dcm_types::ffi;

/// A system of the original, which the drop deletes.
struct System<'a> {
    /// The oracle
    oracle: &'a Oracle,
    /// The system
    ds: *mut ffi::dimension_system,
}

impl<'a> System<'a> {
    /// Make a system with the default resolutions and no callbacks.
    fn new(oracle: &'a Oracle) -> Self {
        // SAFETY: the function gets an opaque application pointer.
        let ds = unsafe { (oracle.api().dimension_system1)(app_pointer(0)) };
        assert!(!ds.is_null(), "the original gave no dimension system");
        Self { oracle, ds }
    }
}

impl Drop for System<'_> {
    fn drop(&mut self) {
        // SAFETY: the system is active, and no value uses it after the drop.
        unsafe { (self.oracle.api().delete_dimension_system)(self.ds) };
    }
}

/// Return the value of a geometry of the original in the form of the port: the values of slots 169, 51, 52, and 54.
fn port_value(g: &Geometry) -> GeometryValue {
    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
    match g.kind() {
        0 => GeometryValue::Point { position: v(g.value()) },
        1 => GeometryValue::Line {
            point: v(g.line_base_point()),
            direction: v(g.line_direction()),
        },
        _ => GeometryValue::Circle {
            centre: v(g.value()),
            radius: g.circle_radius(),
        },
    }
}

/// Make the dimension data of the port with the fields of the original.
fn port_data(fields: &DataFields) -> DimensionData {
    let mut data = DimensionData::new(ConstraintKind(fields.kind), false, fields.value, 0, None, None);
    data.roots = fields.roots;
    data.offset = fields.offset;
    data.flags = fields.flags;
    data
}

/// The objects of the original keep the constructor values, and four functions agree on fixed inputs.
#[test]
fn the_objects_and_four_functions_agree_on_fixed_inputs() {
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = MeasureFunctions::load(&oracle).expect("find the measure functions");
    let system = System::new(&oracle);
    // SAFETY: the system stays active for the lab.
    let mut lab = unsafe { MeasureLab::new(functions, system.ds) };
    let mut point = lab.geometry(Shape::Point([3.0, 4.0]));
    let mut line = lab.geometry(Shape::Line([1.0, 2.0], [3.0, 4.0]));
    let mut circle = lab.geometry(Shape::Circle([-1.0, 0.5], 2.5));
    assert_eq!((point.kind(), line.kind(), circle.kind()), (0, 1, 2));
    assert_eq!(point.value(), [3.0, 4.0]);
    assert_eq!(line.line_base_point(), [1.0, 2.0]);
    assert_eq!(line.line_direction(), [0.6, 0.8]);
    assert_eq!((circle.value(), circle.circle_radius()), ([-1.0, 0.5], 2.5));
    let [linear, angular, zero] = lab.resolutions();
    eprintln!("the resolutions of a default system: {linear:e} {angular:e} {zero:e}");

    let fields = DataFields {
        kind: 0,
        value: 7.0,
        roots: [4, 4],
        offset: 0.0,
        flags: 0x2000_0003,
    };
    let mut data = lab.data(fields, &mut point, &mut circle);
    let (pv, cv) = (port_value(&point), port_value(&circle));
    let theirs = lab.effective_value(4, &mut point, &mut circle, &mut data);
    let ours = dm_effective_value(&port_data(&fields), CircleRoot(4), &pv, &cv, linear);
    assert_eq!(
        (theirs.0, theirs.1.to_bits(), theirs.2),
        (ours.kind.0, ours.value.to_bits(), ours.valid)
    );
    for k in 0..3 {
        let theirs = lab.residual(&mut point, &mut circle, &mut data, k);
        let ours = dm_residual(&pv, &cv, ConstraintKind(0), fields.roots[1], k, zero);
        assert_eq!(theirs.to_bits(), ours.to_bits(), "k = {k}");
    }
    let lv = port_value(&line);
    assert_eq!(
        lab.minimum_residual(&mut point, &mut circle).to_bits(),
        dm_minimum_residual(&pv, &cv).to_bits()
    );
    let theirs = lab.measured_value(0, &mut point, &mut line);
    let ours = dm_measured_value(ConstraintKind(0), &pv, &lv, angular);
    assert_eq!(
        (theirs.0, theirs.1.to_bits()),
        (ours.is_some(), ours.unwrap_or(0.0).to_bits())
    );
}
