//! Compare the measure layer of `dcm-core` with the original, bit for bit: the residuals, the derivatives, the
//! roots, and the half spaces.
//!
//! The objects of the original come from its constructors (refer to `dcm_oracle::measure`). The port gets the values
//! that the methods of the original give for the same objects: the position and the centre of slot 169, the line
//! point of slot 51, the normalised direction of slot 52, and the radius of slot 54.
//!
//! Each property runs 10,000 cases with a constant seed, and a second run adds NaN and infinite values. The
//! comparison uses the bits of each value, and all NaN values are equal unless `DCM_ORACLE_STRICT_NAN` is set. Each
//! property counts the cases of each branch. Run a property with `--nocapture` to see the counts.
//!
//! An ignored test shows a difference between the original and the port. Its reason tells the cause.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::sync::Mutex;

use d3u::geom::Vec2;
use dcm_core::construct::geometry::{BondGeometry, ViewContext};
use dcm_core::measure::derivative::{
    COMPONENTS, DerivativeContext, DerivativeRow, GeometryDerivatives, NumericGeometry, dm_derivatives,
    dm_minimum_derivatives, normalise,
};
use dcm_core::measure::residual::{
    dm_effective_value, dm_measured_value, dm_minimum_residual, dm_residual, measured_radius,
};
use dcm_core::measure::roots::{CircleRoot, LineRoot, lines_relation, pair_half_spaces};
use dcm_core::model::dimension::DimensionData;
use dcm_core::model::geometry::GeometryValue;
use dcm_core::model::kinds::{ConstraintKind, GeometryKind};
use dcm_core::model::view::ApplyState;
use dcm_core::system::circle_root::measured_circle_root;
use dcm_oracle::api::DcmApi;
use dcm_oracle::measure::{DataFields, Geometry, MeasureFunctions, MeasureLab, NumericFields, Shape, Written};
use dcm_oracle::model::app_pointer;
use dcm_oracle::{Oracle, acquire};
use dcm_types::ffi;
use proptest::prelude::*;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// The stack size of the thread of a property. The shrink of a large input can use more than 2 MiB.
const STACK: usize = 64 << 20;

/// The environment variable that makes the comparisons also compare the sign and the payload of a NaN.
const STRICT_NAN_VARIABLE: &str = "DCM_ORACLE_STRICT_NAN";

// The fixture.

/// Open the original and find the measure functions, or `None` if the original is not available.
fn functions() -> Option<(Oracle, MeasureFunctions)> {
    let oracle = acquire().expect("open the original library")?;
    let functions = MeasureFunctions::load(&oracle).expect("find the measure functions of the original");
    Some((oracle, functions))
}

/// A system of the original for the globals of a lab. The drop deletes it.
struct LabSystem {
    /// The C functions
    api: DcmApi,
    /// The system
    ds: *mut ffi::dimension_system,
}

impl LabSystem {
    /// Make a system with the default resolutions and no callbacks.
    fn new(api: DcmApi) -> Self {
        // SAFETY: the function gets an opaque application pointer.
        let ds = unsafe { (api.dimension_system1)(app_pointer(0)) };
        assert!(!ds.is_null(), "the original gave no dimension system");
        Self { api, ds }
    }
}

impl Drop for LabSystem {
    fn drop(&mut self) {
        // SAFETY: the system is active, and no value uses it after the drop.
        unsafe { (self.api.delete_dimension_system)(self.ds) };
    }
}

/// Run `property` with a lab on a thread with a large stack. The lab and its system belong to that thread.
fn with_lab(property: impl FnOnce(&RefCell<MeasureLab>) + Send) {
    let Some((oracle, functions)) = functions() else {
        return;
    };
    let api = *oracle.api();
    on_large_stack(move || {
        let system = LabSystem::new(api);
        // SAFETY: the system stays active for the lab, which the end of this block drops first.
        let lab = RefCell::new(unsafe { MeasureLab::new(functions, system.ds) });
        property(&lab);
        drop(lab);
        drop(system);
    });
    drop(oracle);
}

/// Run `property` on a thread with a stack of [`STACK`] bytes, and give its panic to the caller.
fn on_large_stack(property: impl FnOnce() + Send) {
    let result = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(STACK)
            .spawn_scoped(scope, property)
            .expect("start the thread of the property")
            .join()
    });
    if let Err(payload) = result {
        std::panic::resume_unwind(payload);
    }
}

/// Run a property with a constant seed and [`CASES`] cases, and panic with the smallest input that gives an error.
fn check<S: Strategy>(strategy: &S, test: impl Fn(S::Value) -> Result<(), TestCaseError>)
where
    S::Value: std::fmt::Debug,
{
    let config = Config {
        cases: CASES,
        failure_persistence: None,
        ..Config::default()
    };
    let mut runner = TestRunner::new_with_rng(config, TestRng::deterministic_rng(RngAlgorithm::ChaCha));
    if let Err(error) = runner.run(strategy, test) {
        panic!("{error}");
    }
}

/// Make a test error from a difference.
fn verdict(difference: Option<String>) -> Result<(), TestCaseError> {
    difference.map_or(Ok(()), |text| Err(TestCaseError::fail(text)))
}

/// Return the bits of a value. A NaN gives one pattern unless [`STRICT_NAN_VARIABLE`] is set.
fn bits(value: f64) -> u64 {
    if value.is_nan() && std::env::var_os(STRICT_NAN_VARIABLE).is_none() {
        f64::NAN.to_bits()
    } else {
        value.to_bits()
    }
}

/// Return `true` if two lists of values have the same bits.
fn same(a: &[f64], b: &[f64]) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| bits(*x) == bits(*y))
}

/// The counts of the cases of a property, by a name.
#[derive(Default)]
struct Tally(Mutex<BTreeMap<String, usize>>);

impl Tally {
    /// Add one to the count of `name`.
    fn add(&self, name: impl Into<String>) {
        *self
            .0
            .lock()
            .expect("the lock of the tally")
            .entry(name.into())
            .or_default() += 1;
    }

    /// Print the counts, and panic if a count in `minimums` is less than its minimum.
    fn report(&self, what: &str, minimums: &[(&str, usize)]) {
        let counts = self.0.lock().expect("the lock of the tally");
        eprintln!("{what}: {counts:?}");
        for &(name, minimum) in minimums {
            let count = counts.get(name).copied().unwrap_or_default();
            assert!(
                count >= minimum,
                "{what}: the count of \"{name}\" is {count}, less than {minimum}"
            );
        }
    }
}

// The conversions to the port.

/// Make a vector of the port.
fn vec2(p: [f64; 2]) -> Vec2 {
    Vec2::new(p[0], p[1])
}

/// Return the value of a geometry of the original in the form of the port: the values of slots 169, 51, 52, and 54.
fn port_value(g: &Geometry) -> GeometryValue {
    match g.kind() {
        0 => GeometryValue::Point {
            position: vec2(g.value()),
        },
        1 => GeometryValue::Line {
            point: vec2(g.line_base_point()),
            direction: vec2(g.line_direction()),
        },
        _ => GeometryValue::Circle {
            centre: vec2(g.value()),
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

/// Return the name of a geometry kind for the counts.
fn kind_name(shape: &Shape) -> &'static str {
    match shape {
        Shape::Point(_) => "point",
        Shape::Line(..) => "line",
        Shape::Circle(..) => "circle",
    }
}

/// Return the name of a pair of shapes for the counts.
fn pair_name(a: &Shape, b: &Shape) -> String {
    format!("{} {}", kind_name(a), kind_name(b))
}

// The strategies.

/// The special values: -0.0, ±1, and values near the tolerances. With `nan`, also NaN and the two infinities.
fn specials(nan: bool) -> Vec<f64> {
    let mut values = vec![-0.0, 1.0, -1.0, 1e-300, 1e-8, -1e-8, 2.2e-15, 1e-11, 1e150];
    if nan {
        values.extend([f64::NAN, f64::INFINITY, f64::NEG_INFINITY]);
    }
    values
}

/// A coordinate or a value.
fn number(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        5 => -10.0..10.0_f64,
        2 => -1.0e3..1.0e3_f64,
        1 => -1.0e-7..1.0e-7_f64,
        1 => Just(0.0),
        1 => prop::sample::select(specials(nan)),
    ]
}

/// A radius: usually positive, but also 0, negative, or special.
fn radius(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        6 => 0.0..10.0_f64,
        1 => -10.0..0.0_f64,
        1 => prop::sample::select(specials(nan)),
    ]
}

/// A vector.
fn vector(nan: bool) -> impl Strategy<Value = [f64; 2]> + Clone {
    [number(nan), number(nan)]
}

/// A shape of the kind 0 (point), 1 (line), or 2 (circle).
fn shape(kind: u8, nan: bool) -> BoxedStrategy<Shape> {
    match kind {
        0 => vector(nan).prop_map(Shape::Point).boxed(),
        1 => (vector(nan), vector(nan)).prop_map(|(p, d)| Shape::Line(p, d)).boxed(),
        _ => (vector(nan), radius(nan))
            .prop_map(|(c, r)| Shape::Circle(c, r))
            .boxed(),
    }
}

/// The small changes of a near pair: zero and values near the tolerances.
static NEAR: [f64; 8] = [0.0, 1e-15, -1e-12, 1e-9, -1e-8, 2e-8, 1e-11, -3e-16];

/// Return the centre or the base point of a shape.
fn anchor(shape: &Shape) -> [f64; 2] {
    match *shape {
        Shape::Point(p) | Shape::Line(p, _) | Shape::Circle(p, _) => p,
    }
}

/// Make the second shape of a pair near the first: the same anchor, the same or the opposite direction, or a radius
/// with a small change. `relation` selects the change: 0 none, 1 the anchor, 2 the direction, 3 the radius.
fn near(first: &Shape, second: Shape, relation: u8, delta: f64, sign: f64) -> Shape {
    let shifted = |p: [f64; 2]| [p[0] + delta, p[1]];
    match (relation, second) {
        (1, Shape::Point(_)) => Shape::Point(shifted(anchor(first))),
        (1, Shape::Line(_, d)) => Shape::Line(shifted(anchor(first)), d),
        (1, Shape::Circle(_, r)) => Shape::Circle(shifted(anchor(first)), r),
        (2, Shape::Line(p, _)) => match first {
            Shape::Line(_, d) => Shape::Line(p, [d[0] * sign, d[1] * sign + delta]),
            _ => second,
        },
        (3, Shape::Circle(c, _)) => match first {
            Shape::Circle(_, r) => Shape::Circle(c, r + delta),
            _ => second,
        },
        _ => second,
    }
}

/// A pair of shapes with kinds from `kinds`, frequently near each other.
fn pair(kinds: &'static [u8], nan: bool) -> impl Strategy<Value = (Shape, Shape)> {
    (prop::sample::select(kinds), prop::sample::select(kinds))
        .prop_flat_map(move |(k1, k2)| {
            (
                shape(k1, nan),
                shape(k2, nan),
                prop_oneof![2 => Just(0_u8), 1 => 1_u8..=3],
                prop::sample::select(&NEAR[..]),
                prop::sample::select(vec![1.0, -1.0]),
            )
        })
        .prop_map(|(a, b, relation, delta, sign)| {
            let b = near(&a, b, relation, delta, sign);
            (a, b)
        })
}

/// The kinds of point, line, and circle.
static ALL_KINDS: [u8; 3] = [0, 1, 2];
/// The kinds of point and circle: the geometries with a centre.
static CENTRE_KINDS: [u8; 2] = [0, 2];
/// The line kind only.
static LINE_KIND: [u8; 1] = [1];
/// The circle kind only.
static CIRCLE_KIND: [u8; 1] = [2];

/// The constraint types that the port documents for points, lines, and circles.
static KINDS: [i32; 13] = [0, 1, 2, 3, 4, 5, 6, 7, 12, 13, 18, 25, 43];

/// A root: a minimum-distance root, a root with the bit 0x40, a negative value, or a random `int`.
fn root() -> impl Strategy<Value = i32> + Clone {
    prop_oneof![4 => 0_i32..=9, 3 => 0x40_i32..=0x7F, 1 => -3_i32..0, 1 => any::<i32>()]
}

/// The bits of the flag word that `value()` and the effective value read: HAS_VALUE, MAGNITUDE, CURVE_DISTANCE,
/// VALUE_ARGUMENT, NEGATE_POINT_DISTANCE, PGM_LOOP, and NOT_NEGATIVE.
static FLAG_BITS: [u32; 7] = [0x1, 0x2, 0x4, 0x20, 0x0001_0000, 0x0020_0000, 0x2000_0000];

/// A flag word: a random subset of [`FLAG_BITS`], with HAS_VALUE usually set.
fn flag_word() -> impl Strategy<Value = u32> {
    (
        prop::collection::vec(any::<bool>(), FLAG_BITS.len()),
        prop::bool::weighted(0.8),
    )
        .prop_map(|(on, value)| {
            let word = FLAG_BITS
                .iter()
                .zip(on)
                .filter(|(_, on)| *on)
                .fold(0, |w, (bit, _)| w | bit);
            if value { word | 1 } else { word }
        })
}

/// The fields of the dimension data with a type from `kinds`.
fn data_fields(kinds: &'static [i32], nan: bool) -> impl Strategy<Value = DataFields> {
    (
        prop::sample::select(kinds),
        number(nan),
        [root(), root()],
        prop_oneof![3 => Just(0.0), 1 => number(nan)],
        flag_word(),
    )
        .prop_map(|(kind, value, roots, offset, flags)| DataFields {
            kind,
            value,
            roots,
            offset,
            flags,
        })
}

/// The default resolutions of a system, and other values near and at the limits: linear, angular, and 10ε.
static RESOLUTIONS: [[f64; 3]; 5] = [
    [1e-8, 1.000_000_000_000_000_1e-11, 2.220_446_049_250_313e-15],
    [1e-3, 1e-6, 1e-12],
    [0.0, 0.0, 0.0],
    [1e-12, 1e-14, 2.220_446_049_250_313e-15],
    [10.0, 0.5, 1e-3],
];

/// A set of resolutions, usually the default.
fn resolutions() -> impl Strategy<Value = [f64; 3]> {
    prop_oneof![3 => Just(RESOLUTIONS[0]), 1 => prop::sample::select(&RESOLUTIONS[..])]
}

// The properties of the residuals.

/// `DCM2_dm_effective_value` and `dm_effective_value` give the same type, target, and return value.
fn effective_value_agrees(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (pair(&ALL_KINDS, nan), data_fields(&KINDS, nan), root(), resolutions());
        check(&strategy, |((a, b), fields, rho, res)| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let mut data = lab.data(fields, &mut g1, &mut g2);
            let theirs = lab.effective_value(rho, &mut g1, &mut g2, &mut data);
            let ours = dm_effective_value(
                &port_data(&fields),
                CircleRoot(rho),
                &port_value(&g1),
                &port_value(&g2),
                res[0],
            );
            tally.add(pair_name(&a, &b));
            if !ours.valid {
                tally.add("not valid");
            }
            let agree = theirs.0 == ours.kind.0 && bits(theirs.1) == bits(ours.value) && theirs.2 == ours.valid;
            verdict((!agree).then(|| {
                format!(
                    "effective value of {a:?} {b:?} {fields:?} root {rho} {res:?}: original {theirs:?}, port {ours:?}"
                )
            }))
        });
    });
    tally.report(
        if nan {
            "the effective value with NaN"
        } else {
            "the effective value"
        },
        &[("circle circle", 1_000), ("not valid", 50)],
    );
}

/// The effective value agrees with finite values.
#[test]
fn effective_value_agrees_with_finite_values() {
    effective_value_agrees(false);
}

/// The effective value agrees with NaN and infinite values.
#[test]
fn effective_value_agrees_with_nan_and_infinite_values() {
    effective_value_agrees(true);
}

/// `DCM2_derivatives::dm_residual` and `dm_residual` give the same measure for each component.
fn residual_agrees(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (
            pair(&ALL_KINDS, nan),
            data_fields(&KINDS, nan),
            0_i32..=3,
            resolutions(),
        );
        check(&strategy, |((a, b), fields, k, res)| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let mut data = lab.data(fields, &mut g1, &mut g2);
            let theirs = lab.residual(&mut g1, &mut g2, &mut data, k);
            let ours = dm_residual(
                &port_value(&g1),
                &port_value(&g2),
                ConstraintKind(fields.kind),
                fields.roots[1],
                k,
                res[2],
            );
            tally.add(pair_name(&a, &b));
            verdict((bits(theirs) != bits(ours)).then(|| {
                format!("residual of {a:?} {b:?} {fields:?} k {k} {res:?}: original {theirs:e}, port {ours:e}")
            }))
        });
    });
    tally.report(
        if nan { "the residual with NaN" } else { "the residual" },
        &[("line line", 500), ("point circle", 500)],
    );
}

/// The residual agrees with finite values.
#[test]
fn residual_agrees_with_finite_values() {
    residual_agrees(false);
}

/// The residual agrees with NaN and infinite values.
#[test]
fn residual_agrees_with_nan_and_infinite_values() {
    residual_agrees(true);
}

/// `DCM2_derivatives::dm_minimum_residual` and `dm_minimum_residual` agree for points and circles.
fn minimum_residual_agrees(kinds: &'static [u8], nan: bool) {
    with_lab(|lab| {
        let strategy = pair(kinds, nan);
        check(&strategy, |(a, b)| {
            let mut lab = lab.borrow_mut();
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let theirs = lab.minimum_residual(&mut g1, &mut g2);
            let ours = dm_minimum_residual(&port_value(&g1), &port_value(&g2));
            verdict(
                (bits(theirs) != bits(ours))
                    .then(|| format!("minimum residual of {a:?} {b:?}: original {theirs:e}, port {ours:e}")),
            )
        });
    });
}

/// The minimum residual agrees with finite values.
#[test]
fn minimum_residual_agrees_with_finite_values() {
    minimum_residual_agrees(&CENTRE_KINDS, false);
}

/// The minimum residual agrees with NaN and infinite values.
#[test]
fn minimum_residual_agrees_with_nan_and_infinite_values() {
    minimum_residual_agrees(&CENTRE_KINDS, true);
}

/// The minimum residual with a line: the two use the base point of the line (slot 169 of a line is
/// `line_base_point`, 0x5b7960).
#[test]
fn minimum_residual_with_a_line_agrees() {
    minimum_residual_agrees(&ALL_KINDS, false);
}

/// `DCM2_dm_measured_value` and `dm_measured_value` give the same return value and measure. `None` of the port is
/// `false` with the measure 0.0 of the original.
fn measured_value_agrees(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (pair(&ALL_KINDS, nan), prop::sample::select(&KINDS[..]), resolutions());
        check(&strategy, |((a, b), kind, res)| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let theirs = lab.measured_value(kind, &mut g1, &mut g2);
            let ours = dm_measured_value(ConstraintKind(kind), &port_value(&g1), &port_value(&g2), res[1]);
            tally.add(pair_name(&a, &b));
            if ours.is_none() {
                tally.add("none");
            }
            let agree = theirs.0 == ours.is_some() && bits(theirs.1) == bits(ours.unwrap_or(0.0));
            verdict((!agree).then(|| {
                format!("measured value of {a:?} {b:?} type {kind} {res:?}: original {theirs:?}, port {ours:?}")
            }))
        });
    });
    tally.report(
        if nan {
            "the measured value with NaN"
        } else {
            "the measured value"
        },
        &[("line line", 500), ("none", 50)],
    );
}

/// The measured value agrees with finite values.
#[test]
fn measured_value_agrees_with_finite_values() {
    measured_value_agrees(false);
}

/// The measured value agrees with NaN and infinite values.
#[test]
fn measured_value_agrees_with_nan_and_infinite_values() {
    measured_value_agrees(true);
}

/// `DCM2_dm_measured_radius` and `measured_radius` agree for the type 3 on a circle, and for the types that give no
/// measure with no call.
fn measured_radius_agrees(nan: bool) {
    let other_types: Vec<i32> = (-3..100).filter(|t| !matches!(t, 3 | 10 | 11 | 27 | 35 | 61)).collect();
    with_lab(|lab| {
        let strategy = prop_oneof![
            1 => (shape(2, nan), Just(3)).boxed(),
            1 => (shape(2, nan), prop::sample::select(other_types.clone())).boxed(),
            1 => (shape(0, nan), prop::sample::select(other_types.clone())).boxed(),
            1 => (shape(1, nan), prop::sample::select(other_types)).boxed(),
        ];
        check(&strategy, |(s, kind)| {
            let mut lab = lab.borrow_mut();
            let mut g = lab.geometry(s);
            let theirs = lab.measured_radius(kind, &mut g);
            let ours = measured_radius(ConstraintKind(kind), &port_value(&g));
            let agree = theirs.0 == ours.is_some() && (!theirs.0 || bits(theirs.1) == bits(ours.unwrap_or(0.0)));
            verdict(
                (!agree).then(|| format!("measured radius of {s:?} type {kind}: original {theirs:?}, port {ours:?}")),
            )
        });
    });
}

/// The measured radius agrees with finite values.
#[test]
fn measured_radius_agrees_with_finite_values() {
    measured_radius_agrees(false);
}

/// The measured radius agrees with NaN and infinite values.
#[test]
fn measured_radius_agrees_with_nan_and_infinite_values() {
    measured_radius_agrees(true);
}

/// The type 3 on an internal point or line: the original calls slot 54 and gives `true` with the radius 0.0 of the
/// base method (0x5b87d0), and the port gives `None`. For an application geometry, the base method calls the frustum
/// (refer to `an_application_point_asks_the_frustum_for_its_radius` in `tests/nodes.rs`).
#[test]
fn the_radius_of_an_internal_point_or_line_is_zero_in_the_original() {
    with_lab(|lab| {
        let mut lab = lab.borrow_mut();
        for s in [Shape::Point([1.0, 2.0]), Shape::Line([1.0, 2.0], [0.0, 1.0])] {
            let mut g = lab.geometry(s);
            assert_eq!(lab.measured_radius(3, &mut g), (true, 0.0), "{s:?}");
            assert_eq!(measured_radius(ConstraintKind(3), &port_value(&g)), None, "{s:?}");
        }
    });
}

// The properties of the derivatives.

/// The fields of the two numeric geometries and the row of one derivative case.
#[derive(Clone, Debug)]
struct DerivativeCase {
    /// The two shapes
    shapes: (Shape, Shape),
    /// The two numeric geometries
    numeric: [NumericFields; 2],
    /// The dimension data
    fields: DataFields,
    /// The circle root ρ of the d node
    circle_root: i32,
    /// The component k
    component: i32,
    /// The flags `shared`, `concentric`, and `equal`
    flags: [bool; 3],
    /// The angle scale of the derivative scales
    angle_scale: f64,
    /// The byte +104 of the g2 globals
    g2_byte: bool,
    /// The resolutions
    resolutions: [f64; 3],
}

/// The fields of a numeric geometry.
fn numeric_fields(nan: bool) -> impl Strategy<Value = NumericFields> {
    (
        vector(nan),
        prop_oneof![3 => Just(1.0), 1 => number(nan)],
        prop::bool::weighted(0.2),
    )
        .prop_map(|(reference, angle_scale, reversed)| NumericFields {
            reference,
            angle_scale,
            reversed,
        })
}

/// A derivative case.
fn derivative_case(nan: bool) -> impl Strategy<Value = DerivativeCase> {
    (
        pair(&ALL_KINDS, nan),
        [numeric_fields(nan), numeric_fields(nan)],
        data_fields(&KINDS, nan),
        root(),
        0_i32..=3,
        [any::<bool>(), any::<bool>(), any::<bool>()],
        prop_oneof![3 => Just(1.0), 1 => number(nan)],
        any::<bool>(),
        resolutions(),
    )
        .prop_map(
            |(shapes, numeric, fields, circle_root, component, flags, angle_scale, g2_byte, resolutions)| {
                DerivativeCase {
                    shapes,
                    numeric,
                    fields,
                    circle_root,
                    component,
                    flags,
                    angle_scale,
                    g2_byte,
                    resolutions,
                }
            },
        )
}

/// Make a numeric geometry of the port.
fn port_numeric(g: &Geometry, fields: &NumericFields) -> NumericGeometry {
    NumericGeometry {
        value: port_value(g),
        fixed_radius: false,
        reference: vec2(fields.reference),
        angle_scale: fields.angle_scale,
        reversed: fields.reversed,
    }
}

/// Return the derivatives of the port as the vectors of the original.
fn as_written(d: &GeometryDerivatives) -> Written {
    Written {
        values: d.values.to_vec(),
        step_limits: d.step_limits.to_vec(),
    }
}

/// Return `true` if two written vectors have the same bits.
fn same_written(a: &Written, b: &Written) -> bool {
    same(&a.values, &b.values) && same(&a.step_limits, &b.step_limits)
}

/// Two help points that no case gives: the port reads them only in the branch of `DCM2_dm_get_help_points`.
const PROBE_HELP_POINTS: (Vec2, Vec2) = (Vec2::new(0.25, -3.5), Vec2::new(7.0, 0.125));

/// `DCM2_derivatives::dm_derivatives` and `dm_derivatives` write the same derivatives and step limits.
fn derivatives_agree(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = derivative_case(nan);
        check(&strategy, |case| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(case.resolutions);
            lab.set_angle_scale(case.angle_scale);
            lab.set_g2_byte_104(case.g2_byte);
            let (mut g1, mut g2) = (lab.geometry(case.shapes.0), lab.geometry(case.shapes.1));
            let row = DerivativeRow {
                kind: ConstraintKind(case.fields.kind),
                data_root: case.fields.roots[1],
                circle_root: CircleRoot(case.circle_root),
                component: case.component,
                shared_line_angle_freedoms: case.flags[0],
                concentric: case.flags[1],
                internal_equal_distance: case.flags[2],
            };
            let ctx = DerivativeContext {
                linear: case.resolutions[0],
                angular: case.resolutions[1],
                zero: case.resolutions[2],
                angle_scale: case.angle_scale,
                g2_byte_104: case.g2_byte,
            };
            let (p1, p2) = (port_numeric(&g1, &case.numeric[0]), port_numeric(&g2, &case.numeric[1]));
            let ours = dm_derivatives(&p1, &p2, &row, &ctx, None);
            // The port gets the help points of the original as an input, which this test does not calculate. If the
            // result of the port changes with other help points, the case goes only to the port.
            let probe = dm_derivatives(&p1, &p2, &row, &ctx, Some(PROBE_HELP_POINTS));
            let raw =
                |d: &[GeometryDerivatives; 2]| d.iter().flat_map(|g| g.values).map(f64::to_bits).collect::<Vec<_>>();
            if raw(&ours) != raw(&probe) {
                tally.add("only port: help points");
                return Ok(());
            }
            tally.add(pair_name(&case.shapes.0, &case.shapes.1));
            let mut data = lab.data(case.fields, &mut g1, &mut g2);
            let mut n1 = lab.numeric(&mut g1, case.numeric[0]);
            let mut n2 = lab.numeric(&mut g2, case.numeric[1]);
            let theirs = lab.derivatives(
                &mut n1,
                &mut n2,
                &mut data,
                case.circle_root,
                case.component,
                case.flags,
            );
            for (index, written) in theirs.iter().enumerate() {
                if written.values.len() != COMPONENTS || written.step_limits.len() != COMPONENTS {
                    tally.add(format!("size {} {}", written.values.len(), written.step_limits.len()));
                }
                let _ = index;
            }
            let agree =
                same_written(&theirs[0], &as_written(&ours[0])) && same_written(&theirs[1], &as_written(&ours[1]));
            verdict((!agree).then(|| format!("derivatives of {case:?}: original {theirs:?}, port {ours:?}")))
        });
    });
    tally.report(
        if nan {
            "the derivatives with NaN"
        } else {
            "the derivatives"
        },
        &[("line line", 500), ("circle circle", 500), ("point line", 500)],
    );
}

/// The derivatives agree with finite values.
#[test]
fn derivatives_agree_with_finite_values() {
    derivatives_agree(false);
}

/// The derivatives agree with NaN and infinite values.
#[test]
fn derivatives_agree_with_nan_and_infinite_values() {
    derivatives_agree(true);
}

/// The case of a point at (0, ∞) and a circle at the origin goes to the branch of the help points in the port: the
/// direction `u = (0, ∞) / ∞ = (0, NaN)` has the length 0.0, because the scaled length ignores the NaN. Thus the port
/// reads the help points, and the derivative test gives this case only to the port.
#[test]
fn a_point_at_infinity_reaches_the_help_points() {
    let u = Vec2::new(0.0, f64::INFINITY);
    let u = Vec2::new(u.x / u.length(), u.y / u.length());
    eprintln!("the length of (0, NaN): {:e}", u.length());
    let value = |g: GeometryValue| NumericGeometry {
        value: g,
        fixed_radius: false,
        reference: Vec2::ZERO,
        angle_scale: 1.0,
        reversed: false,
    };
    let g1 = value(GeometryValue::Point {
        position: Vec2::new(0.0, f64::INFINITY),
    });
    let g2 = value(GeometryValue::Circle {
        centre: Vec2::ZERO,
        radius: 0.0,
    });
    let row = DerivativeRow {
        kind: ConstraintKind(0),
        data_root: 0,
        circle_root: CircleRoot(0),
        component: 0,
        shared_line_angle_freedoms: false,
        concentric: false,
        internal_equal_distance: false,
    };
    let [linear, angular, zero] = RESOLUTIONS[0];
    let ctx = DerivativeContext {
        linear,
        angular,
        zero,
        angle_scale: 1.0,
        g2_byte_104: true,
    };
    let none = dm_derivatives(&g1, &g2, &row, &ctx, None);
    let probe = dm_derivatives(&g1, &g2, &row, &ctx, Some(PROBE_HELP_POINTS));
    assert_ne!(
        none[0].values[0].to_bits(),
        probe[0].values[0].to_bits(),
        "the port reads the help points"
    );
}

/// `DCM2_derivatives::dm_minimum_derivatives` and `dm_minimum_derivatives` agree for the geometry kinds `kinds`.
fn minimum_derivatives_agree(kinds: &'static [u8], nan: bool) {
    with_lab(|lab| {
        let strategy = (
            pair(kinds, nan),
            [numeric_fields(nan), numeric_fields(nan)],
            resolutions(),
        );
        check(&strategy, |((a, b), numeric, res)| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let mut n1 = lab.numeric(&mut g1, numeric[0]);
            let mut n2 = lab.numeric(&mut g2, numeric[1]);
            let theirs = lab.minimum_derivatives(&mut n1, &mut n2);
            let ours = dm_minimum_derivatives(
                &port_numeric(&g1, &numeric[0]),
                &port_numeric(&g2, &numeric[1]),
                res[0],
                res[1],
            );
            let agree =
                same_written(&theirs[0], &as_written(&ours[0])) && same_written(&theirs[1], &as_written(&ours[1]));
            verdict(
                (!agree)
                    .then(|| format!("minimum derivatives of {a:?} {b:?} {res:?}: original {theirs:?}, port {ours:?}")),
            )
        });
    });
}

/// The minimum derivatives agree with finite values, for points and circles.
#[test]
fn minimum_derivatives_agree_with_finite_values() {
    minimum_derivatives_agree(&CENTRE_KINDS, false);
}

/// The minimum derivatives agree with NaN and infinite values, for points and circles.
#[test]
fn minimum_derivatives_agree_with_nan_and_infinite_values() {
    minimum_derivatives_agree(&CENTRE_KINDS, true);
}

/// The minimum derivatives with a line: the two use the base point of the line (slot 169 of a line is
/// `line_base_point`, 0x5b7960).
#[test]
fn minimum_derivatives_with_a_line_agree() {
    minimum_derivatives_agree(&ALL_KINDS, false);
}

// The properties of the roots and the half spaces.

/// `DCM2_dm_line_line_root` and `DCM2_dm_lines_root` agree with `LineRoot::measure` and `lines_relation`.
fn line_roots_agree(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (pair(&LINE_KIND, nan), resolutions());
        check(&strategy, |((a, b), res)| {
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let (d1, d2) = (vec2(g1.line_direction()), vec2(g2.line_direction()));
            let theirs = (lab.line_line_root(&mut g1, &mut g2), lab.lines_root(&mut g1, &mut g2));
            let ours = (LineRoot::measure(d1, d2, res[1]).0, lines_relation(d1, d2, res[1]));
            tally.add(format!("root {} relation {}", ours.0, ours.1));
            verdict(
                (theirs != ours)
                    .then(|| format!("line roots of {a:?} {b:?} {res:?}: original {theirs:?}, port {ours:?}")),
            )
        });
    });
    tally.report(
        if nan {
            "the line roots with NaN"
        } else {
            "the line roots"
        },
        &[
            ("root 1 relation 1", 100),
            ("root 2 relation 2", 100),
            ("root 3 relation -2", 100),
            ("root 4 relation 0", 100),
        ],
    );
}

/// The line roots agree with finite values.
#[test]
fn line_roots_agree_with_finite_values() {
    line_roots_agree(false);
}

/// The line roots agree with NaN and infinite values.
#[test]
fn line_roots_agree_with_nan_and_infinite_values() {
    line_roots_agree(true);
}

/// `measured_circle_root` with no help point agrees with `CircleRoot::minimum_distance`: `ra` is the radius of g1, and
/// `rb` the radius of g2, or 0.0 for a point.
fn circle_root_agrees(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (
            prop_oneof![2 => pair(&CIRCLE_KIND, nan).boxed(), 1 => pair(&CENTRE_KINDS, nan).boxed()],
            data_fields(&KINDS, nan),
            any::<bool>(),
            resolutions(),
        );
        check(&strategy, |((a, b), fields, swap, res)| {
            if !matches!(a, Shape::Circle(..)) && !matches!(b, Shape::Circle(..)) {
                return Ok(());
            }
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let mut data = lab.data(fields, &mut g1, &mut g2);
            let theirs = lab.measured_circle_root(&mut data, &mut g1, &mut g2, swap);
            let radius = |g: &Geometry| if g.kind() == 2 { g.circle_radius() } else { 0.0 };
            let d = (vec2(g1.value()) - vec2(g2.value())).length();
            let ours = CircleRoot::minimum_distance(d, radius(&g1), radius(&g2), res[0]).0;
            tally.add(format!("{} root {ours}", pair_name(&a, &b)));
            verdict(
                (theirs != ours)
                    .then(|| format!("circle root of {a:?} {b:?} {fields:?} {res:?}: original {theirs}, port {ours}")),
            )
        });
    });
    tally.report(
        if nan {
            "the circle root with NaN"
        } else {
            "the circle root"
        },
        &[
            ("circle circle root 1", 100),
            ("circle circle root 2", 100),
            ("circle circle root 3", 50),
        ],
    );
}

/// Make the geometry of the port with the constructor values of a lab geometry. The state 0 reads these values.
fn port_geometry(shape: &Shape) -> BondGeometry<'static> {
    let v = |p: [f64; 2]| Vec2::new(p[0], p[1]);
    match *shape {
        Shape::Point(p) => BondGeometry::new(GeometryKind::POINT, GeometryValue::Point { position: v(p) }),
        Shape::Line(p, d) => BondGeometry::new(
            GeometryKind::LINE,
            GeometryValue::Line {
                point: v(p),
                direction: v(d),
            },
        ),
        Shape::Circle(c, r) => BondGeometry::new(
            GeometryKind::CIRCLE,
            GeometryValue::Circle {
                centre: v(c),
                radius: r,
            },
        ),
    }
}

/// `measured_circle_root` with no help point agrees with the port for each pair of a point, a line, and a circle with
/// at least one circle. The pairs with a line test the turning point of a line (`circle_turning_point`, 0x5ce3b0) and
/// the round trip of the help point vector.
fn circle_root_of_all_pairs_agrees(nan: bool) {
    let tally = Tally::default();
    with_lab(|lab| {
        let strategy = (
            pair(&ALL_KINDS, nan),
            data_fields(&KINDS, nan),
            any::<bool>(),
            resolutions(),
        );
        check(&strategy, |((a, b), fields, swap, res)| {
            if !matches!(a, Shape::Circle(..)) && !matches!(b, Shape::Circle(..)) {
                return Ok(());
            }
            let mut lab = lab.borrow_mut();
            lab.set_resolutions(res);
            let (mut g1, mut g2) = (lab.geometry(a), lab.geometry(b));
            let mut data = lab.data(fields, &mut g1, &mut g2);
            let theirs = lab.measured_circle_root(&mut data, &mut g1, &mut g2, swap);
            let view = ViewContext {
                state: ApplyState(0),
                angular: res[1],
                epsilon: res[2],
                renorm: false,
            };
            let ours = measured_circle_root(&port_geometry(&a), &port_geometry(&b), &view, res[0]).0;
            tally.add(format!("{} root {ours}", pair_name(&a, &b)));
            verdict(
                (theirs != ours)
                    .then(|| format!("circle root of {a:?} {b:?} {fields:?} {res:?}: original {theirs}, port {ours}")),
            )
        });
    });
    tally.report(
        if nan {
            "the circle root of all pairs with NaN"
        } else {
            "the circle root of all pairs"
        },
        &[("circle line root 1", 20), ("line circle root 1", 20)],
    );
}

/// The circle root of all pairs agrees with finite values.
#[test]
fn circle_root_of_all_pairs_agrees_with_finite_values() {
    circle_root_of_all_pairs_agrees(false);
}

/// The circle root of all pairs agrees with NaN and infinite values.
#[test]
fn circle_root_of_all_pairs_agrees_with_nan_and_infinite_values() {
    circle_root_of_all_pairs_agrees(true);
}

/// The circle root agrees with finite values.
#[test]
fn circle_root_agrees_with_finite_values() {
    circle_root_agrees(false);
}

/// The circle root agrees with NaN and infinite values.
#[test]
fn circle_root_agrees_with_nan_and_infinite_values() {
    circle_root_agrees(true);
}

/// `DCM2_dm_half_spaces` and `pair_half_spaces` give the same return value and outputs, for all types from −2 to 30.
#[test]
fn half_spaces_agree() {
    let tally = Tally::default();
    with_lab(|lab| {
        // The types of the table get more cases: the point, the line, the circles, the curves, and the ellipses.
        let table = vec![0, 1, 2, 12, 3, 4, 5, 6, 18, 19, 20, 21];
        let types = prop_oneof![3 => prop::sample::select(table), 1 => -2_i32..=30];
        let strategy = (
            root(),
            root(),
            [types.clone(), types],
            any::<bool>(),
            any::<bool>(),
            any::<bool>(),
        );
        check(&strategy, |(r1, r2, types, w1, w2, fixed)| {
            let lab = lab.borrow();
            let theirs = lab.half_spaces(r1, r2, types, (w1, w2), fixed);
            let ours = pair_half_spaces(r1, r2, GeometryKind(types[0]), GeometryKind(types[1]), (w1, w2), fixed);
            let expected = ours.map_or((false, [-7, -7]), |(h1, h2)| {
                (true, [if w1 { h1 as i32 } else { -7 }, if w2 { h2 as i32 } else { -7 }])
            });
            tally.add(if ours.is_some() { "written" } else { "rejected" });
            verdict((theirs != expected).then(|| {
                format!("half spaces of {r1} {r2} {types:?} want {w1} {w2} fixed {fixed}: original {theirs:?}, port {ours:?}")
            }))
        });
    });
    tally.report("the half spaces", &[("written", 3_000), ("rejected", 1_000)]);
}

/// `D3U_normalise` and `normalise` of the port give the same bits.
#[test]
fn normalise_agrees() {
    with_lab(|lab| {
        let strategy = prop_oneof![vector(false), vector(true)];
        check(&strategy, |v| {
            let lab = lab.borrow();
            let theirs = lab.normalise(v);
            let ours = normalise(vec2(v));
            verdict(
                (!same(&theirs, &[ours.x, ours.y]))
                    .then(|| format!("normalise {v:?}: original {theirs:?}, port {ours:?}")),
            )
        });
    });
}

/// The objects of the original keep the constructor values.
#[test]
fn the_objects_keep_the_constructor_values() {
    with_lab(|lab| {
        let mut lab = lab.borrow_mut();
        let point = lab.geometry(Shape::Point([3.0, 4.0]));
        let line = lab.geometry(Shape::Line([1.0, 2.0], [3.0, 4.0]));
        let circle = lab.geometry(Shape::Circle([-1.0, 0.5], 2.5));
        assert_eq!((point.kind(), line.kind(), circle.kind()), (0, 1, 2));
        assert_eq!(point.value(), [3.0, 4.0]);
        assert_eq!((line.value(), line.line_base_point()), ([1.0, 2.0], [1.0, 2.0]));
        assert_eq!(line.line_direction(), [0.6, 0.8]);
        assert_eq!((circle.value(), circle.circle_radius()), ([-1.0, 0.5], 2.5));
        assert_eq!(lab.resolutions(), RESOLUTIONS[0]);
    });
}
