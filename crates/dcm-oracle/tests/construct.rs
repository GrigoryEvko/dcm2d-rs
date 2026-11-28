//! Compare the root functions and the constructions of one bond (`construct/points_lines.rs`) with the original, bit
//! for bit.
//!
//! The original gets a `DCM2_bond_data` from its constructor (0x2bbcb0), with the geometries and the dimension data of
//! the measure lab (refer to `dcm_oracle::measure`). The port gets a `BondData` with the same values. The apply state
//! is 0: the g2 globals of the lab are 0 at +0. Each property runs 10,000 cases with a constant seed, and a second
//! run adds NaN and infinite values. All NaN values are equal, unless `DCM_ORACLE_STRICT_NAN` is set. A case for
//! which the port panics with a task (the help points of task G.7) goes only to the port, and the property counts it.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Mutex;

use d3u::geom::Vec2;
use dcm_core::construct::bond::{BondData, BondGlobals};
use dcm_core::construct::geometry::{BondGeometry, ViewContext};
use dcm_core::construct::points_lines::{r_l_l_a, r_l_l_d, r_l_p, r_p_l, r_p_p, t_l_l_a, t_l_p, t_p_l, t_p_p};
use dcm_core::model::dimension::DimensionData;
use dcm_core::model::geometry::GeometryValue;
use dcm_core::model::kinds::{ConstraintKind, GeometryKind};
use dcm_core::model::transform::{Scale, Transform2d};
use dcm_core::model::view::ApplyState;
use dcm_oracle::acquire;
use dcm_oracle::api::DcmApi;
use dcm_oracle::measure::{Construction, DataFields, MeasureFunctions, MeasureLab, RootFunction, Shape};
use dcm_oracle::model::app_pointer;
use dcm_oracle::transform::{ScaleValue, TransformValue, Transforms};
use dcm_types::ffi;
use proptest::prelude::*;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// The stack size of the thread of a property.
const STACK: usize = 64 << 20;

/// The environment variable that makes the comparisons also compare the sign and the payload of a NaN.
const STRICT_NAN_VARIABLE: &str = "DCM_ORACLE_STRICT_NAN";

/// The offset of the linear accuracy in the g2 globals.
const G2_ACCURACY: usize = 88;
/// The offset of the byte "root writes" in the g2 globals.
const G2_ROOT_WRITES: usize = 138;

// The fixture.

/// A system of the original for the globals of a lab. The drop deletes it.
struct LabSystem {
    /// The C functions
    api: DcmApi,
    /// The system
    ds: *mut ffi::dimension_system,
}

impl Drop for LabSystem {
    fn drop(&mut self) {
        // SAFETY: the system is active, and no value uses it after the drop.
        unsafe { (self.api.delete_dimension_system)(self.ds) };
    }
}

/// Install, one time, a panic hook that does not print the panics of the port that name a task. The hook gives all
/// other panics to the previous hook.
fn quiet_task_panics() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let previous = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            let payload = info.payload();
            let text = payload
                .downcast_ref::<&str>()
                .map(|t| (*t).to_owned())
                .or_else(|| payload.downcast_ref::<String>().cloned())
                .unwrap_or_default();
            if !text.contains("task") {
                previous(info);
            }
        }));
    });
}

/// Run `property` with a lab and the transform functions on a thread with a large stack.
fn with_lab(property: impl FnOnce(&RefCell<MeasureLab>, &Transforms) + Send) {
    quiet_task_panics();
    let Some(oracle) = acquire().expect("open the original library") else {
        return;
    };
    let functions = MeasureFunctions::load(&oracle).expect("find the measure functions of the original");
    let transforms = Transforms::load(&oracle).expect("find the transform functions of the original");
    let api = *oracle.api();
    let result = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(STACK)
            .spawn_scoped(scope, move || {
                // SAFETY: the function gets an opaque application pointer.
                let ds = unsafe { (api.dimension_system1)(app_pointer(0)) };
                assert!(!ds.is_null(), "the original gave no dimension system");
                let system = LabSystem { api, ds };
                // SAFETY: the system stays active for the lab, which the end of this block drops first.
                let lab = RefCell::new(unsafe { MeasureLab::new(functions, system.ds) });
                property(&lab, &transforms);
                drop(lab);
                drop(system);
            })
            .expect("start the thread of the property")
            .join()
    });
    if let Err(payload) = result {
        std::panic::resume_unwind(payload);
    }
    drop(oracle);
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

/// Make the dimension data of the port with the fields of the original.
fn port_data(fields: &DataFields) -> DimensionData {
    let mut data = DimensionData::new(ConstraintKind(fields.kind), false, fields.value, 0, None, None);
    data.roots = fields.roots;
    data.offset = fields.offset;
    data.flags = fields.flags;
    data
}

/// Convert a transform value of the oracle to the transform of the port.
fn to_core(value: &TransformValue) -> Transform2d {
    let scale = match value.scale {
        ScaleValue::Identity => Scale::Identity,
        ScaleValue::Iso(lambda) => Scale::Iso(lambda),
        ScaleValue::Orth { lambda1, lambda2, e } => Scale::Orth {
            lambda1,
            lambda2,
            e: Vec2::new(e[0], e[1]),
        },
    };
    Transform2d {
        offset_1: value.offset_1,
        offset_2: value.offset_2,
        scale,
        c: value.c,
        s: value.s,
        tx: value.tx,
        ty: value.ty,
    }
}

/// Return the bits of the seven values of a transform, with NaN values equal.
fn transform_bits(t: &Transform2d) -> Vec<u64> {
    let scale = match t.scale {
        Scale::Identity => vec![0],
        Scale::Iso(lambda) => vec![1, bits(lambda)],
        Scale::Orth { lambda1, lambda2, e } => vec![2, bits(lambda1), bits(lambda2), bits(e.x), bits(e.y)],
    };
    let mut values: Vec<u64> = [t.offset_1, t.offset_2, t.c, t.s, t.tx, t.ty].map(bits).to_vec();
    values.extend(scale);
    values
}

// The strategies.

/// A coordinate or a value: usual values, small values, zero, and special values. With `nan`, also NaN and the
/// two infinities.
fn number(nan: bool) -> impl Strategy<Value = f64> + Clone {
    let mut specials = vec![-0.0, 1.0, -1.0, 1e-300, 1e-8, -1e-8, 2.2e-15, 1e-11];
    if nan {
        specials.extend([f64::NAN, f64::INFINITY, f64::NEG_INFINITY]);
    }
    prop_oneof![
        5 => -10.0..10.0_f64,
        2 => -1.0e3..1.0e3_f64,
        1 => -1.0e-7..1.0e-7_f64,
        1 => Just(0.0),
        1 => prop::sample::select(specials),
    ]
}

/// A shape of the kind 0 (point), 1 (line), or 2 (circle).
fn shape(kind: u8, nan: bool) -> BoxedStrategy<Shape> {
    let vector = [number(nan), number(nan)];
    match kind {
        0 => vector.prop_map(Shape::Point).boxed(),
        1 => (vector.clone(), vector).prop_map(|(p, d)| Shape::Line(p, d)).boxed(),
        _ => (vector, prop_oneof![4 => 0.0..10.0_f64, 1 => number(nan)])
            .prop_map(|(c, r)| Shape::Circle(c, r))
            .boxed(),
    }
}

/// Make the fixed shape near the moving shape: the same position, or the same direction, with a small change.
fn near(moving: &Shape, fixed: Shape, delta: f64) -> Shape {
    let anchor = match *moving {
        Shape::Point(p) | Shape::Line(p, _) | Shape::Circle(p, _) => p,
    };
    let moved = [anchor[0] + delta, anchor[1]];
    match (fixed, moving) {
        (Shape::Line(_, _), Shape::Line(_, d)) => Shape::Line(moved, [-d[0], d[1] + delta]),
        (Shape::Point(_), _) => Shape::Point(moved),
        (Shape::Line(_, d), _) => Shape::Line(moved, d),
        (Shape::Circle(_, r), _) => Shape::Circle(moved, r),
    }
}

/// The flag bits that the functions of one bond read: HAS_VALUE, MAGNITUDE, the measured side, the specified and
/// the locked alignment, the radius rule, and NOT_NEGATIVE.
static FLAG_BITS: [u32; 7] = [0x1, 0x2, 0x10, 0x40, 0x80, 0x1000, 0x2000_0000];

/// The constraint types of round 5.
static KINDS: [i32; 6] = [0, 1, 4, 5, 6, 7];

/// The fields of dimension data, or `None` for a bond with no dimension data.
fn data_fields(nan: bool) -> impl Strategy<Value = Option<DataFields>> {
    let roots = prop_oneof![4 => 0_i32..=9, 2 => 0x40_i32..=0x7F, 1 => -2_i32..0];
    let fields = (
        prop::sample::select(&KINDS[..]),
        number(nan),
        [roots.clone(), roots],
        prop::collection::vec(any::<bool>(), FLAG_BITS.len()),
    )
        .prop_map(|(kind, value, roots, on)| DataFields {
            kind,
            value,
            roots,
            offset: 0.0,
            flags: FLAG_BITS
                .iter()
                .zip(on)
                .filter(|(_, on)| *on)
                .fold(0, |w, (bit, _)| w | bit),
        });
    prop_oneof![4 => fields.prop_map(Some), 1 => Just(None)]
}

/// The default resolutions of a system, and other values: linear, angular, and 10ε.
static RESOLUTIONS: [[f64; 3]; 4] = [
    [1e-8, 1.000_000_000_000_000_1e-11, 2.220_446_049_250_313e-15],
    [1e-3, 1e-6, 1e-12],
    [1e-12, 1e-14, 2.220_446_049_250_313e-15],
    [10.0, 0.5, 1e-3],
];

/// A start transform: the identity, or a rotation with a translation.
fn start_transform(nan: bool) -> impl Strategy<Value = TransformValue> {
    prop_oneof![
        2 => Just(TransformValue::IDENTITY),
        1 => (-3.2..3.2_f64, number(nan), number(nan)).prop_map(|(angle, tx, ty)| TransformValue {
            c: d3u::maths::cos(angle),
            s: d3u::maths::sin(angle),
            tx,
            ty,
            ..TransformValue::IDENTITY
        }),
    ]
}

/// One case of a function of one bond.
#[derive(Clone, Debug)]
struct BondCase {
    /// The geometry that moves
    moving: Shape,
    /// The fixed partner
    fixed: Shape,
    /// The dimension data, or `None`
    data: Option<DataFields>,
    /// The order byte (+40)
    order: bool,
    /// The value of the bond (+64)
    value: f64,
    /// The resolutions
    resolutions: [f64; 3],
    /// The linear accuracy of the g2 globals (+88)
    accuracy: f64,
    /// The byte "root writes" of the g2 globals (+138)
    root_writes: bool,
    /// The start transform of a construction
    start: TransformValue,
    /// The centre of `t_l_l_a`, or `None`
    centre: Option<[f64; 2]>,
    /// `true` if `r_p_l` gets a flag pointer
    with_flag: bool,
}

/// A case with a moving geometry of a kind in `moving` and a fixed one of a kind in `fixed`.
fn bond_case(moving: &'static [u8], fixed: &'static [u8], nan: bool) -> impl Strategy<Value = BondCase> {
    (prop::sample::select(moving), prop::sample::select(fixed))
        .prop_flat_map(move |(m, f)| {
            (
                (
                    shape(m, nan),
                    shape(f, nan),
                    prop::bool::weighted(0.3),
                    prop::sample::select(vec![0.0, 1e-9, -1e-12, 1e-6]),
                ),
                data_fields(nan),
                any::<bool>(),
                prop_oneof![3 => number(nan), 1 => -6.3..6.3_f64],
                prop_oneof![3 => Just(RESOLUTIONS[0]), 1 => prop::sample::select(&RESOLUTIONS[..])],
                prop_oneof![2 => Just(1e-10), 1 => prop::sample::select(vec![0.0, 1e-8, 1e-3])],
                any::<bool>(),
                start_transform(nan),
                prop_oneof![2 => Just(None), 1 => [number(nan), number(nan)].prop_map(Some)],
                any::<bool>(),
            )
        })
        .prop_map(
            |(
                (moving, fixed, is_near, delta),
                data,
                order,
                value,
                resolutions,
                accuracy,
                root_writes,
                start,
                centre,
                with_flag,
            )| {
                let fixed = if is_near { near(&moving, fixed, delta) } else { fixed };
                BondCase {
                    moving,
                    fixed,
                    data,
                    order,
                    value,
                    resolutions,
                    accuracy,
                    root_writes,
                    start,
                    centre,
                    with_flag,
                }
            },
        )
}

/// Make the bond of the port for a case.
fn port_bond(case: &BondCase) -> BondData<'static> {
    let [linear, angular, epsilon] = case.resolutions;
    let globals = BondGlobals {
        linear,
        angular,
        epsilon,
        accuracy: case.accuracy,
        best_code: false,
        root_writes: case.root_writes,
        view: ViewContext {
            state: ApplyState(0),
            angular,
            epsilon,
            renorm: false,
        },
        correct_s_indices: false,
        minimize_help_parameter_change: false,
        circle_help_points: true,
        prepare_undone: false,
    };
    BondData::new(
        Some(port_geometry(&case.moving)),
        Some(port_geometry(&case.fixed)),
        case.data.as_ref().map(port_data),
        case.order,
        case.value,
        None,
        globals,
    )
}

/// The name of a shape.
fn shape_name(shape: &Shape) -> &'static str {
    match shape {
        Shape::Point(_) => "point",
        Shape::Line(..) => "line",
        Shape::Circle(..) => "circle",
    }
}

/// The kinds with a centre: the point and the circle.
static CENTRES: [u8; 2] = [0, 2];
/// The line.
static LINES: [u8; 1] = [1];

/// The functions of one bond.
#[derive(Clone, Copy, Debug)]
enum Function {
    /// A root function
    Root(RootFunction),
    /// `DCM2_r_p_l`
    RootPointLine,
    /// A construction
    Construct(Construction),
    /// `DCM2_t_l_l_a`
    LineLineAngle,
}

/// Run a function of one bond on the original and on the port, and return a difference or the name of the outcome.
fn compare(
    lab: &mut MeasureLab,
    transforms: &Transforms,
    function: Function,
    case: &BondCase,
) -> Result<String, String> {
    // The port first: a panic with a task gives no call of the original.
    let mut ours = port_bond(case);
    let mut port_t = to_core(&case.start);
    let port = catch_unwind(AssertUnwindSafe(|| match function {
        Function::Root(RootFunction::PointPoint) => (r_p_p(&mut ours), None),
        Function::Root(RootFunction::LinePoint) => (r_l_p(&mut ours), None),
        Function::Root(RootFunction::LineLineAngle) => (r_l_l_a(&ours), None),
        Function::Root(RootFunction::LineLineDistance) => (r_l_l_d(&mut ours), None),
        Function::RootPointLine => {
            let mut flag = true;
            let root = r_p_l(&mut ours, case.with_flag.then_some(&mut flag));
            (root, case.with_flag.then_some(flag))
        }
        Function::Construct(Construction::PointPoint) => (t_p_p(&ours, &mut port_t) as i32, None),
        Function::Construct(Construction::PointLine) => (t_p_l(&ours, &mut port_t) as i32, None),
        Function::Construct(Construction::LinePoint) => (t_l_p(&ours, &mut port_t) as i32, None),
        Function::LineLineAngle => {
            let centre = case.centre.map(|c| Vec2::new(c[0], c[1]));
            (t_l_l_a(&ours, &mut port_t, centre) as i32, None)
        }
    }));
    let (port_result, port_flag) = match port {
        Ok(result) => result,
        Err(payload) => {
            let text = payload
                .downcast_ref::<&str>()
                .map(|t| (*t).to_owned())
                .or_else(|| payload.downcast_ref::<String>().cloned())
                .unwrap_or_default();
            // Only a panic that names a task is a known gap of the port. Each other panic is an error of the port.
            return if text.contains("task") {
                Ok("only port: a panic with a task".to_owned())
            } else {
                Err(format!("the port panicked: {text}"))
            };
        }
    };
    lab.set_resolutions(case.resolutions);
    lab.set_g2_f64(G2_ACCURACY, case.accuracy);
    lab.set_g2_byte(G2_ROOT_WRITES, case.root_writes);
    let (mut g, mut f) = (lab.geometry(case.moving), lab.geometry(case.fixed));
    let mut data = case.data.map(|fields| lab.data(fields, &mut g, &mut f));
    let mut bond = lab.bond(&mut g, &mut f, data.as_mut(), case.order, case.value);
    let made = port_bond(case);
    if (bond.kind(), bond.alignment(), bond.positive()) != (made.kind.0, made.alignment, made.positive) {
        return Err(format!(
            "the constructor: original (type {}, alignment {}, positive {}), port (type {}, alignment {}, positive {})",
            bond.kind(),
            bond.alignment(),
            bond.positive(),
            made.kind.0,
            made.alignment,
            made.positive
        ));
    }
    // SAFETY: `Transforms::load` validated the addresses.
    let mut t = unsafe { transforms.make(&case.start) };
    let (their_result, their_flag) = match function {
        Function::Root(which) => (lab.root(which, &mut bond), None),
        Function::RootPointLine => lab.root_point_line(&mut bond, case.with_flag),
        // SAFETY: the transform is an active object of the original.
        Function::Construct(which) => (unsafe { lab.construct(which, &mut bond, t.as_mut_ptr()) }, None),
        // SAFETY: as above.
        Function::LineLineAngle => (
            unsafe { lab.construct_line_line_angle(&mut bond, t.as_mut_ptr(), case.centre) },
            None,
        ),
    };
    let their_t = to_core(&t.value().map_err(|error| error.to_string())?);
    let their_data = data.as_ref().map(dcm_oracle::measure::Data::fields);
    let our_data = ours.dimension.map(|d| (d.roots, d.flags));
    let mut differences = Vec::new();
    if their_result != port_result {
        differences.push(format!("the result: original {their_result}, port {port_result}"));
    }
    if their_flag != port_flag {
        differences.push(format!("the flag: original {their_flag:?}, port {port_flag:?}"));
    }
    if their_data.map(|d| (d.roots, d.flags)) != our_data {
        differences.push(format!(
            "the dimension data: original {their_data:?}, port {our_data:?}"
        ));
    }
    if (bond.local_root(), bond.alignment()) != (ours.local_root, ours.alignment) {
        differences.push(format!(
            "the local root and the alignment: original ({}, {}), port ({}, {})",
            bond.local_root(),
            bond.alignment(),
            ours.local_root,
            ours.alignment
        ));
    }
    if transform_bits(&their_t) != transform_bits(&port_t) {
        differences.push(format!("the transform: original {their_t:?}, port {port_t:?}"));
    }
    if differences.is_empty() {
        let data = if case.data.is_some() { "data" } else { "no data" };
        let moved = transform_bits(&port_t) != transform_bits(&to_core(&case.start));
        let written = case.data.map(|d| d.roots) != ours.dimension.map(|d| d.roots) || ours.local_root != 0;
        let effect = match (moved, written) {
            (true, _) => ", moved",
            (false, true) => ", root written",
            (false, false) => "",
        };
        Ok(format!(
            "{} {}, {data}{effect}",
            shape_name(&case.moving),
            shape_name(&case.fixed)
        ))
    } else {
        Err(differences.join("; "))
    }
}

/// Run the property of one function, and print the counts.
fn function_agrees(function: Function, moving: &'static [u8], fixed: &'static [u8], nan: bool, minimum: usize) {
    let tally = Tally::default();
    with_lab(|lab, transforms| {
        let strategy = bond_case(moving, fixed, nan);
        check(&strategy, |case| {
            let mut lab = lab.borrow_mut();
            match compare(&mut lab, transforms, function, &case) {
                Ok(name) => {
                    tally.add(name);
                    Ok(())
                }
                Err(text) => verdict(Some(format!("{function:?} {case:?}: {text}"))),
            }
        });
    });
    let name = format!("{function:?}{}", if nan { " with NaN" } else { "" });
    let total: usize = tally
        .0
        .lock()
        .expect("the lock of the tally")
        .iter()
        .filter(|(k, _)| !k.starts_with("only"))
        .map(|(_, v)| v)
        .sum();
    tally.report(&name, &[]);
    assert!(total >= minimum, "{name}: only {total} cases went to the original");
}

/// Make the two tests of a function: finite values, and NaN and infinite values.
macro_rules! bond_tests {
    ($($name:ident: $function:expr, $moving:expr, $fixed:expr;)*) => {
        $(
            mod $name {
                use super::*;

                /// The function agrees with finite values.
                #[test]
                fn agrees_with_finite_values() {
                    function_agrees($function, &$moving, &$fixed, false, 5_000);
                }

                /// The function agrees with NaN and infinite values.
                #[test]
                fn agrees_with_nan_and_infinite_values() {
                    function_agrees($function, &$moving, &$fixed, true, 3_000);
                }
            }
        )*
    };
}

bond_tests! {
    r_p_p_original: Function::Root(RootFunction::PointPoint), CENTRES, CENTRES;
    r_p_l_original: Function::RootPointLine, CENTRES, LINES;
    r_l_p_original: Function::Root(RootFunction::LinePoint), LINES, CENTRES;
    r_l_l_a_original: Function::Root(RootFunction::LineLineAngle), LINES, LINES;
    r_l_l_d_original: Function::Root(RootFunction::LineLineDistance), LINES, LINES;
    t_p_p_original: Function::Construct(Construction::PointPoint), CENTRES, CENTRES;
    t_p_l_original: Function::Construct(Construction::PointLine), CENTRES, LINES;
    t_l_p_original: Function::Construct(Construction::LinePoint), LINES, CENTRES;
    t_l_l_a_original: Function::LineLineAngle, LINES, LINES;
}
