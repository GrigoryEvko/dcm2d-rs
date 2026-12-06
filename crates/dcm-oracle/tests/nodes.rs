//! Compare the measures of the nodes of an active system of the original with the port: the residual of an r node
//! and the order criterion of two g nodes.
//!
//! The runner of the original plays a scenario, and its hook reads the nodes before `DCM_delete_dimension_system`.
//! The port gets the facts that the original reads from the same nodes. Each property runs 10,000 scenarios with a
//! constant seed, and counts the cases of each branch. Run a property with `--nocapture` to see the counts.

use std::collections::BTreeMap;
use std::ffi::c_void;
use std::sync::Mutex;

use d3u::geom::Vec2;
use dcm_core::measure::residual::{measured_radius, r_node_an_angle, r_node_residual};
use dcm_core::model::dimension::DimensionData;
use dcm_core::model::geometry::GeometryValue;
use dcm_core::model::kinds::{ConstraintKind, GeometryKind};
use dcm_core::resolve::order::{OrderNodes, g_node_criterion};
use dcm_oracle::internal::Locator;
use dcm_oracle::lists::port_g_node;
use dcm_oracle::measure::{
    DataFields, GNodeFacts, GeometryView, MeasureFunctions, MeasureLab, g_node_facts, r_node_parts,
};
use dcm_oracle::port::PortRunner;
use dcm_oracle::scenario::{DimensionSpec, EnumValue, GeometrySpec, Shape, Step};
use dcm_oracle::{Oracle, Runner, Scenario, acquire};
use proptest::prelude::*;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// The environment variable that makes the comparisons also compare the sign and the payload of a NaN.
const STRICT_NAN_VARIABLE: &str = "DCM_ORACLE_STRICT_NAN";

/// The r node types that the tests try on each geometry: RADIUS, CURVE_LENGTH, ARC_LENGTH, and the three locks.
const R_TYPES: [i32; 6] = [3, 25, 31, 32, 33, 34];

// The fixture.

/// Open the original and find the measure functions, or `None` if the original is not available.
fn functions() -> Option<(Oracle, MeasureFunctions)> {
    let oracle = acquire().expect("open the original library")?;
    let functions = MeasureFunctions::load(&oracle).expect("find the measure functions of the original");
    Some((oracle, functions))
}

/// Make a scenario with geometries, dimensions, and steps, and with no optional callback.
fn scenario(geometry: Vec<GeometrySpec>, dimensions: Vec<DimensionSpec>, steps: Vec<Step>) -> Scenario {
    Scenario {
        name: "nodes".to_owned(),
        description: String::new(),
        resolutions: None,
        profile: Default::default(),
        callbacks: Vec::new(),
        geometry,
        patterns: Vec::new(),
        dimensions,
        variables: Vec::new(),
        parameters: Vec::new(),
        equations: Vec::new(),
        loops: Vec::new(),
        steps,
        all_numerical: false,
        task_order: Default::default(),
    }
}

/// Make a geometry of the scenario.
fn geometry(id: u32, shape: Shape) -> GeometrySpec {
    GeometrySpec {
        id,
        shape,
        answers: BTreeMap::new(),
        values: BTreeMap::new(),
    }
}

/// Make a dimension of the scenario.
fn dimension(id: u32, kind: i32, value: f64, geometry: Vec<u32>) -> DimensionSpec {
    DimensionSpec {
        id,
        d_type: EnumValue::Int(kind.into()),
        value,
        geometry,
        answers: BTreeMap::new(),
        multipliers: Vec::new(),
        help_parameters: BTreeMap::new(),
        parameters: None,
        help_points: BTreeMap::new(),
        direction: None,
    }
}

/// Return the name of a shape.
fn shape_name(shape: &Shape) -> &'static str {
    match shape {
        Shape::Point(_) => "point",
        Shape::Line { .. } => "line",
        Shape::Circle { .. } => "circle",
        Shape::Ellipse { .. } => "ellipse",
        Shape::Spline(_) => "spline",
        Shape::Parametric(_) => "parametric",
        Shape::Offset(_) => "offset",
        Shape::Conic(_) => "conic",
        Shape::Set(_) => "set",
        Shape::Size(_) => "size",
    }
}

/// Return the value of a geometry of the original in the form of the port.
fn port_value(g: &GeometryView<'_>) -> GeometryValue {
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
    let mut data = DimensionData::new(ConstraintKind(fields.kind), true, fields.value, 0, None, None);
    data.roots = fields.roots;
    data.offset = fields.offset;
    data.flags = fields.flags;
    data
}

/// Return the bits of a value. A NaN gives one pattern unless [`STRICT_NAN_VARIABLE`] is set.
fn bits(value: f64) -> u64 {
    if value.is_nan() && std::env::var_os(STRICT_NAN_VARIABLE).is_none() {
        f64::NAN.to_bits()
    } else {
        value.to_bits()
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

// The r nodes.

/// What the original does with one r node type on one geometry.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum RNodeKind {
    /// `DCM_add_r` gives a null node
    Rejected,
    /// The node uses the code of `DCM2_r_node::residual(subdiagram)`
    Base,
    /// The class of the node replaces the residual
    Replaced,
}

/// Return what the original does with each type of [`R_TYPES`] on a point, a line, and a circle.
fn r_node_kinds(oracle: &Oracle) -> BTreeMap<(&'static str, i32), RNodeKind> {
    // `residual(subdiagram)` (0x93ff90) uses its own code only if slot 84 holds `residual(double*, subdiagram)`.
    let base = Locator::get(oracle)
        .and_then(|l| l.address("_ZN11DCM2_r_node8residualEPdP15DCM2_subdiagram"))
        .expect("find DCM2_r_node::residual(double*, DCM2_subdiagram*)");
    let shapes = [
        Shape::Point([1.0, 2.0]),
        Shape::Line {
            point: [1.0, 2.0],
            direction: [0.6, 0.8],
        },
        Shape::Circle {
            center: [1.0, 2.0],
            radius: 3.0,
        },
    ];
    let mut kinds = BTreeMap::new();
    for shape in shapes {
        for kind in R_TYPES {
            let s = scenario(
                vec![geometry(1, shape.clone())],
                vec![dimension(2, kind, 1.5, vec![1])],
                vec![Step::AddAll],
            );
            let (_, found) = Runner::original(oracle)
                .run_with(&s, |hook| {
                    let r = hook.node(2).unwrap_or(std::ptr::null_mut());
                    if r.is_null() {
                        return RNodeKind::Rejected;
                    }
                    // SAFETY: the node is an active r node of the run.
                    let parts = unsafe { r_node_parts(r) };
                    if parts.residual_slot == base {
                        RNodeKind::Base
                    } else {
                        RNodeKind::Replaced
                    }
                })
                .expect("run the scenario");
            kinds.insert((shape_name(&shape), kind), found);
        }
    }
    kinds
}

/// The pairs of a geometry and a type that `DCM_add_r` accepts, measured by [`the_r_node_types_of_the_original`].
const ACCEPTED: [(u8, i32); 6] = [(2, 3), (2, 32), (2, 33), (1, 32), (1, 34), (0, 32)];

/// The original accepts the pairs of [`ACCEPTED`], and each of these r nodes uses the code of `residual(subdiagram)`.
/// The test prints the table.
#[test]
fn the_r_node_types_of_the_original() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    let kinds = r_node_kinds(&oracle);
    for ((shape, kind), found) in &kinds {
        eprintln!("{shape} type {kind}: {found:?}");
    }
    let names = ["point", "line", "circle"];
    for ((shape, kind), found) in &kinds {
        let accepted = ACCEPTED
            .iter()
            .any(|&(s, k)| names[usize::from(s)] == *shape && k == *kind);
        let expected = if accepted { RNodeKind::Base } else { RNodeKind::Rejected };
        assert_eq!(*found, expected, "{shape} type {kind}");
    }
}

/// The special values: -0.0, ±1, and values near the tolerances. With `nan`, also NaN and the two infinities.
fn specials(nan: bool) -> Vec<f64> {
    let mut values = vec![-0.0, 1.0, -1.0, 1e-300, 1e-8, -1e-8, 2.2e-15, 1e-11];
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

/// A shape of the kind 0 (point), 1 (line), or 2 (circle), with a unit direction for a line.
fn shape(kind: u8, nan: bool) -> BoxedStrategy<Shape> {
    let point = [number(nan), number(nan)];
    match kind {
        0 => point.prop_map(Shape::Point).boxed(),
        1 => (point, -std::f64::consts::PI..std::f64::consts::PI)
            .prop_map(|(point, angle)| Shape::Line {
                point,
                direction: [d3u::maths::cos(angle), d3u::maths::sin(angle)],
            })
            .boxed(),
        _ => (point, prop_oneof![4 => 0.0..10.0_f64, 1 => number(nan)])
            .prop_map(|(center, radius)| Shape::Circle { center, radius })
            .boxed(),
    }
}

/// `DCM2_r_node::residual(subdiagram)` and `r_node_residual` agree. The port gets the measure of `measured_radius`
/// for the radius types, the value of the dimension data of the node, and the angle test of `r_node_an_angle`.
fn r_node_residual_agrees(nan: bool) {
    let Some((oracle, functions)) = functions() else {
        return;
    };
    let base = Locator::get(&oracle)
        .and_then(|l| l.address("_ZN11DCM2_r_node8residualEPdP15DCM2_subdiagram"))
        .expect("find DCM2_r_node::residual(double*, DCM2_subdiagram*)");
    let tally = Tally::default();
    let strategy = prop::sample::select(&ACCEPTED[..]).prop_flat_map(move |(s, kind)| {
        (
            shape(s, nan),
            Just(kind),
            number(nan),
            prop_oneof![3 => Just(1.0), 1 => number(nan)],
        )
    });
    check(&strategy, |(shape, kind, value, scale)| {
        let s = scenario(
            vec![geometry(1, shape.clone())],
            vec![dimension(2, kind, value, vec![1])],
            vec![Step::AddAll],
        );
        let (_, outcome) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                let r = hook.node(2).unwrap_or(std::ptr::null_mut());
                if r.is_null() {
                    return Ok(Some("rejected"));
                }
                // SAFETY: the node is an active r node of the run.
                let parts = unsafe { r_node_parts(r) };
                if parts.residual_slot != base {
                    return Ok(Some("replaced residual"));
                }
                // SAFETY: the system of the run stays active for the lab.
                let lab = unsafe { MeasureLab::new(functions, hook.ds()) };
                // SAFETY: the node is an active r node with one bond.
                let Some(theirs) = (unsafe { lab.r_node_residual(r, scale) }) else {
                    return Ok(Some("only port: solver index"));
                };
                let measure = if matches!(kind, 3 | 10 | 11 | 35) {
                    measured_radius(ConstraintKind(kind), &port_value(&parts.geometry))
                } else {
                    None
                };
                let target = port_data(&parts.data).value();
                let angle = r_node_an_angle(ConstraintKind(kind), false);
                let ours = r_node_residual(ConstraintKind(kind), measure, target, angle, scale);
                if bits(theirs) == bits(ours) {
                    Ok(None)
                } else {
                    Err(format!(
                        "r node type {kind} on {shape:?}, value {value}, scale {scale}: data {:?}, original {theirs:e}, port {ours:e}",
                        parts.data
                    ))
                }
            })
            .expect("run the scenario");
        match outcome {
            Ok(Some(skip)) => {
                tally.add(skip);
                Ok(())
            }
            Ok(None) => {
                tally.add(format!("{} type {kind}", shape_name(&shape)));
                Ok(())
            }
            Err(text) => verdict(Some(text)),
        }
    });
    tally.report(
        if nan {
            "the r node residual with NaN"
        } else {
            "the r node residual"
        },
        &[
            ("circle type 3", 1_000),
            ("line type 34", 1_000),
            ("point type 32", 1_000),
        ],
    );
}

/// The r node residual agrees with finite values.
#[test]
fn r_node_residual_agrees_with_finite_values() {
    r_node_residual_agrees(false);
}

/// The r node residual agrees with NaN and infinite values.
#[test]
fn r_node_residual_agrees_with_nan_and_infinite_values() {
    r_node_residual_agrees(true);
}

/// Slot 54 of an application point calls the frustum function `circle_radius` with the application pointer of the
/// point (the base method 0x5b87d0). The callback of the test application gives an error for a point, and the
/// original gets the fallback 0.0.
#[test]
fn an_application_point_asks_the_frustum_for_its_radius() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    let s = scenario(
        vec![geometry(1, Shape::Point([1.0, 2.0]))],
        Vec::new(),
        vec![Step::AddAll],
    );
    let (log, radius) = Runner::original(&oracle)
        .run_with(&s, |hook| {
            let g = hook.node(1).expect("the point is in the system");
            // SAFETY: the node is an active g node of the run.
            let facts = unsafe { g_node_facts(g) };
            facts.geometry.circle_radius()
        })
        .expect("run the scenario");
    assert_eq!(radius, 0.0);
    assert!(
        log.errors().any(|entry| entry.to_string().contains("circle_radius")),
        "the original did not call circle_radius:\n{log}"
    );
}

// The order criterion.

/// The facts of the g nodes of a run, by index, for the order criterion of the port.
struct Facts<'a>(Vec<GNodeFacts<'a>>);

impl Facts<'_> {
    /// Return the geometry of a node.
    fn geometry(&self, n: usize) -> GeometryView<'_> {
        self.0[n].geometry
    }
}

/// The facts that the original reads, for the geometry of a point, a line, or a circle.
impl OrderNodes<usize> for Facts<'_> {
    fn fixed_state(&self, n: &usize) -> i32 {
        self.0[*n].fixed_state
    }
    fn geometry_kind(&self, n: &usize) -> GeometryKind {
        GeometryKind(self.geometry(*n).kind())
    }
    fn type_bit(&self, n: &usize) -> u32 {
        self.geometry(*n).type_bit()
    }
    fn bond_count(&self, n: &usize) -> i32 {
        self.0[*n].bond_count
    }
    fn second_bond_count(&self, n: &usize) -> Option<i32> {
        self.0[*n].second_bond_count
    }
    fn variable_value(&self, n: &usize) -> Option<f64> {
        assert!(!self.0[*n].variable, "a g node of the test is not a variable");
        None
    }
    fn set_member_count(&self, _: &usize) -> i32 {
        unreachable!("the test has no set")
    }
    fn set_mean_position(&self, _: &usize) -> Vec2 {
        unreachable!("the test has no set")
    }
    fn line_direction(&self, n: &usize) -> Vec2 {
        let d = self.geometry(*n).line_direction();
        Vec2::new(d[0], d[1])
    }
    fn line_point(&self, n: &usize) -> Vec2 {
        let p = self.geometry(*n).line_base_point();
        Vec2::new(p[0], p[1])
    }
    fn pattern_values(&self, _: &usize) -> (f64, f64) {
        unreachable!("the test has no pattern")
    }
    fn pattern_member_directions(&self, _: &usize) -> (Vec2, Vec2) {
        unreachable!("the test has no pattern")
    }
    fn position(&self, n: &usize) -> Vec2 {
        let p = self.geometry(*n).value();
        Vec2::new(p[0], p[1])
    }
    fn relative_translation(&self, _: &usize) -> Vec2 {
        unreachable!("the test has no relative transform")
    }
    fn radius(&self, n: &usize) -> f64 {
        self.geometry(*n).circle_radius()
    }
    fn ellipse_radii(&self, _: &usize) -> (f64, f64) {
        unreachable!("the test has no ellipse")
    }
    fn ellipse_direction(&self, _: &usize) -> Vec2 {
        unreachable!("the test has no ellipse")
    }
}

/// The resolutions of the criterion: the default of a system, and other values: linear and angular.
static CRITERION_RESOLUTIONS: [[f64; 2]; 4] = [
    [1e-8, 1.000_000_000_000_000_1e-11],
    [1e-3, 1e-6],
    [0.0, 0.0],
    [1.0, 0.5],
];

/// A model for the order criterion: shapes (frequently near each other), the fixed geometries, the dimensions between
/// pairs, and the r nodes.
#[derive(Clone, Debug)]
struct OrderModel {
    /// The shapes, with the ids 1 to n
    shapes: Vec<Shape>,
    /// The fixed geometries
    fixed: Vec<bool>,
    /// The dimensions: the type, the value, and two geometry indexes
    dimensions: Vec<(i32, f64, usize, usize)>,
    /// The r nodes: the type and the geometry index
    r_nodes: Vec<(i32, usize)>,
    /// The resolutions
    resolutions: [f64; 2],
}

/// The changes of a near copy: zero and values near the tolerances.
static NEAR: [f64; 6] = [0.0, 1e-12, -1e-9, 1e-8, -2e-8, 1e-6];

/// Make the shape `shape` near the shape `other`: the same position or the same direction, with a small change.
fn near(shape: Shape, other: &Shape, delta: f64) -> Shape {
    let anchor = match other {
        Shape::Point(p)
        | Shape::Line { point: p, .. }
        | Shape::Circle { center: p, .. }
        | Shape::Ellipse { center: p, .. } => *p,
        Shape::Spline(spline) => spline.control_points.first().copied().unwrap_or_default(),
        Shape::Parametric(curve) => curve.origin,
        Shape::Offset(_) | Shape::Set(_) | Shape::Size(_) => [0.0, 0.0],
        Shape::Conic(conic) => conic.control_points.first().copied().unwrap_or_default(),
    };
    let moved = [anchor[0] + delta, anchor[1] - delta];
    match (shape, other) {
        (
            shape @ (Shape::Ellipse { .. }
            | Shape::Spline(_)
            | Shape::Parametric(_)
            | Shape::Offset(_)
            | Shape::Conic(_)
            | Shape::Set(_)
            | Shape::Size(_)),
            _,
        ) => shape,
        (Shape::Line { .. }, Shape::Line { direction, .. }) => Shape::Line {
            point: moved,
            direction: [-direction[0], direction[1] + delta],
        },
        (Shape::Point(_), _) => Shape::Point(moved),
        (Shape::Line { direction, .. }, _) => Shape::Line {
            point: moved,
            direction,
        },
        (Shape::Circle { radius, .. }, Shape::Circle { radius: r, .. }) => Shape::Circle {
            center: moved,
            radius: if delta == 0.0 { *r } else { radius },
        },
        (Shape::Circle { radius, .. }, _) => Shape::Circle { center: moved, radius },
    }
}

/// An order model with 2 to 5 geometries.
fn order_model(nan: bool) -> impl Strategy<Value = OrderModel> {
    (2_usize..=5)
        .prop_flat_map(move |n| {
            (
                prop::collection::vec((0_u8..=2).prop_flat_map(move |k| shape(k, nan)), n),
                prop::collection::vec((any::<bool>(), 0..n, prop::sample::select(&NEAR[..])), n),
                prop::collection::vec(prop::bool::weighted(0.3), n),
                prop::collection::vec(
                    (prop::sample::select(vec![0, 1, 4, 5, 6, 7]), number(false), 0..n, 0..n),
                    0..=4,
                ),
                prop::collection::vec((prop::sample::select(vec![3, 32, 33, 34]), 0..n), 0..=2),
                prop::sample::select(&CRITERION_RESOLUTIONS[..]),
            )
        })
        .prop_map(|(mut shapes, nears, fixed, dimensions, r_nodes, resolutions)| {
            for (i, (copy, from, delta)) in nears.into_iter().enumerate() {
                if copy && from != i {
                    shapes[i] = near(shapes[i].clone(), &shapes[from].clone(), delta);
                }
            }
            OrderModel {
                shapes,
                fixed,
                dimensions: dimensions.into_iter().filter(|d| d.2 != d.3).collect(),
                r_nodes,
                resolutions,
            }
        })
}

/// Make the scenario of an order model. The geometries have the ids 1 to n, the dimensions the ids 101 and more, and
/// the r nodes the ids 201 and more.
fn order_scenario(model: &OrderModel) -> Scenario {
    let id = |i: usize| u32::try_from(i + 1).expect("a small index");
    let geometry_specs = model
        .shapes
        .iter()
        .enumerate()
        .map(|(i, s)| geometry(id(i), s.clone()))
        .collect();
    let mut dimensions: Vec<DimensionSpec> = model
        .dimensions
        .iter()
        .enumerate()
        .map(|(k, &(kind, value, a, b))| dimension(101 + id(k) - 1, kind, value, vec![id(a), id(b)]))
        .collect();
    dimensions.extend(
        model
            .r_nodes
            .iter()
            .enumerate()
            .map(|(k, &(kind, g))| dimension(201 + id(k) - 1, kind, 1.0, vec![id(g)])),
    );
    let mut steps = vec![Step::AddAll];
    steps.extend(
        model
            .fixed
            .iter()
            .enumerate()
            .filter(|(_, f)| **f)
            .map(|(i, _)| Step::Fix { id: id(i) }),
    );
    scenario(geometry_specs, dimensions, steps)
}

/// `DCM2_g_node::dcm_order_criterion_calc` and `g_node_criterion` agree for each ordered pair of g nodes of a run,
/// also a node with itself. The port gets the facts that the original reads from the nodes.
fn g_node_criterion_agrees(nan: bool) {
    let Some((oracle, functions)) = functions() else {
        return;
    };
    let tally = Tally::default();
    check(&order_model(nan), |model| {
        let s = order_scenario(&model);
        let (_, outcome) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                let nodes: Vec<*mut c_void> = (1..=model.shapes.len())
                    .filter_map(|i| hook.node(u32::try_from(i).expect("a small index")))
                    .filter(|g| !g.is_null())
                    .collect();
                // SAFETY: the system of the run stays active for the lab, and each node is an active g node.
                let mut lab = unsafe { MeasureLab::new(functions, hook.ds()) };
                let [_, _, zero] = lab.resolutions();
                lab.set_resolutions([model.resolutions[0], model.resolutions[1], zero]);
                // SAFETY: each node is an active g node of the run.
                let facts = Facts(nodes.iter().map(|&g| unsafe { g_node_facts(g) }).collect());
                let mut found = Vec::new();
                for (i, &a) in nodes.iter().enumerate() {
                    for (j, &b) in nodes.iter().enumerate() {
                        // SAFETY: the two nodes are active g nodes of the run.
                        let theirs = unsafe { lab.g_node_criterion(a, b) };
                        let ours = g_node_criterion(&facts, &i, &j, model.resolutions[0], model.resolutions[1]);
                        if theirs != ours {
                            return Err(format!(
                                "criterion of {i} and {j}: original {theirs}, port {ours}, facts {:?} {:?}",
                                facts.0[i], facts.0[j]
                            ));
                        }
                        found.push(format!("result {ours}"));
                        if i != j {
                            let (p, q) = (&facts.0[i], &facts.0[j]);
                            let first = |f: &GNodeFacts<'_>| {
                                (f.fixed_state, f.geometry.kind(), f.bond_count, f.second_bond_count)
                            };
                            if first(p) == first(q) {
                                // The geometry values give the result: the line, the position, or the radius tests.
                                found.push(format!("two nodes with the same first facts, result {ours}"));
                            }
                        }
                    }
                }
                let deciding: Vec<String> = facts
                    .0
                    .iter()
                    .map(|f| {
                        format!(
                            "fixed {} bonds {} second {:?}",
                            f.fixed_state, f.bond_count, f.second_bond_count
                        )
                    })
                    .collect();
                Ok((found, deciding))
            })
            .expect("run the scenario");
        match outcome {
            Ok((found, deciding)) => {
                for value in found {
                    tally.add(value);
                }
                for fact in deciding {
                    tally.add(fact);
                }
                Ok(())
            }
            Err(text) => verdict(Some(format!("{model:?}: {text}"))),
        }
    });
    tally.report(
        if nan {
            "the order criterion with NaN"
        } else {
            "the order criterion"
        },
        &[
            ("result 1", 5_000),
            ("result -1", 5_000),
            ("result 0", 5_000),
            ("two nodes with the same first facts, result 1", 500),
            ("two nodes with the same first facts, result -1", 500),
            ("two nodes with the same first facts, result 0", 100),
        ],
    );
}

/// The order criterion agrees with finite values.
#[test]
fn g_node_criterion_agrees_with_finite_values() {
    g_node_criterion_agrees(false);
}

/// The order criterion agrees with NaN and infinite values.
#[test]
fn g_node_criterion_agrees_with_nan_and_infinite_values() {
    g_node_criterion_agrees(true);
}

// The plan.

/// The plan facts of a g node of the original after a solve.
#[derive(Clone, Copy, Debug, PartialEq)]
struct PlanFacts {
    /// The sequence of the resolve (+320): 1 for the first resolved node
    sequence: i32,
    /// The resolvable type (+288)
    resolvable_type: i32,
    /// The value of the s index data at the pointer +256
    s_value: f64,
    /// The case of the s index data at the pointer +256
    s_case: i32,
    /// The dwords +148 and +152
    classes: (i32, i32),
}

/// Read the plan facts of a g node.
///
/// # Safety
///
/// `g` must be an active g node of the original.
unsafe fn plan_facts(g: *mut c_void) -> PlanFacts {
    let base = g.cast::<u8>();
    // SAFETY: +288 and +320 are dwords of a g node, and +256 points to the 16-byte s index data that
    // `DCM2_g_node::construct` (0x5e38d0) makes: a `double` at +0 and a case at +8.
    unsafe {
        let data = base.add(256).cast::<*const u8>().read();
        PlanFacts {
            sequence: base.add(320).cast::<i32>().read(),
            resolvable_type: base.add(288).cast::<i32>().read(),
            s_value: data.cast::<f64>().read(),
            s_case: data.add(8).cast::<i32>().read(),
            classes: (base.add(148).cast::<i32>().read(), base.add(152).cast::<i32>().read()),
        }
    }
}

/// The plan of the slice models in the original: the sequence of the resolve, the s index, and the equivalence
/// classes of each node (F, P1, P2). The second `DCM_re_evaluate` of each scenario uses the plan again, thus the
/// facts are the facts of the first solve.
///
/// - The star resolves P1, P2, then F, for the two add orders. P1 and P2 keep the s index of `construct` (0.0, the
///   case 2): they go through the level-0 list Z, not through the level-1 heap.
/// - The class at +152 is the position in `unknown_list` after `order_dcm` (F, then the larger x for the star, the
///   smaller bond count for the chain). `prune_overconstrained` (0x644410) puts the nodes into buckets by class and
///   back, and thus reverses the classes in `unknown_list`.
/// - The chain resolves P2 (s index 2.0, the case 4), P1 (the case 3), then F.
#[test]
fn the_plan_of_the_star_and_of_the_chain_in_the_original() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    let fact = |sequence, resolvable_type, s_value, s_case, class| PlanFacts {
        sequence,
        resolvable_type,
        s_value,
        s_case,
        classes: (0, class),
    };
    let star = [fact(3, 4, 0.0, 2, 1), fact(1, 4, 0.0, 2, 2), fact(2, 4, 0.0, 2, 3)];
    let chain = [
        fact(3, 4, 0.0, 2, 1),
        fact(2, 4, 0.042_108_213_082_245_69, 3, 3),
        fact(1, 4, 2.0, 4, 2),
    ];
    for (name, expected) in [
        ("r5_star", star),
        ("r5_star_swapped", star),
        ("r5_chain", chain),
        ("r5_chain_swapped", chain),
    ] {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenarios")
            .join(format!("{name}.json"));
        let s = Scenario::read(&path).expect("read the scenario");
        let (_, facts) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                [1, 2, 3].map(|id| {
                    let g = hook.node(id).expect("a node of the scenario");
                    // SAFETY: the node is an active g node of the run.
                    unsafe { plan_facts(g) }
                })
            })
            .expect("run the scenario");
        assert_eq!(facts, expected, "{name}");
    }
}

/// The equivalence classes (+148, +152, +156, +160) and the sequence of the resolve (+320) of each geometry of
/// more slice models in the original, in the order of the scenario ids. The models with a fixed line and a fixed
/// point show that a step before `prune_equivalent` puts the fixed line first.
#[test]
fn the_classes_of_the_slice_models_in_the_original() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    type Row = ([i32; 4], i32);
    let models: [(&str, &[Row]); 6] = [
        (
            "r5_point_two_distances",
            &[([0, 2, 0, 0], 3), ([0, 1, 0, 0], 2), ([0, 3, 0, 0], 1)],
        ),
        (
            "r5_line_angle_distance",
            &[([1, 0, 0, 1], 3), ([0, 2, 0, 0], 2), ([3, 0, 0, 2], 1)],
        ),
        ("r5_circle_radius_tangent", &[([0, 1, 1, 0], 2), ([0, 2, 2, 0], 1)]),
        (
            "o4_angle_lines",
            &[
                ([1, 0, 0, 1], 4),
                ([4, 0, 0, 2], 1),
                ([0, 3, 0, 0], 2),
                ([0, 2, 0, 0], 3),
            ],
        ),
        (
            "o4_rectangle",
            &[
                ([1, 0, 0, 1], 8),
                ([1, 0, 0, 1], 5),
                ([-1, 0, 0, 2], 6),
                ([-1, 0, 0, 2], 3),
                ([0, 5, 0, 0], 7),
                ([0, 3, 0, 0], 2),
                ([0, 2, 0, 0], 1),
                ([0, 4, 0, 0], 4),
            ],
        ),
        (
            "o4_twelve_geometries",
            &[
                ([0, 2, 0, 0], 13),
                ([0, 5, 0, 0], 9),
                ([0, 4, 0, 0], 5),
                ([0, 6, 0, 0], 8),
                ([1, 0, 0, 1], 12),
                ([-1, 0, 0, 3], 7),
                ([1, 0, 0, 2], 6),
                ([-1, 0, 0, 4], 11),
                ([0, 8, 7, 0], 10),
                ([0, 3, 5, 0], 4),
                ([0, 7, 6, 0], 2),
                ([0, 3, 0, 0], 3),
            ],
        ),
    ];
    for (name, expected) in models {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenarios")
            .join(format!("{name}.json"));
        let s = Scenario::read(&path).expect("read the scenario");
        let ids: Vec<u32> = s.geometry.iter().map(|g| g.id).collect();
        let (_, rows) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                ids.iter()
                    .map(|&id| {
                        let g = hook.node(id).expect("a node of the scenario").cast::<u8>();
                        // SAFETY: the node is an active g node of the run, and +148 to +163 and +320 are dwords.
                        unsafe {
                            let at = |offset: usize| g.add(offset).cast::<i32>().read();
                            ([at(148), at(152), at(156), at(160)], at(320))
                        }
                    })
                    .collect::<Vec<Row>>()
            })
            .expect("run the scenario");
        assert_eq!(rows, expected, "{name}");
    }
}

/// The plan facts of three models with line partners in the original, after `add_all`, `fix` of the id 1, and
/// `re_evaluate`: the sequence (+320), the resolvable type (+288), and the value, the bits, and the case of the s
/// index, for the ids 1, 2, and 3. Each node with two bonds gets its s index from `s_index_from_two` (0x58b650).
///
/// - a: a fixed line, a point with a distance to the line and to a point on the line (COINCIDENT)
/// - b: a fixed point, a point with a distance to the fixed point and to a free line
/// - c: a fixed point, a line with a distance to the fixed point and to a free point (two point partners)
#[test]
fn the_s_index_of_line_partners_in_the_original() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    type Facts = [(i32, i32, f64, u64, i32); 3];
    let line = |id, p: [f64; 2], d: [f64; 2]| geometry(id, Shape::Line { point: p, direction: d });
    let point = |id, p: [f64; 2]| geometry(id, Shape::Point(p));
    let (distance, coincident) = (0, 6);
    let fixed = (3, 4, 0.0, 0, 2);
    let models: [(&str, Vec<GeometrySpec>, Vec<DimensionSpec>, Facts); 3] = [
        (
            "a",
            vec![
                line(1, [0.0, 0.0], [1.0, 0.0]),
                point(2, [2.0, 3.0]),
                point(3, [5.0, 0.5]),
            ],
            vec![
                dimension(10, distance, 4.0, vec![2, 1]),
                dimension(11, coincident, 0.0, vec![3, 1]),
                dimension(12, distance, 6.0, vec![2, 3]),
            ],
            [
                fixed,
                (2, 4, 0.768_221_279_597_375_7, 0x3FE8_9544_CAFE_C8B6, 3),
                (1, 4, 0.768_221_279_597_375_7, 0x3FE8_9544_CAFE_C8B6, 3),
            ],
        ),
        (
            "b",
            vec![
                point(1, [0.0, 0.0]),
                point(2, [1.5, 0.2]),
                line(3, [3.0, 1.0], [0.6, 0.8]),
            ],
            vec![
                dimension(10, distance, 2.0, vec![1, 2]),
                dimension(11, distance, 1.0, vec![2, 3]),
            ],
            [
                fixed,
                (2, 4, 0.700_467_716_482_395_1, 0x3FE6_6A3B_45C6_4312, 3),
                (1, 4, 2.0, 0x4000_0000_0000_0000, 4),
            ],
        ),
        (
            "c",
            vec![
                point(1, [0.0, 0.0]),
                line(2, [1.0, 0.3], [0.8, 0.6]),
                point(3, [3.2, 2.5]),
            ],
            vec![
                dimension(10, distance, 2.0, vec![1, 2]),
                dimension(11, distance, 1.0, vec![2, 3]),
            ],
            [
                fixed,
                (2, 4, 0.999_805_924_163_039_9, 0x3FEF_FE68_FE54_12F2, 3),
                (1, 4, 2.0, 0x4000_0000_0000_0000, 4),
            ],
        ),
    ];
    for (name, g, d, expected) in models {
        let s = scenario(
            g,
            d,
            vec![Step::AddAll, Step::Fix { id: 1 }, Step::ReEvaluate { flag: 1 }],
        );
        let (_, facts) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                [1, 2, 3].map(|id| {
                    let g = hook.node(id).expect("a node of the scenario");
                    // SAFETY: the node is an active g node of the run.
                    let f = unsafe { plan_facts(g) };
                    (f.sequence, f.resolvable_type, f.s_value, f.s_value.to_bits(), f.s_case)
                })
            })
            .expect("run the scenario");
        assert_eq!(facts, expected, "model {name}");
    }
}

/// The plan facts of each geometry of the circle scenarios in the two libraries, after the first `re_evaluate`, in the
/// order of the scenario ids: the sequence (+320), the resolvable type (+288), and the bits and the case of the s
/// index. `calculate_s_index` (0x90fa80) loads the bonds of a circle with the circle node (0x682450).
///
/// - `o4_twelve_geometries` (the steps 0 to 3): the circle 9 (two TANGENT bonds to the fixed line 5 and the line 8, and
///   a RADIUS) gets 1.0 with the case 3 at the sequence 10. The circle 10 gets 2.0 with the case 4.
/// - `g7g_circle_level_1_tangents` (the steps 0 to 3): the circle 3 (a TANGENT bond to the fixed line 1, a TANGENT
///   bond to the line 2 with the direction (0.6, 0.8), and a RADIUS) gets 0.8 with the case 3. The line 2 has a
///   fixed point and an angle to the line 1.
///
/// Pitfall (measured): a circle with two TANGENT bonds to two lines that are fixed at the start keeps the s index of
/// `construct` (0.0, the case 2). It does not go through the level-1 heap, thus `calculate_s_index` does not run.
#[test]
fn the_s_index_of_the_circle_scenarios_agrees() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    let (one, two) = (0x3FF0_0000_0000_0000, 0x4000_0000_0000_0000);
    let o4: [SIndexFacts; 12] = [
        (13, 4, (0, 2)),
        (9, 4, (0, 2)),
        (5, 4, (one, 3)),
        (8, 4, (0, 2)),
        (12, 4, (0, 2)),
        (7, 4, (0, 2)),
        (6, 4, (0, 2)),
        (11, 4, (0, 2)),
        (10, 4, (one, 3)),
        (4, 4, (two, 4)),
        (2, 4, (0, 2)),
        (3, 4, (two, 4)),
    ];
    assert_eq!(s_index_facts(&oracle, "o4_twelve_geometries", 4), o4);
    let tangents: [SIndexFacts; 4] = [
        (3, 4, (0, 2)),
        (2, 4, (0, 2)),
        (1, 4, (0.8_f64.to_bits(), 3)),
        (4, 4, (0, 2)),
    ];
    assert_eq!(s_index_facts(&oracle, "g7g_circle_level_1_tangents", 4), tangents);
}

/// The plan facts of a g node: the sequence, the resolvable type, and the bits and the case of the s index.
type SIndexFacts = (i32, i32, (u64, i32));

/// Play the first `steps` steps of a scenario file on the two libraries, compare the [`SIndexFacts`] of each geometry,
/// and return the facts of the original in the order of the scenario ids. O(n) in the geometries.
fn s_index_facts(oracle: &Oracle, file: &str, steps: usize) -> Vec<SIndexFacts> {
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("scenarios")
        .join(format!("{file}.json"));
    let mut s = Scenario::read(&path).expect("read the scenario");
    s.steps.truncate(steps);
    let ids: Vec<u32> = s.geometry.iter().map(|g| g.id).collect();
    let (_, original) = Runner::original(oracle)
        .run_with(&s, |hook| {
            ids.iter()
                .map(|&id| {
                    let g = hook.node(id).expect("a node of the scenario");
                    // SAFETY: the node is an active g node of the run.
                    let f = unsafe { plan_facts(g) };
                    (f.sequence, f.resolvable_type, (f.s_value.to_bits(), f.s_case))
                })
                .collect::<Vec<_>>()
        })
        .expect("run the scenario on the original");
    let (run, port) = PortRunner
        .run_with(&s, |system| {
            ids.iter()
                .map(|&id| {
                    let g = &system.g_nodes[port_g_node(system, id).expect("a node of the port")];
                    (g.sequence, g.resolvable_type, (g.s_index.to_bits(), g.s_index_case.0))
                })
                .collect::<Vec<_>>()
        })
        .expect("run the scenario on the port");
    let port = port.unwrap_or_else(|| panic!("{file}: the port stopped: {:?}", run.stop));
    assert_eq!(port, original, "{file}");
    original
}

/// The identity classes (the dword +144) of each geometry of the slice models in the original, in the order of the
/// scenario ids. `DCM2_idimension_system::prune_identity` (0x632cd0) gives each point, line, and circle a class
/// more than 0. Thus the byte +1688 of the solver of `DCM2_g_node::calculate_s_index` (0x90fa80), which tests
/// `+144 > 0` of the node, is 1 in the slice.
#[test]
fn the_identity_classes_of_the_slice_models_in_the_original() {
    let Some((oracle, _)) = functions() else {
        return;
    };
    let models: [(&str, &[i32]); 7] = [
        ("r5_chain", &[1, 3, 2]),
        ("r5_star", &[1, 2, 3]),
        ("o4_point_line_distance", &[1, 3, 2]),
        ("r5b_free_partners", &[2, 1, 3]),
        ("r5_point_two_distances", &[2, 1, 3]),
        ("r5_line_angle_distance", &[2, 1, 3]),
        ("o4_rectangle", &[1, 6, 8, 7, 5, 3, 2, 4]),
    ];
    for (name, expected) in models {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("scenarios")
            .join(format!("{name}.json"));
        let s = Scenario::read(&path).expect("read the scenario");
        let ids: Vec<u32> = s.geometry.iter().map(|g| g.id).collect();
        let (_, classes) = Runner::original(&oracle)
            .run_with(&s, |hook| {
                ids.iter()
                    .map(|&id| {
                        let g = hook.node(id).expect("a node of the scenario").cast::<u8>();
                        // SAFETY: the node is an active g node of the run, and +144 is a dword.
                        unsafe { g.add(144).cast::<i32>().read() }
                    })
                    .collect::<Vec<i32>>()
            })
            .expect("run the scenario");
        assert_eq!(classes, expected, "{name}");
    }
}
