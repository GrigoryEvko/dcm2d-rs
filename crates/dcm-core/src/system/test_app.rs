//! A recording application for the tests of the core.
//!
//! The application answers from a small model of points, lines, circles, and dimensions. It records each
//! callback with its arguments, in the text form `name(arguments)`. A test compares these entries with the order
//! of the original (the records of the oracle).

use std::cell::RefCell;
use std::collections::HashMap;

use dcm_frustum::app::{
    AppPtr, Control, DimensionRead, DirectedDistance, Ellipses, Equations, GeometryOutput, GeometryProperty,
    GeometryRead, HelpParameters, Patterns, Resolution, StatusOutput, TaskSet,
};
use dcm_frustum::app::{Offsets, Parametrics, ValueOutput};
use dcm_types::enums::{DNodeStatus, DType, FOutcome, GNodeStatus, GType, NodeType};
use dcm_types::ffi;
use dcm_types::handles::AnyNode;

/// One geometry of the model.
#[derive(Clone, Copy, Debug)]
pub enum Shape {
    /// A point at a position
    Point([f64; 2]),
    /// A line through a point with a direction
    Line([f64; 2], [f64; 2]),
    /// A circle with a centre and a radius
    Circle([f64; 2], f64),
    /// An ellipse with a centre, a major direction, a major radius, and a minor radius
    Ellipse([f64; 2], [f64; 2], f64, f64),
    /// A set of the type (one of the four set types)
    Set(GType),
    /// A size (`DCM_DISTANCE_SIZE`) with the start value that `size_start_value` gives
    Size(f64),
}

/// The recording application.
#[derive(Debug, Default)]
pub struct TestApp {
    /// The geometry of each application pointer
    pub shapes: HashMap<usize, Shape>,
    /// The type and the value of each dimension pointer
    pub dimensions: HashMap<usize, (DType, f64)>,
    /// The recorded callbacks
    pub log: RefCell<Vec<String>>,
    /// The answer of `abort_dcm`
    pub abort_answer: bool,
    /// The answer of `dimension_alignment`, or `None` for the default 0 (`NOT_SPECIFIED`)
    pub alignment_answer: Option<i32>,
    /// The answer of `tangent_alignment`, or `None` for the default 3 (`FREE`)
    pub tangent_answer: Option<i32>,
    /// The answer of `equal_derivative_alignment`, or `None` for the default 2 (`DCM_ED_ALIGNMENT_CURRENT`)
    pub ed_alignment_answer: Option<i32>,
    /// The value of each variable pointer: the answer of `variable_start_value`. `variable_new_value` changes it.
    pub variables: RefCell<HashMap<usize, f64>>,
    /// The type and the constant of each equation pointer
    pub equations: HashMap<usize, (i32, f64)>,
    /// The answers of `inequality_minimum` and `inequality_maximum` of each equation pointer. No entry gives no bound
    pub bounds: HashMap<usize, (Option<f64>, Option<f64>)>,
    /// The value of each coefficient pointer
    pub coefficients: HashMap<usize, f64>,
    /// The answer of `pattern_multiplier` for each patterned dimension pointer
    pub multipliers: HashMap<usize, i32>,
    /// The terms (the handle of the variable and the coefficient) of each non-linear equation pointer: the residual is
    /// the constant of [`Self::equations`] plus c·x of each term, with x from `DCM_value` (the reader of the callback)
    pub residual_terms: HashMap<usize, Vec<(dcm_types::handles::VNode, f64)>>,
    /// The help parameter of each (dimension pointer, geometry pointer): `ellipse_dimension_parameter` gives
    /// `PARAMETER` and the value, and `VECTOR` for a pair with no value. `dimension_parameter_update` changes it.
    pub help_parameters: RefCell<HashMap<(usize, usize), f64>>,
    /// The answer of `pattern_2d_multipliers` for each 2D patterned dimension pointer
    pub multipliers_2d: HashMap<usize, (i32, i32)>,
    /// The matrix of `relative_transform_transform` for each relative transform pointer. A pointer with no matrix
    /// gets the identity.
    pub relative_transforms: HashMap<usize, [[f64; 3]; 3]>,
    /// The code of `relative_transform_transform` for each relative transform pointer. A pointer with no code gets 0
    /// (specified).
    pub relative_transform_codes: HashMap<usize, i32>,
    /// The matrix of `copy_transform` for each copy pointer. A pointer with no matrix gets the identity.
    pub copy_transforms: HashMap<usize, [[f64; 3]; 3]>,
    /// The help point of each (dimension pointer, geometry pointer): the answer of `dimension_point`. A pair with no
    /// point gives `DCM_FALSE`. `dimension_point_update` changes it.
    pub dimension_points: RefCell<HashMap<(usize, usize), [f64; 2]>>,
    /// The answer of `equal_distance_half_space` for each wanted half space, or `None` for the default 0
    /// (`DCM_HALF_SPACE_NOT_SPECIFIED`)
    pub half_space_answer: Option<i32>,
    /// The tasks that `run_multiple_tasks` runs with `TaskSet::run`, in this order, and then the result
    /// `DCM_F_OUTCOME_OK`. `None` gives the default of the library: no task and `DCM_F_OUTCOME_NOT_REGISTERED`, with no
    /// record.
    pub task_runs: Option<Vec<i32>>,
}

impl TestApp {
    /// Record one callback.
    pub(crate) fn record(&self, entry: String) {
        self.log.borrow_mut().push(entry);
    }

    /// Return the shape of a pointer.
    ///
    /// # Panics
    ///
    /// If the test gave no shape for the pointer.
    fn shape(&self, g: AppPtr) -> Shape {
        *self
            .shapes
            .get(&g.addr())
            .unwrap_or_else(|| panic!("the test gives no shape for the pointer {g:?}"))
    }

    /// Return the dimension of a pointer.
    ///
    /// # Panics
    ///
    /// If the test gave no dimension for the pointer.
    fn dimension(&self, d: AppPtr) -> (DType, f64) {
        *self
            .dimensions
            .get(&d.addr())
            .unwrap_or_else(|| panic!("the test gives no dimension for the pointer {d:?}"))
    }

    /// Return the recorded callbacks and clear the log.
    pub fn take_log(&self) -> Vec<String> {
        std::mem::take(&mut *self.log.borrow_mut())
    }
}

impl GeometryRead for TestApp {
    fn g_identify(&self, g: AppPtr) -> GType {
        self.record(format!("g_identify({})", g.addr()));
        match self.shape(g) {
            Shape::Point(_) => GType::Point,
            Shape::Line(..) => GType::Line,
            Shape::Circle(..) => GType::Circle,
            Shape::Ellipse(..) => GType::Ellipse,
            Shape::Set(kind) => kind,
            Shape::Size(_) => GType::DistanceSize,
        }
    }
    fn point_point(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("point_point({})", g.addr()));
        match self.shape(g) {
            Shape::Point(p) => p,
            other => panic!("point_point on {other:?}"),
        }
    }
    fn line_point(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("line_point({})", g.addr()));
        match self.shape(g) {
            Shape::Line(p, _) => p,
            other => panic!("line_point on {other:?}"),
        }
    }
    fn line_direction(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("line_direction({})", g.addr()));
        match self.shape(g) {
            Shape::Line(_, d) => d,
            other => panic!("line_direction on {other:?}"),
        }
    }
    fn circle_center(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("circle_center({})", g.addr()));
        match self.shape(g) {
            Shape::Circle(c, _) => c,
            other => panic!("circle_center on {other:?}"),
        }
    }
    fn circle_radius(&self, g: AppPtr) -> f64 {
        self.record(format!("circle_radius({})", g.addr()));
        match self.shape(g) {
            Shape::Circle(_, r) => r,
            other => panic!("circle_radius on {other:?}"),
        }
    }
}

impl DimensionRead for TestApp {
    fn dimension_type(&self, d: AppPtr) -> DType {
        self.record(format!("dimension_type({})", d.addr()));
        self.dimension(d).0
    }
    fn dimension_value(&self, d: AppPtr) -> f64 {
        self.record(format!("dimension_value({})", d.addr()));
        self.dimension(d).1
    }
    fn dimension_point(&self, d: AppPtr, g: AppPtr) -> Option<[f64; 2]> {
        self.record(format!("dimension_point({}, {})", d.addr(), g.addr()));
        self.dimension_points.borrow().get(&(d.addr(), g.addr())).copied()
    }
    fn directed_distance(&self, d: AppPtr) -> DirectedDistance {
        self.record(format!("directed_distance({})", d.addr()));
        DirectedDistance::NOT_DIRECTED
    }
    /// An EQUAL of the test application is always equal in DISTANCE (0).
    fn equal_value_dimension_type(&self, d: AppPtr) -> ffi::DCM_d_type {
        self.record(format!("equal_value_dimension_type({})", d.addr()));
        ffi::DCM_d_type(0)
    }
    fn ellipse_dimension_parameter(&self, d: AppPtr, g: AppPtr) -> (ffi::DCM_ellipse_parameter, f64) {
        self.record(format!("ellipse_dimension_parameter({}, {})", d.addr(), g.addr()));
        self.help_parameters
            .borrow()
            .get(&(d.addr(), g.addr()))
            .map_or((ffi::DCM_ellipse_parameter(1), 0.0), |&t| {
                (ffi::DCM_ellipse_parameter(0), t)
            })
    }
}

impl Ellipses for TestApp {
    fn ellipse_center(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("ellipse_center({})", g.addr()));
        match self.shape(g) {
            Shape::Ellipse(c, ..) => c,
            other => panic!("ellipse_center on {other:?}"),
        }
    }
    fn ellipse_direction(&self, g: AppPtr) -> [f64; 2] {
        self.record(format!("ellipse_direction({})", g.addr()));
        match self.shape(g) {
            Shape::Ellipse(_, d, ..) => d,
            other => panic!("ellipse_direction on {other:?}"),
        }
    }
    fn ellipse_major_radius(&self, g: AppPtr) -> f64 {
        self.record(format!("ellipse_major_radius({})", g.addr()));
        match self.shape(g) {
            Shape::Ellipse(_, _, a, _) => a,
            other => panic!("ellipse_major_radius on {other:?}"),
        }
    }
    fn ellipse_minor_radius(&self, g: AppPtr) -> f64 {
        self.record(format!("ellipse_minor_radius({})", g.addr()));
        match self.shape(g) {
            Shape::Ellipse(_, _, _, b) => b,
            other => panic!("ellipse_minor_radius on {other:?}"),
        }
    }
    fn set_major_radius(&self, g: AppPtr, radius: f64) {
        self.record(format!("set_major_radius({}, {radius})", g.addr()));
    }
    fn set_minor_radius(&self, g: AppPtr, radius: f64) {
        self.record(format!("set_minor_radius({}, {radius})", g.addr()));
    }
}

impl HelpParameters for TestApp {
    fn dimension_parameter(&self, d: AppPtr, g: AppPtr) -> f64 {
        self.record(format!("dimension_parameter({}, {})", d.addr(), g.addr()));
        self.help_parameters
            .borrow()
            .get(&(d.addr(), g.addr()))
            .copied()
            .unwrap_or_else(|| panic!("the test gave no help parameter for ({}, {})", d.addr(), g.addr()))
    }
    fn dimension_point_update(&self, d: AppPtr, g: AppPtr, point: [f64; 2]) {
        self.record(format!("dimension_point_update({}, {}, {point:?})", d.addr(), g.addr()));
        self.dimension_points.borrow_mut().insert((d.addr(), g.addr()), point);
    }
    fn dimension_parameter_update(&self, value: f64, d: AppPtr, g: AppPtr) {
        self.record(format!(
            "dimension_parameter_update({value}, {}, {})",
            d.addr(),
            g.addr()
        ));
        self.help_parameters.borrow_mut().insert((d.addr(), g.addr()), value);
    }
}

/// The test application has no parametric curve: each method is the default of the trait, the same as a null field.
impl Parametrics for TestApp {}

/// Each offset curve is on the side 1 (right) at the distance 0.5 from its parent. The other methods are the
/// defaults of the trait.
impl Offsets for TestApp {
    fn offset_orientation(&self, offset: AppPtr, parent: AppPtr) -> ffi::DCM_offset_side {
        self.record(format!("offset_orientation({}, {})", offset.addr(), parent.addr()));
        ffi::DCM_offset_side::DCM_OFFSET_RIGHT
    }

    fn offset_distance(&self, offset: AppPtr, parent: AppPtr) -> f64 {
        self.record(format!("offset_distance({}, {})", offset.addr(), parent.addr()));
        0.5
    }
}

/// The core calls no output of this trait yet: each method is the default of the trait, the same as a null field.
impl ValueOutput for TestApp {}

/// The query callbacks record their call and give the default answer of the library.
impl Resolution for TestApp {
    fn dd_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.record(format!("dd_alignment({})", d.addr()));
        ffi::DCM_alignment(0)
    }
    fn dimension_alignment(&self, d: AppPtr) -> ffi::DCM_alignment {
        self.record(format!("dimension_alignment({})", d.addr()));
        ffi::DCM_alignment(self.alignment_answer.unwrap_or(0))
    }
    fn symmetry_alignment(&self, d: AppPtr) -> ffi::DCM_sym_alignment {
        self.record(format!("symmetry_alignment({})", d.addr()));
        ffi::DCM_sym_alignment(self.alignment_answer.unwrap_or(0))
    }
    fn tangent_alignment(&self, d: AppPtr) -> ffi::DCM_tan_alignment {
        self.record(format!("tangent_alignment({})", d.addr()));
        ffi::DCM_tan_alignment(self.tangent_answer.unwrap_or(3))
    }
    fn normal_alignment(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> ffi::DCM_norm_alignment {
        self.record(format!("normal_alignment({}, {}, {})", d.addr(), g1.addr(), g2.addr()));
        ffi::DCM_norm_alignment(3)
    }
    fn equal_derivative_alignment(&self, d: AppPtr) -> ffi::DCM_ed_alignment {
        self.record(format!("equal_derivative_alignment({})", d.addr()));
        ffi::DCM_ed_alignment(self.ed_alignment_answer.unwrap_or(2))
    }
    fn dimension_rigid(&self, d: AppPtr) -> ffi::DCM_d_rigidity {
        self.record(format!("dimension_rigid({})", d.addr()));
        ffi::DCM_d_rigidity(0)
    }
    fn dimension_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        self.record(format!(
            "dimension_half_space({}, {}, {}, {want:?})",
            d.addr(),
            g1.addr(),
            g2.addr()
        ));
        (ffi::DCM_half_space(0), ffi::DCM_half_space(0))
    }
    fn equal_distance_half_space(
        &self,
        d: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
        want: (bool, bool),
    ) -> (ffi::DCM_half_space, ffi::DCM_half_space) {
        self.record(format!(
            "equal_distance_half_space({}, {}, {}, {want:?})",
            d.addr(),
            g1.addr(),
            g2.addr()
        ));
        let answer = ffi::DCM_half_space(self.half_space_answer.unwrap_or(0));
        (answer, answer)
    }
}

impl GeometryProperty for TestApp {
    fn relative_transform_transform(&self, r: AppPtr) -> (ffi::DCM_relative_transform_transform_return, [[f64; 3]; 3]) {
        let code = self.relative_transform_codes.get(&r.addr()).copied().unwrap_or(0);
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let matrix = self.relative_transforms.get(&r.addr()).copied().unwrap_or(identity);
        self.record(format!("relative_transform_transform({}) = {code}", r.addr()));
        (ffi::DCM_relative_transform_transform_return(code), matrix)
    }
    fn copy_transform(&self, copy: AppPtr, original: AppPtr) -> [[f64; 3]; 3] {
        self.record(format!("copy_transform({}, {})", copy.addr(), original.addr()));
        let identity = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        self.copy_transforms.get(&copy.addr()).copied().unwrap_or(identity)
    }
    fn size_start_value(&self, g: AppPtr) -> f64 {
        self.record(format!("size_start_value({})", g.addr()));
        match self.shape(g) {
            Shape::Size(value) => value,
            _ => panic!("size_start_value of the pointer {g:?}, which is not a size"),
        }
    }
}

impl GeometryOutput for TestApp {
    fn transform(&self, g: AppPtr, matrix: &[[f64; 3]; 3]) {
        self.record(format!("transform({}, {matrix:?})", g.addr()));
    }
    fn set_radius(&self, g: AppPtr, radius: f64) {
        self.record(format!("set_radius({}, {radius})", g.addr()));
    }
    fn spline_update(&self, g: AppPtr, mask: u32) {
        self.record(format!("spline_update({}, {mask:#x})", g.addr()));
    }
}

impl StatusOutput for TestApp {
    fn g_status(&self, old: GNodeStatus, new: GNodeStatus, g: AppPtr) {
        self.record(format!("g_status({}, {}, {})", old as i32, new as i32, g.addr()));
    }
    fn v_status(&self, old: GNodeStatus, new: GNodeStatus, v: AppPtr) {
        self.record(format!("v_status({}, {}, {})", old as i32, new as i32, v.addr()));
    }
    fn p_status(&self, old: GNodeStatus, new: GNodeStatus, p: AppPtr) {
        self.record(format!("p_status({}, {}, {})", old as i32, new as i32, p.addr()));
    }
    fn e_status(&self, old: dcm_types::enums::DNodeStatus, new: dcm_types::enums::DNodeStatus, e: AppPtr) {
        self.record(format!("e_status({}, {}, {})", old as i32, new as i32, e.addr()));
    }
    fn new_underdefined_status(&self, old: i32, new: i32, g: AppPtr) {
        self.record(format!("new_underdefined_status({old}, {new}, {})", g.addr()));
    }
    fn d_status(&self, old: DNodeStatus, new: DNodeStatus, d: AppPtr) {
        self.record(format!("d_status({}, {}, {})", old as i32, new as i32, d.addr()));
    }
    fn d_satisfied_status(&self, status: dcm_types::enums::SatisfiedStatus, d: AppPtr) {
        self.record(format!("d_satisfied_status({}, {})", status as i32, d.addr()));
    }
}

impl Control for TestApp {
    fn abort_dcm(&self, ds: AppPtr) -> bool {
        self.record(format!("abort_dcm({})", ds.addr()));
        self.abort_answer
    }

    fn erased_node(&self, kind: NodeType, _node: AnyNode, app: AppPtr) {
        self.record(format!("erased_node({}, {})", kind as i32, app.addr()));
    }

    fn run_multiple_tasks(&self, ds: AppPtr, tasks: &dyn TaskSet) -> FOutcome {
        let Some(indexes) = &self.task_runs else {
            return FOutcome::NotRegistered;
        };
        self.record(format!("run_multiple_tasks({}, {})", ds.addr(), tasks.count()));
        for &index in indexes {
            let outcome = tasks.run(index);
            self.record(format!("task({index}) = {}", outcome as i32));
        }
        FOutcome::Ok
    }

    /// The test application registers `size_start_value` and `equal_value_dimension_type`, which have no default.
    fn registered_function(&self, field: &str) -> usize {
        usize::from(matches!(field, "size_start_value" | "equal_value_dimension_type"))
    }
}

impl Equations for TestApp {
    fn variable_start_value(&self, v: AppPtr) -> f64 {
        let value = *self
            .variables
            .borrow()
            .get(&v.addr())
            .unwrap_or_else(|| panic!("the test gave no variable for {}", v.addr()));
        self.record(format!("variable_start_value({}) = {value}", v.addr()));
        value
    }

    fn variable_new_value(&self, value: f64, v: AppPtr) {
        self.record(format!("variable_new_value({value}, {})", v.addr()));
        self.variables.borrow_mut().insert(v.addr(), value);
    }

    fn inequality_minimum(&self, e: AppPtr, value: &mut f64) -> i32 {
        let minimum = self.bounds.get(&e.addr()).and_then(|&(minimum, _)| minimum);
        self.record(format!("inequality_minimum({}) = {minimum:?}", e.addr()));
        minimum.map_or(0, |minimum| {
            *value = minimum;
            1
        })
    }

    fn inequality_maximum(&self, e: AppPtr, value: &mut f64) -> i32 {
        let maximum = self.bounds.get(&e.addr()).and_then(|&(_, maximum)| maximum);
        self.record(format!("inequality_maximum({}) = {maximum:?}", e.addr()));
        maximum.map_or(0, |maximum| {
            *value = maximum;
            1
        })
    }

    fn equation_type(&self, e: AppPtr) -> ffi::DCM_e_type {
        let kind = self.equations.get(&e.addr()).map_or(0, |&(kind, _)| kind);
        self.record(format!("equation_type({}) = {kind}", e.addr()));
        ffi::DCM_e_type(kind)
    }

    fn equation_constant_value(&self, e: AppPtr) -> f64 {
        let &(_, constant) = self
            .equations
            .get(&e.addr())
            .unwrap_or_else(|| panic!("the test gave no equation for {}", e.addr()));
        self.record(format!("equation_constant_value({}) = {constant}", e.addr()));
        constant
    }

    fn equation_coefficient_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> f64 {
        let value = *self
            .coefficients
            .get(&c.addr())
            .unwrap_or_else(|| panic!("the test gave no coefficient for {}", c.addr()));
        self.record(format!(
            "equation_coefficient_value({}, {}, {}) = {value}",
            e.addr(),
            v.addr(),
            c.addr()
        ));
        value
    }

    fn equation_residual(
        &self,
        e: AppPtr,
        values: &dyn dcm_frustum::app::VariableValues,
    ) -> (ffi::DCM_equation_status, f64) {
        let &(_, constant) = self
            .equations
            .get(&e.addr())
            .unwrap_or_else(|| panic!("the test gave no equation for {}", e.addr()));
        let terms = self
            .residual_terms
            .get(&e.addr())
            .unwrap_or_else(|| panic!("the test gave no residual terms for {}", e.addr()));
        let mut r = constant;
        for &(v, c) in terms {
            r += c * values.value(v).expect("the term is a live variable");
        }
        self.record(format!("equation_residual({}) = {r}", e.addr()));
        (ffi::DCM_equation_status::DCM_EQUATION_OK, r)
    }

    fn equation_derivative_value(&self, e: AppPtr, v: AppPtr, c: AppPtr) -> (ffi::DCM_equation_status, f64) {
        let value = self.coefficients.get(&c.addr()).copied();
        self.record(format!(
            "equation_derivative_value({}, {}, {}) = {value:?}",
            e.addr(),
            v.addr(),
            c.addr()
        ));
        value.map_or((ffi::DCM_equation_status::DCM_EQUATION_FAIL, 0.0), |d| {
            (ffi::DCM_equation_status::DCM_EQUATION_OK, d)
        })
    }
}

impl Patterns for TestApp {
    fn pattern_multiplier(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> i32 {
        let m = *self
            .multipliers
            .get(&d.addr())
            .unwrap_or_else(|| panic!("the test gave no multiplier for {}", d.addr()));
        self.record(format!(
            "pattern_multiplier({}, {}, {}) = {m}",
            d.addr(),
            g1.addr(),
            g2.addr()
        ));
        m
    }

    fn pattern_2d_multipliers(&self, d: AppPtr, g1: AppPtr, g2: AppPtr) -> (i32, i32) {
        let (m1, m2) = *self
            .multipliers_2d
            .get(&d.addr())
            .unwrap_or_else(|| panic!("the test gave no 2D multipliers for {}", d.addr()));
        self.record(format!(
            "pattern_2d_multipliers({}, {}, {}) = ({m1}, {m2})",
            d.addr(),
            g1.addr(),
            g2.addr()
        ));
        (m1, m2)
    }

    fn pattern_value_update(&self, pattern: AppPtr, value: f64) {
        self.record(format!("pattern_value_update({}, {value})", pattern.addr()));
    }

    fn pattern_2d_value_update(&self, pattern: AppPtr, value1: f64, value2: f64) {
        self.record(format!(
            "pattern_2d_value_update({}, {value1}, {value2})",
            pattern.addr()
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_application_answers_from_its_model_and_records_each_call() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([3.0, 4.0]));
        app.shapes.insert(2, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        app.shapes.insert(3, Shape::Circle([1.0, 1.0], 2.0));
        app.dimensions.insert(9, (DType::Distance, 5.0));
        let (p, l, c, d) = (
            AppPtr::from_addr(1),
            AppPtr::from_addr(2),
            AppPtr::from_addr(3),
            AppPtr::from_addr(9),
        );
        assert_eq!(app.g_identify(p), GType::Point);
        assert_eq!(app.point_point(p), [3.0, 4.0]);
        assert_eq!(app.line_direction(l), [1.0, 0.0]);
        assert_eq!(app.circle_radius(c), 2.0);
        assert_eq!(app.dimension_value(d), 5.0);
        assert_eq!(
            app.take_log(),
            [
                "g_identify(1)",
                "point_point(1)",
                "line_direction(2)",
                "circle_radius(3)",
                "dimension_value(9)"
            ]
        );
        assert!(app.take_log().is_empty());
    }

    #[test]
    fn an_ellipse_and_its_help_parameter_come_from_the_model() {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([1.0, 2.0], [0.0, 1.0], 3.0, 2.0));
        app.help_parameters.borrow_mut().insert((9, 1), 0.5);
        let (e, d) = (AppPtr::from_addr(1), AppPtr::from_addr(9));
        assert_eq!(app.g_identify(e), GType::Ellipse);
        assert_eq!(app.ellipse_center(e), [1.0, 2.0]);
        assert_eq!(app.ellipse_direction(e), [0.0, 1.0]);
        assert_eq!((app.ellipse_major_radius(e), app.ellipse_minor_radius(e)), (3.0, 2.0));
        assert_eq!(
            app.ellipse_dimension_parameter(d, e),
            (ffi::DCM_ellipse_parameter(0), 0.5)
        );
        app.dimension_parameter_update(0.25, d, e);
        assert_eq!(app.dimension_parameter(d, e), 0.25);
        assert_eq!(
            app.ellipse_dimension_parameter(d, AppPtr::from_addr(2)),
            (ffi::DCM_ellipse_parameter(1), 0.0)
        );
        assert_eq!(app.take_log().len(), 9);
    }
}
