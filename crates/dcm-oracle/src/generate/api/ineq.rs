//! The profile `ineq` of the generator (task C.1kz): sessions with inequalities of each kind that the original
//! supports.
//!
//! The original has two classes of inequality e nodes. Option 10420 (`BLOCK_OLD_INEQUALITIES`) selects the class at the
//! add of the e node:
//!
//! - The option off: the type `DCM_INEQUALITY` gives a `DCM2_inequality_e_node`. Its bounds come from the callbacks
//!   `inequality_minimum` and `inequality_maximum`, and they apply to the value of its one variable.
//! - The option on (the default): the type `DCM_RIGID_LINEAR_INEQUALITY` gives a `DCM2_linear_inequality_e_node`, the
//!   inequality c·v + k ≥ 0 of its one variable.
//!
//! The add of the other type gives null. The original refuses a change of option 10420 while a partition has an
//! inequality e node (`allow_changing_block_old_ineqs`, 0x3363c0). Thus each session selects the class of its first
//! inequality, and the subsequent changes of the option are refused until no inequality e node stays.
//!
//! A session starts with the CAD model of its seed (refer to `cad::model`) or with no model. Then it adds two to five
//! islands, each with variables on a distance, a radius, or an angle, free variables, linear and non-linear equations,
//! and one or more inequalities on the variables. Sometimes the inequalities also bound the dimensions of the CAD
//! model. Some sessions call the backdoors `DCM2_toggle_simplex_for_inequalities` (the byte +388) and
//! `DCM2_set_linear_inequalities_analytical_resolving` (the byte +252). Then the session makes 10 to 25 actions: solves,
//! drags with each solving mode, changes of the dimension values and of the constants, erases, changes of option
//! 10420, the statuses, the values and the satisfied tests of the nodes, the walks and the lists, the journal, and the
//! debug transmit file.

use super::*;
use crate::scenario::Drag;

/// The value that changes the seed of the CAD model into the seed of the islands and the actions.
const SALT: u64 = 0x1e9a_17b0_0c1d_0002;

/// The callbacks of the variables, the linear equations, and the inequalities, as the scenario `cb_inequalities`
/// registers them.
const INEQUALITY_CALLBACKS: [&str; 7] = [
    "variable_start_value",
    "variable_new_value",
    "equation_type",
    "equation_constant_value",
    "equation_coefficient_value",
    "inequality_minimum",
    "inequality_maximum",
];

/// The mangled name of `DCM2_toggle_simplex_for_inequalities(void *)` (0x2b2d20).
const TOGGLE_SIMPLEX: &str = "_Z36DCM2_toggle_simplex_for_inequalitiesPv";

/// The mangled name of `DCM2_set_linear_inequalities_analytical_resolving(void *, int)` (0x2b3250).
const ANALYTICAL: &str = "_Z49DCM2_set_linear_inequalities_analytical_resolvingPvi";

/// The key of option 10420 (`BLOCK_OLD_INEQUALITIES`).
const BLOCK_OLD: i32 = 10420;

/// The quantity that a variable measures. It gives the grid and the range of the bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Quantity {
    /// A distance or a radius
    Length,
    /// An angle in radians
    Angle,
    /// A free variable
    Free,
}

impl Quantity {
    /// Return the grid of the values and the minimum and the maximum distance of a bound from the value.
    const fn grid(self) -> (f64, f64, f64) {
        match self {
            Self::Length => (0.25, 0.25, 2.0),
            Self::Angle => (0.05, 0.05, 0.4),
            Self::Free => (0.25, 0.25, 3.0),
        }
    }
}

/// The state of the generator of one session of the profile.
struct Ineq {
    /// The state of the API generator: the scenario, the nodes, and the random numbers
    api: Api,
    /// The state of option 10420 in the library: `true` (the default) refuses `DCM_INEQUALITY`
    block_old: bool,
    /// `true` after an inequality e node that the runner does not keep (`DCM_add_e_pointer_value`). The library keeps
    /// it until `DCM_erase_all`, thus it refuses each change of option 10420
    hidden: bool,
    /// The variables in the scenario, with their quantity and their value
    variables: Vec<(u32, Quantity, f64)>,
}

impl Ineq {
    /// Return `true` if the equation `id` of the scenario has an inequality type.
    fn is_inequality(&self, id: u32) -> bool {
        self.api.scenario.equations.iter().any(|e| {
            e.id == id && (e.e_type == name("DCM_INEQUALITY") || e.e_type == name("DCM_RIGID_LINEAR_INEQUALITY"))
        })
    }

    /// Return `true` if the library has an inequality e node: a node in the system or a hidden node.
    fn any_inequalities(&self) -> bool {
        self.hidden || self.api.live.iter().any(|id| self.is_inequality(*id))
    }

    /// Push a change of option 10420. The library refuses it while it has an inequality e node. O(n) in the nodes.
    fn set_block_old(&mut self, value: bool) {
        if !self.any_inequalities() {
            self.block_old = value;
        }
        self.api.push(Step::SetOption2 {
            key: BLOCK_OLD,
            value: i32::from(value),
        });
    }

    /// Return a pair of bounds for a variable with the value `x`: both bounds with `x` between them, below them, or
    /// above them, one bound, no bound, two crossed bounds, or two equal bounds.
    fn bounds(&mut self, x: f64, quantity: Quantity) -> (Option<f64>, Option<f64>) {
        let (step, near, far) = quantity.grid();
        let rng = &mut self.api.rng;
        let mut gap = || snap(rng.range(near, far), step).max(step);
        let (a, b, c) = (gap(), gap(), gap());
        let x = snap(x, step);
        match self
            .api
            .rng
            .weighted(&[0.24, 0.14, 0.14, 0.12, 0.12, 0.06, 0.06, 0.06, 0.06])
        {
            0 => (Some(x - a), Some(x + b)),
            1 => (Some(x + a), Some(x + a + b)),
            2 => (Some(x - a - b), Some(x - a)),
            3 => (Some(x + c - a), None),
            4 => (None, Some(x + a - c)),
            5 => (None, None),
            6 => (Some(x + a), Some(x - b)),
            7 => (Some(x + a - b), Some(x + a - b)),
            _ => (Some(x), Some(x + a)),
        }
    }

    /// Add an inequality on the variable `v` with the value `x`, with its steps: the e node and its term. The class
    /// follows option 10420. Sometimes the session first changes the option, and sometimes it adds the type that the
    /// option refuses: then the add gives null, and no term follows. Return the id of the e node in the system.
    fn inequality(&mut self, v: u32, quantity: Quantity, x: f64) -> Option<u32> {
        if self.api.rng.chance(0.2) {
            let value = !self.block_old;
            self.set_block_old(value);
        }
        let old = if self.api.rng.chance(0.9) {
            !self.block_old
        } else {
            self.block_old
        };
        let (kind, constant, coefficient, values) = if old {
            let (minimum, maximum) = self.bounds(x, quantity);
            let mut values = BTreeMap::new();
            if let Some(minimum) = minimum {
                values.insert("inequality_minimum".to_owned(), vec![minimum]);
            }
            if let Some(maximum) = maximum {
                values.insert("inequality_maximum".to_owned(), vec![maximum]);
            }
            // The original reads no constant and no coefficient of this class.
            let constant = self.api.value(-1.0, 1.0, 0.5);
            ("DCM_INEQUALITY", constant, 1.0, values)
        } else {
            // c·v + k ≥ 0: v ≥ b for c > 0, and v ≤ b for c < 0. Sometimes c is zero.
            let (step, near, far) = quantity.grid();
            let offset = snap(self.api.rng.range(-far, far), step);
            let bound = snap(x, step) + if offset.abs() < near { near } else { offset };
            let coefficient = [1.0, -1.0, 2.0, -0.5, 0.0][self.api.rng.weighted(&[0.35, 0.35, 0.12, 0.12, 0.06])];
            let constant = if coefficient == 0.0 {
                self.api.value(-1.0, 1.0, 0.5)
            } else {
                -coefficient * bound
            };
            ("DCM_RIGID_LINEAR_INEQUALITY", constant, coefficient, BTreeMap::new())
        };
        let (e, terms) = self.api.equation(true, constant, &[(v, coefficient)]);
        if let Some(spec) = self.api.scenario.equations.last_mut() {
            spec.e_type = name(kind);
            spec.values = values;
        }
        if old != self.block_old {
            self.api.add_all(&[e]);
            self.api.add_all(&terms);
            Some(e)
        } else {
            // The library gives null, thus no later step uses the e node or its term.
            self.api.scenario.steps.push(Step::Add { id: e });
            None
        }
    }

    /// Add one to three inequalities on the variable `v`: more than one inequality on a variable intersects their
    /// bounds.
    fn bound_variable(&mut self, v: u32, quantity: Quantity, x: f64) {
        let count = 1 + self.api.rng.weighted(&[0.7, 0.22, 0.08]);
        for _ in 0..count {
            self.inequality(v, quantity, x);
        }
    }

    /// Add a variable on the dimension `d` with the value `x`, and remember it.
    fn dimension_variable(&mut self, d: u32, quantity: Quantity, x: f64) -> u32 {
        let start = if self.api.rng.chance(0.7) {
            x
        } else {
            snap(x + self.api.rng.range(-1.0, 1.0), quantity.grid().0)
        };
        let v = self.api.variable(Some(d), start);
        self.api.add_all(&[v]);
        self.variables.push((v, quantity, x));
        v
    }

    /// Add a free variable with the value `x`, and remember it.
    fn free_variable(&mut self, x: f64) -> u32 {
        let v = self.api.variable(None, x);
        self.api.add_all(&[v]);
        self.variables.push((v, Quantity::Free, x));
        v
    }

    // The islands.

    /// A fixed point and a point at a distance, a variable on the distance, and inequalities on it.
    fn distance_island(&mut self) {
        let length = self.api.value(2.0, 5.0, 0.5);
        let angle = self.api.rng.range(0.0, 360.0);
        let a = self.api.geometry(Shape::Point(self.api.at(0.0, 0.0)));
        let end = scale(unit_at(angle), length + self.api.rng.range(-0.3, 0.3));
        let b = self
            .api
            .geometry(Shape::Point(self.api.at(snap(end[0], 0.01), snap(end[1], 0.01))));
        let d = self.api.dimension("DCM_DISTANCE", length, vec![a, b]);
        self.api.add_all(&[a, b, d]);
        self.api.fix_all(&[a]);
        let v = self.dimension_variable(d, Quantity::Length, length);
        self.bound_variable(v, Quantity::Length, length);
    }

    /// A circle with a radius, a variable on the radius, and inequalities on it. Sometimes a point on the circle and a
    /// fixed center hold it.
    fn radius_island(&mut self) {
        let radius = self.api.value(1.0, 3.0, 0.25);
        let circle = self.api.geometry(Shape::Circle {
            center: self.api.at(0.0, 0.0),
            radius: radius + 0.1,
        });
        let r = self.api.dimension("DCM_RADIUS", radius, vec![circle]);
        self.api.add_all(&[circle, r]);
        if self.api.rng.chance(0.5) {
            let center = self.api.geometry(Shape::Point(self.api.at(0.0, 0.0)));
            let concentric = self.api.dimension("DCM_CONCENTRIC", 0.0, vec![center, circle]);
            self.api.add_all(&[center, concentric]);
            self.api.fix_all(&[center]);
        }
        let v = self.dimension_variable(r, Quantity::Length, radius);
        self.bound_variable(v, Quantity::Length, radius);
    }

    /// A fixed line and a line through a fixed point at an angle, a variable on the angle, and inequalities on it.
    fn angle_island(&mut self) {
        let angle = self.api.value(0.3, 1.2, 0.05);
        let first = self.api.geometry(Shape::Line {
            point: self.api.at(0.0, 0.0),
            direction: [1.0, 0.0],
        });
        let drawn = angle + self.api.rng.range(-0.1, 0.1);
        let second = self.api.geometry(Shape::Line {
            point: self.api.at(0.0, 0.0),
            direction: [maths::cos(drawn), maths::sin(drawn)],
        });
        let pivot = self.api.geometry(Shape::Point(self.api.at(0.0, 0.0)));
        let on = self.api.dimension("DCM_COINCIDENT", 0.0, vec![pivot, second]);
        let d = self.api.dimension("DCM_ANGLE", angle, vec![first, second]);
        self.api.add_all(&[first, second, pivot, on, d]);
        self.api.fix_all(&[first, pivot]);
        let v = self.dimension_variable(d, Quantity::Angle, angle);
        self.bound_variable(v, Quantity::Angle, angle);
    }

    /// A free variable with inequalities and no equation: its value comes from its bounds.
    fn free_island(&mut self) {
        let x = self.api.value(-2.0, 2.0, 0.25);
        let v = self.free_variable(x);
        self.bound_variable(v, Quantity::Free, x);
    }

    /// A distance variable and a free variable in a linear equation f − c·v + k = 0, with inequalities on the free
    /// variable, on the distance variable, or on the two. Sometimes a second free variable shares the equation.
    fn chain_island(&mut self) {
        let length = self.api.value(2.0, 4.0, 0.5);
        let a = self.api.geometry(Shape::Point(self.api.at(0.0, 0.0)));
        let b = self.api.geometry(Shape::Point(self.api.at(0.0, length + 0.2)));
        let d = self.api.dimension("DCM_DISTANCE", length, vec![a, b]);
        self.api.add_all(&[a, b, d]);
        self.api.fix_all(&[a]);
        let v = self.dimension_variable(d, Quantity::Length, length);
        let c = [1.0, 2.0, -1.0, 0.5][self.api.rng.below(4)];
        let k = self.api.value(-1.0, 1.0, 0.25);
        let f = self.free_variable(snap(c * length - k, 0.25));
        let mut terms = vec![(f, 1.0), (v, -c)];
        if self.api.rng.chance(0.3) {
            let g = self.free_variable(0.0);
            terms.push((g, 1.0));
        }
        let (e, ids) = self.api.equation(true, k, &terms);
        self.api.add_all(&[e]);
        self.api.add_all(&ids);
        match self.api.rng.below(3) {
            0 => self.bound_variable(f, Quantity::Free, c * length - k),
            1 => self.bound_variable(v, Quantity::Length, length),
            _ => {
                self.bound_variable(f, Quantity::Free, c * length - k);
                self.bound_variable(v, Quantity::Length, length);
            }
        }
    }

    /// A circle, a free variable in a non-linear equation with a g term of the circle, and inequalities on the free
    /// variable, as the island of the equations of the API profile with bounds.
    fn non_linear_island(&mut self) {
        self.api.register(&EQUATION_CALLBACKS);
        let radius = self.api.value(0.5, 2.0, 0.25);
        let circle = self.api.geometry(Shape::Circle {
            center: self.api.at(0.0, 0.0),
            radius,
        });
        let r = self.api.dimension("DCM_RADIUS", radius, vec![circle]);
        self.api.add_all(&[circle, r]);
        let x = self.api.value(-1.0, 1.0, 0.25);
        let f = self.free_variable(x);
        let (e, terms) = self.api.equation(false, 2.0 * radius, &[(circle, 0.0), (f, -2.0)]);
        self.api.add_all(&[e]);
        self.api.add_all(&terms);
        self.bound_variable(f, Quantity::Free, radius);
    }

    /// Variables on distances, radii, and angles of the CAD model, with inequalities on them.
    fn model_island(&mut self) {
        let mut candidates: Vec<(u32, Quantity, f64)> = Vec::new();
        let taken: BTreeSet<u32> = self.api.scenario.variables.iter().filter_map(|v| v.dimension).collect();
        for spec in &self.api.scenario.dimensions {
            if !self.api.live.contains(&spec.id) || taken.contains(&spec.id) {
                continue;
            }
            let quantity = match &spec.d_type {
                EnumValue::Name(text) if text == "DCM_DISTANCE" || text == "DCM_RADIUS" => Quantity::Length,
                EnumValue::Name(text) if text == "DCM_ANGLE" => Quantity::Angle,
                _ => continue,
            };
            candidates.push((spec.id, quantity, spec.value));
        }
        for _ in 0..self.api.rng.between(1, 3) {
            if candidates.is_empty() {
                return;
            }
            let (d, quantity, x) = candidates.swap_remove(self.api.rng.below(candidates.len()));
            let v = self.dimension_variable(d, quantity, x);
            self.bound_variable(v, quantity, x);
        }
    }

    /// Add the islands of the session: two to five, in a random sequence, and a solve.
    fn islands(&mut self, model: bool) {
        type Island = fn(&mut Ineq);
        let all: [Island; 6] = [
            Self::distance_island,
            Self::radius_island,
            Self::angle_island,
            Self::free_island,
            Self::chain_island,
            Self::non_linear_island,
        ];
        if model && self.api.rng.chance(0.7) {
            self.model_island();
        }
        for _ in 0..self.api.rng.between(2, 5) {
            self.api.next_island();
            let island = all[self.api.rng.weighted(&[0.25, 0.15, 0.15, 0.12, 0.2, 0.13])];
            island(self);
        }
        self.api.solve();
    }

    // The actions.

    /// A drag of a point or a circle with `DCM_dynamic_evaluateg`: a move of 0.3 to 2.0 in a random direction, with a
    /// random solving mode.
    fn drag(&mut self) -> bool {
        let movable = self.api.movable();
        let Some(id) = self.api.pick(&movable) else {
            return false;
        };
        let step = scale(unit_at(self.api.rng.range(0.0, 360.0)), self.api.rng.range(0.3, 2.0));
        let mode = self.api.mode();
        let option = name(if self.api.rng.chance(0.8) {
            "DCM_DRAG_POSSIBLE"
        } else {
            "DCM_DRAG_SPECIFIC"
        });
        self.api.push(Step::DynamicEvaluate {
            drags: vec![Drag {
                id,
                transformation: name("DCM_DT_TRANSLATION"),
                matrix: translation([snap(step[0], 1e-3), snap(step[1], 1e-3)]),
                value: 0.0,
            }],
            option,
            mode,
        });
        true
    }

    /// A new value of a dimension with a variable, or of a dimension of the model, in the range of its bounds or out
    /// of it.
    fn new_value(&mut self) -> bool {
        let dimensions: Vec<u32> = self
            .api
            .scenario
            .dimensions
            .iter()
            .filter(|d| self.api.live.contains(&d.id) && d.d_type != name("DCM_COINCIDENT") && d.value != 0.0)
            .map(|d| d.id)
            .collect();
        let Some(id) = self.api.pick(&dimensions) else {
            return false;
        };
        let spec = self.api.dimension_mut(id);
        let (old, angle) = (spec.value, spec.d_type == name("DCM_ANGLE"));
        let change = if angle {
            snap(self.api.rng.range(-0.4, 0.4), 0.05)
        } else {
            snap(self.api.rng.range(-2.0, 2.0), 0.25)
        };
        let value = if angle {
            (old + change).clamp(0.05, 3.0)
        } else {
            (old + change).max(0.25)
        };
        self.api.push(Step::SetValue { id, value });
        true
    }

    /// A new constant of an equation in the system.
    fn new_constant(&mut self) -> bool {
        let equations = self.api.live_where(|kind| kind == Kind::E);
        let Some(id) = self.api.pick(&equations) else {
            return false;
        };
        let value = self.api.value(-3.0, 3.0, 0.25);
        self.api.push(Step::SetConstant { id, value });
        true
    }

    /// `DCM_value` of a variable in the system.
    fn value(&mut self) -> bool {
        let variables = self.api.live_where(|kind| kind == Kind::V);
        let Some(id) = self.api.pick(&variables) else {
            return false;
        };
        self.api.push(Step::Value { id });
        true
    }

    /// `DCM_status_e` of an equation in the system, or the status of a variable.
    fn equation_status(&mut self) -> bool {
        let nodes = self.api.live_where(|kind| matches!(kind, Kind::E | Kind::V));
        let Some(id) = self.api.pick(&nodes) else {
            return false;
        };
        self.api.push(Step::Status { id });
        true
    }

    /// Erase an inequality e node in the system (then option 10420 can change again if no other stays), or a
    /// different node that is not a geometry.
    fn erase(&mut self) -> bool {
        let inequalities: Vec<u32> = self
            .api
            .live
            .iter()
            .copied()
            .filter(|id| self.is_inequality(*id))
            .collect();
        if self.api.rng.chance(0.6)
            && let Some(id) = self.api.pick(&inequalities)
        {
            self.api.push(Step::Erase { id });
            return true;
        }
        self.api.erase_node()
    }

    /// A change of option 10420, which the library refuses while it has an inequality e node, or a query of it.
    fn option(&mut self) -> bool {
        if self.api.rng.chance(0.3) {
            let default = self.api.rng.chance(0.3);
            self.api.push(Step::OptionQuery {
                key: BLOCK_OLD,
                default,
            });
        } else {
            let value = !self.block_old;
            self.set_block_old(value);
        }
        true
    }

    /// A call of one of the two inequality backdoors: the simplex byte +388 or the analytical byte +252.
    fn backdoor(&mut self) -> bool {
        let step = if self.api.rng.chance(0.5) {
            Step::Backdoor {
                function: TOGGLE_SIMPLEX.to_owned(),
                args: Vec::new(),
            }
        } else {
            Step::Backdoor {
                function: ANALYTICAL.to_owned(),
                args: vec![Arg::Int(self.api.rng.below(2) as i32)],
            }
        };
        self.api.push(step);
        true
    }

    /// A new inequality on a variable in the system, an inequality with a fixed constant of `DCM_add_e_pointer_value`,
    /// or a fixed term of `DCM_add_v_to_e_value` on an inequality with no term.
    fn more_inequalities(&mut self) -> bool {
        match self.api.rng.weighted(&[0.6, 0.2, 0.2]) {
            0 => {
                let live: Vec<(u32, Quantity, f64)> = self
                    .variables
                    .iter()
                    .copied()
                    .filter(|(v, ..)| self.api.live.contains(v))
                    .collect();
                let Some(&(v, quantity, x)) = live.get(self.api.rng.below(live.len().max(1))) else {
                    return false;
                };
                self.inequality(v, quantity, x).is_some()
            }
            1 => {
                // With option 10420 on, the type of the callback gives a linear inequality with a fixed constant. With
                // the option off, the type is `DCM_LINEAR_EQUATION`.
                let k = self.api.value(-2.0, 2.0, 0.25);
                let (e, _) = self.api.equation(true, k, &[]);
                if let Some(spec) = self.api.scenario.equations.last_mut() {
                    spec.e_type = name("DCM_RIGID_LINEAR_INEQUALITY");
                }
                self.hidden |= self.block_old;
                self.api
                    .push(call("DCM_add_e_pointer_value", vec![Arg::App(e), Arg::F64(k)]));
                true
            }
            _ => {
                let variables = self.api.live_where(|kind| kind == Kind::V);
                let Some(v) = self.api.pick(&variables) else {
                    return false;
                };
                let old = !self.block_old;
                let kind = if old {
                    "DCM_INEQUALITY"
                } else {
                    "DCM_RIGID_LINEAR_INEQUALITY"
                };
                let k = self.api.value(-2.0, 2.0, 0.25);
                let (e, _) = self.api.equation(true, k, &[]);
                if let Some(spec) = self.api.scenario.equations.last_mut() {
                    spec.e_type = name(kind);
                    if old {
                        spec.values.insert("inequality_maximum".to_owned(), vec![k + 2.0]);
                    }
                }
                self.api.add_all(&[e]);
                let c = [1.0, -1.0, 2.0, 0.0][self.api.rng.below(4)];
                self.api.push(call(
                    "DCM_add_v_to_e_value",
                    vec![Arg::F64(c), Arg::Node(e), Arg::Node(v)],
                ));
                true
            }
        }
    }

    /// The actions of the session: 10 to 25 actions, and a solve after many of them. At the end, the values of the
    /// variables, the statuses of the equations, and a snapshot.
    fn actions(&mut self) {
        type Action = fn(&mut Ineq) -> bool;
        let all: [(Action, f64); 21] = [
            (Self::drag, 3.0),
            (|s| s.api.move_geometry(), 1.0),
            (Self::new_value, 2.5),
            (Self::new_constant, 1.0),
            (Self::value, 1.5),
            (Self::equation_status, 1.5),
            (|s| s.api.status(), 0.5),
            (|s| s.api.satisfied(), 1.5),
            (Self::erase, 1.0),
            (Self::option, 0.7),
            (Self::backdoor, 0.7),
            (Self::more_inequalities, 1.0),
            (|s| s.api.solve_form(), 1.0),
            (|s| s.api.walk(), 0.6),
            (|s| s.api.list(), 0.6),
            (|s| s.api.journal(), 0.8),
            (|s| s.api.changed(), 0.5),
            (|s| s.api.last_type(), 0.3),
            (|s| s.api.pointers(), 0.3),
            (|s| s.api.measured(), 0.3),
            (|s| s.api.value_add(), 0.4),
        ];
        let weights: Vec<f64> = all.iter().map(|(_, weight)| *weight).collect();
        for _ in 0..self.api.rng.between(10, 25) {
            let (action, _) = all[self.api.rng.weighted(&weights)];
            if action(self) && self.api.rng.chance(0.4) {
                self.api.solve();
            }
        }
        self.api.solve();
        let variables = self.api.live_where(|kind| kind == Kind::V);
        for id in variables {
            self.api.push(Step::Value { id });
        }
        let equations = self.api.live_where(|kind| kind == Kind::E);
        for id in equations {
            self.api.push(Step::Status { id });
        }
        self.api.push(Step::Snapshot);
    }
}

/// Return a scenario with no node and no step, as the start of a session with no CAD model.
fn empty(seed: u64) -> Scenario {
    Scenario {
        name: format!("ineq_{seed}"),
        description: String::new(),
        resolutions: None,
        profile: Profile::Oracle,
        callbacks: Vec::new(),
        geometry: Vec::new(),
        patterns: Vec::new(),
        dimensions: Vec::new(),
        variables: Vec::new(),
        parameters: Vec::new(),
        equations: Vec::new(),
        loops: Vec::new(),
        steps: Vec::new(),
        all_numerical: false,
        task_order: TaskOrder::Forward,
    }
}

/// Make the session of a seed of the profile `ineq`: the CAD model of the seed in half of the sessions, the backdoors,
/// the islands, and the actions. O(n³) in the geometries of the CAD model.
pub(in crate::generate) fn make(seed: u64, size: usize) -> Scenario {
    let mut rng = Rng::new(seed ^ SALT);
    let model = rng.chance(0.5);
    let start = if model { cad::model(seed, size) } else { empty(seed) };
    let mut ineq = Ineq {
        api: Api::new(seed ^ SALT, start),
        block_old: true,
        hidden: false,
        variables: Vec::new(),
    };
    ineq.api.rng = rng;
    ineq.api.register(&INEQUALITY_CALLBACKS);
    if ineq.api.rng.chance(0.15) {
        let resolutions = [[1e-8, 1000.0], [1e-6, 100.0], [1e-10, 10_000.0]];
        ineq.api.scenario.resolutions = Some(resolutions[ineq.api.rng.below(resolutions.len())]);
    }
    // The first class of inequality: the option off in 55 % of the sessions.
    if ineq.api.rng.chance(0.55) {
        ineq.set_block_old(false);
    }
    if ineq.api.rng.chance(0.25) {
        ineq.api.push(Step::Backdoor {
            function: TOGGLE_SIMPLEX.to_owned(),
            args: Vec::new(),
        });
    }
    if ineq.api.rng.chance(0.25) {
        let flag = ineq.api.rng.below(2) as i32;
        ineq.api.push(Step::Backdoor {
            function: ANALYTICAL.to_owned(),
            args: vec![Arg::Int(flag)],
        });
    }
    ineq.islands(model);
    ineq.actions();
    let mut scenario = ineq.api.scenario;
    scenario.name = format!("ineq_{seed}_{size}");
    scenario.description = format!(
        "A generated session of the profile ineq (dcm_oracle::generate::api::ineq, seed {seed}, size {size}): {}, {} \
         islands with inequalities, and actions.",
        if model {
            "the CAD model of the seed"
        } else {
            "no CAD model"
        },
        ineq.api.islands
    );
    scenario
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The types of the equations that a scenario adds with a step `add`.
    fn added_types(scenario: &Scenario) -> BTreeSet<String> {
        let added: BTreeSet<u32> = scenario
            .steps
            .iter()
            .filter_map(|step| match step {
                Step::Add { id } => Some(*id),
                _ => None,
            })
            .collect();
        scenario
            .equations
            .iter()
            .filter(|e| added.contains(&e.id))
            .map(|e| format!("{:?}", e.e_type))
            .collect()
    }

    #[test]
    fn the_same_seed_gives_the_same_session() {
        let first = make(5, 12);
        assert_eq!(first, make(5, 12));
        assert_ne!(first, make(6, 12));
        assert!(first.name.starts_with("ineq_5_12"));
        assert_eq!(generate_with(GeneratorProfile::Ineq, 5, 12), first);
        assert_eq!(GeneratorProfile::parse("ineq"), Some(GeneratorProfile::Ineq));
    }

    /// Each session is valid for the runner, and the sessions together add the two inequality types, read the two
    /// bounds, call the two backdoors, drag with each solving mode, and change option 10420.
    #[test]
    fn each_session_is_valid_and_the_sessions_have_each_kind_of_inequality() {
        let mut types = BTreeSet::new();
        let (mut minimum, mut maximum, mut drags, mut options) = (0, 0, BTreeSet::new(), 0);
        let mut backdoors = BTreeSet::new();
        for seed in 0..200 {
            let scenario = make(seed, 12);
            let model = crate::model::Model::from_scenario(&scenario)
                .unwrap_or_else(|error| panic!("the model of the seed {seed}: {error}"));
            crate::runner::validate_steps(&scenario, &model)
                .unwrap_or_else(|error| panic!("the steps of the seed {seed}: {error}"));
            types.extend(added_types(&scenario));
            for e in &scenario.equations {
                minimum += usize::from(e.values.contains_key("inequality_minimum"));
                maximum += usize::from(e.values.contains_key("inequality_maximum"));
            }
            for step in &scenario.steps {
                match step {
                    Step::DynamicEvaluate { mode, .. } => {
                        drags.insert(format!("{mode:?}"));
                    }
                    Step::SetOption2 { key: BLOCK_OLD, .. } => options += 1,
                    Step::Backdoor { function, .. } => {
                        backdoors.insert(function.clone());
                    }
                    _ => {}
                }
            }
        }
        for kind in [
            "DCM_INEQUALITY",
            "DCM_RIGID_LINEAR_INEQUALITY",
            "DCM_LINEAR_EQUATION",
            "DCM_NON_LINEAR_EQUATION",
        ] {
            assert!(types.contains(&format!("{:?}", name(kind))), "no {kind} in {types:?}");
        }
        assert!(minimum > 100 && maximum > 100, "the bounds: {minimum} {maximum}");
        assert_eq!(drags.len(), 5, "the drag modes: {drags:?}");
        assert!(options > 100, "the changes of option 10420: {options}");
        assert_eq!(backdoors.len(), 2);
    }
}
