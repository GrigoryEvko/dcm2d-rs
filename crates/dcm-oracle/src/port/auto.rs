//! The callbacks of auto-constrain, auto-dimension, and deduce of [`PortApp`] (tasks CB.A1 to CB.A12).
//!
//! Each method writes the entry that the C callback of [`crate::frustum::auto`] writes: the same arguments in the C
//! sequence, the same pointer numbers, and the same weights from the answers of the scenario. A g node of the core gets
//! the number of the library pointer of the same node, as for `erased_node`. A field that the scenario does not
//! register gives the default of the original: the weight 0.0, or [`Unregistered`] for a field with no default.

use dcm_frustum::automatic::{Automatic, Unregistered, Vector};
use dcm_types::enums::DType;
use dcm_types::handles::{AnyNode, GNode};
use dcm_types::{AppPtr, ffi};

use super::{PortApp, PortPointer, PortState};
use crate::frustum::auto::weight_of;
use crate::log::Value;
use crate::model::app_id;

impl PortState {
    /// Return the log value of a g node of the core: the number of its object, or a new number. O(1).
    fn g_node(&mut self, node: Option<GNode>) -> Value {
        let Some(node) = node else {
            return Value::Null;
        };
        let handle = AnyNode::G(node);
        let object = self.nodes.get(&handle).copied().unwrap_or(PortPointer::Handle(handle));
        self.number(object)
    }

    /// Return the log values of g nodes, then of application pointers, in sequence. O(n) in the pointers.
    fn nodes_and_apps(&mut self, nodes: &[Option<GNode>], apps: &[AppPtr]) -> Vec<Value> {
        let mut values: Vec<Value> = nodes.iter().map(|&node| self.g_node(node)).collect();
        values.extend(apps.iter().map(|&app| self.pointer(app)));
        values
    }

    /// Return the weight of the field `name` for the application pointers `apps` (refer to [`weight_of`]).
    fn weight(&self, name: &str, apps: &[AppPtr]) -> Result<f64, String> {
        weight_of(&self.model, name, apps.iter().filter_map(|app| app_id(app.as_raw())))
    }
}

/// Return the log value of a help point or a direction.
fn vector(value: Vector) -> Value {
    value.map_or(Value::Null, |pair| Value::doubles(&pair))
}

/// Return the log value of a type.
fn d_type_value(d_type: DType) -> Value {
    Value::Int(ffi::DCM_d_type::from(d_type).0.into())
}

/// Return the log values of two help points and two values.
fn points_and_values(points: [Vector; 2], values: [f64; 2]) -> impl Iterator<Item = Value> {
    points
        .into_iter()
        .map(vector)
        .chain(values.into_iter().map(|value| Value::F64(value.into())))
}

impl PortApp {
    /// The body of a weight field: record the arguments that `args` gives and the weight of the answers of `apps`.
    fn weight(&self, name: &'static str, apps: &[AppPtr], args: impl FnOnce(&mut PortState) -> Vec<Value>) -> f64 {
        self.callback(
            name,
            || 0.0,
            0.0,
            |state| {
                let answer = state.weight(name, apps)?;
                let record = (args(state), Vec::new(), Some(Value::F64(answer.into())));
                Ok((record, answer))
            },
        )
    }

    /// The body of an output field with no default: record the arguments that `args` gives.
    fn output(&self, name: &'static str, args: impl FnOnce(&mut PortState) -> Vec<Value>) -> Result<(), Unregistered> {
        if !self.registered.contains(name) {
            return Err(Unregistered);
        }
        self.callback(name, || (), (), |state| Ok(((args(state), Vec::new(), None), ())));
        Ok(())
    }

    /// The body of `automatic_class` and `deduced_class`.
    fn class(&self, name: &'static str, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        self.output(name, |state| {
            let count = i64::try_from(nodes.len()).unwrap_or(i64::MAX);
            let mut args = vec![d_type_value(d_type), Value::Int(count)];
            let nodes: Vec<Option<GNode>> = nodes.iter().copied().map(Some).collect();
            args.extend(state.nodes_and_apps(&nodes, apps));
            args
        })
    }
}

impl Automatic for PortApp {
    fn autodim_weight(
        &self,
        d_type: DType,
        value: f64,
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        self.weight("autodim_weight", &apps, |state| {
            let mut args = vec![d_type_value(d_type), Value::F64(value.into())];
            args.extend(state.nodes_and_apps(&[], &apps));
            args.extend(points_and_values(points, values));
            args
        })
    }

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
        self.weight("autodim_dir_weight", &[apps[0], apps[1], line], |state| {
            let mut args = vec![Value::Int(kind.0.into()), Value::F64(value.into())];
            args.extend(state.nodes_and_apps(&[], &apps));
            args.push(vector(direction));
            args.push(state.pointer(line));
            args.extend(points_and_values(points, values));
            args
        })
    }

    fn automatic_dimension(
        &self,
        d_type: DType,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        self.output("automatic_dimension", |state| {
            let mut args = vec![d_type_value(d_type), Value::F64(value.into())];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args.extend(points_and_values(points, values));
            args
        })
    }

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
        self.output("automatic_dir_dimension", |state| {
            let mut args = vec![Value::Int(kind.0.into()), Value::F64(value.into())];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args.push(vector(direction));
            args.extend(state.nodes_and_apps(&[line.0], &[line.1]));
            args.extend(points_and_values(points, values));
            args
        })
    }

    fn autocon_weight(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        self.weight("autocon_weight", &apps, |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args.extend(points_and_values(points, values));
            args
        })
    }

    fn autocon_weight3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
        self.weight("autocon_weight3", &apps, |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args
        })
    }

    fn automatic_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        self.class("automatic_class", d_type, nodes, apps)
    }

    fn automatic_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        self.output("automatic_constraint", |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args.extend(points_and_values(points, values));
            args
        })
    }

    fn automatic_constraint3(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
    ) -> Result<(), Unregistered> {
        self.output("automatic_constraint3", |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args
        })
    }

    fn deduced_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        self.class("deduced_class", d_type, nodes, apps)
    }

    fn deduced_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        self.output("deduced_constraint", |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args.extend(points_and_values(points, values));
            args
        })
    }

    fn deduced_constraint4(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 4],
        apps: [AppPtr; 4],
    ) -> Result<(), Unregistered> {
        self.output("deduced_constraint4", |state| {
            let mut args = vec![d_type_value(d_type)];
            args.extend(state.nodes_and_apps(&nodes, &apps));
            args
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frustum::auto::DEFAULT_WEIGHT;
    use crate::log::Entry;
    use crate::model::{Model, app_pointer};
    use crate::scenario::Scenario;

    /// A port application with two points: the point 1 has the answer -1 for `autocon_weight`.
    fn app(registered: &[&str]) -> PortApp {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0.0, 0.0], "answers": { "autocon_weight": -1 } },
                { "id": 2, "point": [1.0, 0.0] } ], "steps": [] }"#,
        )
        .unwrap();
        let names: Vec<String> = registered.iter().map(|&name| name.to_owned()).collect();
        PortApp::new(Model::from_scenario(&scenario).unwrap(), &names)
    }

    #[test]
    fn the_port_records_the_entries_of_the_c_callbacks() {
        let port = app(&["autocon_weight", "automatic_class", "deduced_constraint4"]);
        let g = |index| GNode::new(index).expect("not 0");
        let (a1, a2) = (AppPtr::from_raw(app_pointer(1)), AppPtr::from_raw(app_pointer(2)));
        let d = DType::Coincident;
        let weights = [
            port.autocon_weight(
                d,
                [Some(g(1)), Some(g(2))],
                [a1, a2],
                [None, Some([8.0, 0.5])],
                [0.0; 2],
            ),
            port.autocon_weight(d, [Some(g(2)), None], [a2, AppPtr::NULL], [None; 2], [0.0; 2]),
            port.autocon_weight3(d, [None; 3], [a1, a2, a1]),
        ];
        assert_eq!(weights.map(f64::to_bits), [-1.0, DEFAULT_WEIGHT, 0.0].map(f64::to_bits));
        assert_eq!(port.automatic_class(DType::Parallel, &[g(1), g(2)], &[a1, a2]), Ok(()));
        assert_eq!(port.deduced_class(DType::Parallel, &[], &[]), Err(Unregistered));
        assert_eq!(
            port.deduced_constraint4(DType::EqualDistance, [Some(g(1)); 4], [a1; 4]),
            Ok(())
        );
        let entries = port.state.borrow_mut().take_entries();
        assert_eq!(entries.len(), 4, "{entries:?}");
        let Entry::Callback { name, args, result, .. } = &entries[0] else {
            panic!("the first entry is not a callback: {:?}", entries[0]);
        };
        assert_eq!(name, "autocon_weight");
        assert_eq!(
            args,
            &[
                Value::Int(6),
                Value::Ptr(0),
                Value::Ptr(1),
                Value::App(1),
                Value::App(2),
                Value::Null,
                Value::doubles(&[8.0, 0.5]),
                Value::F64(0.0.into()),
                Value::F64(0.0.into())
            ]
        );
        assert_eq!(result, &Some(Value::F64((-1.0).into())));
        let Entry::Callback { args, .. } = &entries[2] else {
            panic!("the third entry is not a callback: {:?}", entries[2]);
        };
        assert_eq!(
            args,
            &[
                Value::Int(4),
                Value::Int(2),
                Value::Ptr(0),
                Value::Ptr(1),
                Value::App(1),
                Value::App(2)
            ]
        );
    }
}
