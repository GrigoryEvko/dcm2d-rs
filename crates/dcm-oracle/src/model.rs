//! The data of the test application: geometries and dimensions, and the application pointers.
//!
//! The application pointer of a node encodes its scenario id. Thus the callbacks find the node with no
//! table, the pointer is known before `DCM_add_g` returns, and the log is the same in each process.

use std::collections::BTreeMap;
use std::ffi::c_void;

use crate::loader::Error;
use crate::scenario::{EnumValue, Scenario, Shape};

/// The application pointer of the id 0.
const APP_BASE: usize = 0x0dc0_0000;
/// The distance between two application pointers. A multiple of 16 keeps the pointers aligned.
const APP_STRIDE: usize = 16;

/// Return the application pointer of the node `id`. The id 0 is the dimension system.
#[must_use]
pub fn app_pointer(id: u32) -> *mut c_void {
    // A u32 always fits in the usize of a 64-bit target, and the product is less than 2^37.
    std::ptr::without_provenance_mut(APP_BASE + id as usize * APP_STRIDE)
}

/// Return the id that an application pointer encodes, or `None` for a different pointer.
#[must_use]
pub fn app_id(pointer: *const c_void) -> Option<u32> {
    let offset = pointer.addr().checked_sub(APP_BASE)?;
    if offset % APP_STRIDE != 0 {
        return None;
    }
    u32::try_from(offset / APP_STRIDE).ok()
}

/// One dimension of the model.
#[derive(Clone, PartialEq, Debug)]
pub struct Dimension {
    /// The `DCM_d_type` value
    pub d_type: i32,
    /// The value
    pub value: f64,
    /// The ids of the geometries
    pub geometry: Vec<u32>,
}

/// One node of the model.
#[derive(Clone, PartialEq, Debug)]
pub enum Node {
    /// A geometry
    Geometry(Shape),
    /// A dimension or a constraint
    Dimension(Dimension),
}

/// The data of the application, by id.
#[derive(Clone, PartialEq, Debug, Default)]
pub struct Model {
    /// The geometries and the dimensions, by id
    nodes: BTreeMap<u32, Node>,
    /// The answers of the optional query callbacks, by node id and callback name
    answers: BTreeMap<(u32, String), EnumValue>,
    /// The ids of the geometries, in the sequence of the scenario
    geometry_order: Vec<u32>,
    /// The ids of the dimensions, in the sequence of the scenario
    dimension_order: Vec<u32>,
}

impl Model {
    /// Make the model of a scenario.
    ///
    /// # Errors
    ///
    /// If an id is 0 or occurs two times, if a dimension refers to an unknown geometry or has no
    /// geometry or more than three, or if a type name is not a `DCM_d_type` member.
    pub fn from_scenario(scenario: &Scenario) -> Result<Self, Error> {
        let mut model = Self::default();
        for spec in &scenario.geometry {
            model.insert(spec.id, Node::Geometry(spec.shape.clone()))?;
            model.geometry_order.push(spec.id);
            for (name, answer) in &spec.answers {
                model.answers.insert((spec.id, name.clone()), answer.clone());
            }
        }
        for spec in &scenario.dimensions {
            if spec.geometry.is_empty() || spec.geometry.len() > 4 {
                return Err(Error::new(format!(
                    "the dimension {} has {} geometries. Give one, two, three, or four",
                    spec.id,
                    spec.geometry.len()
                )));
            }
            if let Some(unknown) = spec
                .geometry
                .iter()
                .find(|g| !matches!(model.nodes.get(g), Some(Node::Geometry(_))))
            {
                return Err(Error::new(format!(
                    "the dimension {} refers to {unknown}, which is not a geometry of the scenario",
                    spec.id
                )));
            }
            let dimension = Dimension {
                d_type: spec.d_type.resolve_int("DCM_d_type")?,
                value: spec.value,
                geometry: spec.geometry.clone(),
            };
            model.insert(spec.id, Node::Dimension(dimension))?;
            model.dimension_order.push(spec.id);
            for (name, answer) in &spec.answers {
                model.answers.insert((spec.id, name.clone()), answer.clone());
            }
        }
        Ok(model)
    }

    /// Add a node with a new id.
    fn insert(&mut self, id: u32, node: Node) -> Result<(), Error> {
        if id == 0 {
            return Err(Error::new(
                "the id 0 is the dimension system. Give each node an id of 1 or more",
            ));
        }
        if self.nodes.insert(id, node).is_some() {
            return Err(Error::new(format!(
                "the id {id} occurs two times. Give each node a different id"
            )));
        }
        Ok(())
    }

    /// Return the node `id`.
    #[must_use]
    pub fn node(&self, id: u32) -> Option<&Node> {
        self.nodes.get(&id)
    }

    /// Return the ids of the geometries, in the sequence of the scenario.
    #[must_use]
    pub fn geometry_ids(&self) -> &[u32] {
        &self.geometry_order
    }

    /// Return the ids of the dimensions, in the sequence of the scenario.
    #[must_use]
    pub fn dimension_ids(&self) -> &[u32] {
        &self.dimension_order
    }

    /// Return the shape of the geometry `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry.
    pub fn shape(&self, id: u32) -> Result<&Shape, String> {
        match self.nodes.get(&id) {
            Some(Node::Geometry(shape)) => Ok(shape),
            _ => Err(format!("app#{id} is not a geometry of the model")),
        }
    }

    /// Return the mutable shape of the geometry `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry.
    pub fn shape_mut(&mut self, id: u32) -> Result<&mut Shape, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Geometry(shape)) => Ok(shape),
            _ => Err(format!("app#{id} is not a geometry of the model")),
        }
    }

    /// Return the dimension `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a dimension.
    pub fn dimension(&self, id: u32) -> Result<&Dimension, String> {
        match self.nodes.get(&id) {
            Some(Node::Dimension(dimension)) => Ok(dimension),
            _ => Err(format!("app#{id} is not a dimension of the model")),
        }
    }

    /// Return the mutable dimension `id`.
    ///
    /// # Errors
    ///
    /// If `id` is not a dimension.
    pub fn dimension_mut(&mut self, id: u32) -> Result<&mut Dimension, String> {
        match self.nodes.get_mut(&id) {
            Some(Node::Dimension(dimension)) => Ok(dimension),
            _ => Err(format!("app#{id} is not a dimension of the model")),
        }
    }

    /// Return the answer of the scenario for the callback `callback` on the node `id`.
    #[must_use]
    pub fn answer(&self, id: u32, callback: &str) -> Option<&EnumValue> {
        self.answers.get(&(id, callback.to_owned()))
    }

    /// Move the geometry `id` with a transform of `DCM_transform`: 9 values in row order.
    ///
    /// The application does what the convention of the notes (section 11) tells: `x' = m00 x + m01 y + m02`
    /// and `y' = m10 x + m11 y + m12`. A direction gets only the 2×2 part. A radius does not change.
    ///
    /// # Errors
    ///
    /// If `id` is not a geometry.
    pub fn apply_transform(&mut self, id: u32, m: &[f64; 9]) -> Result<(), String> {
        let move_point = |p: [f64; 2]| [m[0] * p[0] + m[1] * p[1] + m[2], m[3] * p[0] + m[4] * p[1] + m[5]];
        let turn = |d: [f64; 2]| [m[0] * d[0] + m[1] * d[1], m[3] * d[0] + m[4] * d[1]];
        match self.shape_mut(id)? {
            Shape::Point(p) => *p = move_point(*p),
            Shape::Line { point, direction } => {
                *point = move_point(*point);
                *direction = turn(*direction);
            }
            Shape::Circle { center, .. } => *center = move_point(*center),
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn app_pointers_encode_the_id() {
        for id in [0, 1, 2, 1000, u32::MAX >> 8] {
            assert_eq!(app_id(app_pointer(id)), Some(id));
        }
        assert!(!app_pointer(0).is_null());
        assert_eq!(app_id(std::ptr::null()), None);
        assert_eq!(app_id(app_pointer(1).cast::<u8>().wrapping_add(1).cast()), None);
    }

    #[test]
    fn a_transform_moves_a_point_and_turns_a_line() {
        let scenario = Scenario::from_json(
            r#"{ "name": "t", "geometry": [
                { "id": 1, "point": [1.0, 0.0] },
                { "id": 2, "line": { "point": [0.0, 1.0], "direction": [1.0, 0.0] } } ], "steps": [] }"#,
        )
        .unwrap();
        let mut model = Model::from_scenario(&scenario).unwrap();
        // c = 0, s = 1: a turn of 90 degrees clockwise, then a shift of (10, 0).
        let m = [0.0, 1.0, 10.0, -1.0, 0.0, 0.0, 0.0, 0.0, 1.0];
        model.apply_transform(1, &m).unwrap();
        model.apply_transform(2, &m).unwrap();
        assert_eq!(model.shape(1).unwrap(), &Shape::Point([10.0, -1.0]));
        assert_eq!(model.shape(2).unwrap().values(), vec![11.0, 0.0, 0.0, -1.0]);
        assert!(model.apply_transform(3, &m).is_err());
    }

    #[test]
    fn bad_models_are_errors() {
        let bad = [
            r#"{ "name": "t", "geometry": [ { "id": 0, "point": [0, 0] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] }, { "id": 1, "point": [0, 0] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "dimensions": [ { "id": 2, "type": "DCM_DISTANCE", "geometry": [1, 5] } ], "steps": [] }"#,
            r#"{ "name": "t", "geometry": [ { "id": 1, "point": [0, 0] } ],
                "dimensions": [ { "id": 2, "type": "NO_TYPE", "geometry": [1] } ], "steps": [] }"#,
        ];
        for text in bad {
            assert!(
                Model::from_scenario(&Scenario::from_json(text).unwrap()).is_err(),
                "{text}"
            );
        }
    }
}
