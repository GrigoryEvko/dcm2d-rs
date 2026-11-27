//! The record of one run: the API calls, the callbacks, and their values, in sequence.
//!
//! A `double` value keeps its 64-bit pattern. The JSON form writes the pattern in hexadecimal and the
//! decimal value after it, for example `"0x3ff0000000000000 1.0"`. Only the pattern is important.

use std::fmt;

use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// A `double` value, kept as its 64-bit pattern.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct F64(pub u64);

impl F64 {
    /// Keep the bits of `value`.
    #[must_use]
    pub const fn new(value: f64) -> Self {
        Self(value.to_bits())
    }

    /// Return the `double` value.
    #[must_use]
    pub const fn value(self) -> f64 {
        f64::from_bits(self.0)
    }
}

impl From<f64> for F64 {
    fn from(value: f64) -> Self {
        Self::new(value)
    }
}

impl fmt::Display for F64 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?} [{:016x}]", self.value(), self.0)
    }
}

impl fmt::Debug for F64 {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl Serialize for F64 {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_str(&format!("{:#018x} {:?}", self.0, self.value()))
    }
}

impl<'de> Deserialize<'de> for F64 {
    fn deserialize<D: Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let text = String::deserialize(deserializer)?;
        let bits = text.split_whitespace().next().unwrap_or_default();
        let digits = bits.strip_prefix("0x").ok_or_else(|| {
            serde::de::Error::custom(format!("the double {text:?} does not start with a 0x bit pattern"))
        })?;
        u64::from_str_radix(digits, 16)
            .map(Self)
            .map_err(|error| serde::de::Error::custom(format!("the bit pattern of {text:?} is not correct: {error}")))
    }
}

/// Return the distance in units in the last place between two `double` values.
///
/// The function maps the bits to integers that have the same sequence as the values. Thus `+0.0` and
/// `-0.0` have the distance 0, and the distance across zero is the sum of the two distances to zero.
/// The result is `None` if one value is NaN.
#[must_use]
pub fn ulp_distance(a: f64, b: f64) -> Option<u64> {
    if a.is_nan() || b.is_nan() {
        return None;
    }
    let ordered = |value: f64| -> i128 {
        let bits = i128::from(value.to_bits());
        if value.is_sign_negative() {
            -(bits & 0x7fff_ffff_ffff_ffff)
        } else {
            bits
        }
    };
    u64::try_from((ordered(a) - ordered(b)).unsigned_abs()).ok()
}

/// One value of an API call or a callback.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Value {
    /// A null pointer
    Null,
    /// An integer or an enum value
    Int(i64),
    /// One `double`
    F64(F64),
    /// An array of `double` values, for example a point (2) or a transform (9, row order)
    Doubles(Vec<F64>),
    /// An application pointer of the model: the id of a geometry or a dimension. The id 0 is the system.
    App(u32),
    /// A different pointer, for example a node of the library. The number is the sequence of the first occurrence.
    Ptr(u32),
    /// A text
    Text(String),
}

impl Value {
    /// Make a [`Value::Doubles`] from values.
    #[must_use]
    pub fn doubles(values: &[f64]) -> Self {
        Self::Doubles(values.iter().copied().map(F64::new).collect())
    }
}

impl fmt::Display for Value {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Null => f.write_str("null"),
            Self::Int(value) => write!(f, "{value}"),
            Self::F64(value) => write!(f, "{value}"),
            Self::Doubles(values) => {
                f.write_str("[")?;
                for (index, value) in values.iter().enumerate() {
                    if index > 0 {
                        f.write_str(", ")?;
                    }
                    write!(f, "{value}")?;
                }
                f.write_str("]")
            }
            Self::App(0) => f.write_str("system"),
            Self::App(id) => write!(f, "app#{id}"),
            Self::Ptr(index) => write!(f, "ptr#{index}"),
            Self::Text(text) => write!(f, "{text:?}"),
        }
    }
}

/// One event of a run.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum Entry {
    /// The runner calls a C function of the library.
    Call {
        /// The C name, for example `DCM_re_evaluate`
        name: String,
        /// The arguments, without the dimension system
        args: Vec<Value>,
    },
    /// A C function of the library returns.
    Return {
        /// The C name
        name: String,
        /// The values that the library writes through output pointers
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        out: Vec<Value>,
        /// The return value, if the function has one
        #[serde(default, skip_serializing_if = "Option::is_none")]
        result: Option<Value>,
    },
    /// The library calls a callback of the application.
    Callback {
        /// The field name in `DCM_frustum_functions`, for example `transform`
        name: String,
        /// The input arguments
        args: Vec<Value>,
        /// The values that the application writes through output pointers
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        out: Vec<Value>,
        /// The return value, if the callback has one
        #[serde(default, skip_serializing_if = "Option::is_none")]
        result: Option<Value>,
    },
    /// The scenario changes the data of a node in the model: a `set_value`, a `set_shape`, a `set_help_point`, a
    /// `set_constant`, or a `set_help_parameter` step.
    Edit {
        /// The id of the node
        id: u32,
        /// The new values: a dimension value, the values of a shape, the id of the geometry and the help point (refer
        /// to [`help_point_edit`]), the constant of an equation, or the id of the geometry and the help parameter
        /// (refer to [`help_parameter_edit`])
        values: Vec<F64>,
    },
    /// The geometry of the model at a `snapshot` step.
    Geometry {
        /// The id of the geometry
        id: u32,
        /// The values: a point (x, y), a line (point, direction), or a circle (center, radius)
        values: Vec<F64>,
    },
    /// The application found a problem, for example a callback for an unknown application pointer.
    Error {
        /// Where the problem occurred
        context: String,
        /// What the problem is
        text: String,
    },
}

/// Return the log entry of a `set_help_point` step: an [`Entry::Edit`] of the dimension `d` with the values (g, x, y).
/// Each runner writes this entry, thus the logs of the original and the port agree.
#[must_use]
pub fn help_point_edit(d: u32, g: u32, point: [f64; 2]) -> Entry {
    Entry::Edit {
        id: d,
        values: vec![F64::new(g.into()), F64::new(point[0]), F64::new(point[1])],
    }
}

/// Return the log entry of a `set_help_parameter` step: an [`Entry::Edit`] of the dimension `d` with the values
/// (g, value). Each runner writes this entry, thus the logs of the original and the port agree.
#[must_use]
pub fn help_parameter_edit(d: u32, g: u32, value: f64) -> Entry {
    Entry::Edit {
        id: d,
        values: vec![F64::new(g.into()), F64::new(value)],
    }
}

/// Write values with a comma between them.
fn write_list(f: &mut fmt::Formatter<'_>, values: &[Value]) -> fmt::Result {
    for (index, value) in values.iter().enumerate() {
        if index > 0 {
            f.write_str(", ")?;
        }
        write!(f, "{value}")?;
    }
    Ok(())
}

impl fmt::Display for Entry {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Call { name, args } => {
                write!(f, "call {name}(")?;
                write_list(f, args)?;
                f.write_str(")")
            }
            Self::Return { name, out, result } => {
                write!(f, "return {name}")?;
                if !out.is_empty() {
                    f.write_str(" out ")?;
                    write_list(f, out)?;
                }
                match result {
                    Some(result) => write!(f, " = {result}"),
                    None => Ok(()),
                }
            }
            Self::Callback {
                name,
                args,
                out,
                result,
            } => {
                write!(f, "  callback {name}(")?;
                write_list(f, args)?;
                f.write_str(")")?;
                if !out.is_empty() {
                    f.write_str(" out ")?;
                    write_list(f, out)?;
                }
                if let Some(result) = result {
                    write!(f, " = {result}")?;
                }
                Ok(())
            }
            Self::Edit { id, values } => write!(f, "edit app#{id} {}", Value::Doubles(values.clone())),
            Self::Geometry { id, values } => write!(f, "geometry app#{id} {}", Value::Doubles(values.clone())),
            Self::Error { context, text } => write!(f, "error in {context}: {text}"),
        }
    }
}

/// The record of one run of a scenario on one library.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
pub struct Log {
    /// The name of the scenario
    pub scenario: String,
    /// The library and the source of its maths functions
    pub library: String,
    /// The fields of `DCM_frustum_functions` that the application registered
    pub callbacks: Vec<String>,
    /// The events, in sequence
    pub entries: Vec<Entry>,
}

impl Log {
    /// Return the entries of the kind [`Entry::Error`].
    pub fn errors(&self) -> impl Iterator<Item = &Entry> {
        self.entries.iter().filter(|entry| matches!(entry, Entry::Error { .. }))
    }

    /// Return the callbacks with the name `name`.
    pub fn callbacks_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Entry> {
        self.entries
            .iter()
            .filter(move |entry| matches!(entry, Entry::Callback { name: n, .. } if n == name))
    }

    /// Write the log as JSON text, with one entry on each line.
    ///
    /// This form is smaller than the pretty form of `serde_json`, and a line diff shows each changed event.
    ///
    /// # Errors
    ///
    /// If serde cannot write a value. This does not occur for the types of this module.
    pub fn to_json(&self) -> Result<String, serde_json::Error> {
        let mut text = format!(
            "{{\n  \"scenario\": {},\n  \"library\": {},\n  \"callbacks\": {},\n  \"entries\": [",
            serde_json::to_string(&self.scenario)?,
            serde_json::to_string(&self.library)?,
            serde_json::to_string(&self.callbacks)?,
        );
        for (index, entry) in self.entries.iter().enumerate() {
            text.push_str(if index == 0 { "\n    " } else { ",\n    " });
            text.push_str(&serde_json::to_string(entry)?);
        }
        text.push_str("\n  ]\n}");
        Ok(text)
    }

    /// Read a log from JSON text.
    ///
    /// # Errors
    ///
    /// If the text is not a correct log.
    pub fn from_json(text: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(text)
    }
}

impl fmt::Display for Log {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "# scenario {}, {}", self.scenario, self.library)?;
        for (index, entry) in self.entries.iter().enumerate() {
            writeln!(f, "{index:5} {entry}")?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_help_point_edit_gives_the_geometry_and_the_point() {
        let Entry::Edit { id, values } = help_point_edit(16, 2, [0.3, 1.6]) else {
            panic!("the entry is not an edit");
        };
        assert_eq!(id, 16);
        assert_eq!(values, [F64::new(2.0), F64::new(0.3), F64::new(1.6)]);
    }

    #[test]
    fn ulp_distance_counts_across_zero() {
        assert_eq!(ulp_distance(0.0, -0.0), Some(0));
        assert_eq!(ulp_distance(1.0, 1.0), Some(0));
        assert_eq!(ulp_distance(1.0, f64::from_bits(1.0_f64.to_bits() + 3)), Some(3));
        let tiny = f64::from_bits(1);
        assert_eq!(ulp_distance(tiny, -tiny), Some(2));
        assert_eq!(ulp_distance(f64::MAX, f64::INFINITY), Some(1));
        assert_eq!(ulp_distance(f64::NAN, 1.0), None);
        assert_eq!(
            ulp_distance(-f64::INFINITY, f64::INFINITY),
            Some(2 * 0x7ff0_0000_0000_0000)
        );
    }

    #[test]
    fn f64_json_keeps_the_bits() {
        for value in [0.1, -0.0, f64::NAN, f64::INFINITY, f64::from_bits(1), 1.0e300] {
            let text = serde_json::to_string(&F64::new(value)).unwrap();
            let back: F64 = serde_json::from_str(&text).unwrap();
            assert_eq!(back.0, value.to_bits(), "{text}");
        }
        assert_eq!(
            serde_json::to_string(&F64::new(1.0)).unwrap(),
            "\"0x3ff0000000000000 1.0\""
        );
        assert!(serde_json::from_str::<F64>("\"1.0\"").is_err());
    }

    #[test]
    fn log_json_round_trip() {
        let log = Log {
            scenario: "test".to_owned(),
            library: "none".to_owned(),
            callbacks: vec!["transform".to_owned()],
            entries: vec![
                Entry::Call {
                    name: "DCM_re_evaluate".to_owned(),
                    args: vec![Value::Int(1)],
                },
                Entry::Callback {
                    name: "transform".to_owned(),
                    args: vec![Value::App(3), Value::doubles(&[1.0, 0.0, 0.5])],
                    out: Vec::new(),
                    result: None,
                },
                Entry::Return {
                    name: "DCM_re_evaluate".to_owned(),
                    out: Vec::new(),
                    result: Some(Value::Int(0)),
                },
            ],
        };
        let back = Log::from_json(&log.to_json().unwrap()).unwrap();
        assert_eq!(back, log);
        assert_eq!(log.callbacks_named("transform").count(), 1);
        assert!(
            log.to_string()
                .contains("callback transform(app#3, [1.0 [3ff0000000000000]")
        );
    }
}
