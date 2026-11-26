//! Find the first difference between two logs.
//!
//! The comparison uses the entries only, because the headers name different libraries. A `double`
//! must have the same bits. The report of a `double` difference gives the distance in units in the
//! last place (ULP).

use std::fmt;

use crate::log::{Entry, F64, Log, Value, ulp_distance};

/// The number of entries before the difference that the report shows.
pub const CONTEXT: usize = 6;

/// The first difference between two logs.
#[derive(Clone, PartialEq, Debug)]
pub struct Difference {
    /// The index of the first entry that is different
    pub index: usize,
    /// The entry of the expected log, or `None` if the expected log is shorter
    pub expected: Option<Entry>,
    /// The entry of the actual log, or `None` if the actual log is shorter
    pub actual: Option<Entry>,
    /// Where the two entries are different, and how much
    pub detail: String,
    /// The equal entries before the difference, with their indexes
    pub context: Vec<(usize, Entry)>,
}

impl fmt::Display for Difference {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(f, "the logs are different at entry {}: {}", self.index, self.detail)?;
        for (index, entry) in &self.context {
            writeln!(f, "  {index:5} {entry}")?;
        }
        let show = |entry: &Option<Entry>| {
            entry
                .as_ref()
                .map_or_else(|| "(no entry)".to_owned(), ToString::to_string)
        };
        writeln!(f, "> {:5} expected {}", self.index, show(&self.expected))?;
        write!(f, "> {:5} actual   {}", self.index, show(&self.actual))
    }
}

/// Return the first difference between the entries of `expected` and `actual`, or `None` if they are equal.
///
/// O(n) in the number of entries.
#[must_use]
pub fn first_difference(expected: &Log, actual: &Log) -> Option<Difference> {
    let length = expected.entries.len().max(actual.entries.len());
    (0..length).find_map(|index| {
        let (a, b) = (expected.entries.get(index), actual.entries.get(index));
        let detail = match (a, b) {
            (Some(a), Some(b)) => entry_difference(a, b)?,
            (Some(_), None) => "the actual log has no more entries".to_owned(),
            (None, Some(_)) => "the expected log has no more entries".to_owned(),
            (None, None) => return None,
        };
        let start = index.saturating_sub(CONTEXT);
        Some(Difference {
            index,
            expected: a.cloned(),
            actual: b.cloned(),
            detail,
            context: (start..index).map(|i| (i, expected.entries[i].clone())).collect(),
        })
    })
}

/// Describe the first difference of two `double` values.
fn f64_difference(path: &str, a: F64, b: F64) -> Option<String> {
    if a == b {
        return None;
    }
    let distance =
        ulp_distance(a.value(), b.value()).map_or_else(|| "a NaN value".to_owned(), |ulp| format!("{ulp} ULP"));
    Some(format!("{path}: expected {a}, actual {b}, {distance}"))
}

/// Describe the first difference of two values, or `None` if they are equal.
fn value_difference(path: &str, a: &Value, b: &Value) -> Option<String> {
    match (a, b) {
        (Value::F64(x), Value::F64(y)) => f64_difference(path, *x, *y),
        (Value::Doubles(x), Value::Doubles(y)) if x.len() == y.len() => x
            .iter()
            .zip(y)
            .enumerate()
            .find_map(|(i, (x, y))| f64_difference(&format!("{path}[{i}]"), *x, *y)),
        _ if a == b => None,
        _ => Some(format!("{path}: expected {a}, actual {b}")),
    }
}

/// Describe the first difference of two lists of values.
fn list_difference(path: &str, a: &[Value], b: &[Value]) -> Option<String> {
    if a.len() != b.len() {
        return Some(format!(
            "{path}: expected {} values, actual {} values",
            a.len(),
            b.len()
        ));
    }
    a.iter()
        .zip(b)
        .enumerate()
        .find_map(|(i, (x, y))| value_difference(&format!("{path}[{i}]"), x, y))
}

/// Describe the first difference of two optional values.
fn option_difference(path: &str, a: Option<&Value>, b: Option<&Value>) -> Option<String> {
    match (a, b) {
        (Some(a), Some(b)) => value_difference(path, a, b),
        (None, None) => None,
        _ => Some(format!("{path}: expected {a:?}, actual {b:?}")),
    }
}

/// Describe the first difference of two lists of `double` values.
fn f64s_difference(path: &str, a: &[F64], b: &[F64]) -> Option<String> {
    value_difference(path, &Value::Doubles(a.to_vec()), &Value::Doubles(b.to_vec()))
}

/// Describe the first difference of two entries, or `None` if they are equal.
fn entry_difference(a: &Entry, b: &Entry) -> Option<String> {
    if a == b {
        return None;
    }
    let names = |x: &str, y: &str| (x != y).then(|| format!("the name: expected {x}, actual {y}"));
    match (a, b) {
        (Entry::Call { name: n1, args: a1 }, Entry::Call { name: n2, args: a2 }) => {
            names(n1, n2).or_else(|| list_difference("args", a1, a2))
        }
        (
            Entry::Return {
                name: n1,
                out: o1,
                result: r1,
            },
            Entry::Return {
                name: n2,
                out: o2,
                result: r2,
            },
        ) => names(n1, n2)
            .or_else(|| option_difference("result", r1.as_ref(), r2.as_ref()))
            .or_else(|| list_difference("out", o1, o2)),
        (
            Entry::Callback {
                name: n1,
                args: a1,
                out: o1,
                result: r1,
            },
            Entry::Callback {
                name: n2,
                args: a2,
                out: o2,
                result: r2,
            },
        ) => names(n1, n2)
            .or_else(|| list_difference("args", a1, a2))
            .or_else(|| list_difference("out", o1, o2))
            .or_else(|| option_difference("result", r1.as_ref(), r2.as_ref())),
        (Entry::Edit { id: i1, values: v1 }, Entry::Edit { id: i2, values: v2 })
        | (Entry::Geometry { id: i1, values: v1 }, Entry::Geometry { id: i2, values: v2 }) => (i1 != i2)
            .then(|| format!("the id: expected {i1}, actual {i2}"))
            .or_else(|| f64s_difference("values", v1, v2)),
        _ => None,
    }
    .or_else(|| Some("the kinds or the texts of the entries are different".to_owned()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn log(entries: Vec<Entry>) -> Log {
        Log {
            scenario: "test".to_owned(),
            library: "test".to_owned(),
            callbacks: Vec::new(),
            entries,
        }
    }

    fn transform(x: f64) -> Entry {
        Entry::Callback {
            name: "transform".to_owned(),
            args: vec![Value::doubles(&[1.0, 0.0, x]), Value::App(2)],
            out: Vec::new(),
            result: None,
        }
    }

    fn call(name: &str) -> Entry {
        Entry::Call {
            name: name.to_owned(),
            args: Vec::new(),
        }
    }

    #[test]
    fn equal_logs_have_no_difference() {
        let a = log(vec![call("DCM_evaluate"), transform(1.0)]);
        assert_eq!(first_difference(&a, &a.clone()), None);
    }

    #[test]
    fn a_changed_double_gives_its_path_and_ulp() {
        let a = log(vec![call("DCM_evaluate"), transform(1.0), call("DCM_reset")]);
        let mut b = a.clone();
        b.entries[1] = transform(f64::from_bits(1.0_f64.to_bits() + 2));
        let difference = first_difference(&a, &b).unwrap();
        assert_eq!(difference.index, 1);
        assert!(difference.detail.starts_with("args[0][2]"), "{}", difference.detail);
        assert!(difference.detail.ends_with("2 ULP"), "{}", difference.detail);
        assert_eq!(difference.context, vec![(0, call("DCM_evaluate"))]);
        assert!(difference.to_string().contains("> "), "{difference}");
    }

    #[test]
    fn a_missing_entry_is_a_difference() {
        let a = log(vec![call("DCM_evaluate"), call("DCM_reset")]);
        let b = log(vec![call("DCM_evaluate")]);
        let difference = first_difference(&a, &b).unwrap();
        assert_eq!(difference.index, 1);
        assert_eq!(difference.actual, None);
        assert_eq!(first_difference(&b, &a).unwrap().expected, None);
    }

    #[test]
    fn different_kinds_and_names_are_differences() {
        let a = log(vec![call("DCM_evaluate")]);
        let b = log(vec![transform(0.0)]);
        assert!(first_difference(&a, &b).unwrap().detail.contains("kinds"));
        let c = log(vec![call("DCM_reset")]);
        assert!(first_difference(&a, &c).unwrap().detail.contains("the name"));
        let nan = log(vec![transform(f64::NAN)]);
        assert!(first_difference(&b, &nan).unwrap().detail.contains("NaN"));
    }
}
