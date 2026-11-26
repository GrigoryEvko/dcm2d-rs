//! The floors of the scenario tests: for each scenario variant, the minimum number of entries that the test of the
//! core compares (task O.6).
//!
//! The tests `tests/port.rs`, `tests/capi.rs`, and `tests/cpp.rs` compare the log of the port with the record of the
//! original, up to the step where the port stops. Thus, without a floor, a change that makes the port stop at a
//! previous step also passes. With a floor, the test fails if the number of compared entries is less than the floor.
//!
//! [`FLOORS`] gives the floors of the core (`tests/port.rs`). The log of `libdcm_capi.so` (`tests/capi.rs`) and the log
//! of the drop-in `libdcu2d.so` (`tests/cpp.rs`) have the registration entries before the entries of the core. Thus
//! their floor is the floor of the table plus [`REGISTRATION_ENTRIES`] (refer to [`library_floor`]). A scenario
//! variant with no row has the floor 0. A count that is more than the floor passes, because the floor is a minimum.
//!
//! Only the coordinator changes [`FLOORS`], after each merge into main, with the generator of `tests/port.rs`:
//!
//! ```text
//! DCM_ORACLE_FLOORS=1 cargo test -p dcm-oracle --test port write_the_floors -- --nocapture
//! ```
//!
//! The generator compares each scenario variant on the core again, and gives each row the maximum of the previous
//! floor and the new count. Thus it never decreases a floor. A variant with a difference from its record gives no
//! count, thus its row does not change. The generator writes the rows sorted by name, and it prints each row that it
//! increased. To decrease a floor, for example after a change to a scenario file, change its row by hand.

use std::collections::BTreeMap;

use crate::known::REGISTRATION_ENTRIES;

/// The floors of the core: the name of a scenario variant (with the suffix of the variant) and the minimum number of
/// entries that `tests/port.rs` compares. The rows are sorted by name, and each name occurs one time.
///
/// The generator of `tests/port.rs` writes the rows. Refer to the module documentation.
pub const FLOORS: &[(&str, usize)] = &[];

/// The start of the line that starts the declaration of [`FLOORS`].
const DECLARATION: &str = "pub const FLOORS: &[(&str, usize)] = &[";

/// The line that ends the declaration of [`FLOORS`] if the table has rows.
const DECLARATION_END: &str = "];";

/// The possible causes of a count that is less than its floor, in the message of [`check`].
const CAUSES: &str = "a change made the port stop earlier, or the floor is too high: refer to dcm_oracle::floors";

/// Return the floor of a scenario variant in a table, or `None` if the table has no row for it. O(log n) in the rows,
/// because the rows are sorted by name.
fn row(table: &[(&str, usize)], scenario: &str) -> Option<usize> {
    table
        .binary_search_by(|&(name, _)| name.cmp(scenario))
        .ok()
        .map(|index| table[index].1)
}

/// Return the floor of a scenario variant on the core (`tests/port.rs`), or 0 if [`FLOORS`] has no row for it. O(log n)
/// in the rows.
#[must_use]
pub fn floor(scenario: &str) -> usize {
    row(FLOORS, scenario).unwrap_or(0)
}

/// Return the floor of a scenario variant through `libdcm_capi.so` or the drop-in `libdcu2d.so`: the floor of the core
/// plus [`REGISTRATION_ENTRIES`], or 0 if [`FLOORS`] has no row for it. O(log n) in the rows.
#[must_use]
pub fn library_floor(scenario: &str) -> usize {
    row(FLOORS, scenario).map_or(0, |floor| floor + REGISTRATION_ENTRIES)
}

/// Compare the number of compared entries of a scenario variant with its floor. `stop` tells where the port stopped, in
/// the words of the test.
///
/// # Errors
///
/// If `count` is less than `floor`, the error gives the scenario, the floor, the count, the stop, and the possible
/// causes.
pub fn check(scenario: &str, floor: usize, count: usize, stop: &str) -> Result<(), String> {
    if count >= floor {
        return Ok(());
    }
    Err(format!(
        "{scenario}: the test compared {count} entries, but the floor is {floor}. {stop}. Possible causes: {CAUSES}"
    ))
}

/// A row that the generator changed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Change {
    /// The name of the scenario variant
    pub scenario: String,
    /// The floor in the previous table, or 0 if the previous table has no row for the variant
    pub previous: usize,
    /// The floor in the new table: the count of the present run
    pub new: usize,
}

/// Return the rows of a new table, and the rows that changed, sorted by name.
///
/// Each row of `previous` stays in the new table. For each count of `counts`, the new floor is the maximum of the
/// previous floor and the count. Thus the merge never decreases a floor. O((n + m) log(n + m)) for n rows and m counts.
#[must_use]
pub fn merge(previous: &[(&str, usize)], counts: &BTreeMap<String, usize>) -> (BTreeMap<String, usize>, Vec<Change>) {
    let mut rows: BTreeMap<String, usize> = BTreeMap::new();
    for &(name, floor) in previous {
        let kept = rows.entry(name.to_owned()).or_insert(floor);
        *kept = (*kept).max(floor);
    }
    let mut changes = Vec::new();
    for (name, &count) in counts {
        let floor = rows.get(name).copied().unwrap_or(0);
        if count > floor {
            changes.push(Change {
                scenario: name.clone(),
                previous: floor,
                new: count,
            });
            rows.insert(name.clone(), count);
        }
    }
    (rows, changes)
}

/// Return `source` with a new declaration of [`FLOORS`] that has `rows`, sorted by name, with one row on each line.
/// The new declaration agrees with `cargo fmt`. O(n) in the length of `source` and of the rows.
///
/// # Errors
///
/// If no line of `source` starts with the declaration of [`FLOORS`], or if the declaration has no line `];`.
pub fn replace_table(source: &str, rows: &BTreeMap<String, usize>) -> Result<String, String> {
    let lines: Vec<&str> = source.split_inclusive('\n').collect();
    let start = lines
        .iter()
        .position(|line| line.starts_with(DECLARATION))
        .ok_or_else(|| format!("no line starts with `{DECLARATION}`: write the declaration of FLOORS again"))?;
    let end = if lines[start].trim_end() == format!("{DECLARATION}{DECLARATION_END}") {
        start
    } else {
        lines[start + 1..]
            .iter()
            .position(|line| line.trim_end() == DECLARATION_END)
            .map(|offset| start + 1 + offset)
            .ok_or_else(|| {
                format!("the declaration of FLOORS has no line `{DECLARATION_END}`: add it after the rows")
            })?
    };
    let declaration = if rows.is_empty() {
        format!("{DECLARATION}{DECLARATION_END}\n")
    } else {
        let body: String = rows
            .iter()
            .map(|(name, floor)| format!("    ({name:?}, {floor}),\n"))
            .collect();
        format!("{DECLARATION}\n{body}{DECLARATION_END}\n")
    };
    Ok([lines[..start].concat(), declaration, lines[end + 1..].concat()].concat())
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use super::{
        CAUSES, Change, DECLARATION, DECLARATION_END, FLOORS, REGISTRATION_ENTRIES, check, floor, library_floor, merge,
        replace_table, row,
    };

    /// A small table for the tests. It does not change when the generator writes [`FLOORS`] again.
    const TABLE: &[(&str, usize)] = &[("a_scenario", 40), ("a_scenario_with_queries", 42), ("b_scenario", 7)];

    /// Return a map of rows from a list.
    fn rows(list: &[(&str, usize)]) -> BTreeMap<String, usize> {
        list.iter().map(|&(name, floor)| (name.to_owned(), floor)).collect()
    }

    #[test]
    fn a_count_less_than_the_floor_fails_and_a_count_at_the_floor_or_more_passes() {
        let stop = "the port stopped at step 9 (add): the port panicked: no implementation";
        let message = check("a_scenario", 40, 39, stop).expect_err("39 is less than the floor 40");
        for part in ["a_scenario:", "39 entries", "the floor is 40", stop, CAUSES] {
            assert!(message.contains(part), "the message has no `{part}`: {message}");
        }
        assert!(CAUSES.starts_with("a change made the port stop earlier, or the floor is too high"));
        assert_eq!(check("a_scenario", 40, 40, stop), Ok(()));
        assert_eq!(check("a_scenario", 40, 41, "the port did all steps"), Ok(()));
    }

    #[test]
    fn a_scenario_with_no_row_has_the_floor_0() {
        assert_eq!(row(TABLE, "a_scenario"), Some(40));
        assert_eq!(row(TABLE, "a_scenario_with_queries"), Some(42));
        assert_eq!(row(TABLE, "b_scenario"), Some(7));
        assert_eq!(row(TABLE, "a"), None);
        assert_eq!(row(TABLE, "c_scenario"), None);
        assert_eq!(row(&[], "a_scenario"), None);
        assert_eq!(floor("no_such_scenario"), 0);
        assert_eq!(library_floor("no_such_scenario"), 0);
        assert_eq!(
            check(
                "no_such_scenario",
                floor("no_such_scenario"),
                0,
                "the port did all steps"
            ),
            Ok(())
        );
    }

    #[test]
    fn the_library_floor_is_the_core_floor_plus_the_registration_entries() {
        for &(name, floor_of_row) in FLOORS {
            assert_eq!(floor(name), floor_of_row, "{name}");
            assert_eq!(library_floor(name), floor_of_row + REGISTRATION_ENTRIES, "{name}");
        }
    }

    #[test]
    fn the_rows_are_sorted_by_name_and_each_name_occurs_one_time() {
        for pair in FLOORS.windows(2) {
            assert!(pair[0].0 < pair[1].0, "{} must be before {}", pair[1].0, pair[0].0);
        }
    }

    #[test]
    fn the_merge_keeps_the_maximum_and_never_decreases_a_floor() {
        let counts = rows(&[("a_scenario", 39), ("a_scenario_with_queries", 50), ("c_scenario", 12)]);
        let (new, changes) = merge(TABLE, &counts);
        assert_eq!(
            new,
            rows(&[
                ("a_scenario", 40),
                ("a_scenario_with_queries", 50),
                ("b_scenario", 7),
                ("c_scenario", 12),
            ])
        );
        assert_eq!(
            changes,
            [
                Change {
                    scenario: "a_scenario_with_queries".to_owned(),
                    previous: 42,
                    new: 50,
                },
                Change {
                    scenario: "c_scenario".to_owned(),
                    previous: 0,
                    new: 12,
                },
            ]
        );
        assert_eq!(merge(TABLE, &BTreeMap::new()), (rows(TABLE), Vec::new()));
    }

    #[test]
    fn the_replacement_writes_one_row_on_each_line() {
        let empty = format!("//! Head\n\n/// The table\n{DECLARATION}{DECLARATION_END}\n\nfn tail() {{}}\n");
        let full = replace_table(&empty, &rows(&[("b_scenario", 7), ("a_scenario", 40)])).expect("replace the table");
        assert_eq!(
            full,
            format!(
                "//! Head\n\n/// The table\n{DECLARATION}\n    (\"a_scenario\", 40),\n    (\"b_scenario\", 7),\n\
                 {DECLARATION_END}\n\nfn tail() {{}}\n"
            )
        );
        assert_eq!(
            replace_table(&full, &rows(&[("b_scenario", 7), ("a_scenario", 40)])),
            Ok(full.clone())
        );
        assert_eq!(replace_table(&full, &BTreeMap::new()), Ok(empty));
        assert!(replace_table("fn tail() {}\n", &rows(TABLE)).is_err());
        assert!(replace_table(&format!("{DECLARATION}\n    (\"a\", 1),\n"), &rows(TABLE)).is_err());
    }

    #[test]
    fn this_file_holds_the_table_in_the_form_of_the_generator() {
        let source = include_str!("floors.rs");
        assert_eq!(replace_table(source, &rows(FLOORS)).as_deref(), Ok(source));
    }
}
