//! The names of the enum members, from `spec/enums.json`.
//!
//! A scenario can give an enum value by its member name, for example `"DCM_OP_CHAIN_SOLVING_ON"`.

use std::collections::HashMap;
use std::sync::OnceLock;

use serde::Deserialize;

use crate::loader::Error;

/// The enum specification of the workspace.
const ENUMS_JSON: &str = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../spec/enums.json"));

/// One enum of `spec/enums.json`.
#[derive(Deserialize)]
struct EnumSpec {
    /// The name of the enum
    name: String,
    /// The known members. Some enums have none
    #[serde(default)]
    members: Vec<MemberSpec>,
}

/// One member of an enum.
#[derive(Deserialize)]
struct MemberSpec {
    /// The name of the member
    name: String,
    /// The value of the member
    value: i64,
}

/// The members of each enum, by enum name.
type Table = HashMap<String, Vec<(String, i64)>>;

/// Parse the enum specification one time.
fn table() -> Result<&'static Table, Error> {
    static TABLE: OnceLock<Result<Table, Error>> = OnceLock::new();
    TABLE
        .get_or_init(|| {
            let enums: Vec<EnumSpec> = serde_json::from_str(ENUMS_JSON).map_err(|error| {
                Error::new(format!(
                    "spec/enums.json is not correct ({error}). Run `cargo xtask gen` again"
                ))
            })?;
            Ok(enums
                .into_iter()
                .map(|spec| {
                    let members = spec.members.into_iter().map(|m| (m.name, m.value)).collect();
                    (spec.name, members)
                })
                .collect())
        })
        .as_ref()
        .map_err(Clone::clone)
}

/// Return the value of the member `member` of the enum `enum_name`.
///
/// # Errors
///
/// If the specification does not have the enum or the member.
pub fn value_of(enum_name: &str, member: &str) -> Result<i64, Error> {
    let members = table()?
        .get(enum_name)
        .ok_or_else(|| Error::new(format!("spec/enums.json has no enum {enum_name}")))?;
    members
        .iter()
        .find(|(name, _)| name == member)
        .map(|(_, value)| *value)
        .ok_or_else(|| {
            Error::new(format!(
                "the enum {enum_name} has no member {member}. Use a name from spec/enums.json or an integer"
            ))
        })
}

/// Return the name of the member of `enum_name` with the value `value`, if the specification has one.
#[must_use]
pub fn name_of(enum_name: &str, value: i64) -> Option<&'static str> {
    table()
        .ok()?
        .get(enum_name)?
        .iter()
        .find(|(_, v)| *v == value)
        .map(|(name, _)| name.as_str())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_values_agree() {
        assert_eq!(value_of("DCM_option", "DCM_OP_CHAIN_SOLVING_ON").unwrap(), 40);
        assert_eq!(value_of("DCM_d_type", "DCM_DISTANCE").unwrap(), 0);
        assert_eq!(name_of("g_node_status", 10), Some("G_WELL_DEFINED"));
        assert!(value_of("DCM_option", "NO_SUCH_OPTION").is_err());
        assert!(value_of("NO_SUCH_ENUM", "X").is_err());
    }
}
