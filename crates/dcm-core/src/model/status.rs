//! The internal node status and the construction status.
//!
//! The maps to the public statuses, the rank tables, and the version conversions are in the status
//! module of task S.3 (notes sections 73 and 74).

use core::fmt;

/// The internal status `DCM2_node_status` of a node: 17 values.
///
/// The names are the texts of `DCM2_enum_to_string(DCM2_node_status, bool)` (0x5f9a40) with the bool
/// false. With the bool true, the library writes `BETWEEN_FIXD` for [`Self::BetweenFixed`].
#[repr(i32)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub enum NodeStatus {
    /// `NON_ALGEBRAIC`
    NonAlgebraic = 0,
    /// `UNRESOLVED`
    Unresolved = 1,
    /// `NOT_RESOLVABLE`
    NotResolvable = 2,
    /// `OVER_DEF`
    OverDefined = 3,
    /// `BETWEEN_FIXED`
    BetweenFixed = 4,
    /// `BETWEEN_SET_MEMBERS`
    BetweenSetMembers = 5,
    /// `NOT_CONSISTENT_DIMENSIONS`
    NotConsistentDimensions = 6,
    /// `NOT_CONSISTENT_OTHER`
    NotConsistentOther = 7,
    /// `NOT_CONSISTENT_UNKNOWN`
    NotConsistentUnknown = 8,
    /// `NOT_CONSISTENT_PENDING`
    NotConsistentPending = 9,
    /// `NOT_CHANGED`
    NotChanged = 10,
    /// `RESOLVED`: the resolve stage put the node into the plan
    Resolved = 11,
    /// `WELL_DEF`
    WellDefined = 12,
    /// `UNDER_DEF`
    UnderDefined = 13,
    /// `PRUNED`
    Pruned = 14,
    /// `REDUNDANT`
    Redundant = 15,
    /// `UNKNOWN`
    Unknown = 16,
}

impl NodeStatus {
    /// All values, in value order.
    pub const ALL: [Self; 17] = [
        Self::NonAlgebraic,
        Self::Unresolved,
        Self::NotResolvable,
        Self::OverDefined,
        Self::BetweenFixed,
        Self::BetweenSetMembers,
        Self::NotConsistentDimensions,
        Self::NotConsistentOther,
        Self::NotConsistentUnknown,
        Self::NotConsistentPending,
        Self::NotChanged,
        Self::Resolved,
        Self::WellDefined,
        Self::UnderDefined,
        Self::Pruned,
        Self::Redundant,
        Self::Unknown,
    ];

    /// Return the status of a stored value, or `None` for a value outside 0 to 16.
    #[must_use]
    pub fn from_value(value: i32) -> Option<Self> {
        usize::try_from(value)
            .ok()
            .and_then(|index| Self::ALL.get(index))
            .copied()
    }

    /// Return the stored value.
    #[must_use]
    pub const fn value(self) -> i32 {
        self as i32
    }

    /// Return the text of `DCM2_enum_to_string(DCM2_node_status, short)` (0x5f9a40).
    #[must_use]
    pub const fn text(self, short: bool) -> &'static str {
        match self {
            Self::NonAlgebraic => "NON_ALGEBRAIC",
            Self::Unresolved => "UNRESOLVED",
            Self::NotResolvable => "NOT_RESOLVABLE",
            Self::OverDefined => "OVER_DEF",
            Self::BetweenFixed if short => "BETWEEN_FIXD",
            Self::BetweenFixed => "BETWEEN_FIXED",
            Self::BetweenSetMembers => "BETWEEN_SET_MEMBERS",
            Self::NotConsistentDimensions => "NOT_CONSISTENT_DIMENSIONS",
            Self::NotConsistentOther => "NOT_CONSISTENT_OTHER",
            Self::NotConsistentUnknown => "NOT_CONSISTENT_UNKNOWN",
            Self::NotConsistentPending => "NOT_CONSISTENT_PENDING",
            Self::NotChanged => "NOT_CHANGED",
            Self::Resolved => "RESOLVED",
            Self::WellDefined => "WELL_DEF",
            Self::UnderDefined => "UNDER_DEF",
            Self::Pruned => "PRUNED",
            Self::Redundant => "REDUNDANT",
            Self::Unknown => "UNKNOWN",
        }
    }
}

/// `CSWTCH.120` at 0xba6b20: the public `g_node_status` of the internal statuses 0 to 13.
const G_NODE_STATUS_OF: [i32; 14] = [4, 3, 3, 3, 0, 0, 6, 7, 8, 8, 9, 10, 10, 11];

/// `CSWTCH.117` at 0xba6b60: the public `d_node_status` of the internal statuses 0 to 15.
const D_NODE_STATUS_OF: [i32; 16] = [4, 3, 3, 3, 1, 2, 6, 7, 8, 8, 9, 11, 11, 11, 11, 11];

/// Map a raw internal status to a public `g_node_status`: `DCM2_s_node::node_status_to_g_node_status`
/// (0x9d6e30). The code tests `raw > 13` unsigned first, thus 14, 15, 16, and each negative value give 0
/// (`G_UNKNOWN`).
#[must_use]
pub fn g_node_status_of(raw: i32) -> i32 {
    usize::try_from(raw)
        .ok()
        .and_then(|i| G_NODE_STATUS_OF.get(i))
        .copied()
        .unwrap_or(0)
}

/// Map a raw internal status to a public `d_node_status`: `DCM2_s_node::node_status_to_d_node_status`
/// (0x9d6de0). The code tests `raw > 15` unsigned first, thus 16 and each negative value give 0 (`D_UNKNOWN`).
#[must_use]
pub fn d_node_status_of(raw: i32) -> i32 {
    usize::try_from(raw)
        .ok()
        .and_then(|i| D_NODE_STATUS_OF.get(i))
        .copied()
        .unwrap_or(0)
}

/// Convert a public g status or d status for the status version: `DCM2_convert_not_consistent` (0x5610e0).
///
/// `version_index` is the typed value of option 10060 (0 for 400, 1 for 410, 2 for 420 and 1000). For the
/// version 400 (400 + 10 · index ≤ 409), the statuses 6, 7, and 8 become 5 (`NOT_CONSISTENT`). Else no change.
#[must_use]
pub fn convert_not_consistent(version_index: i32, status: i32) -> i32 {
    if 400 + 10 * version_index <= 409 && matches!(status, 6..=8) {
        5
    } else {
        status
    }
}

impl fmt::Display for NodeStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.text(false))
    }
}

/// The status of a construction, `DCM2_t_status` (notes section 50). A lower value is worse.
///
/// The library has no text function for this enum. The meanings come from the uses: a construction
/// returns 0 if two circles do not intersect, 1 in the tangent band, and 2 for a regular solution.
#[repr(i32)]
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, Debug)]
pub enum TStatus {
    /// 0: the construction failed
    Failed = 0,
    /// 1: solved to the resolution
    Resolution = 1,
    /// 2: solved exactly. A node with no support also returns this value.
    Exact = 2,
}

impl TStatus {
    /// Return the worse of two statuses: `DCM2_worse_status` (0xb2d900).
    ///
    /// The original returns the second status when the two are equal, which gives the same value.
    #[must_use]
    pub fn worse(self, other: Self) -> Self {
        if other <= self { other } else { self }
    }

    /// Return the worse of two statuses, with a failure ignored: `DCM2_worse_non_failure` (0xb2d910).
    ///
    /// The first status counts as [`Self::Exact`] if it is [`Self::Failed`]. A failed second status has no
    /// effect. Thus the result is never [`Self::Failed`].
    #[must_use]
    pub fn worse_non_failure(self, other: Self) -> Self {
        let first = if self == Self::Failed { Self::Exact } else { self };
        if other != Self::Failed && other < first {
            other
        } else {
            first
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_status_agrees_with_the_spec() {
        let text = include_str!("../../../../spec/enums.json");
        let enums: serde_json::Value = serde_json::from_str(text).expect("spec/enums.json is valid JSON");
        let members = enums
            .as_array()
            .and_then(|all| all.iter().find(|e| e["name"] == "DCM2_node_status"))
            .and_then(|record| record["members"].as_array())
            .expect("spec/enums.json has the members of DCM2_node_status");
        assert_eq!(members.len(), NodeStatus::ALL.len());
        for member in members {
            let value = member["value"]
                .as_i64()
                .and_then(|v| i32::try_from(v).ok())
                .expect("a 32-bit value");
            let status = NodeStatus::from_value(value).expect("each spec value is a status");
            assert_eq!(status.value(), value);
            assert_eq!(Some(status.text(false)), member["name"].as_str());
        }
    }

    #[test]
    fn only_between_fixed_has_a_short_text() {
        for status in NodeStatus::ALL {
            let changes = status.text(true) != status.text(false);
            assert_eq!(changes, status == NodeStatus::BetweenFixed, "{status}");
        }
        assert_eq!(NodeStatus::from_value(17), None);
        assert_eq!(NodeStatus::from_value(-1), None);
    }

    #[test]
    fn worse_is_the_minimum() {
        use TStatus::{Exact, Failed, Resolution};
        for (a, b, expected) in [
            (Exact, Resolution, Resolution),
            (Failed, Exact, Failed),
            (Resolution, Resolution, Resolution),
        ] {
            assert_eq!(a.worse(b), expected);
            assert_eq!(b.worse(a), expected);
        }
    }

    #[test]
    fn worse_non_failure_follows_the_original() {
        use TStatus::{Exact, Failed, Resolution};
        // (first, second, result) for all nine pairs, from the code of 0xb2d910.
        let table = [
            (Failed, Failed, Exact),
            (Failed, Resolution, Resolution),
            (Failed, Exact, Exact),
            (Resolution, Failed, Resolution),
            (Resolution, Resolution, Resolution),
            (Resolution, Exact, Resolution),
            (Exact, Failed, Exact),
            (Exact, Resolution, Resolution),
            (Exact, Exact, Exact),
        ];
        for (a, b, expected) in table {
            assert_eq!(a.worse_non_failure(b), expected, "{a:?} {b:?}");
        }
    }
}
