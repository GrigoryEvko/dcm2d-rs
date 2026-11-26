//! The slots of the g node vtable that the pattern node classes override, and the overrides of the resolve: slot 165
//! (`resolvable`), slot 178 (`mark_resolved`), `check_supports`, and slot 68 (`set_output_status`) of a linear
//! pattern node.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::view::ApplyState;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};
use crate::system::pattern_star::PATTERN_STAR_D;

/// The status 2 of `DCM2_s_node::status`: the resolve overrides give 0 for it.
const STATUS_2: i32 = 2;
/// The bit 0 of the d node flag word +296 (an identity).
const D_IDENTITY: u32 = 1;
/// The apply-transforms state of `mark_resolved` (0x7a3a80) for slot 182.
const S_INDEX_STATE: ApplyState = ApplyState(11);
/// `DCM2_g_node::an_angular_geometry(false)` (0x5913e0): bit t of 0x3D007A for the geometry type t.
const ANGULAR_TYPES: u32 = 0x3D_007A;

/// A slot of the g node vtable (`DCM2_g_node`, 0xe0cb18) that a pattern node class overrides.
///
/// The addresses come from the vtables of `DCM2_linear_pattern_node` (0xdfe3f8) and `DCM2_circular_pattern_node`
/// (0xdfefc0) of the loaded library, measured with `gdb`. The address 0 tells that the class keeps the function of
/// `DCM2_g_node`. The slots 367 thru 374 are the new slots of `DCM2_pattern_node`: only the pattern code calls them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct PatternNodeSlot {
    /// The slot
    pub slot: u16,
    /// The name of the function
    pub name: &'static str,
    /// The function of `DCM2_linear_pattern_node`, or 0
    pub linear: u32,
    /// The function of `DCM2_circular_pattern_node`, or 0
    pub circular: u32,
    /// `true` if the port dispatches the slot of a pattern node to its own function. Else a base function of the port
    /// stops at the slot with [`System::stop_at_pattern_node_slot`], or the port has no function for the slot.
    pub ported: bool,
}

/// Make one row of [`PATTERN_NODE_G_SLOTS`].
const fn row(slot: u16, name: &'static str, linear: u32, circular: u32, ported: bool) -> PatternNodeSlot {
    PatternNodeSlot {
        slot,
        name,
        linear,
        circular,
        ported,
    }
}

/// The overrides of the two pattern node classes, by slot.
///
/// The port functions of the ported rows: `erase_g` (21), `update_pattern_cache` (45),
/// [`System::linear_pattern_set_output_status`] (68), the field `GNode::pattern` (135, 137, 138, and 369),
/// `pattern_associated` (163), [`System::pattern_resolvable`] (165 and 370),
/// [`System::pattern_mark_resolved`] (178), `pattern_node_compute` (185), `apply_pattern_internal` (188),
/// `initialise_pattern_node` (194), `update_pattern_internal_geometry` (204), and `jiggle_pattern_node` (244).
///
/// The rows 197, 371, and 373 are ported only for the linear class: `initialise_after_constraints` runs them for a
/// linear pattern node, and it does not run them for a circular pattern node (the known difference of
/// `p4_circular_pattern`).
///
/// The rows that are not ported: the base `activate_g_node` stops at slot 195, and `erase_g` stops at slot 44. The
/// port has no base function for the other rows (the export slots 357 thru 363, `get_g`, `pin_hub`, `replace_ref`,
/// and the centre slots 142 and 143).
pub const PATTERN_NODE_G_SLOTS: &[PatternNodeSlot] = &[
    row(21, "DCM2_pattern_node::erase", 0x79_db80, 0x79_db80, true),
    row(44, "DCM2_pattern_node::on_erase", 0x79_f630, 0x79_f630, false),
    row(45, "update_cache", 0x79_dc60, 0x79_f130, true),
    row(68, "DCM2_linear_pattern_node::set_output_status", 0x79_d9f0, 0, true),
    row(135, "DCM2_pattern_node::pattern_node", 0x7a_5510, 0x7a_5510, true),
    row(137, "DCM2_linear_pattern_node::linear_pattern_node", 0x79_daa0, 0, true),
    row(
        138,
        "DCM2_circular_pattern_node::circular_pattern_node",
        0,
        0x79_daa0,
        true,
    ),
    row(142, "DCM2_circular_pattern_node::cpatt_centre", 0, 0x7a_5550, false),
    row(143, "DCM2_circular_pattern_node::set_cpatt_centre", 0, 0x7a_5560, false),
    row(156, "DCM2_pattern_node::get_g", 0x28_83e0, 0x28_83e0, false),
    row(163, "DCM2_pattern_node::associated", 0x6a_9120, 0x6a_9120, true),
    row(165, "resolvable", 0x79_eb20, 0x79_e780, true),
    row(178, "DCM2_pattern_node::mark_resolved", 0x7a_3a80, 0x7a_3a80, true),
    row(185, "DCM2_pattern_node::compute", 0x79_def0, 0x79_def0, true),
    row(188, "DCM2_pattern_node::apply_internal", 0x79_f6e0, 0x79_f6e0, true),
    row(194, "initialise", 0x79_f7b0, 0x79_f910, true),
    row(195, "activate", 0x79_e400, 0x79_e4e0, false),
    row(
        197,
        "DCM2_pattern_node::initialise_after_constraints",
        0x79_d970,
        0x79_d970,
        false,
    ),
    row(
        204,
        "DCM2_pattern_node::update_internal_geometry",
        0x79_d9a0,
        0x79_d9a0,
        true,
    ),
    row(244, "DCM2_pattern_node::jiggle", 0x79_f570, 0x79_f570, true),
    row(
        259,
        "DCM2_pattern_node::initialise_variable",
        0x79_d990,
        0x79_d990,
        false,
    ),
    row(264, "DCM2_pin_hub::pin_hub", 0x7a_54f0, 0x7a_54f0, false),
    row(317, "DCM2_pattern_node::replace_ref", 0x79_da50, 0x79_da50, false),
    row(357, "export_dependencies", 0x59_5080, 0x59_5290, false),
    row(358, "export_class", 0x59_5200, 0x59_5310, false),
    row(
        361,
        "DCM2_linear_pattern_node::requires_export_pass_two",
        0x59_7150,
        0,
        false,
    ),
    row(
        362,
        "DCM2_linear_pattern_node::export_class_pass_two",
        0x59_71c0,
        0,
        false,
    ),
    row(363, "export_name", 0x7a_5540, 0x7a_5570, false),
    row(367, "equal_multipliers", 0x37_ea60, 0x79_dab0, false),
    row(368, "relative_multiplier", 0x7a_5530, 0x79_db20, false),
    row(369, "DCM2_pattern_node::pattern_reference", 0x34_bf30, 0x34_bf30, true),
    row(370, "DCM2_pattern_node::value_dimensioned", 0x79_da70, 0x79_da70, true),
    row(371, "check_for_bad_user_value", 0x7a_5520, 0x79_e5e0, false),
    row(372, "equal_values", 0x79_da30, 0x79_e0b0, false),
    row(373, "initialise_value", 0x7a_32b0, 0x7a_3fe0, false),
    row(374, "replace_by", 0x7a_5330, 0x7a_53f0, false),
];

/// The two counts of `resolvable` (0x79e780) of a circular pattern node: edx and r14d of the disassembly.
#[derive(Clone, Copy, Debug)]
struct CircularCounts {
    /// edx: the angle components
    angles: i32,
    /// r14d: the centre rows
    centres: i32,
}

impl<F: Application> System<F> {
    /// The stop of a base function of the port at a slot that the class of the pattern node `g` overrides and that
    /// the port does not dispatch ([`PATTERN_NODE_G_SLOTS`]). Each other node returns. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a pattern node and its class overrides `slot` with a function that has no port: task B.4.
    pub fn stop_at_pattern_node_slot(&self, g: Id<GNode>, slot: u16) {
        if self.g_nodes[g].pattern.is_none() {
            return;
        }
        let linear = self.geometry(g).kind == GeometryKind::LINEAR_PATTERN;
        let Some(row) = PATTERN_NODE_G_SLOTS.iter().find(|r| r.slot == slot) else {
            return;
        };
        let address = if linear { row.linear } else { row.circular };
        if address != 0 && !row.ported {
            let class = if linear { "linear" } else { "circular" };
            panic!(
                "{} ({address:#x}, slot {slot} of a {class} pattern node) comes with task B.4",
                row.name
            );
        }
    }

    /// The number of active radius bonds of the pattern node `g` (+176): `DCM2_pattern_node::value_dimensioned`
    /// (slot 370, 0x79da70) gives it, or 0 with no radius bond list. O(1).
    fn pattern_value_dimensioned(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        node.radius_bonds.map_or(0, |_| node.radius_bond_counts.0[0])
    }

    /// The d node of each active bond of `g`, from the head of the list +168. O(n) in the bonds.
    fn active_d_nodes(&self, g: Id<GNode>) -> Vec<Id<DNode>> {
        self.active_bonds(g).into_iter().map(|h| self.bonds[h].d_node).collect()
    }

    /// Slot 303 (`active_angle_component`, 0x9cb510) and slot 304 (`active_centre_component`, 0x9cb590) of a star d
    /// node of a pattern star: the components of the rigid star. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a pattern star.
    fn pattern_d_components(&self, d: Id<DNode>) -> (bool, bool) {
        let star = self
            .pattern_star_of_d(d)
            .unwrap_or_else(|| panic!("the components (0x9cb510) of the d node {d:?}, which has no pattern star"));
        let rigid = self.g_nodes[star].rigid_star.expect("a pattern star is a rigid star");
        (rigid.active_angle(), rigid.active_centre())
    }

    /// Slot 204 (`angle(false)`) of a d node of a pattern node. O(1).
    ///
    /// - A star d node of a pattern star: `DCM2_rigid_star_d_node::angle` (0x9cb970). The result is `true` if
    ///   `an_angular_geometry(false)` (0x5913e0) of the g node of its first bond is true, and the component of the
    ///   star (+552) is 2 (the angle only).
    /// - A plain d node: `DCM2_d_node::angle(false)` (0x3fe120).
    ///
    /// # Panics
    ///
    /// For a star d node of another star: its slot 204 is not read for a pattern node (task B.4).
    fn pattern_bond_angle(&self, d: Id<DNode>) -> bool {
        if let Some(star) = self.pattern_star_of_d(d) {
            let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
            let kind = u32::try_from(self.geometry(g).kind.0).unwrap_or(u32::MAX);
            let angular = kind <= 21 && ANGULAR_TYPES & (1 << kind) != 0;
            let component = self.g_nodes[star].rigid_star.map_or(0, |r| r.component);
            return angular && component == 2;
        }
        assert!(
            self.star_of_d(d).is_none(),
            "slot 204 of a star d node of another star on a pattern node comes with task B.4"
        );
        self.d_angle(d)
    }

    /// The geometry type of `star_orig_gact` (slot 282) of a star d node of a pattern star, after `offset_base`
    /// (slot 13 of the node data). A node of the port has no offset, thus the base is the node. O(1).
    fn pattern_d_gact_kind(&self, d: Id<DNode>) -> i32 {
        let star = self
            .pattern_star_of_d(d)
            .unwrap_or_else(|| panic!("star_orig_gact (slot 282) of the d node {d:?}, which has no pattern star"));
        self.geometry(self.gact_node(star)).kind.0
    }

    /// Slot 165 of a pattern node: `DCM2_linear_pattern_node::resolvable` (0x79eb20) or
    /// `DCM2_circular_pattern_node::resolvable` (0x79e780). The result is 4 or 0. The two functions do not read the
    /// arguments `stack`, `want`, and `stack2`, and they fill no stack. With the result 4, they write the node into
    /// `alt`. O(n) in the bonds.
    #[must_use]
    pub fn pattern_resolvable(&self, g: Id<GNode>) -> i32 {
        if self.g_status(g) == STATUS_2 {
            return 0;
        }
        if self.geometry(g).kind == GeometryKind::LINEAR_PATTERN {
            self.linear_pattern_resolvable(g)
        } else {
            self.circular_pattern_resolvable(g)
        }
    }

    /// `DCM2_linear_pattern_node::resolvable` (0x79eb20) after the status test. O(n) in the bonds.
    ///
    /// 1. A step (slot 370 gives v > 0): 0 if v > 1 or if more than one bond is active. One active star d node of a
    ///    pattern star with its centre component (slot 304) gives 0. Else 4.
    /// 2. With no step: 0 for more than two active bonds, 4 for none. Each active bond counts: an angle (slot 204)
    ///    counts one angle. A star d node counts one angle if its angle component (slot 303) is active, else one
    ///    free angle, and its rows (slot 64) less that angle. A d node with bit 0 of +296 counts one row and one
    ///    angle. Two angles, or more than two angles and rows, give 0.
    /// 3. Then two free angles and two ends parallel to the reference give 0. Else more than one free angle gives
    ///    4, an end parallel to the reference gives 0, and the result is 4.
    ///
    /// # Panics
    ///
    /// For a star end that is a line: `DCM2_g_node::parallel` (0x48d...) of the ends is not read (task B.4).
    fn linear_pattern_resolvable(&self, g: Id<GNode>) -> i32 {
        let ds = self.active_d_nodes(g);
        let dimensioned = self.pattern_value_dimensioned(g);
        if dimensioned > 0 {
            if dimensioned > 1 || ds.len() > 1 {
                return 0;
            }
            if let [d] = ds[..] {
                if self.d_nodes[d].kind == PATTERN_STAR_D && self.pattern_d_components(d).1 {
                    return 0;
                }
            }
            return 4;
        }
        if ds.len() > 2 {
            return 0;
        }
        let (mut angles, mut rows, mut free) = (0_i32, 0_i32, 0_i32);
        for d in ds {
            if self.pattern_bond_angle(d) {
                angles += 1;
            } else if self.d_nodes[d].kind == PATTERN_STAR_D {
                let (angle, _) = self.pattern_d_components(d);
                if angle {
                    angles += 1;
                } else {
                    free += 1;
                }
                rows += self.d_rows(d) - i32::from(angle);
                let star = self
                    .pattern_star_of_d(d)
                    .expect("a type 42 d node has its pattern star");
                assert!(
                    self.geometry(self.gact_node(star)).kind != GeometryKind::LINE,
                    "the parallel test of a line end in resolvable (0x79eb20) comes with task B.4"
                );
            } else if self.d_nodes[d].flags & D_IDENTITY != 0 {
                rows += 1;
                angles += 1;
            } else {
                if angles + rows > 2 {
                    return 0;
                }
                continue;
            }
            if angles == 2 || angles + rows > 2 {
                return 0;
            }
        }
        // No end is a line, thus the count of the ends parallel to the reference is 0, and step 3 gives 4 for each
        // count of free angles.
        let _ = free;
        4
    }

    /// `DCM2_circular_pattern_node::resolvable` (0x79e780) after the status test, read in the disassembly. O(n) in
    /// the bonds.
    ///
    /// With a radius bond list, a count c > 1 gives 0, and u = 1 if c ≤ 0, else u = 0. With no list, u = 1. More than
    /// two active bonds give 0, and none gives 4. Then each active bond adds to two counts, the angles and the centre
    /// rows: refer to [`Self::circular_first_bond`] and [`Self::circular_second_bond`]. One active bond gives 4.
    fn circular_pattern_resolvable(&self, g: Id<GNode>) -> i32 {
        let unit = match self.g_nodes[g].radius_bonds {
            None => 1,
            Some(_) => {
                let count = self.g_nodes[g].radius_bond_counts.0[0];
                if count > 1 {
                    return 0;
                }
                i32::from(count <= 0)
            }
        };
        let ds = self.active_d_nodes(g);
        if ds.len() > 2 {
            return 0;
        }
        let Some(&first) = ds.first() else {
            return 4;
        };
        let Some(counts) = self.circular_first_bond(first, unit) else {
            return 0;
        };
        match ds.get(1) {
            None => 4,
            Some(&second) => self.circular_second_bond(second, unit, counts),
        }
    }

    /// The first active bond of [`Self::circular_pattern_resolvable`] (0x79e801 thru 0x79e836). `None` is the result
    /// 0. O(1).
    ///
    /// - A CONCENTRIC: no angle and two centre rows.
    /// - A star d node of a pattern star, by the type of its first end: a point, a circle, or the type 12 gives no
    ///   angle and two centre rows. A line (1) or the types 3 to 6 give the centre component (slot 304) as one row
    ///   (a line) or two rows. With the angle component (slot 303), u must be 1 (else the result is 0), and the
    ///   angles are 1. Each other type gives no angle and no row.
    /// - Another d node with bit 0 of +296: u angles and two centre rows. Without the bit, the result is 0.
    fn circular_first_bond(&self, d: Id<DNode>, unit: i32) -> Option<CircularCounts> {
        let kind = self.d_nodes[d].kind;
        if kind == ConstraintKind::CONCENTRIC {
            return Some(CircularCounts { angles: 0, centres: 2 });
        }
        if kind != PATTERN_STAR_D {
            return (self.d_nodes[d].flags & D_IDENTITY != 0).then_some(CircularCounts {
                angles: unit,
                centres: 2,
            });
        }
        let per_row = match self.pattern_d_gact_kind(d) {
            0 | 2 | 12 => return Some(CircularCounts { angles: 0, centres: 2 }),
            1 => 1,
            3..=6 => 2,
            _ => return Some(CircularCounts { angles: 0, centres: 0 }),
        };
        let (angle, centre) = self.pattern_d_components(d);
        let centres = per_row * i32::from(centre);
        if !angle {
            return Some(CircularCounts { angles: 0, centres });
        }
        (unit > 0).then_some(CircularCounts { angles: 1, centres })
    }

    /// The second active bond of [`Self::circular_pattern_resolvable`] (0x79e836 thru 0x79e875). The result is 4 or
    /// 0. O(1).
    ///
    /// - A CONCENTRIC, or a star d node of a point, a circle, or the type 12: 4 if the centre rows become 2 with two
    ///   more rows, else 0.
    /// - A star d node of a line (one row) or of the types 3 to 6 (two rows): the angle component adds one angle.
    ///   With no centre component, the result is 4 with no angle, else the angle test. With the centre component,
    ///   the rows add, then the test.
    /// - A star d node of another type gives 4.
    /// - Another d node: two rows and u angles. Without bit 0 of +296, the result is 0. Else the test.
    ///
    /// The test: more than two centre rows give 0. Then u less than the angles gives 0. Else 4.
    fn circular_second_bond(&self, d: Id<DNode>, unit: i32, counts: CircularCounts) -> i32 {
        let CircularCounts {
            mut angles,
            mut centres,
        } = counts;
        let kind = self.d_nodes[d].kind;
        let point_like = kind == ConstraintKind::CONCENTRIC
            || (kind == PATTERN_STAR_D && matches!(self.pattern_d_gact_kind(d), 0 | 2 | 12));
        if point_like {
            return if centres + 2 == 2 { 4 } else { 0 };
        }
        if kind == PATTERN_STAR_D {
            let per_row = match self.pattern_d_gact_kind(d) {
                1 => 1,
                3..=6 => 2,
                _ => return 4,
            };
            let (angle, centre) = self.pattern_d_components(d);
            if angle {
                angles += 1;
            }
            if !centre {
                if !angle {
                    return 4;
                }
                return if unit < angles { 0 } else { 4 };
            }
            centres += per_row;
        } else {
            centres += 2;
            angles += unit;
            if self.d_nodes[d].flags & D_IDENTITY == 0 {
                return 0;
            }
        }
        if centres > 2 || unit < angles { 0 } else { 4 }
    }

    /// `DCM2_pattern_node::check_supports()` (0x7a3500). O(n) in the bonds.
    ///
    /// A linear pattern node gives `true`. For a circular pattern node:
    ///
    /// - One active bond with a step (slot 370): if the d node is a star d node of a pattern star with two points
    ///   A and B (`gact_node` and `goth_node`), the result is `L <= |A − B|`, with L the linear resolution
    ///   (`ucomisd` with `setbe`, thus a NaN gives `true`). Else `true`.
    /// - Two active bonds that are star d nodes with four line ends: `DCM2_pattern_constraint_bisector` and
    ///   `DCM2_geometries_parallel`. Else `true`.
    /// - Each other count gives `true`.
    ///
    /// The points are slot 50 of the geometries (`point_value(true)`).
    ///
    /// # Panics
    ///
    /// For two star d nodes with four line ends: the bisector test is not read (task B.4).
    #[must_use]
    pub fn check_pattern_supports(&self, g: Id<GNode>) -> bool {
        if self.geometry(g).kind != GeometryKind::CIRCULAR_PATTERN {
            return true;
        }
        let ds = self.active_d_nodes(g);
        match ds[..] {
            [d] => {
                if self.pattern_value_dimensioned(g) <= 0 || self.d_nodes[d].kind != PATTERN_STAR_D {
                    return true;
                }
                let star = self
                    .pattern_star_of_d(d)
                    .expect("a type 42 d node has its pattern star");
                let (a, b) = (self.gact_node(star), self.goth_node(star));
                if self.geometry(a).kind != GeometryKind::POINT || self.geometry(b).kind != GeometryKind::POINT {
                    return true;
                }
                let view = self.bond_globals().view;
                let length = (self.bond_geometry(a).value(&view) - self.bond_geometry(b).value(&view)).length();
                crate::branch::jbe(self.globals.resolutions.linear, length)
            }
            [d1, d2] => {
                let (Some(s1), Some(s2)) = (self.star_of_d(d1), self.star_of_d(d2)) else {
                    return true;
                };
                let ends = [
                    self.gact_node(s1),
                    self.gact_node(s2),
                    self.goth_node(s1),
                    self.goth_node(s2),
                ];
                assert!(
                    !ends.iter().all(|&e| self.geometry(e).kind == GeometryKind::LINE),
                    "the bisector test of check_supports (0x7a3500) of two pattern stars of lines comes with task B.4"
                );
                true
            }
            _ => true,
        }
    }

    /// `DCM2_pattern_node::mark_resolved(alt, want, prune)` (slot 178, 0x7a3a80). The result is 1 or 0. O(n) in the
    /// bonds.
    ///
    /// 1. The status 2 gives 0. Slot 165 ([`Self::pattern_resolvable`]) must give 4, and
    ///    [`Self::check_pattern_supports`] must give `true`. Else the result is 0.
    /// 2. In the apply-transforms state 11, slot 182 (`calculate_s_index`) gives the s index data. The case 0 gives
    ///    0.
    /// 3. Else `set_s_index` writes the data and the mask 0x20000000 of +488, the resolvable type (+288) becomes 4,
    ///    and the result is 1.
    ///
    /// The function does not write the flags of +488 that the base function clears, and it writes +288 only in
    /// step 3.
    pub fn pattern_mark_resolved(&mut self, g: Id<GNode>) -> i32 {
        if self.g_status(g) == STATUS_2 || self.pattern_resolvable(g) != 4 || !self.check_pattern_supports(g) {
            return 0;
        }
        let saved = self.globals.apply_state;
        self.globals.apply_state = S_INDEX_STATE;
        let s = self.calculate_s_index(g);
        let level = if s.case.0 == 0 {
            0
        } else {
            let node = &mut self.g_nodes[g];
            (node.s_index, node.s_index_case) = (s.value, s.case);
            node.flags |= crate::system::resolve::S_INDEX_SET;
            node.resolvable_type = 4;
            1
        };
        self.globals.apply_state = saved;
        level
    }

    /// `DCM2_linear_pattern_node::set_output_status(s)` (slot 68, 0x79d9f0): slot 68 of the object +544 if it is not
    /// null, then slot 34 of the node data (`DCM2_g_node_data::set_output_status`, 0x5de500). O(1).
    ///
    /// # Panics
    ///
    /// If the object +544 is not null: no function of the port writes it (task B.4).
    pub fn linear_pattern_set_output_status(&mut self, g: Id<GNode>, s: i32) {
        let object = self.g_nodes[g].pattern.as_ref().map_or(0, |data| data.word_544);
        assert!(
            object == 0,
            "slot 68 of the object +544 of a linear pattern node (0x79d9f0) comes with task B.4"
        );
        self.node_data_set_output_status(g, s);
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::PATTERN_NODE_G_SLOTS;
    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the reference 1 (a line if `linear`, else a point at the origin), the points 2 at (2, 0) and 3
    /// at (0.25, 1.75), the pattern node 10, and the PATTERNED d node 20 with the multiplier 2 and its star.
    fn star(linear: bool) -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let reference = if linear {
            Shape::Line([0.0, 0.0], [1.0, 0.0])
        } else {
            Shape::Point([0.0, 0.0])
        };
        s.app.shapes.insert(1, reference);
        s.app.shapes.insert(2, Shape::Point([2.0, 0.0]));
        s.app.shapes.insert(3, Shape::Point([0.25, 1.75]));
        s.app.dimensions.insert(20, (DType::Patterned, 0.0));
        s.app.multipliers.insert(20, 2);
        let mut g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let pattern = s.add_pattern(AppPtr::from_addr(10), g[0]).expect("a pattern");
        g.push(pattern);
        let d = s
            .add_d3(AppPtr::from_addr(20), g[1], g[2], pattern)
            .expect("the d node");
        let main = s.main;
        s.initialise_g_node(main, pattern);
        s.prepare_patterned_for_resolve(d, true);
        (s, g, d)
    }

    #[test]
    fn the_table_goes_by_slot_and_each_row_has_a_function() {
        assert!(PATTERN_NODE_G_SLOTS.windows(2).all(|w| w[0].slot < w[1].slot));
        assert!(PATTERN_NODE_G_SLOTS.iter().all(|r| r.linear != 0 || r.circular != 0));
        let ported: Vec<u16> = PATTERN_NODE_G_SLOTS
            .iter()
            .filter(|r| r.ported)
            .map(|r| r.slot)
            .collect();
        assert!([68, 165, 178].iter().all(|slot| ported.contains(slot)));
    }

    #[test]
    #[should_panic(expected = "activate (0x79e4e0, slot 195 of a circular pattern node)")]
    fn the_guard_stops_at_a_slot_with_no_port() {
        let (s, g, _) = star(false);
        s.stop_at_pattern_node_slot(g[0], 195);
        s.stop_at_pattern_node_slot(g[3], 68);
        s.stop_at_pattern_node_slot(g[3], 165);
        s.stop_at_pattern_node_slot(g[3], 195);
    }

    #[test]
    fn a_pattern_node_with_two_active_supports_or_none_is_resolvable_by_its_rules() {
        for linear in [true, false] {
            let (mut s, g, _) = star(linear);
            let p = g[3];
            let ds = s.active_d_nodes(p);
            assert_eq!(ds.len(), 2, "the internal constraint and the star d node");
            // Linear: the PARALLEL is an angle and the star d node has its angle component: two angles.
            // Circular: the CONCENTRIC and a star d node of a point give four centre rows.
            assert_eq!(s.pattern_resolvable(p), 0);
            for h in s.active_bonds(p) {
                s.passify_bond(h);
            }
            assert_eq!(s.pattern_resolvable(p), 4, "no active bond");
        }
    }

    #[test]
    fn one_star_bond_with_a_step_gives_four_only_without_the_centre_component() {
        let (mut s, g, _) = star(false);
        s.app.dimensions.insert(21, (DType::PatternValue, 0.5));
        s.add_r(AppPtr::from_addr(21), g[3]).expect("the step");
        let p = g[3];
        let concentric = s
            .active_bonds(p)
            .into_iter()
            .find(|&h| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::CONCENTRIC)
            .expect("the bond of the internal CONCENTRIC");
        s.passify_bond(concentric);
        s.g_nodes[p].radius_bond_counts.0[0] = 1;
        assert_eq!(s.pattern_resolvable(p), 4, "a circular node reads no centre component");
        assert!(s.check_pattern_supports(p), "the points are apart");
        assert_eq!(s.pattern_mark_resolved(p), 1);
        assert_eq!(s.g_nodes[p].resolvable_type, 4);
    }

    #[test]
    fn the_linear_output_status_is_the_status_of_the_node_data() {
        let (mut s, g, _) = star(true);
        s.g_nodes[g[3]].status = 0;
        s.linear_pattern_set_output_status(g[3], 11);
        let mut t = star(true).0;
        t.g_nodes[g[3]].status = 0;
        t.node_data_set_output_status(g[3], 11);
        assert_eq!(s.g_nodes[g[3]].status, t.g_nodes[g[3]].status);
    }
}
