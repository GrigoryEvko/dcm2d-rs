//! Slot 165 (`resolvable(alt, stack, want, stack2)`) of a scalable set with members (task C.1jd):
//! `DCM2_scalable_set_g_node::resolvable` (0x733250, the type 7) and `DCM2_ani_scalable_set_g_node::resolvable`
//! (0x276190, the types 8 and 9).
//!
//! The two functions walk the members of the set from the head of the member list, and the active bonds of each
//! member from the head of its bond list. Each d node counts one time (a `DCM2_flagged_nodes` or a
//! `DCM2_auto_reset_flag`). The walk counts the internal constraints of the set, the rows of the bonds to geometries
//! outside the set, and the angles, and it keeps at most two "parts": the members that the bonds can split off. Then
//! the counts and the freedoms of the set select the code: 4 for a set that the resolve can treat as one body, the
//! codes 16 thru 19 and 21 for the split cases, 23 for a numeric test with the estimate 0, or 0.
//!
//! A member on a spoke of a hub that is not resolved (`actively_constrained_by_hub_node`, 0x60adb0) gives 0. The port
//! has no `DCM2_interp_d_node` (slot 254, `an_interp_d_node`, gives `false`). The bit 0 of the v node
//! flag word +228 of a d node is set only by the inequalities and by a directed d node of an inequality
//! (`DCM2_directed_d_node::initialise`, 0x414ae0), which the port does not have. Thus the tests of that bit give
//! `false`.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::System;
use super::equal_distance::EqualLink;
use super::nodes::{DNode, FixedState, GNode};
use super::set_node::SetKind;
use d3u::geom::Vec2;

use crate::model::arena::Id;
use crate::model::view::ApplyState;

/// The option 10210 (`DCM_OP_SCALING_CENTRE_ENQUIRE`).
const SCALING_CENTRE_OPTION: i32 = 10210;
/// The scaling centre code 2 (+688): the application gave a geometry.
const CENTRE_GEOMETRY: i32 = 2;
/// The bit 1 of d node +296: a between-fixed d node.
const D_BETWEEN_FIXED: u32 = 2;
/// The bit 0 of d node +296.
const D_FLAG_1: u32 = 1;

/// Panic for a path of the two functions that has no port.
fn not_ported(what: &str, address: u32) -> ! {
    panic!("{what} in the resolvable test of a scalable set with members ({address:#x}) comes with task C.1jd")
}

/// The two parts of a set and their flags: `v104` and `v102` of 0x733250, `v129` and `v128` of 0x276190.
#[derive(Default)]
struct Parts {
    /// The parts (at most two are kept)
    nodes: [Option<Id<GNode>>; 2],
    /// The count of the parts, also the parts that are not kept
    count: i32,
    /// For each kept part: a member of the part has internal freedoms (`no_internal_freedoms` gives `false`)
    internal: [bool; 2],
}

impl Parts {
    /// The part `i`. O(1).
    ///
    /// # Panics
    ///
    /// If the part is not kept.
    fn get(&self, i: usize) -> Id<GNode> {
        self.nodes[i].expect("the walk of the counts reads only a kept part")
    }
}

impl<F: Application> System<F> {
    /// `DCM2_set_utils::globally_free(g)` (0x967390): `global_fixed_state` is 2. O(1).
    fn globally_free(&self, g: Id<GNode>) -> bool {
        self.global_fixed_state(g) == 2
    }

    /// `DCM2_set_utils::no_internal_freedoms(g)` (0x967350): the geometry type is 0 or 1 (a point or a line). O(1).
    fn no_internal_freedoms(&self, g: Id<GNode>) -> bool {
        (0..=1).contains(&self.geometry(g).kind.0)
    }

    /// `DCM2_set_utils::is_splittable_geometry(g, translation)` (0x967360): `true` for a line, else
    /// `splittable_geometry(translation)`. O(1).
    fn is_splittable_geometry(&self, g: Id<GNode>, translation: bool) -> bool {
        self.geometry(g).kind.0 == 1 || self.split_splittable_geometry(g, translation)
    }

    /// The type of the geometry of `g` (+208, then +24).
    fn geometry_type(&self, g: Id<GNode>) -> i32 {
        self.geometry(g).kind.0
    }

    /// The graph node of the bond `i` of `d` (`DCM2_h_node::graph_node`): the set of its g node, or the g node.
    fn d_graph(&self, d: Id<DNode>, i: usize) -> Id<GNode> {
        self.graph_node(self.bonds[self.d_nodes[d].bonds[i]].g_node)
    }

    /// `true` if the scaling centre test of the two functions holds: `centre_gnode` (+672, else +680) is not null,
    /// the option 10210 is on, and the scaling centre code (+688) is 2. O(1).
    ///
    /// # Panics
    ///
    /// For the code 2 with no geometry at +672: only `deduce_scaling_centre` (0x734a70, from
    /// `process_non_rigid_sets`) writes +680, and the port has no port of it.
    fn scaling_centre_set(&self, set: Id<GNode>, address: u32) -> bool {
        let data = self.app_set_data(set);
        if !self.globals.options.flag(SCALING_CENTRE_OPTION) || data.scaling_centre != CENTRE_GEOMETRY {
            return false;
        }
        if data.scaling_centre_geometry.is_null() {
            not_ported(
                "the deduced scaling centre (+680, deduce_scaling_centre 0x734a70)",
                address,
            );
        }
        true
    }

    /// Slot 204 (`angle(a1)`) of a d node: refer to [`Self::slot_204_angle`]. With `a1`, the base function
    /// (0x3fe120) also accepts the types 49 and 73.
    ///
    /// # Panics
    ///
    /// For a star d node with `a1`: the override of a rigid star (0x9cb970) with `a1` has no port.
    fn d_angle_a1(&self, d: Id<DNode>, a1: bool) -> bool {
        if !a1 {
            return self.slot_204_angle(d);
        }
        if self.star_of_d(d).is_some() {
            not_ported("angle(true) of a star d node", 0x73_3250);
        }
        matches!(self.d_nodes[d].kind.0, 1 | 4 | 5 | 63 | 49 | 73)
    }

    /// The part step of the member walk (`LABEL_155` and `LABEL_173` of 0x733250, `LABEL_182` of 0x276190): the
    /// member `m` joins the part that is splitting equivalent to it, or becomes a new part. O(1).
    fn add_scalable_part(&self, parts: &mut Parts, m: Id<GNode>) {
        let joined = (0..2)
            .find(|&i| usize::try_from(parts.count).is_ok_and(|n| i < n) && self.splitting_equivalent(m, parts.get(i)));
        if let Some(i) = joined {
            parts.internal[i] |= !self.no_internal_freedoms(m);
            if !self.globally_free(m) {
                parts.nodes[i] = Some(m);
            }
            return;
        }
        if let Ok(i @ 0..=1) = usize::try_from(parts.count) {
            parts.internal[i] |= !self.no_internal_freedoms(m);
            parts.nodes[i] = Some(m);
        }
        parts.count += 1;
    }

    /// `true` if the member `m` has no work in the member walk: it is globally free, and it has no active bond and no
    /// active radius bond. O(1).
    fn member_skipped(&self, m: Id<GNode>) -> bool {
        let node = &self.g_nodes[m];
        let radius = node.radius_bonds.is_some() && node.radius_bond_counts.0[0] != 0;
        self.globally_free(m) && node.bond_counts.0[0] == 0 && !radius
    }

    /// `DCM2_scalable_set_g_node::resolvable(alt, stack, want, stack2)` (0x733250) of the scalable set `set` with
    /// members. The result is the code. O(m · b) in the members and their bonds.
    ///
    /// 1. More than one active radius bond (+176) gives 0. Else the active radius bond count is the start of the
    ///    internal count I. C is the scaling centre test ([`Self::scaling_centre_set`]).
    /// 2. For each member m, from the head: unresolved offsets give 0, and a spoke of a hub that is not resolved on m
    ///    (`actively_constrained_by_hub_node`) gives 0. A member with no work goes to the next member. The flag S (the
    ///    member is a part) starts as "m is not globally free and the set is free".
    /// 3. Each active bond of m whose d node was not seen, has no bit 1 of +296, and is not on a curve length: the
    ///    types 66, 15, and 24 with m as the dependee give 0, and a set that is not free gives 0. The type 49 is an
    ///    angle. A d node within the set (slot 263), or with a hes node (slot 76) and the same graph nodes, adds 1 to
    ///    I for the types 0, 43, and 50, and for the type 25 with two fixed p nodes (the second gives 0). Each other
    ///    type within the set gives 0. Each other d node: an angle (slot 204 with `false`, or the type 73 of a member
    ///    that is not of the types 4 thru 6) counts as an angle. The types 12, 44, and 45 add 1 to I (the second gives
    ///    0), the type 25 and an internal equal derivative give 0. The rows (slot 64) add to R. A point member keeps
    ///    the d node with the bit 0 of +296 and the d node that is a minimum (slot 122). Then S becomes `true` if m
    ///    is splittable (`splittable_geometry(false)`, not for the types 4 thru 6), else m is the fixed shape F.
    /// 4. I gets the internal constraints of m (slot 200), and more than 1 gives 0. With S, m joins the parts.
    /// 5. A set that is not free gives 0 with a part. With angles and at most two parts, the angle walk
    ///    ([`Self::scalable_set_angle_walk`]) counts the angles again. Then the tail
    ///    ([`Self::scalable_set_code`]) selects the code.
    ///
    /// # Panics
    ///
    /// For the deduced scaling centre, and for `angle(true)` of a star d node.
    ///
    /// The renormalised d nodes: before the type 49, a d node of slot 251 (`unresolvable_renormalised_bond`) gives 0
    /// if the byte +528 of its marker is clear, else it adds 1 to the count N of the renormalised bonds. A d node of
    /// slot 252 (`always_resolvable_renormalised_bond`) gives 4. After the walk, N = 2 gives 21 for a free set with one
    /// angle, one part, and one row, and each other N that is not 0 gives 0.
    pub(crate) fn scalable_set_resolvable(&mut self, set: Id<GNode>) -> i32 {
        const ADDRESS: u32 = 0x73_3250;
        self.stop_at_marked_partition(set, "DCM2_scalable_set_g_node::resolvable", ADDRESS);
        let node = &self.g_nodes[set];
        let mut c = ScalableCounts::default();
        if node.radius_bonds.is_some() {
            c.internal = node.radius_bond_counts.0[0];
            if c.internal > 1 {
                return 0;
            }
        }
        let centre = self.scaling_centre_set(set, ADDRESS);
        let set_free = self.g_nodes[set].fixed == FixedState::FREE;
        let members = self.set_members(set);
        let mut seen = HashSet::new();
        for &m in &members {
            if self.unresolved_offsets(m) || self.actively_constrained_by_hub_node(m) {
                return 0;
            }
            if self.member_skipped(m) {
                continue;
            }
            let mut part = !self.globally_free(m) && set_free;
            let kind = self.geometry_type(m);
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if !seen.insert(d) || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.on_curve_length(d) {
                    continue;
                }
                let t = self.d_nodes[d].kind.0;
                let dependee = self.d_dependee(d) == Some(m);
                if (matches!(t, 66 | 15 | 24) && dependee) || !set_free {
                    return 0;
                }
                if self.unresolvable_renormalised_bond(d) {
                    // The byte +528 of the marker (+328) of the renormalised d node (slot 161).
                    if !self.renormalised_marker_angles(d) {
                        return 0;
                    }
                    c.renormalised += 1;
                    continue;
                }
                if self.always_resolvable_renormalised_bond(d) {
                    return 4;
                }
                if t == 49 {
                    c.angles += 1;
                    c.last_angle = Some(d);
                    continue;
                }
                let hes = self.an_internal_equal_dimension(d) && self.d_graph(d, 0) == self.d_graph(d, 1);
                if self.within_set(d) || hes {
                    match t {
                        0 | 43 | 50 => {}
                        25 => {
                            let [Some(p1), Some(p2)] = self.find_pnodes(d) else {
                                continue;
                            };
                            let fixed = |p| self.p_nodes.nodes[p].fixed == FixedState::FIXED;
                            if !fixed(p1) || !fixed(p2) {
                                return 0;
                            }
                        }
                        _ => return 0,
                    }
                    c.internal += 1;
                    if c.internal == 2 {
                        return 0;
                    }
                    continue;
                }
                if self.d_angle_a1(d, false) || (t == 73 && !(4..=6).contains(&kind)) {
                    c.angles += 1;
                    c.last_angle = Some(d);
                    continue;
                }
                if matches!(t, 12 | 44 | 45) {
                    c.internal += 1;
                    if c.internal == 2 {
                        return 0;
                    }
                } else if t == 25 {
                    return 0;
                }
                if self.an_internal_equal_derivative(d) {
                    return 0;
                }
                if kind == 0 {
                    if self.d_nodes[d].flags & D_FLAG_1 != 0 {
                        c.flagged = Some(d);
                    }
                    if self.is_a_minimum(d) {
                        c.minimum = Some(d);
                    }
                }
                c.rows += self.d_rows(d);
                if !(4..=6).contains(&kind) && self.split_splittable_geometry(m, false) {
                    part = true;
                } else {
                    c.fixed_shape = Some(m);
                }
            }
            c.internal += self.n_internal_constraints(m);
            if c.internal > 1 {
                return 0;
            }
            if part {
                self.add_scalable_part(&mut c.parts, m);
            }
        }
        if !set_free && c.parts.count != 0 {
            return 0;
        }
        // The renormalised bonds of slot 251 (v90): two of them give 21 for a free set with one angle, one part, and
        // one row. Each other count that is not 0 gives 0.
        if c.renormalised != 0 {
            let line_set = set_free && c.angles == 1 && c.parts.count == 1 && c.rows == 1 && c.renormalised == 2;
            return if line_set { 21 } else { 0 };
        }
        let mut split = c.parts.count;
        if c.angles > 0 && c.parts.count <= 2 {
            split = self.scalable_set_angle_walk(&members, &mut c);
        }
        self.scalable_set_code(set, &c, split, centre)
    }

    /// The angle walk of 0x733250 (`LABEL_25`): the angles of all the members again, with no flag on the d nodes.
    /// The result is the new part count v19. O(m · b).
    ///
    /// The counts of the angles A and of the split angles N start at 0. Each active bond with no bit 1 of +296 whose
    /// d node is an angle (slot 204 with `true`) adds 1 to N if its member is globally free and splitting equivalent
    /// to a part. A globally free line member with one part becomes the second part and adds 1 to N. Each other
    /// angle adds 1 to A.
    fn scalable_set_angle_walk(&self, members: &[Id<GNode>], c: &mut ScalableCounts) -> i32 {
        let mut split = c.parts.count;
        c.angles = 0;
        c.renormalised = 0;
        for &m in members {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
                    continue;
                }
                if self.d_nodes[d].kind.0 != 49 && !self.d_angle_a1(d, true) {
                    continue;
                }
                let free = self.globally_free(m);
                if split > 0 && free {
                    let first = self.splitting_equivalent(m, c.parts.get(0));
                    if first || (split == 2 && self.splitting_equivalent(m, c.parts.get(1))) {
                        c.renormalised += 1;
                        continue;
                    }
                }
                if self.geometry_type(m) == 1 && split == 1 && free {
                    c.parts.nodes[1] = Some(m);
                    c.renormalised += 1;
                    split = 2;
                } else {
                    c.angles += 1;
                }
            }
        }
        split
    }

    /// The tail of 0x733250 after the walks (`LABEL_144` and the labels after it). O(m) for the freedoms.
    ///
    /// The free freedoms (T, Q, K) are the translations, the rotations, and the scales of
    /// `DCM2_non_rigid_set::fixed_freedoms(&free, &fixed, true)` ([`Self::non_rigid_set_freedoms`]). The caller
    /// returns before this function for a count of renormalised bonds (slot 251) that is not 0.
    ///
    /// - With a fixed shape: I more than T, or R + A more than Q + K, gives 0. Then the general test.
    /// - An angle with the bit 0 of +228 gives 0 (no such d node in the port).
    /// - One part: with R more than 1 or I more than 0, a part with internal freedoms goes to the general test.
    ///   With angles, 17 if the part `is_splittable_geometry(true)`, else the general test. With no angle, 16 if the
    ///   part is splittable, else the last test.
    /// - Two parts, with I = 0 and no internal freedoms: two parts that are not globally free give 0 with R or A, else
    ///   the last test. With angles, 19 if `splittable_with(true, true)`, the last angle is of the types 4 or 5, and
    ///   the parts are coincident (`all_coincident_to`), else the general test. With no angle, 18 if
    ///   `splittable_with(false, true)` and not C. Else 17 for one real part that `is_splittable_geometry(true)` with
    ///   no C, else the last test.
    /// - Each other count: the general test.
    ///
    /// The general test (`LABEL_188`) gives 4 for no I, one angle, three rows, a point d node with the bit 0 of +296,
    /// and a minimum d node between two points. Else the last test (`LABEL_191`): 4 if I ≤ T, N + A ≤ Q,
    /// N + A + R ≤ Q + K, and (I ≤ 0 or N + A + R is not Q + K), else 0.
    fn scalable_set_code(&self, set: Id<GNode>, c: &ScalableCounts, split: i32, centre: bool) -> i32 {
        let (free, _, _) = self.non_rigid_set_freedoms(set, true);
        let last = |c: &ScalableCounts| {
            let n = c.renormalised + c.angles;
            let fits =
                c.internal <= free.translations && n <= free.rotations && n + c.rows <= free.rotations + free.scales;
            if fits && (c.internal <= 0 || n + c.rows != free.rotations + free.scales) {
                4
            } else {
                0
            }
        };
        let general = |c: &ScalableCounts| {
            let points = c.minimum.is_some_and(|d| {
                let [h1, h2] = self.d_nodes[d].bonds;
                self.geometry_type(self.bonds[h1].g_node) == 0 && self.geometry_type(self.bonds[h2].g_node) == 0
            });
            if c.internal == 0 && c.angles == 1 && c.rows == 3 && c.flagged.is_some() && points {
                4
            } else {
                last(c)
            }
        };
        if c.fixed_shape.is_some() {
            if c.internal > free.translations || c.rows + c.angles > free.rotations + free.scales {
                return 0;
            }
            return general(c);
        }
        if split == 1 {
            if (c.rows > 1 || c.internal > 0) && c.parts.internal[0] {
                return general(c);
            }
            if c.angles != 0 {
                return if self.is_splittable_geometry(c.parts.get(0), true) {
                    17
                } else {
                    general(c)
                };
            }
            return if self.split_splittable_geometry(c.parts.get(0), false) {
                16
            } else {
                last(c)
            };
        }
        if split != 2 || c.internal != 0 || c.parts.internal[0] || c.parts.internal[1] {
            return general(c);
        }
        let (a, b) = (c.parts.get(0), c.parts.get(1));
        if !self.globally_free(a) && !self.globally_free(b) {
            return if c.rows != 0 || c.angles != 0 { 0 } else { last(c) };
        }
        if c.angles != 0 {
            let angle = c.last_angle.expect("an angle count has a last angle");
            let coincident = self.split_splittable_with(a, b, true, true)
                && matches!(self.d_nodes[angle].kind.0, 4 | 5)
                && self.all_coincident_to(a, b);
            return if coincident { 19 } else { general(c) };
        }
        if !self.split_splittable_with(a, b, false, true) {
            if c.parts.count == 1 && self.is_splittable_geometry(a, true) && !centre {
                return 17;
            }
            return last(c);
        }
        if centre { last(c) } else { 18 }
    }

    /// `DCM2_ani_scalable_set_g_node::resolvable(alt, stack, want, stack2)` (0x276190) of the uni- or bi-scalable set
    /// `set` with members. The result is the code. O(m · b) in the members and their bonds.
    ///
    /// 1. A member on a spoke of a hub that is not resolved (`actively_constrained_by_hub_node`) gives 0. Then the
    ///    equal size walk ([`Self::ani_set_equal_sizes_inside`]): an equal size whose active hes nodes all have a d
    ///    node on the members gives 0.
    /// 2. For each member m, from the head: unresolved offsets give 0, and a member with no work goes to the next
    ///    member. S starts as "m is not globally free and the set is free".
    /// 3. Each active bond of m whose d node was not seen, has no bit 1 of +296, and is not on a curve length: the
    ///    types 15, 24, and 66 with m as the dependee give 0, and a set that is not free gives 0. A d node within the
    ///    set (slot 263) must be valid in the set (slot 264, [`Self::valid_within_scalable_set`]) and a scaling bond
    ///    (slot 368, [`Self::ani_scaling_bond`]), else 0: its rows add to I. An angle (slot 204) counts as an angle.
    ///    Each other d node: the types 12, 44, and 45 add 1 to I, and I more than the limit (slot 375: 1 for a
    ///    uni-scalable set, 2 for a bi-scalable set) gives 0. The type 25 and an internal equal derivative give 0. The
    ///    rows add to R. S becomes `true` if m is splittable (not for the types 4 thru 6), else m is the fixed shape F.
    /// 4. I more than the limit gives 0. With S, m joins the parts.
    /// 5. A set that is not free gives 0 with a part. With angles and at most two parts, the angle walk
    ///    ([`Self::ani_set_angle_walk`]). Then [`Self::ani_set_code`].
    ///
    /// # Panics
    ///
    /// For the deduced scaling centre, and for the panics of the equal size walk and of the numeric test of the code
    /// 23 (`scalable_set_numeric_test`).
    ///
    /// A d node of slot 251 (`unresolvable_renormalised_bond`) gives 0. A d node of slot 252
    /// (`always_resolvable_renormalised_bond`) ends the walk of the members, and the tail reads the counts.
    pub(crate) fn ani_scalable_set_resolvable(&mut self, set: Id<GNode>) -> i32 {
        const ADDRESS: u32 = 0x27_6190;
        self.stop_at_marked_partition(set, "DCM2_ani_scalable_set_g_node::resolvable", ADDRESS);
        let members = self.set_members(set);
        if members.iter().any(|&m| self.actively_constrained_by_hub_node(m)) {
            return 0;
        }
        let centre = self.scaling_centre_set(set, ADDRESS);
        if self.ani_set_equal_sizes_inside(&members) {
            return 0;
        }
        let set_free = self.g_nodes[set].fixed == FixedState::FREE;
        let limit = if self.app_set_data(set).kind == SetKind::BiScalable {
            2
        } else {
            1
        };
        let mut c = ScalableCounts::default();
        let mut seen = HashSet::new();
        'walk: for &m in &members {
            if self.unresolved_offsets(m) {
                return 0;
            }
            if self.member_skipped(m) {
                continue;
            }
            let mut part = !self.globally_free(m) && set_free;
            let kind = self.geometry_type(m);
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if !seen.insert(d) || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || self.on_curve_length(d) {
                    continue;
                }
                let t = self.d_nodes[d].kind.0;
                if (matches!(t, 15 | 24 | 66) && self.d_dependee(d) == Some(m)) || !set_free {
                    return 0;
                }
                if self.unresolvable_renormalised_bond(d) {
                    return 0;
                }
                // Slot 252 ends the walk of the members (`LABEL_63`): the tail reads the counts as they are.
                if self.always_resolvable_renormalised_bond(d) {
                    break 'walk;
                }
                if self.within_set(d) {
                    if !self.valid_within_scalable_set(d) || !self.ani_scaling_bond(set, d) {
                        return 0;
                    }
                    c.internal += self.d_rows(d);
                } else if self.d_angle_a1(d, false) {
                    c.angles += 1;
                } else {
                    if matches!(t, 12 | 44 | 45) {
                        c.internal += 1;
                        if c.internal > limit {
                            return 0;
                        }
                    }
                    if t == 25 || self.an_internal_equal_derivative(d) {
                        return 0;
                    }
                    c.rows += self.d_rows(d);
                    if !(4..=6).contains(&kind) && self.split_splittable_geometry(m, false) {
                        part = true;
                    } else {
                        c.fixed_shape = Some(m);
                    }
                }
            }
            if limit < c.internal {
                return 0;
            }
            if part {
                self.add_scalable_part(&mut c.parts, m);
            }
        }
        if !set_free && c.parts.count != 0 {
            return 0;
        }
        let mut split = c.parts.count;
        if c.angles != 0 && c.parts.count <= 2 {
            split = self.ani_set_angle_walk(&members, &mut c);
        }
        self.ani_set_code(set, &c, split, centre)
    }

    /// The equal size walk of 0x276190 (decompiled lines 196 to 320): `true` if an equal size has all its active hes
    /// nodes on the members. O(m · b) in the members and their bonds.
    ///
    /// Each bond of each member (the first active count bonds), one time for each d node, adds 1 to the counter
    /// (+48) of the equal size g node of slot 77 (`DCM2_d_node::equal_size`, 0x401e80). Then each counted g node,
    /// from the last one, with an equal size (slot 266) compares its counter with the count of the active hes nodes
    /// of `DCM2_equal_size_util` (0x486770, +1064) and clears the counter.
    ///
    /// # Panics
    ///
    /// For an equal parameter node (slot 266 of a `DCM2_equal_para` is not measured), and for the panics of
    /// [`Self::equal_size_util_counts`].
    fn ani_set_equal_sizes_inside(&self, members: &[Id<GNode>]) -> bool {
        let mut seen = HashSet::new();
        let mut sizes: Vec<(Id<GNode>, usize)> = Vec::new();
        for &m in members {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if !seen.insert(d) {
                    continue;
                }
                if matches!(self.d_nodes[d].equal, Some(EqualLink::Parameter { .. })) {
                    not_ported("the equal size walk of an equal parameter", 0x27_6190);
                }
                let Some(size) = self.equal_size_of_d(d) else { continue };
                match sizes.iter_mut().find(|(g, _)| *g == size) {
                    Some((_, n)) => *n += 1,
                    None => sizes.push((size, 1)),
                }
            }
        }
        let mut inside = false;
        for &(size, n) in sizes.iter().rev() {
            if self.g_nodes[size].equal_size.is_some() && self.equal_size_util_counts(size).active_hes == n {
                inside = true;
            }
        }
        inside
    }

    /// The angle walk of 0x276190 (decompiled lines 437 to 520): the angles (slot 204 with `false`) of all the
    /// members again, with no flag on the d nodes. The angles A become the angles that join no part, and the split
    /// count N gets the others. A globally free line with one part becomes the second part. The result is the new
    /// part count. O(m · b).
    fn ani_set_angle_walk(&self, members: &[Id<GNode>], c: &mut ScalableCounts) -> i32 {
        let mut split = c.parts.count;
        let mut other = 0;
        for &m in members {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 || !self.d_angle_a1(d, false) {
                    continue;
                }
                let free = self.globally_free(m);
                if split > 0 && free {
                    if self.splitting_equivalent(m, c.parts.get(0)) {
                        c.renormalised += 1;
                        continue;
                    }
                    if split == 2 {
                        if self.splitting_equivalent(m, c.parts.get(1)) {
                            c.renormalised += 1;
                        } else {
                            other += 1;
                        }
                        continue;
                    }
                }
                if split == 1 && self.geometry_type(m) == 1 && free {
                    c.parts.nodes[1] = Some(m);
                    split = 2;
                    c.renormalised += 1;
                } else {
                    other += 1;
                }
            }
        }
        c.angles = other;
        split
    }

    /// The tail of 0x276190 (`LABEL_138`). O(m) for the freedoms.
    ///
    /// The fixed freedoms come from `analyse_fixed_dofs(true)`, with the sum X, and the free freedoms (T, Q, K) from
    /// `analyse_symmetries`. Let S = I + R + A (A the angles after the angle walk, N the split angles).
    ///
    /// 1. With a fixed shape: T less than I, or S more than T + Q + K, gives 0.
    /// 2. The freedoms of the set (+136) less than X + S give 0.
    /// 3. With no C, a set that is not bi-scalable, and no fixed shape: one part with (R ≤ 1 and I ≤ 0) or with no
    ///    internal freedoms gives 17 if A is not 0 and `is_splittable_geometry(true)`, or 16 if A is 0 and the part is
    ///    splittable. Two parts with I = 0 and no internal freedoms: two parts that are not globally free give 18 with
    ///    R = A = 0, else 0. With angles, `splittable_with(true, true)` runs and the result goes to step 4. Else 18 if
    ///    `splittable_with(false, true)`, and 17 for one real part that `is_splittable_geometry(true)`.
    /// 4. S = 0 gives 4. T less than I, or I + R + N + A more than T + Q + K, gives 0.
    /// 5. Else the numeric test of a `DCM2_scalable_set_subdiagram`: a named stop.
    fn ani_set_code(&mut self, set: Id<GNode>, c: &ScalableCounts, split: i32, centre: bool) -> i32 {
        let fixed = self.analyse_fixed_dofs(set, true);
        let sym = self.analyse_symmetries(set);
        let sym_total = sym.scales + sym.translations + sym.rotations;
        let sum = c.internal + c.rows + c.angles;
        if c.fixed_shape.is_some() && (sym.translations < c.internal || sum > sym_total) {
            return 0;
        }
        let fixed_total = fixed.scales + fixed.translations + fixed.rotations;
        let freedoms = i32::try_from(self.g_nodes[set].freedoms).unwrap_or(-1);
        if freedoms < fixed_total + sum {
            return 0;
        }
        if !centre && self.geometry_type(set) != 9 && c.fixed_shape.is_none() {
            if split == 1 {
                if (c.rows <= 1 && c.internal <= 0) || !c.parts.internal[0] {
                    let part = c.parts.get(0);
                    if c.angles != 0 {
                        if self.is_splittable_geometry(part, true) {
                            return 17;
                        }
                    } else if self.split_splittable_geometry(part, false) {
                        return 16;
                    }
                }
            } else if split == 2 && c.internal == 0 && !c.parts.internal[0] && !c.parts.internal[1] {
                let (a, b) = (c.parts.get(0), c.parts.get(1));
                if !self.globally_free(a) && !self.globally_free(b) {
                    return if c.rows == 0 && c.angles == 0 { 18 } else { 0 };
                }
                if c.angles != 0 {
                    let _ = self.split_splittable_with(a, b, true, true);
                } else {
                    if self.split_splittable_with(a, b, false, true) {
                        return 18;
                    }
                    if c.parts.count == 1 && self.is_splittable_geometry(a, true) {
                        return 17;
                    }
                }
            }
        }
        if sum == 0 {
            return 4;
        }
        if sym.translations < c.internal || c.internal + c.rows + c.renormalised + c.angles > sym_total {
            return 0;
        }
        self.scalable_set_numeric_test(set)
    }

    /// The numeric test of the end of `DCM2_ani_scalable_set_g_node::resolvable` (0x276190): a
    /// `DCM2_scalable_set_subdiagram(set, false)` (0x955180, the flag +176 set) and `DCM2_subdiagram::resolvable(&e,
    /// build_for_single_subdiagram(), true)` (0xaca400). The collect of slot 12 (`collect_members`, 0x955e80) and
    /// `process_members` come first in the port, then [`Self::subdiagram_resolvable`] with `collect` false. The
    /// result 1 gives the code 23 for the estimate e = 0.0, with `set_s_index_by_value(0.0)` of the set, and else the
    /// code 4. Each other result gives the code 0. O(n + m) and the cost of the rank test.
    fn scalable_set_numeric_test(&mut self, set: Id<GNode>) -> i32 {
        let mut s = crate::numeric::subdiagram::Subdiagram::new(set, true).with_simplex(self.simplex());
        // The base constructor (0xabd7d0) sets the byte +156 of the global data.
        self.note_subdiagram();
        s.scalable_set = true;
        self.collect_scalable_set_members(&mut s);
        let _ = self.process_members(&mut s);
        let mut params = crate::numeric::params::SubResolvabilityParameters::single();
        let mut estimate = 0.0;
        if self.subdiagram_resolvable(&mut s, &mut params, false, Some(&mut estimate)) != 1 {
            return 0;
        }
        if estimate == 0.0 {
            self.set_s_index_by_value(set, estimate);
            23
        } else {
            4
        }
    }

    /// `DCM2_d_node::invalid_within_scalable_set()` (slot 266, 0x402fc0) with the base slot 265: `false` for a d node
    /// that is not within a set (slot 263) and for the types 0, 25, and 43. A d node of the type 1 or 5 whose first
    /// graph node is an anisotropically scalable set (slot 117) is invalid if its second graph node is a different
    /// node. Each other d node within a set is invalid. O(1).
    pub(crate) fn invalid_within_scalable_set(&self, d: Id<DNode>) -> bool {
        if !self.within_set(d) {
            return false;
        }
        let t = self.d_nodes[d].kind.0;
        if matches!(t, 0 | 25 | 43) {
            return false;
        }
        let graph = self.d_graph(d, 0);
        if matches!(t, 1 | 5) && self.is_app_set(graph) && self.app_set_data(graph).kind.anisotropic() {
            return self.d_graph(d, 1) != graph;
        }
        true
    }

    /// `DCM2_d_node::valid_within_scalable_set()` (slot 264, 0x403710) of a d node within an anisotropically
    /// scalable set. O(1).
    ///
    /// A d node with an equal handler (+288) needs the same graph node at its two bonds, else `false`. Then (and for
    /// a d node within the set, slot 263) slot 265 (`valid_within_scalable_set_type`, 0x4029d0): `true` for the types
    /// 0, 25, and 43, and for the types 1 and 5 if the graph node of the first bond is an anisotropically scalable set
    /// (slot 117) and the graph node of the second bond is the same node.
    pub(crate) fn valid_within_scalable_set(&self, d: Id<DNode>) -> bool {
        let same = self.d_graph(d, 0) == self.d_graph(d, 1);
        if self.an_internal_equal_dimension(d) {
            if !same {
                return false;
            }
        } else if !self.within_set(d) {
            return false;
        }
        match self.d_nodes[d].kind.0 {
            0 | 25 | 43 => true,
            1 | 5 => {
                let graph = self.d_graph(d, 0);
                self.is_app_set(graph) && self.app_set_data(graph).kind.anisotropic() && same
            }
            _ => false,
        }
    }

    /// Slot 368 (`scaling_bond(d)`) of the scalable, uni-, or bi-scalable set `set`. O(1).
    ///
    /// - A scalable set (`DCM2_scalable_set_g_node::scaling_bond`, 0x731980): the two g nodes of `d` have `set` as
    ///   their set, and `d` has the type 0, 25, or 43 (the bits of 0x80002000001).
    /// - A uni- or a bi-scalable set: [`Self::ani_scaling_bond`].
    ///
    /// # Panics
    ///
    /// For a rigid set: its slot 368 is not measured.
    pub(crate) fn set_scaling_bond(&self, set: Id<GNode>, d: Id<DNode>) -> bool {
        match self.app_set_data(set).kind {
            SetKind::Scalable => {
                let [h1, h2] = self.d_nodes[d].bonds;
                self.my_set(self.bonds[h1].g_node) == Some(set)
                    && self.my_set(self.bonds[h2].g_node) == Some(set)
                    && matches!(self.d_nodes[d].kind.0, 0 | 25 | 43)
            }
            SetKind::UniScalable | SetKind::BiScalable => self.ani_scaling_bond(set, d),
            SetKind::Rigid => panic!("slot 368 (scaling_bond) of a rigid set comes with task C.1jd"),
        }
    }

    /// `DCM2_ani_scalable_set_g_node::scaling_bond(d)` (slot 368, 0x274bc0) of the uni- or bi-scalable set `set`:
    /// `true` if the d node `d` between two members of the set changes with the scale of the set. O(1).
    ///
    /// The two g nodes of `d` must have `set` as their set. A is the angular resolution, s the scale direction of the
    /// set (slot 172 with `(false, true)`), and u and v the directions of the two lines (slot 52 with
    /// `(false, true)`). `×` is the cross product and `·` the scalar product.
    ///
    /// - The type 0 (DISTANCE): n is the normal (y, −x) of the direction of the first line, else of the second line,
    ///   else the normalised difference of the values (slot 169 with `false`) of the two geometries. Two lines with
    ///   A ≤ |u × v| give `false`. The result is `true` if |n · s| is not less than A, else `true` only for a
    ///   bi-scalable set.
    /// - The type 1 (ANGLE): with A > |u · v|, `true` if |u · s| > A and |u × s| > A. Else `true` if A ≤ |u × v|.
    /// - The type 5: let P be `true`, or A > |u · s| if A ≤ |u × s|. The result is `true` if A ≤ |v × s|,
    ///   A ≤ |v · s|, A ≤ |u × v|, and P is `false`.
    /// - The types 25 and 43 give `true`, each other type `false`.
    pub(crate) fn ani_scaling_bond(&self, set: Id<GNode>, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g3, g4) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if self.my_set(g3) != Some(set) || self.my_set(g4) != Some(set) {
            return false;
        }
        let view = self.bond_globals().view;
        let a = self.globals.resolutions.angular;
        let dir = |g| self.bond_geometry(g).line_direction(&view, false, true);
        let s = || self.aniso_set_direction(set, true);
        match self.d_nodes[d].kind.0 {
            0 => {
                let sd = s();
                let n = if self.geometry_type(g3) == 1 {
                    let u = dir(g3);
                    if self.geometry_type(g4) == 1 && a <= u.cross(dir(g4)).abs() {
                        return false;
                    }
                    Vec2::new(u.y, -u.x)
                } else if self.geometry_type(g4) == 1 {
                    let v = dir(g4);
                    Vec2::new(v.y, -v.x)
                } else {
                    let raw = crate::construct::geometry::ViewContext {
                        state: ApplyState(0),
                        ..view
                    };
                    let p4 = self.bond_geometry(g4).value(&raw);
                    let p3 = self.bond_geometry(g3).value(&raw);
                    (p3 - p4).normalised()
                };
                if n.dot(sd).abs() < a {
                    return self.geometry_type(set) == 9;
                }
                true
            }
            1 => {
                let (u, v) = (dir(g3), dir(g4));
                let parallel = a > u.cross(v).abs();
                if a > u.dot(v).abs() {
                    let sd = s();
                    return u.dot(sd).abs() > a && u.cross(sd).abs() > a;
                }
                !parallel
            }
            5 => {
                let (u, v) = (dir(g3), dir(g4));
                let sd = s();
                let cross = u.cross(v);
                let mut p = true;
                if a <= u.cross(sd).abs() {
                    p = a > u.dot(sd).abs();
                }
                if a <= v.cross(sd).abs() && a <= v.dot(sd).abs() {
                    return !(p || a > cross.abs());
                }
                false
            }
            25 | 43 => true,
            _ => false,
        }
    }
}

/// The counts of the member walk of the two functions.
#[derive(Default)]
struct ScalableCounts {
    /// I: the internal constraints (v83 of 0x733250, v117 of 0x276190)
    internal: i32,
    /// R: the rows of the bonds to geometries outside the set (v96, v122)
    rows: i32,
    /// A: the angles (v88, v120)
    angles: i32,
    /// N: the renormalised bonds of 0x733250 (v90), which the angle walk uses again for the split angles, and the
    /// split angles of 0x276190 (v121)
    renormalised: i32,
    /// The last angle (v89)
    last_angle: Option<Id<DNode>>,
    /// A d node of a point member with the bit 0 of +296 (v94)
    flagged: Option<Id<DNode>>,
    /// A d node of a point member that is a minimum (v95)
    minimum: Option<Id<DNode>>,
    /// F: the last member that is not splittable (v92, v130)
    fixed_shape: Option<Id<GNode>>,
    /// The parts
    parts: Parts,
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::{DType, GType};

    use crate::model::arena::Id;
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};

    /// A scalable set (app 1) with the points 2 and 3 as members and the DISTANCE 10 between them, and the point 4
    /// outside the set. With `outside`, the DISTANCE 11 connects the point 2 to the point 4. Return the system, the
    /// set, and the three points.
    fn scalable_set(outside: bool) -> (System<TestApp>, Id<GNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::ScalableSet));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        app.shapes.insert(3, Shape::Point([1.0, 0.0]));
        app.shapes.insert(4, Shape::Point([0.0, 2.0]));
        app.dimensions.insert(10, (DType::Distance, 1.0));
        app.dimensions.insert(11, (DType::Distance, 2.0));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let p = [2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"));
        s.add_d(AppPtr::from_addr(10), p[0], p[1]).expect("a dimension");
        if outside {
            s.add_d(AppPtr::from_addr(11), p[0], p[2]).expect("a dimension");
        }
        s.add_to_set(p[0], set);
        s.add_to_set(p[1], set);
        (s, set)
    }

    /// `DCM2_g_node::my_set(true)` (0x5f3c90) gives only a rigid set (the type 10). A member of a scalable set has no
    /// set for it, thus `DCM2_internal_freedom::add` (0x6610a0) does not measure the member. Measured with `gdb` in
    /// the `feat` model of the seed 2491 (step 120): the internal freedoms have the states 0 and 1 in
    /// `DCM2_internal_freedom::prune` (0x65ed10), with two circles of two scalable sets.
    #[test]
    fn a_member_of_a_scalable_set_has_no_rigid_set() {
        let (s, set) = scalable_set(false);
        let member = s.set_members(set)[0];
        assert_eq!(s.my_set(member), Some(set));
        assert_eq!(s.my_rigid_set(member), None);
        assert!(!s.measured(member));
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Set(GType::Set));
        app.shapes.insert(2, Shape::Point([0.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let set = s.add_g(AppPtr::from_addr(1)).expect("a set");
        let point = s.add_g(AppPtr::from_addr(2)).expect("a point");
        s.add_to_set(point, set);
        assert_eq!(s.my_rigid_set(point), Some(set));
        assert!(s.measured(point));
    }

    #[test]
    fn a_scalable_set_with_one_internal_distance_is_resolvable() {
        let (mut s, set) = scalable_set(false);
        // The internal DISTANCE counts one time, and no member is a part: the last test gives 4.
        assert_eq!(s.scalable_set_resolvable(set), 4);
    }

    #[test]
    fn a_free_point_with_a_distance_to_a_point_outside_splits_off() {
        let (mut s, set) = scalable_set(true);
        // The point 2 has one row to the point 4 and becomes the only part. A point is splittable: the code 16.
        assert_eq!(s.scalable_set_resolvable(set), 16);
    }
}
