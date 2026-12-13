//! `DCM2_set_g_node::resolvable(alt, stack, want, stack2)` (slot 165, 0x95f4e0) of a rigid set with members (task
//! C.1gm).
//!
//! The function walks the members of the set from the head of the member list. It counts the bonds of the members to
//! geometries outside the set: the rows of the rigid bonds that are not angles, the angles, and the non-rigid bonds.
//! The members that the bonds can split off (`splittable_geometry`) go into an array of at most two "parts". The
//! counts then select the code: 4 for a set that the resolve can treat as one rigid body, the codes 16 thru 21 for
//! the split cases, or 0.
//!
//! `gdb` measured the `wide` model of the seed 6615: the three calls (in `DCM2_prune_constrained_to_fixed`,
//! `mark_resolved`, and `resolve`) give 4. The internal set has the fixed spline as its only part, and no member has an
//! active bond.

use dcm_frustum::app::Application;

use super::System;
use super::nodes::{DNode, FixedState, GNode};
use super::set_node::SetKind;
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::resolve::s_index::SIndexCase;

/// The bit 1 of d node +296: a between-fixed d node.
const D_BETWEEN_FIXED: u32 = 2;
/// The d node type 66, whose dependee in the set gives the code 0.
const TYPE_66: i32 = 66;
/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;
/// The internal status `UNDER_DEF`.
const UNDER_DEF: i32 = 13;

/// Panic for a path of the function that no measured model reaches.
fn not_ported(what: &str) -> ! {
    panic!("{what} of DCM2_set_g_node::resolvable (0x95f4e0) comes with task C.1gm")
}

/// The counts of the walk of the members.
#[derive(Default)]
struct Counts {
    /// v50: a member is a regenerated parametric with a fixed shape that is not resolved
    regenerated: bool,
    /// v54: the non-rigid bonds of a free member
    non_rigid: i32,
    /// v53: the unresolvable renormalised bonds
    renormalised: i32,
    /// v63: the parts that are not globally free
    held: i32,
    /// v66 and v60: the parts, and their count (at most 3, the array has two items)
    parts: Vec<Id<GNode>>,
    /// v60
    part_count: i32,
    /// v59: the rows of the rigid bonds that are not angles
    rows: i32,
    /// v55: the angles
    angles: i32,
    /// The set of the walk, for `line_set_resolvable`
    set: Option<Id<GNode>>,
}

/// The counts after the walk of the angles (decompiled lines 302 thru 382), or the counts of the walk of the members
/// if the walk of the angles does not run.
struct AngleWalk {
    /// v66: the parts, with the second part of the walk
    parts: Vec<Id<GNode>>,
    /// v56, then v60: the part count
    part_count: i32,
    /// v61, then v55: the angles that no part explains
    angles: i32,
    /// v51: the d nodes of the type 41
    type_41: i32,
    /// v14, then v34: the d nodes of the type 42
    type_42: i32,
    /// v65\[0\]: each counted angle is on a line, thus `line_set_resolvable` runs at `LABEL_138`
    line_set: bool,
    /// The walk ran
    walked: bool,
}

impl AngleWalk {
    /// The counts of the walk of the members, with no walk of the angles (`LABEL_60`). O(1).
    fn none(c: &Counts) -> Self {
        Self {
            parts: c.parts.clone(),
            part_count: c.part_count,
            angles: c.angles,
            type_41: 0,
            type_42: 0,
            line_set: true,
            walked: false,
        }
    }
}

impl<F: Application> System<F> {
    /// `DCM2_set_g_node::resolvable` (0x95f4e0) of the rigid set `set` with members, with no alt and no stack. The
    /// result is the code. O(m · b) in the members and their bonds.
    ///
    /// For each member m, from the head (slots 304 and 306 are the base `rigid_copy_base`, which gives null):
    ///
    /// 1. A spoke of a hub that is not resolved on m (`actively_constrained_by_hub_but_not_centroid`, 0x60ae60) gives
    ///    0, and unresolved offsets of m (`unresolved_offsets`) give 0. A regenerated parametric whose fixed shapes are
    ///    not resolved sets the flag R.
    /// 2. A globally free member (`global_fixed_state` 2) with no active bond and no active radius bond goes to the
    ///    next member. Let S be `true` if m is not globally free and the set is free (+140 is 2).
    /// 3. Each active bond of m, from the head, with no bit 1 of +296: the type 66 gives 0 if m is its dependee. Else a
    ///    set that is not free gives 0. A non-rigid bond (`non_rigid_bond`) gives 0 with no t nodes (the manager
    ///    globals byte +19 is 0), and with no S it counts as non-rigid. Else a partner on a spoke of a hub that is not
    ///    resolved (`actively_constrained_by_hub_node`, 0x60adb0) gives 0. Else an unresolvable renormalised bond (a
    ///    directed d node in the set, the renormalised d nodes of a two-point split) gives 0 if the byte +528 of its
    ///    marker is clear, else it counts as renormalised. Else a bond whose two graph nodes are the same gives 0, an
    ///    angle (slot 204, `angle(false)`) counts as an angle, and each other bond needs
    ///    `splittable_geometry(m, false)` (else 0), and adds its rows (slot 64, `n_constraints`) to the rows. S becomes
    ///    the result of `splittable_geometry`.
    /// 4. Internal constraints of m (slot 200) give 0. With S, m becomes a part ([`Self::add_set_part`]): a new part, or
    ///    the part that is equivalent to it. A third part with rows stops the walk with its code.
    ///
    /// With at most two parts and an angle, the walk of the angles ([`Self::rigid_set_angle_walk`]) changes the counts.
    /// Then the counts select the code: refer to [`Self::rigid_set_code`]. The s index of the set gets the case 4.
    ///
    /// # Panics
    ///
    /// Where [`Self::rigid_set_code`] panics: task C.1gm.
    pub(crate) fn rigid_set_resolvable(&mut self, set: Id<GNode>) -> i32 {
        let set_free = self.g_nodes[set].fixed == FixedState::FREE;
        let p = self.partition_of(set);
        let mut c = Counts {
            set: Some(set),
            ..Counts::default()
        };
        for m in self.set_members(set) {
            if self.actively_constrained_by_hub_but_not_centroid(m).0 || self.unresolved_offsets(m) {
                return 0;
            }
            if self.a_regenerated_parametric(m, false) && !self.all_fixed_shapes_resolved(m) {
                c.regenerated = true;
            }
            let free = self.global_fixed_state(m) == 2;
            if free && self.active_bonds(m).is_empty() && !self.has_active_radius_bond(m) {
                continue;
            }
            let held_in_free_set = !free && set_free;
            let mut part = held_in_free_set;
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if node.flags & D_BETWEEN_FIXED != 0 {
                    continue;
                }
                if node.kind.0 == TYPE_66 {
                    if self.bonds[node.bonds[1]].g_node == m {
                        return 0;
                    }
                    continue;
                }
                if !set_free {
                    return 0;
                }
                if self.non_rigid_bond(d) {
                    if !self.use_t_nodes(p) {
                        return 0;
                    }
                    if !held_in_free_set {
                        c.non_rigid += 1;
                        continue;
                    }
                }
                if self.actively_constrained_by_hub_node(self.other_node(h)) {
                    return 0;
                }
                if self.unresolvable_renormalised_bond(d) {
                    // The byte +528 of the marker (+328) of the renormalised d node: the angle flag of the split.
                    if !self.renormalised_marker_angles(d) {
                        return 0;
                    }
                    c.renormalised += 1;
                    continue;
                }
                let [h1, h2] = self.d_nodes[d].bonds;
                let graph = |s: &Self, h| {
                    let g = s.bonds[h].g_node;
                    s.my_set(g).unwrap_or(g)
                };
                if graph(self, h1) == graph(self, h2) {
                    return 0;
                }
                if d_angle(self.d_nodes[d].kind.0, false) {
                    c.angles += 1;
                    continue;
                }
                part = self.split_splittable_geometry(m, false);
                if !part {
                    return 0;
                }
                c.rows += self.d_nodes[d].rows;
            }
            if self.n_internal_constraints(m) > 0 {
                return 0;
            }
            if !part {
                continue;
            }
            if let Some(code) = self.add_set_part(&mut c, m, free, set_free) {
                self.set_s_index_case(set, SIndexCase::LARGE);
                return code;
            }
        }
        // `LABEL_17`: v13 of the decompiled function.
        let few_parts = if set_free {
            if c.part_count == 2 && self.concentric_parts(c.parts[0], c.parts[1]) {
                return 0;
            }
            c.part_count <= 2
        } else if c.part_count != 0 {
            return 0;
        } else {
            true
        };
        let w = if few_parts && c.angles > 0 {
            self.rigid_set_angle_walk(set, &c)
        } else {
            AngleWalk::none(&c)
        };
        let code = self.rigid_set_code(&c, &w);
        self.set_s_index_case(set, SIndexCase::LARGE);
        code
    }

    /// The walk of the angles of `DCM2_set_g_node::resolvable` (0x95f4e0, decompiled lines 302 thru 382) after the walk
    /// of the members, with at most two parts and an angle. O(m · b) in the members and their bonds.
    ///
    /// Each active bond of each member m, from the head of the member list, with no bit 1 of +296: the type 41 and
    /// the type 42 count. An angle (slot 204, `angle(false)`) that is not a non-rigid bond then counts as an angle
    /// of the walk, unless m is splitting equivalent to the first part, or to the second part of two. With one part,
    /// a globally free line m becomes the second part, and its angle does not count. An angle of a member that is not
    /// a line clears the flag "line set" (v65\[0\]).
    fn rigid_set_angle_walk(&self, set: Id<GNode>, c: &Counts) -> AngleWalk {
        let mut w = AngleWalk {
            parts: c.parts.clone(),
            part_count: c.part_count,
            angles: 0,
            type_41: 0,
            type_42: 0,
            line_set: true,
            walked: true,
        };
        for m in self.set_members(set) {
            for h in self.active_bonds(m) {
                let d = self.bonds[h].d_node;
                let node = &self.d_nodes[d];
                if node.flags & D_BETWEEN_FIXED != 0 {
                    continue;
                }
                match node.kind.0 {
                    41 => w.type_41 += 1,
                    42 => w.type_42 += 1,
                    _ => {}
                }
                if !d_angle(node.kind.0, false) || self.non_rigid_bond(d) {
                    continue;
                }
                let line = self.geometry(m).kind == GeometryKind::LINE;
                if w.part_count != 0 {
                    if self.splitting_equivalent(m, w.parts[0]) {
                        continue;
                    }
                    if w.part_count == 2 && self.splitting_equivalent(m, w.parts[1]) {
                        continue;
                    }
                    if w.part_count == 1 && line && self.global_fixed_state(m) == 2 {
                        w.parts.push(m);
                        w.part_count = 2;
                        continue;
                    }
                }
                w.line_set &= line;
                w.angles += 1;
            }
        }
        w
    }

    /// The test of two parts at `LABEL_17` (0x95f8a0): `true` if the alias (slot 3 of the geometry, 0 for a point, a
    /// circle, and a fixed radius circle) of the two parts is 0 and their positions are concentric
    /// (`DCM2_geometries_concentric(a, b, L, A)`, the reads of `b` first). The alias of `b` and the positions are read
    /// only for an alias 0 of `a`. Then the code is 0. O(1).
    fn concentric_parts(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let (ga, gb) = (self.bond_geometry(a), self.bond_geometry(b));
        if ga.alias().0 != 0 || gb.alias().0 != 0 {
            return false;
        }
        let view = self.bond_globals().view;
        super::failure::rig::geometries_concentric(&ga, &gb, self.globals.linear_accuracy, &view)
    }

    /// Step 4 of [`Self::rigid_set_resolvable`]: the member `m` becomes a part (decompiled lines 227 thru 365). The
    /// result is the code if the walk of the members stops here. O(1) and the equivalence tests.
    ///
    /// 1. The parts from the first: a part that is splitting equivalent (`splitting_equivalent`) and geometrically
    ///    equivalent ([`Self::set_part_geometrically_equivalent`]) to `m` takes `m`. Then a globally free part that
    ///    `m` replaces, with `m` not globally free, adds 1 to the held count. A globally free `m` changes nothing.
    /// 2. Else, with one part or none, `m` becomes a new part (`LABEL_112`), and the held count adds 1 if `m` is not
    ///    globally free.
    /// 3. Else (`LABEL_57`, two parts or more) the part count and the held count change as in step 2, but the array
    ///    keeps its two parts. With rows (v59 more than 0), the walk stops: a set that is not free gives 0, and a free
    ///    set gives the code of the counts at this point with no walk of the angles (`LABEL_60`, refer to
    ///    [`Self::rigid_set_code`]).
    fn add_set_part(&self, c: &mut Counts, m: Id<GNode>, free: bool, set_free: bool) -> Option<i32> {
        let globally_free = |g: Id<GNode>| self.global_fixed_state(g) == 2;
        for k in 0..c.parts.len() {
            let part = c.parts[k];
            if self.splitting_equivalent(m, part) && self.set_part_geometrically_equivalent(m, part) {
                if !free {
                    c.held += i32::from(globally_free(part));
                    c.parts[k] = m;
                }
                return None;
            }
        }
        c.part_count += 1;
        c.held += i32::from(!free);
        if c.parts.len() < 2 {
            c.parts.push(m);
            return None;
        }
        if c.rows <= 0 {
            return None;
        }
        if !set_free {
            return Some(0);
        }
        Some(self.rigid_set_code(c, &AngleWalk::none(c)))
    }

    /// `geometrically_equivalent(a, b)` (0x95c310, a static function of the set code) for two members of a set. O(1).
    ///
    /// The type t of `a` (more than 21 gives `false`) selects the test. The types of the mask 0x3C07F0 (4 thru 10 and
    /// 18 thru 21) give `a == b`. The types 0, 2, and 12 give `DCM2_geometries_concentric(a, b, L, A)`, and the types 1
    /// and 3 give `DCM2_geometry::identical(a, b, L, A, false)`, with L and A the g2 globals +88 and +96 (the linear
    /// and the incremental accuracy). Each other type gives `false`.
    fn set_part_geometrically_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let Ok(t) = u32::try_from(self.geometry(a).kind.0) else {
            return false;
        };
        if t > 21 {
            return false;
        }
        let bit = 1u32 << t;
        let view = self.bond_globals().view;
        let (linear, angular) = (self.globals.linear_accuracy, self.globals.incremental_accuracy);
        if bit & 0x3C_07F0 != 0 {
            a == b
        } else if bit & 0x1005 != 0 {
            super::failure::rig::geometries_concentric(&self.bond_geometry(a), &self.bond_geometry(b), linear, &view)
        } else if bit & 0xA != 0 {
            crate::construct::identical::identical(
                &self.bond_geometry(a),
                &self.bond_geometry(b),
                linear,
                angular,
                false,
                &view,
            )
        } else {
            false
        }
    }

    /// `DCM2_set_g_node::line_set_resolvable()` (0x95f370) of the rigid set `set`: 20 for a set of parallel lines and
    /// one other geometry, else 0. O(m · b) in the members and their bonds.
    ///
    /// For each member m, from the head of the member list:
    ///
    /// 1. A fixed m (+140 is 0) that is not a line gives 0.
    /// 2. An m with a really active bond (`no_really_active(true)` gives `false`: a bond that is not non-rigid and not
    ///    between-fixed), or a fixed m, is tested. A line must be parallel (`DCM2_g_node::parallel`, 0x48d0b0) to the
    ///    first such line. The first other geometry must not be directed (`DCM2_g_node::directed`, 0x591320), and each
    ///    other geometry after it must be splitting equivalent and geometrically equivalent to it. Else 0.
    ///
    /// With no such other geometry, the result is 0. Else the offset base (slot 13 of the node data +120,
    /// `offset_root`) of that geometry with a type of 4 thru 6 gives 0, and each other type gives 20.
    fn line_set_resolvable(&self, set: Id<GNode>) -> i32 {
        let mut line: Option<Id<GNode>> = None;
        let mut other: Option<Id<GNode>> = None;
        for m in self.set_members(set) {
            let fixed = self.g_nodes[m].fixed.0 == 0;
            let is_line = self.geometry(m).kind == GeometryKind::LINE;
            if fixed && !is_line {
                return 0;
            }
            if self.no_really_active_rigid(m) && !fixed {
                continue;
            }
            if is_line {
                match line {
                    Some(l) if !self.g_parallel(l, m) => return 0,
                    Some(_) => {}
                    None => line = Some(m),
                }
            } else if let Some(o) = other {
                if !(self.splitting_equivalent(o, m) && self.set_part_geometrically_equivalent(o, m)) {
                    return 0;
                }
            } else {
                if self.directed(m) {
                    return 0;
                }
                other = Some(m);
            }
        }
        let Some(o) = other else { return 0 };
        let base = self.offset_root(o);
        if (4..=6).contains(&self.geometry(base).kind.0) {
            0
        } else {
            20
        }
    }

    /// `DCM2_g_node::no_really_active(g, true)` (0x5e44b0): `true` if each active bond of `g` (the first c bonds from
    /// the head, with c the active count) is a non-rigid bond (`non_rigid_bond`) or has a between-fixed d node (bit 1
    /// of +296). O(b) in the active bonds.
    fn no_really_active_rigid(&self, g: Id<GNode>) -> bool {
        self.active_bonds(g).into_iter().all(|h| {
            let d = self.bonds[h].d_node;
            self.non_rigid_bond(d) || self.d_nodes[d].flags & D_BETWEEN_FIXED != 0
        })
    }

    /// The code of [`Self::rigid_set_resolvable`] after the walk of the members, with no walk of the angles
    /// (decompiled `LABEL_20`, `LABEL_60`, `LABEL_62`, `LABEL_129`, and `LABEL_131`). O(1).
    ///
    /// Let A be `true` with no flag R and no non-rigid or renormalised bond (v65\[1\]).
    ///
    /// - With no A: two renormalised bonds give 21 with no angle and at most one part, else 0. One renormalised bond or
    ///   more than two give 0. With none, the tail ([`Self::rigid_set_tail`]) gets the flags "last" = no R, "held" =
    ///   `false`, and "no rows" = the rows are 0.
    /// - With A: no part, no angle, and no rows give 4. If the rows are 0 and each part is held (the held count is
    ///   the part count), no angle gives 4. Else the tail gets "last" = `true`, "held" = `true`, and "no rows" =
    ///   the rows are 0.
    fn rigid_set_code(&self, c: &Counts, w: &AngleWalk) -> i32 {
        let a = !c.regenerated && c.non_rigid == 0 && c.renormalised == 0;
        if !a {
            return match c.renormalised {
                0 => self.rigid_set_tail(c, w, !c.regenerated, false, c.rows == 0),
                2 if w.angles == 0 && w.part_count <= 1 => 21,
                _ => 0,
            };
        }
        // `LABEL_60` (no walk of the angles): no part, no angle, and no rows give 4.
        if !w.walked && c.part_count == 0 && c.angles == 0 && c.rows == 0 {
            return 4;
        }
        // `LABEL_129`: the part count after the walk, and the angle count before it (v55).
        if c.rows == 0 && w.part_count == c.held && c.angles == 0 {
            return 4;
        }
        self.rigid_set_tail(c, w, true, true, c.rows == 0)
    }

    /// The tail `LABEL_65` of [`Self::rigid_set_code`]. `last` is v65\[2\], `held` is v64, and `no_rows` is v35. The
    /// parts and the angles are the counts of `w`. O(1).
    ///
    /// - No part and no angle: 4 with `last` and no non-rigid bond, else `LABEL_138`.
    /// - No part and one angle: with `last`, no non-rigid bond, and no d node of the types 41 and 42 in the walk of
    ///   the angles, 4 if the bit 0 of +228 of the last angle of the walk of the members is clear. Else `LABEL_138`.
    /// - One part and no angle: 16 if the part is splittable (`splittable_geometry(false)`), else 0. One part and
    ///   angles: 17 if `is_splittable_geometry(part, true)`, else 0.
    /// - Two parts that are not globally free: 4 with `held`, `no_rows`, and no angle before the walk, else 0. Else,
    ///   with no angle, 18 if `splittable_with(a, b, false, true)` ([`Self::split_splittable_with`]) gives `true`.
    ///   Else a part count of 1 before the walk gives 17 if `is_splittable_geometry(a, true)`, and 2 gives 0. With
    ///   angles, `splittable_with(a, b, true, true)` gives 19.
    /// - Each other count: `LABEL_138`, which gives 0 if an angle of the walk is not on a line (the flag v65\[0\]),
    ///   else [`Self::line_set_resolvable`].
    ///
    /// # Panics
    ///
    /// For `is_splittable_geometry` and `splittable_with` with angles: task C.1gm.
    fn rigid_set_tail(&self, c: &Counts, w: &AngleWalk, last: bool, held: bool, no_rows: bool) -> i32 {
        // `LABEL_138`: with the flag "line set" (v65[0]) clear, `LABEL_126` gives 0.
        let line_set_resolvable = || match c.set {
            Some(set) if w.line_set => self.line_set_resolvable(set),
            _ => 0,
        };
        match (w.part_count, w.angles) {
            (0, 0) if last && c.non_rigid == 0 => 4,
            (0, 0) => line_set_resolvable(),
            // The bit 0 of the v node flag word +228 is set only by `mark_dependents` of the two inequality e nodes
            // (0x65afb0, 0x65b030), by `replace_2d_patterns` (0x7aaf70) on a pattern value r node, and by
            // `DCM2_directed_d_node::initialise` (0x414ae0) from its original DISTANCE (+312), which is a d node. Thus
            // the bit of an angle d node is 0, and the code is 4.
            (0, 1) if last && c.non_rigid == 0 && w.type_41 == 0 && w.type_42 == 0 => 4,
            (0, 1) => line_set_resolvable(),
            (1, 0) => 16 * i32::from(self.split_splittable_geometry(w.parts[0], false)),
            (1, _) => not_ported("is_splittable_geometry of one part with angles"),
            (2, _) => {
                let free = |g: Id<GNode>| self.global_fixed_state(g) == 2;
                if !free(w.parts[0]) && !free(w.parts[1]) {
                    // v33: the angle count before the walk.
                    4 * i32::from(held && no_rows && c.angles == 0)
                } else if w.angles != 0 {
                    not_ported("splittable_with of two parts with angles")
                } else if self.split_splittable_with(w.parts[0], w.parts[1], false, true) {
                    18
                } else if c.part_count == 1 {
                    // v32, the part count before the walk: the walk made the second part.
                    not_ported("is_splittable_geometry of the part before the walk of the angles")
                } else {
                    0
                }
            }
            _ => line_set_resolvable(),
        }
    }

    /// `DCM2_set_g_node::resolve(R, U, D)` (slot 174, 0x966aa0) of the rigid set `set` with members and the code 4.
    /// O(m · b) in the members and their bonds.
    ///
    /// 1. `process_complete_resolve` (0x960330): `remove_depth` of each member (no member has a depth +448 in the
    ///    port), `set_root_number(0)`, then each member with a really active bond (`no_really_active(false)` gives
    ///    `false`), from the head, goes to the head of the member list (`DCM2_node::move_to_head`). Slot 96
    ///    (`set_member_statuses(11, false)`): slot 29 of each member. Slot 181 (`passify_all_active`, 0x9600e0) is
    ///    `DCM2_set_utils::passify_active_bonds` (0x9671a0) of the member list: slot 111 of the set
    ///    (`a_non_rigid_set`) gives `false`, thus slot 181 of each member ([`Self::passify_all_active`]).
    /// 2. `DCM2_g_node::resolve_common(R)` (0x902ef0): the set goes to the head of the resolved list, gets the next plan
    ///    sequence number and the status 11.
    /// 3. Slot 173 (`DCM2_set_g_node::resolve_internal`, 0x963440): the base function, then slot 173 of each member
    ///    with a list of radius bonds (+176).
    /// 4. `DCM2_g_node::resolve_between_fixed_bonds` (0x904ac0) of each member: each bond of its list (also the passive
    ///    bonds) with the bit 1 of +296 gives its d node the status 11.
    /// 5. Slot 176 (`DCM2_set_g_node::move_supports(U)`, 0x95ce40): refer to [`Self::rigid_set_move_supports`].
    pub(crate) fn rigid_set_resolve(
        &mut self,
        p: Id<super::Partition>,
        set: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) {
        self.g_nodes[set].root_number = 0;
        for m in self.set_members(set) {
            if !self.no_really_active(m) {
                crate::model::list::move_to_head(&mut self.g_nodes, &mut self.g_lists, m);
            }
        }
        for m in self.set_members(set) {
            self.set_node_status(m, RESOLVED);
        }
        for m in self.set_members(set) {
            self.passify_all_active(m);
        }
        let resolved = self.partitions[p].resolved;
        crate::model::list::move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[set].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(set, RESOLVED);
        self.resolve_internal(set);
        for m in self.set_members(set) {
            if self.g_nodes[m].radius_bonds.is_some() {
                self.resolve_internal(m);
            }
        }
        for m in self.set_members(set) {
            let list = self.g_nodes[m].bonds;
            for h in crate::model::list::nodes_of(&self.bonds, &self.bond_lists, list) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & D_BETWEEN_FIXED != 0 {
                    self.set_d_status(d, RESOLVED);
                }
            }
        }
        self.rigid_set_move_supports(p, set, unknown);
    }

    /// `DCM2_g_node_data::move_radial_supports(U)` (0x9035a0) of the node `g`: slot 63 (`move_dependent(U)`,
    /// [`Self::r_move_dependent`]) of the r node of each of the first n radius bonds (+176) from the head, with n the
    /// active count (+16) at the start. A node with no radius bond list does nothing. O(r) in the radius bonds, plus
    /// the moves.
    pub(crate) fn move_radial_supports(
        &mut self,
        p: Id<super::Partition>,
        g: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let n = self.g_nodes[g].radius_bond_counts.0[0];
        let mut next = self.radius_bond_lists[list].head();
        for _ in 0..n {
            let Some(h) = next else { break };
            next = self.radius_bonds[h].links.next();
            let r = self.radius_bonds[h].r_node;
            self.r_move_dependent(p, r, unknown);
        }
    }

    /// `DCM2_set_g_node::move_supports(U)` (slot 176, 0x95ce40) of the rigid set `set`. O(m + b) in the members and
    /// the bonds.
    ///
    /// The walk of the members from the head stops at the first member M with a really active bond. Each member
    /// before M with an active radius bond (+176, the count +16) gets `DCM2_g_node_data::move_radial_supports(U)`
    /// (0x9035a0): slot 63 (`move_dependent(U)`) of the r node of each of the first (active count) radius bonds. With
    /// no M, the function ends. Else the first bond of M, from the head, whose d node has no bit 1 of +296: slot 63 of
    /// the d node (`move_dependent(U)`), then slot 177 (`move_now_resolvable_to_unknown_list(U)`) of the graph node of
    /// its pair bond.
    fn rigid_set_move_supports(
        &mut self,
        p: Id<super::Partition>,
        set: Id<GNode>,
        unknown: Id<crate::model::list::NodeList<GNode>>,
    ) {
        for m in self.set_members(set) {
            if self.no_really_active(m) {
                self.move_radial_supports(p, m, unknown);
                continue;
            }
            let list = self.g_nodes[m].bonds;
            let h = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, list)
                .into_iter()
                .find(|&h| self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED == 0)
                .expect("a member with a really active bond has a bond with no bit 1");
            let d = self.bonds[h].d_node;
            self.d_move_dependent(p, d, unknown);
            let other = self.other_node(h);
            let graph = self.my_set(other).unwrap_or(other);
            let _ = self.move_now_resolvable_to_unknown_list(p, graph, unknown);
            return;
        }
    }

    /// `DCM2_set_g_node::compute(args)` (slot 185, 0x963ca0) of the rigid set `set` with members. O(m) in the members.
    ///
    /// 1. The root −1 gives the status 13 and `true`.
    /// 2. With the internal status 0, the d node of the first bond of the head member gets the status 0, if that
    ///    member has an active bond.
    /// 3. A set that is not `RESOLVED` gives `true`.
    /// 4. `compute_set(T)` (0x960080) with T the identity: `single_bond_compute_case` (0x95ffa0) finds the first member
    ///    with a really active bond, and its first bond with no bit 1 of +296. With no such member, T stays the
    ///    identity and the members do not move. A d node of the type 40 (the symmetry transforms), a midpoint d node
    ///    (slot 295, `midpoint`), or an angle (slot 105, `an_angle`) gives a transform. Each other d node, for example
    ///    the DISTANCE of `DCM_check_type`, gives the result 0 and T stays the identity.
    /// 5. `reshape_parametrics(incremental)` (0x960570): each member that is a regenerated parametric
    ///    (`a_regenerated_parametric(false)`) gets `regenerate_during_compute(true, false)`, and with the incremental
    ///    argument (the byte +2 of the arguments) the set and the member get `mark_incremental`.
    /// 6. Slot 76 (`unacceptable_geometry_solution`, 0x95cf70) of the set walks the members
    ///    ([`Self::unacceptable_geometry_solution`]): a member that gives `true` makes the result `false`. Else slot
    ///    186 (`restore_graph`, 0x95d000): the set and each member with the status 11 get the status 13. The result is
    ///    `true`.
    ///
    /// # Panics
    ///
    /// For the transforms of `compute_set` (a single bond of the type 40, a midpoint, or an angle): task C.1gm. For
    /// the panics of [`Self::unacceptable_geometry_solution`].
    pub(crate) fn rigid_set_compute(&mut self, set: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        if self.g_nodes[set].root_number == -1 {
            self.set_node_status(set, UNDER_DEF);
            return true;
        }
        let members = self.set_members(set);
        if self.g_status(set) == 0
            && let Some(&head) = members.first()
            && self.g_nodes[head].bond_counts.0[0] > 0
            && let Some(h) = self.bond_lists[self.g_nodes[head].bonds].head()
        {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, 0);
        }
        if self.g_status(set) != RESOLVED {
            return true;
        }
        if let Some(h) = self.single_bond_compute_case(set) {
            let d = self.bonds[h].d_node;
            let kind = self.d_nodes[d].kind;
            assert!(
                kind.0 != 40 && kind != crate::model::kinds::ConstraintKind::MIDPOINT && !self.d_an_angle(d),
                "the transform of DCM2_set_g_node::compute_set (0x960080) of a member with a really active bond of \
                 the type {} comes with task C.1gm",
                kind.0
            );
        }
        for &m in &members {
            if self.a_regenerated_parametric(m, false) {
                let _ = self.regenerate_during_compute(m, true, false);
                if args.incremental {
                    self.mark_incremental(set);
                    self.mark_incremental(m);
                }
            }
        }
        if members.iter().any(|&m| self.unacceptable_geometry_solution(m)) {
            return false;
        }
        self.set_node_restore_graph(set);
        true
    }

    /// `DCM2_set_g_node::restore_graph()` (slot 186, 0x95d000): the set and then each member of its member list (slot
    /// 26, from the head) with the status `RESOLVED` (11) get the status 13 (slot 29). The members get no p node
    /// status. O(m) in the members.
    ///
    /// Measured with `gdb` in the drags of the generated wide model of seed 15376: `reset_for_compute_for_drag` gives
    /// the members of the internal rigid set of a spline the status 11, and this function then gives them 13.
    pub fn set_node_restore_graph(&mut self, set: Id<GNode>) {
        if self.g_status(set) == RESOLVED {
            self.set_node_status(set, UNDER_DEF);
        }
        for m in self.set_members(set) {
            if self.g_status(m) == RESOLVED {
                self.set_node_status(m, UNDER_DEF);
            }
        }
    }

    /// `DCM2_set_g_node::single_bond_compute_case()` (0x95ffa0): the first member of the set, from the head of the
    /// member list, with a really active bond (`no_really_active(false)` gives `false`), and then its first bond, from
    /// the head, whose d node has no bit 1 of +296. With no such member, the result is `None`. O(m + b).
    ///
    /// # Panics
    ///
    /// If the member has no bond without the bit 1: the walk of the original does not stop at the end of the list.
    pub(crate) fn single_bond_compute_case(&self, set: Id<GNode>) -> Option<Id<super::nodes::Bond>> {
        let member = self.set_members(set).into_iter().find(|&m| !self.no_really_active(m))?;
        let list = self.g_nodes[member].bonds;
        let bond = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, list)
            .into_iter()
            .find(|&h| self.d_nodes[self.bonds[h].d_node].flags & D_BETWEEN_FIXED == 0)
            .expect("a member with a really active bond has a bond with no bit 1 (single_bond_compute_case, 0x95ffa0)");
        Some(bond)
    }

    /// `DCM2_g_node::splitting_equivalent(other)` (0x48d310): the same geometry type, and for a point or a circle
    /// the same concentric class (+152, not 0), for a line or an ellipse the same identity class (+144, more than 0),
    /// and for the types 4 thru 10 and 18 thru 21 the same node. O(1).
    pub(crate) fn splitting_equivalent(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let kind = self.geometry(a).kind.0;
        if kind != self.geometry(b).kind.0 {
            return false;
        }
        let (x, y) = (&self.g_nodes[a], &self.g_nodes[b]);
        match kind {
            0 | 2 | 12 => x.classes[1] != 0 && y.classes[1] == x.classes[1],
            1 | 3 => x.identity_class > 0 && y.identity_class == x.identity_class,
            4..=10 | 18..=21 => a == b,
            _ => false,
        }
    }

    /// `DCM2_d_node::unresolvable_renormalised_bond()` (slot 251, 0x4005a0): a directed d node (slot 82) whose two
    /// ends are in one set, and slot 369 of that set ([`Self::set_resolvable_renormalised_bond`]) gives `false`. O(1).
    pub(crate) fn unresolvable_renormalised_bond(&self, d: Id<DNode>) -> bool {
        if !self.d_directed(d) {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let Some(set) = self.my_set(self.bonds[h1].g_node) else {
            return false;
        };
        Some(set) == self.my_set(self.bonds[h2].g_node) && !self.set_resolvable_renormalised_bond(set, d)
    }

    /// `DCM2_d_node::always_resolvable_renormalised_bond()` (slot 252, 0x4004b0): a directed d node (slot 82) whose
    /// first end is in a set, and slot 369 of that set gives `true`. O(1).
    pub(crate) fn always_resolvable_renormalised_bond(&self, d: Id<DNode>) -> bool {
        if !self.d_directed(d) {
            return false;
        }
        let h1 = self.d_nodes[d].bonds[0];
        self.my_set(self.bonds[h1].g_node)
            .is_some_and(|set| self.set_resolvable_renormalised_bond(set, d))
    }

    /// Slot 369 of the set g node `set` for the d node `d`. O(1).
    ///
    /// - A rigid, a bi-scalable, or an anisotropic set: `DCM2_set_g_node::solvable_in_set` (0x95bf90) gives 0.
    /// - A scalable set (`resolvable_renormalised_bond`, 0x7319f0): `d` is directed, its two ends are in `set`, and its
    ///   type is 0 or 43.
    /// - A uni-scalable set (0x731a70): `d` is directed, its two ends are in `set`, its type is 0, 1, or 43, and slot
    ///   368 of the set (`scaling_bond`, [`Self::ani_scaling_bond`]) gives `true`.
    pub(crate) fn set_resolvable_renormalised_bond(&self, set: Id<GNode>, d: Id<DNode>) -> bool {
        let kind = self.app_set_data(set).kind;
        if !matches!(kind, SetKind::Scalable | SetKind::UniScalable) || !self.d_directed(d) {
            return false;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        if self.my_set(self.bonds[h1].g_node) != Some(set) || self.my_set(self.bonds[h2].g_node) != Some(set) {
            return false;
        }
        let t = self.d_nodes[d].kind.0;
        if kind == SetKind::Scalable {
            return t == 0 || t == 43;
        }
        (t <= 1 || t == 43) && self.ani_scaling_bond(set, d)
    }

    /// The byte +528 of the marker (+328) of the renormalised d node `d`: the constructor of the marker writes its
    /// `bool` argument, which is also the dword +532 (the kind of the marker, 2 for the line set object). O(log n).
    ///
    /// # Panics
    ///
    /// For a renormalised d node with no marker.
    pub(crate) fn renormalised_marker_angles(&self, d: Id<DNode>) -> bool {
        let marker = self
            .split_nodes
            .renormalised
            .get(&d)
            .and_then(|r| r.marker)
            .expect("a renormalised d node of a split has its marker (+328)");
        let kind = self
            .split_nodes
            .markers
            .get(&marker)
            .map_or_else(|| self.split_nodes.one_point_markers[&marker].kind, |m| m.kind);
        kind != 0
    }
}

/// `DCM2_d_node::angle(a1)` (slot 204, 0x3fe120): the types 1, 4, 5, and 63, and with `a1` also 49 and 73. O(1).
const fn d_angle(kind: i32, a1: bool) -> bool {
    (a1 && matches!(kind, 49 | 73)) || matches!(kind, 1 | 4 | 5 | 63)
}
