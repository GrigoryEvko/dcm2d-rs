//! The resolve level of a ladder resolved set: `DCM2_g_node::ladder_resolved_set_resolve_level` (0x91f370), the
//! codes 10 and 11 of `determine_resolve_level` (0x908a00), and its callees (task B.4):
//!
//! - `DCM2_g_node::find_ladder_equivalent(stack)` (0x91bb80)
//! - `support_of_fixed(list, d)` (0x917410, static): [`System::support_of_fixed`]
//! - `DCM2_g_node::ladder_parallel_class(c)` (0x91bf00) and `ladder_concentric_class(c)` (0x91bd70)
//! - `DCM2_g_node::equivalence_class()` (0x48d060): [`System::equivalence_class`]
//!
//! The stacks of the original give the item 0 at the top. The port keeps each stack as a vector in the order of the
//! pushes, thus the original reads the vector from its end.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::resolve::s_index::SIndexCase;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode};

/// The bit 0 of the d node flag word (+296): an identity d node
const D_IDENTITY: u32 = 1;

/// `true` for a fixed state (+140) more than 1 in an unsigned compare (`jbe` with 1): a free node, or a negative
/// state. The states 0 (fixed) and 1 (frozen) give `false`.
const fn above_frozen(state: i32) -> bool {
    state < 0 || state > 1
}

/// Panic for a path of the original that no scenario reaches.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::ladder_resolved_set_resolve_level()` (0x91f370): the level of the codes 10 and 11. O(n · (n + b))
    /// in the nodes of the ladder.
    ///
    /// 1. The set bond type (+292) selects the bond type of the walk: the kind 1 follows the bond type 2, the kind 3
    ///    the bond type 0, and the kind 0 the bond type 1. Each other kind gives 0.
    /// 2. [`Self::get_ladder_resolved_set_bonds`] must give exactly two external bonds. X is the top bond, and Y the
    ///    other. GX and GY are their own nodes (h +8), and LX and LY their other nodes (h +64).
    /// 3. E = [`Self::find_ladder_equivalent`] of LX with the ladder bonds.
    /// 4. GY and GX equivalent for the kind (`equivalent_by_bond_type`, 0x48ce60) give 0.
    /// 5. The type of GY selects the path (refer to [`Self::ladder_level_of_point`] for a point, and
    ///    [`Self::ladder_level_of_line`] for a line). A circle (2 or 12) gives 0 for the code 11. If LY and LX have
    ///    the same alias (slot 3 of the geometry), a circle also gives 0 if LY has the ladder class of LX
    ///    ([`Self::ladder_class`]), or if GX is a circle with the equal radius class of GY and LY is parallel to LX.
    /// 6. The end (`LABEL_22`): 2 if R(LY) or R(LX) is not 0 (slot 165 of the graph node, which is the set of a set
    ///    member), else 1. Measured with `gdb` in the wide model of the seed 722 (the evaluate of the step 241): LY
    ///    is a point of a rigid set whose own slot 165 gives 4, and the original gives the level 1.
    ///
    /// # Panics
    ///
    /// For the panics of the callees, for example the kind 1 of `equivalent_by_bond_type`.
    pub(crate) fn ladder_resolved_set_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        let kind = self.g_nodes[g].set_bond_type;
        let along = match kind {
            1 => 2,
            3 => 0,
            0 => 1,
            _ => return 0,
        };
        let (externals, mut ladders) = self.get_ladder_resolved_set_bonds(g, along, kind);
        let [y, x] = externals[..] else {
            return 0;
        };
        let (gx, gy) = (self.bonds[x].g_node, self.bonds[y].g_node);
        let (lx, ly) = (self.other_node(x), self.other_node(y));
        let equivalent = self.find_ladder_equivalent(lx, &ladders);
        if self.equivalent_by_set_kind(gy, gx, kind) {
            return 0;
        }
        let same_alias = self.geometry(ly).kind.class_alias() == self.geometry(lx).kind.class_alias();
        match self.geometry(gy).kind.0 {
            0 => {
                let ends = LadderEnds { x, y, lx, ly, gx, gy };
                if let Some(level) = self.ladder_level_of_point(g, ends, equivalent, &mut ladders) {
                    return level;
                }
            }
            1 => {
                if !self.ladder_level_of_line(ly, lx, same_alias, &mut ladders) {
                    return 0;
                }
            }
            2 | 12 => {
                if self.g_nodes[g].resolvable_type == 11 {
                    return 0;
                }
                if same_alias {
                    let class = self.ladder_class(lx, &mut ladders);
                    if self.equivalence_class(ly) == class {
                        return 0;
                    }
                    let circle = matches!(self.geometry(gx).kind.0, 2 | 12);
                    if circle && self.equal_radius_classes(gx, gy) && self.g_parallel(ly, lx) {
                        return 0;
                    }
                }
            }
            _ => {}
        }
        // LABEL_22 asks slot 165 of the graph node (`DCM2_g_node::graph_node`, the set of a set member) of LY, then
        // of LX.
        let (ny, nx) = (self.graph_node(ly), self.graph_node(lx));
        if self.resolvable_code(ny) != 0 || self.resolvable_code(nx) != 0 {
            2
        } else {
            1
        }
    }

    /// The path of a point GY in [`Self::ladder_resolved_set_resolve_level`] (0x91f880 thru 0x91f9f0). The result is
    /// the level, or `None` for the end (`LABEL_22`). O(n + b) for the walks.
    ///
    /// 1. GY must be free: its fixed state (+140) more than 1 (`jbe` at 0x91f88d) and no fixed support
    ///    ([`Self::support_of_fixed`]). Else the level is 0.
    /// 2. If GY and GX do not have one identity class (+144, more than 0), a point GX must also be free. Else the
    ///    level is 0.
    /// 3. If LY and LX have the same alias (slot 3 of the geometry), the level is 2 if LY does not have the ladder
    ///    class of LX ([`Self::ladder_class`]), else 0.
    /// 4. Else, with an equivalent E of LX and two COINCIDENT bonds X and Y: each TANGENT d node of the bonds between
    ///    the rigid supports of (GY, GX, LY, E), from the top, writes the s index case 4 of `g`
    ///    (`set_s_index(4)`, 0x901f10). Then the end.
    fn ladder_level_of_point(
        &mut self,
        g: Id<GNode>,
        ends: LadderEnds,
        equivalent: Option<Id<GNode>>,
        ladders: &mut Vec<Id<Bond>>,
    ) -> Option<i32> {
        let LadderEnds { x, y, lx, ly, gx, gy } = ends;
        let free = |s: &Self, n: Id<GNode>| above_frozen(s.g_nodes[n].fixed.0) && !s.support_of_fixed(n, None);
        if !free(self, gy) {
            return Some(0);
        }
        let class = self.g_nodes[gy].identity_class;
        let one_class = class > 0 && class == self.g_nodes[gx].identity_class;
        if !one_class && self.geometry(gx).kind == GeometryKind::POINT && !free(self, gx) {
            return Some(0);
        }
        if self.geometry(ly).kind.class_alias() == self.geometry(lx).kind.class_alias() {
            let class = self.ladder_class(lx, ladders);
            return Some(2 * i32::from(self.equivalence_class(ly) != class));
        }
        let coincident = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
        if let Some(e) = equivalent
            && coincident(self, y)
            && coincident(self, x)
        {
            let (_, b) = self.find_bonds_between_rigid_supports(gy, gx, ly, e);
            for &d in b.iter().rev() {
                if self.d_nodes[d].kind == ConstraintKind::TANGENT {
                    self.set_s_index_case(g, SIndexCase(4));
                }
            }
        }
        None
    }

    /// The path of a line GY in [`Self::ladder_resolved_set_resolve_level`] (0x91f7b8 thru 0x91f872 and 0x91fa10). The
    /// result is `false` for the level 0, and `true` for the end (`LABEL_22`). O(l · b) for the l ladder bonds.
    ///
    /// - Two lines LY and LX: the ladder parallel class of LX (from its parallel class +148, with each ladder bond
    ///   from the top until a class 0) must be the parallel class of LY.
    /// - Else, if LY and LX have the same alias, LY must not have the ladder class of LX ([`Self::ladder_class`]).
    fn ladder_level_of_line(
        &self,
        ly: Id<GNode>,
        lx: Id<GNode>,
        same_alias: bool,
        ladders: &mut Vec<Id<Bond>>,
    ) -> bool {
        let line = GeometryKind::LINE;
        if self.geometry(ly).kind == line && self.geometry(lx).kind == line {
            let class = self.ladder_class(lx, ladders);
            return self.g_nodes[ly].classes[0] == class;
        }
        !(same_alias && self.equivalence_class(ly) == self.ladder_class(lx, ladders))
    }

    /// The ladder class of `n` (the loops of 0x91f6e8 and 0x91fbc0 of `ladder_resolved_set_resolve_level`): the
    /// class through the axes of the ladder bonds. The loop pops `ladders` from the top. O(l · b) for the l ladder
    /// bonds.
    ///
    /// A line starts with its parallel class (+148), and each bond changes the class with
    /// [`Self::ladder_parallel_class`] of the axis of its d node (slot 287, [`Self::symmetry_axis`]). Each other
    /// type starts with its concentric class (+152) and uses [`Self::ladder_concentric_class`]. A class 0 stops the
    /// loop with 0.
    ///
    /// # Panics
    ///
    /// For a ladder bond whose d node has no axis: the original reads a null pointer then.
    fn ladder_class(&self, n: Id<GNode>, ladders: &mut Vec<Id<Bond>>) -> i32 {
        let line = self.geometry(n).kind == GeometryKind::LINE;
        let mut class = self.g_nodes[n].classes[usize::from(!line)];
        while let Some(h) = ladders.pop() {
            let axis = self
                .symmetry_axis(self.bonds[h].d_node)
                .expect("slot 287 of a ladder bond gives the axis of its star");
            class = if line {
                self.ladder_parallel_class(axis, class)
            } else {
                self.ladder_concentric_class(axis, class)
            };
            if class == 0 {
                return 0;
            }
        }
        class
    }

    /// `DCM2_g_node::ladder_parallel_class(c)` (0x91bf00) of the axis `axis`. O(n + b) in the identicals of the axis.
    ///
    /// If c or −c is the parallel class (+148) of the axis, the result is c. Else, for each AXIS_SYMMETRY bond of the
    /// axis (`store_all_bonds(41)`, from the top) with the classes a and b of the two ends of its star (slots 282
    /// and 283): c = a gives b, −c = a gives −b, c = b gives a, and −c = b gives −a. With no such bond, the result is
    /// 0.
    #[must_use]
    pub fn ladder_parallel_class(&self, axis: Id<GNode>, c: i32) -> i32 {
        let own = self.g_nodes[axis].classes[0];
        let minus = c.wrapping_neg();
        if c == own || minus == own {
            return c;
        }
        for h in self.all_bonds_stack(axis, ConstraintKind::AXIS_SYMMETRY) {
            let (gact, goth, _) = self.symmetry_star_nodes(self.bonds[h].d_node);
            let (a, b) = (self.g_nodes[gact].classes[0], self.g_nodes[goth].classes[0]);
            if c == a {
                return b;
            }
            if minus == a {
                return b.wrapping_neg();
            }
            if c == b {
                return a;
            }
            if minus == b {
                return a.wrapping_neg();
            }
        }
        0
    }

    /// `DCM2_g_node::ladder_concentric_class(c)` (0x91bd70) of the axis `axis`. O(n + b) in the identicals of the
    /// axis.
    ///
    /// 1. For each AXIS_SYMMETRY bond of the axis (`store_all_bonds(41)`, from the top) with the concentric classes
    ///    (+152) a and b of the two ends of its star: c = a gives b, and c = b gives a.
    /// 2. Then, for each COINCIDENT bond of the axis (`store_all_bonds(6)`, from the top): c = the concentric class
    ///    of the other node gives c.
    /// 3. Else the result is 0.
    #[must_use]
    pub fn ladder_concentric_class(&self, axis: Id<GNode>, c: i32) -> i32 {
        for h in self.all_bonds_stack(axis, ConstraintKind::AXIS_SYMMETRY) {
            let (gact, goth, _) = self.symmetry_star_nodes(self.bonds[h].d_node);
            let (a, b) = (self.g_nodes[gact].classes[1], self.g_nodes[goth].classes[1]);
            if c == a {
                return b;
            }
            if c == b {
                return a;
            }
        }
        let coincident = self.all_bonds_stack(axis, ConstraintKind::COINCIDENT);
        if coincident
            .iter()
            .any(|&h| self.g_nodes[self.other_node(h)].classes[1] == c)
        {
            return c;
        }
        0
    }

    /// `DCM2_g_node::equivalence_class()` (0x48d060): the concentric class (+152) for the types 0, 2, 12, and 17, the
    /// parallel class (+148) for the types 1 and 16, and 0 for each other type. O(1).
    #[must_use]
    pub fn equivalence_class(&self, g: Id<GNode>) -> i32 {
        match self.geometry(g).kind.0 {
            0 | 2 | 12 | 17 => self.g_nodes[g].classes[1],
            1 | 16 => self.g_nodes[g].classes[0],
            _ => 0,
        }
    }

    /// `support_of_fixed(g +168, skip)` (0x917410, static): `true` if a bond of the list of `g` (passive bonds also,
    /// from the head) goes through an identity d node to a fixed point. O(n + b) for the walk.
    ///
    /// A bond counts if its d node is not `skip`, has the identity bit (bit 0 of +296), its pair bond (h +64) is
    /// active (+52), and its other node P is a point (the type 0). Then P with a fixed state (+140) of 1 or less
    /// (`jbe`) gives `true`, and else the function continues on the list of P with the d node as `skip`.
    ///
    /// The original has no flag: a cycle of identity d nodes between free points does not stop. The port has the same
    /// walk.
    #[must_use]
    pub fn support_of_fixed(&self, g: Id<GNode>, skip: Option<Id<DNode>>) -> bool {
        let list = crate::model::list::nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        list.into_iter().any(|h| {
            let d = self.bonds[h].d_node;
            if Some(d) == skip || self.d_nodes[d].flags & D_IDENTITY == 0 {
                return false;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has a pair (h +64)");
            let other = self.bonds[pair].g_node;
            if self.bonds[pair].passive || self.geometry(other).kind != GeometryKind::POINT {
                return false;
            }
            !above_frozen(self.g_nodes[other].fixed.0) || self.support_of_fixed(other, Some(d))
        })
    }

    /// `DCM2_g_node::find_ladder_equivalent(stack)` (0x91bb80) of `g`: the node that the stars of the ladder bonds take
    /// `g` to, or `None`. O(l · (n + b)) for the l ladder bonds.
    ///
    /// The loop reads `ladders` from the top, and N starts as `g`. For each bond h with the d node D, A is the third
    /// node of the star of D (`star_node` +544, then its end):
    ///
    /// - The type 40 (`SYMMETRY`): `symmetric_to(A, true, null, false, false)` (0xae0730,
    ///   [`Self::symmetric_to_by_query`]) of N becomes N. With no node, N must be symmetric to itself about A (slot
    ///   261, [`Self::self_symmetric`]), else the result is `None`.
    /// - The type 42 (a pattern star): with Q the star partner of the own node E of h, and m the pattern multiplier
    ///   of (Q, E) (slot 293), `patterned_to(A, m)` (0x7bf040) of N becomes N. With no node, N must be patterned to
    ///   itself by A (`self_patterned`, 0x7befe0), else the result is `None`.
    /// - Each other type gives `None`.
    ///
    /// # Panics
    ///
    /// For the type 64 (`ert_to` and `self_erted` of a relative transform, task B.4), and for the panics of the
    /// callees.
    #[must_use]
    pub(crate) fn find_ladder_equivalent(&self, g: Id<GNode>, ladders: &[Id<Bond>]) -> Option<Id<GNode>> {
        let mut n = g;
        for &h in ladders.iter().rev() {
            let d = self.bonds[h].d_node;
            let star = self.star_of_d(d).expect("a ladder bond has its star (slot 279)");
            let third = self.star_third_node(star);
            match self.d_nodes[d].kind.0 {
                40 => match self.symmetric_to_by_query(n, third) {
                    Some(found) => n = found,
                    None if self.self_symmetric(n, third) => {}
                    None => return None,
                },
                42 => {
                    let own = self.bonds[h].g_node;
                    let origin = self
                        .pattern_star_origin(d)
                        .expect("a star d node of a pattern star has its PATTERNED d node");
                    // A null partner gives the multiplier 0 (`signed_pattern_multiplier` of an unknown pair).
                    let m = self
                        .star_partner_of(star, own)
                        .map_or(0, |partner| self.signed_pattern_multiplier(origin, partner, own));
                    match self.patterned_to_node(n, third, m) {
                        Some(found) => n = found,
                        None if self.self_patterned(n, third) => {}
                        None => return None,
                    }
                }
                64 => not_ported("ert_to and self_erted in find_ladder_equivalent", 0x91_bc30, "B.4"),
                _ => return None,
            }
        }
        Some(n)
    }

    /// `DCM2_g_node::symmetric_to(axis, true, null, false, false)` (0xae0730) of `g`: the form with the query
    /// `DCM2_symmetry_to_given_axis` (0xae1930). O(n + b) in the identicals of `g`.
    ///
    /// 1. If `g` is symmetric to itself about `axis` (slot 261, [`Self::self_symmetric`]), the result is `g`.
    /// 2. Else `store_all_bonds_h_node_query` ([`Self::store_all_bonds_query`]) pushes each bond of `g` and of its
    ///    identicals whose d node is a SYMMETRY star d node (40) with no ignored star d node and whose axis has the
    ///    identity class of `axis` (more than 0).
    /// 3. With no bond, the result is `None`. Else the result is the star partner of the top bond.
    #[must_use]
    pub(crate) fn symmetric_to_by_query(&self, g: Id<GNode>, axis: Id<GNode>) -> Option<Id<GNode>> {
        if self.self_symmetric(g, axis) {
            return Some(g);
        }
        let wanted = self.g_nodes[axis].identity_class;
        let query = |s: &Self, h: Id<Bond>| {
            let d = s.bonds[h].d_node;
            if s.d_nodes[d].kind != ConstraintKind::SYMMETRY {
                return false;
            }
            let Some(star) = s.symmetry_star_of_d(d) else {
                return false;
            };
            if s.star_d_nodes(star).into_iter().any(|x| s.d_ignore(x)) {
                return false;
            }
            let class = s.g_nodes[s.star_third_node(star)].identity_class;
            class > 0 && class == wanted
        };
        let mut stack = Vec::new();
        self.store_all_bonds_query(g, &query, None, &mut stack);
        let &h = stack.last()?;
        let star = self
            .symmetry_star_of_d(self.bonds[h].d_node)
            .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
        self.star_partner_of(star, self.bonds[h].g_node)
    }
}

/// The two external bonds of a ladder resolved set and their nodes: X is the top bond, and Y the other.
#[derive(Clone, Copy, Debug)]
struct LadderEnds {
    /// The top external bond
    x: Id<Bond>,
    /// The other external bond
    y: Id<Bond>,
    /// The other node of X (h +64)
    lx: Id<GNode>,
    /// The other node of Y (h +64)
    ly: Id<GNode>,
    /// The own node of X (h +8)
    gx: Id<GNode>,
    /// The own node of Y (h +8)
    gy: Id<GNode>,
}

#[cfg(test)]
mod tests;
