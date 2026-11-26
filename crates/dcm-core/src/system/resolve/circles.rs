//! The circle paths of the node resolve (task G.7): the concentric point of `move_supports` (notes section 115.8).

use dcm_frustum::app::Application;

use super::{RESOLVED, is_circle};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::system::edit::status_slot;
use crate::system::nodes::GNode;
use crate::system::{Partition, System};

/// The constraint type `TANGENT` (7) of the first bond of the circle in `move_supports`.
const TANGENT: i32 = 7;
/// The constraint type `CONCENTRIC` (2).
const CONCENTRIC: i32 = 2;
/// The bit of +296 of a d node for a bond between two identical classes (`set_identity`).
const D_IDENTITY: u32 = 1;
/// The internal status 1 of a point that `unresolved_concentric_point` gives.
const STATUS_1: i32 = 1;
/// The constraint type `COINCIDENT` (6).
const COINCIDENT: i32 = 6;
/// The key of option 10050 (`FALLOW_ZERO_RADIUS`).
const ALLOW_ZERO_RADIUS: i32 = 10_050;

impl<F: Application> System<F> {
    /// The circle rule of `determine_resolve_level` for the code 2 (0x908a00, the decompiled lines 47 thru 63 and
    /// 188 thru 222, notes section 104.1). O(n) in the bonds.
    ///
    /// 1. With option 10050 off: 0 if `implied_zero_radius` (0x9171f0) is true. That function gives false for a
    ///    circle with no concentric point.
    /// 2. With an active count of 0 or less: 1.
    /// 3. With the manager globals byte +19 clear: the first active bond with the type `COINCIDENT`, or 1 if none.
    /// 4. 3 if `resolvable` (slot 165) of the node at the other end of that bond gives a code that is not 0, else 1.
    ///
    /// # Panics
    ///
    /// For a concentric point (`concentric_point`, then `all_coincident_to`) and for the byte +19 set (the
    /// `to_circle_centre` loop): open items of task G.7.
    pub(super) fn circle_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        if !self.globals.options.flag(ALLOW_ZERO_RADIUS) {
            let concentric_point = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
                .into_iter()
                .any(|h| {
                    self.d_nodes[self.bonds[h].d_node].kind.0 == CONCENTRIC
                        && self.g_nodes[self.other_node(h)].geometry.kind == GeometryKind::POINT
                });
            assert!(
                !concentric_point,
                "implied_zero_radius (0x9171f0) of a circle with a concentric point comes with task G.7"
            );
        }
        let bonds = self.active_bonds(g);
        if bonds.is_empty() {
            return 1;
        }
        assert!(
            !self.globals.use_best_code,
            "the to_circle_centre loop of the circle rule (0x908a00) comes with task G.7"
        );
        let Some(&h) = bonds
            .iter()
            .find(|&&h| self.d_nodes[self.bonds[h].d_node].kind.0 == COINCIDENT)
        else {
            return 1;
        };
        let partner = self.other_node(h);
        if self.resolvable_code(partner) != 0 { 3 } else { 1 }
    }

    /// `DCM2_g_node::resolve_internal()` (slot 173, 0x8fed20): `DCM2_r_node::resolve` (slot 157, 0x942ae0) of the r
    /// node of each of the first (active count, read again after each node) radius bonds of +176, from the head.
    /// That function writes the status 11 into the slot of the apply-transforms state (`DCM2_s_node::set_status`).
    /// The r node of the slice has no variable (+128), thus no `DCM2_ap_node::passify`. O(n) in the radius bonds.
    pub(super) fn resolve_internal(&mut self, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let k = status_slot(self.globals.apply_state.0);
        let mut h = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(cur) = h else { break };
            let r = self.radius_bonds[cur].r_node;
            self.r_nodes[r].s_status[k] = RESOLVED;
            h = self.radius_bonds[cur].links.next();
            i += 1;
        }
    }

    /// The entry tests of the centre test of `resolve_level` for a circle (0x91618b thru 0x91649d, notes section
    /// 114.3). O(1).
    ///
    /// The code tests the bond of e1, then the bond of e2, as hc: `would_be_to_circle_centre(hc, g)`, and a
    /// `dim_end` of the other bond with an object at +24 (a help point). If no order passes, the code goes on at
    /// 0x914e33 with the effective types. The result is `true` if one order passes.
    pub(super) fn centre_test_reached(&self, g: Id<GNode>, e1: super::End, e2: super::End) -> bool {
        let bond_of = |e: super::End| {
            let [h1, h2] = self.d_nodes[e.d].bonds;
            if self.bonds[h1].g_node == g { h1 } else { h2 }
        };
        let help_point = |e: super::End| {
            let h = bond_of(e);
            let i = usize::from(self.d_nodes[e.d].bonds[0] != h);
            self.d_nodes[e.d].data.help_points[i]
        };
        (self.would_be_to_circle_centre(bond_of(e1), g) && help_point(e2))
            || (self.would_be_to_circle_centre(bond_of(e2), g) && help_point(e1))
    }

    /// The body of the loop over the bonds B of `resolve_level` for one d node b with no variable (0x9167f7 thru
    /// 0x916875 and 0x916d68 thru 0x916d90, notes section 114.3). O(1).
    ///
    /// `an_internal_equal_dimension` is false in the slice. With the manager globals byte +19 ("use best code")
    /// clear, only a point with two `COINCIDENT` bonds and a `TANGENT` b goes on to `constrained_directly_to`. With
    /// the byte set and the g2 globals byte +8 (correct s indices) clear, a `TANGENT` b goes to
    /// `level_0_tangent_supports` (0x913c00). The other cases do nothing.
    ///
    /// # Panics
    ///
    /// For the two cases that go on: `constrained_directly_to` and `level_0_tangent_supports` can give the level 1
    /// with `set_s_index(4)` (open items of task G.7).
    pub(super) fn tangent_tests(
        &self,
        g: Id<GNode>,
        b: Id<crate::system::nodes::DNode>,
        e1: super::End,
        e2: super::End,
    ) {
        if self.d_nodes[b].kind.0 != TANGENT {
            return;
        }
        if !self.globals.use_best_code {
            let coincident = |e: super::End| self.d_nodes[e.d].kind.0 == 6;
            if self.g_nodes[g].geometry.kind == GeometryKind::POINT && coincident(e1) && coincident(e2) {
                panic!("constrained_directly_to of the tangent tests of resolve_level (0x916dd2) comes with task G.7");
            }
            return;
        }
        if !self.globals.correct_s_indices_required {
            panic!("level_0_tangent_supports of the tangent tests of resolve_level (0x916860) comes with task G.7");
        }
    }

    /// The circle branch of `DCM2_g_node_data::move_supports` (0x90e85e thru 0x90e8d0, notes section 115.8). The
    /// caller moved the partner `c` to U. O(n) in the nodes that `unresolved_concentric_point` walks.
    ///
    /// If `c` is a circle (the types 2 and 12) with two active bonds, and the first bond is `TANGENT` and the second
    /// bond is `CONCENTRIC`, then `unresolved_concentric_point` finds a point. That point also goes to U, if it is
    /// resolvable now.
    pub(super) fn move_concentric_point(&mut self, p: Id<Partition>, c: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        if !is_circle(self.g_nodes[c].geometry.kind) || self.g_nodes[c].bond_counts.0[0] != 2 {
            return;
        }
        let bonds = self.active_bonds(c);
        let kind = |i: usize| self.d_nodes[self.bonds[bonds[i]].d_node].kind.0;
        if kind(0) != TANGENT || kind(1) != CONCENTRIC {
            return;
        }
        // `DCM2_auto_reset_flag` (0x90e8a0): the flag clears on each node at the end of the call.
        let mut flagged = Vec::new();
        if let Some(q) = self.unresolved_concentric_point(c, &mut flagged) {
            self.move_now_resolvable_to_unknown_list(p, q, unknown);
        }
    }

    /// `unresolved_concentric_point(g, F)` (0x90e530). The result is a point that is not resolved, in a chain of
    /// `CONCENTRIC` bonds (or bonds with the bit 1 of d +296) from `g`. O(n) in the nodes of the chain.
    ///
    /// A point (the type 0) with the internal status 1 is the result. Else the node gets the flag F, and each active
    /// bond of the node to an active pair bond of a point or a circle without F gives a recursive call. The first
    /// result that is not resolved is the result. The slice has no sets, thus `my_set` gives null.
    fn unresolved_concentric_point(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> Option<Id<GNode>> {
        if self.g_nodes[g].geometry.kind == GeometryKind::POINT && self.g_status(g) == STATUS_1 {
            return Some(g);
        }
        flagged.push(g);
        let list = self.g_nodes[g].bonds;
        let mut h = self.bond_lists[list].head();
        let mut i = 0;
        let mut n = self.g_nodes[g].bond_counts.0[0];
        while i < n {
            let Some(cur) = h else { break };
            h = self.bonds[cur].links.next();
            i += 1;
            let Some(pair) = self.bonds[cur].pair else { continue };
            if self.bonds[pair].passive {
                continue;
            }
            let other = self.bonds[pair].g_node;
            let kind = self.g_nodes[other].geometry.kind;
            if flagged.contains(&other) || !(is_circle(kind) || kind == GeometryKind::POINT) {
                continue;
            }
            let d = &self.d_nodes[self.bonds[cur].d_node];
            if d.kind.0 != CONCENTRIC && d.flags & D_IDENTITY == 0 {
                continue;
            }
            let found = self.unresolved_concentric_point(other, flagged);
            if let Some(q) = found
                && self.g_status(q) != RESOLVED
            {
                return Some(q);
            }
            n = self.g_nodes[g].bond_counts.0[0];
        }
        None
    }
}
