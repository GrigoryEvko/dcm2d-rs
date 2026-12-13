//! The symmetric pair: `DCM2_symmetric_pair` (0x238 bytes, vtable 0xe1f0e0, constructor 0xae4c80) (task B.4, part h).
//!
//! # The resolve
//!
//! Two geometries that a symmetry star connects resolve together. The resolvable test of one end
//! (`symmetric_pair_resolvable`, 0x920ce0) counts the active bonds of the two ends to other nodes, and gives the code
//! 8 for two points with one row for each bond. The resolve of that end (`symmetric_pair_resolve`, 0x918b10) makes a
//! g node of the type 23 (`NOT_GEOMETRY`) at the head of the resolved list: the pair. The supports of the pair are
//! the active bonds of the end and of its star partner that do not go to the end. The resolve of the pair
//! (`resolve_pair`, 0xae4400) calculates the root from the supports, resolves the two ends and the star, and gives
//! each end the pair as its computing object.
//!
//! # The class
//!
//! [`SYMMETRIC_PAIR_G_SLOTS`] gives the slots of the class that differ from `DCM2_g_node`, measured with `gdb` in the
//! vtable of the loaded library. The base class `DCM2_star_set_base` gives the slots 367 to 370.

use std::collections::HashSet;

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::resolve::RESOLVED;
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::construct::points_lines::two_bonds::{t_1d_1a, t_2d};
use crate::construct::points_lines::{r_p_l, t_l_p_translate, t_p_l};
use crate::construct::symmetry_star::{r_sym_lla_d, r_sym_lld_a, r_sym_pp_d};
use crate::measure::residual::d_node_effective_value;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::dimension::DimensionData;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list, nodes_of};
use crate::model::status::{NodeStatus, TStatus};
use crate::model::transform::Transform2d;
use crate::model::view::{ApplyState, ViewModelMode, view_state};

/// The internal status `UNDER_DEF` (13) that `restore_graph` writes.
const UNDER_DEF: i32 = 13;

/// The slots of `DCM2_symmetric_pair` (0xe1f0e0) that differ from the g node vtable `DCM2_g_node` (0xe0cb18), without
/// the destructors and the export functions (357 to 363): the slot, the function, and its address. Measured with
/// `gdb` in the vtables of the loaded library.
pub const SYMMETRIC_PAIR_G_SLOTS: &[(u16, &str, u32)] = &[
    (21, "DCM2_symmetric_pair::erase", 0xae_2560),
    (38, "DCM2_symmetric_pair::support_h_nodes", 0xae_2f50),
    (39, "DCM2_symmetric_pair::find_root_number", 0xae_2970),
    (40, "DCM2_symmetric_pair::compute_root", 0xae_34b0),
    (55, "DCM2_symmetric_pair::system", 0xae_24c0),
    (57, "DCM2_symmetric_pair::non_application_node", 0xae_24d0),
    (58, "DCM2_symmetric_pair::computing_object_type", 0xae_4d50),
    (72, "DCM2_symmetric_pair::not_changed", 0xae_25b0),
    (73, "DCM2_symmetric_pair::reset_not_changed_transforms", 0xae_2580),
    (74, "DCM2_symmetric_pair::not_consistent", 0xae_3090),
    (121, "DCM2_symmetric_pair::my_symmetric_pair", 0xae_4d60),
    (185, "DCM2_symmetric_pair::compute", 0xae_4080),
    (186, "DCM2_symmetric_pair::restore_graph", 0xae_33c0),
    (188, "DCM2_symmetric_pair::apply_internal", 0xae_32a0),
    (213, "DCM2_symmetric_pair::passify_transient_bonds", 0xae_2dd0),
    (214, "DCM2_symmetric_pair::activate_transient_bonds", 0xae_24e0),
    (221, "DCM2_symmetric_pair::enter_lc_subdiag", 0x67_0b30),
    (318, "DCM2_symmetric_pair::generate_foa_data", 0x53_47d0),
    (367, "DCM2_symmetric_pair::root_support", 0xae_2ef0),
    (368, "DCM2_symmetric_pair::compute_support", 0xae_2c20),
    (369, "DCM2_symmetric_pair::solve_geometry", 0xae_2e90),
    (370, "DCM2_symmetric_pair::make_equal_radius", 0xae_2bc0),
];

/// The mask of the geometry type bit (+28) of the star partner that makes `symmetric_pair_resolvable` give 0.
const PARTNER_TYPE_BITS: u32 = 0x400_0380;
/// The d node types 15, 24, and 41 (the mask 0x20001008000 of `symmetric_pair_resolvable`).
const REJECTED_TYPES: u64 = 0x200_0100_8000;
/// The limit of the absolute dot product of the two fixed directions in `coupled_angles` (the qword at 0xb89f20)
const COUPLED_ANGLE_LIMIT: f64 = 0.2;

/// Panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The data of a `DCM2_symmetric_pair` (+528 thru +561).
#[derive(Clone, Debug)]
pub struct SymmetricPairData {
    /// The supports (+528, the count at +536): `initialise_from_h_stack` (0xae47b0) copies them in the order of the
    /// pushes of `get_symmetric_pair_bonds`, without the `EQUAL_RADIUS` between the two ends.
    pub supports: Vec<Id<Bond>>,
    /// The symmetry star (+544)
    pub star: Id<GNode>,
    /// The `EQUAL_RADIUS` (12) d node between the two ends (+552), or `None`
    pub equal_radius: Option<Id<DNode>>,
    /// The byte +560: a support goes between the two ends. That support is the first support.
    pub between: bool,
    /// The byte +561: the first support is on a line, and the pair has three supports.
    pub line_three: bool,
}

/// A support of `symmetric_pair_resolve_level` (0x91c260): the arrays at `rsp+190h` (the node of the bond), `rsp+1C0h`
/// (the d node), and `rsp+130h` (the other node, or the axis for a support to the star partner or to the node itself).
/// The array at `rsp+160h` (`DCM2_h_node::graph_node`) gives the same nodes in the port.
#[derive(Clone, Copy, Debug)]
struct PairSupport {
    /// The node of the bond
    own: Id<GNode>,
    /// The d node of the bond
    d: Id<DNode>,
    /// The other node, or the axis
    other: Id<GNode>,
}

/// The counts of `symmetric_pair_resolvable` (0x920ce0): the four dwords of the local block at `rsp+60h`.
#[derive(Clone, Copy, Default, Debug)]
struct PairCounts {
    /// The counted bonds
    bonds: i32,
    /// The sum of the rows (slot 64) of the counted bonds
    rows: i32,
    /// The counted bonds whose d node is an angle (slot 204)
    angles: i32,
    /// The counted `EQUAL_RADIUS` (12) bonds that are not angles
    equal_radii: i32,
}

impl<F: Application> System<F> {
    /// The data of a symmetric pair.
    ///
    /// # Panics
    ///
    /// If `pair` is not a symmetric pair.
    #[must_use]
    pub fn pair_data(&self, pair: Id<GNode>) -> &SymmetricPairData {
        self.g_nodes[pair]
            .symmetric_pair
            .as_deref()
            .expect("a symmetric pair has its data (+528 thru +561)")
    }

    /// The stop of a generic g node function at a slot that `DCM2_symmetric_pair` overrides
    /// ([`SYMMETRIC_PAIR_G_SLOTS`]): the status walks of a compute that fails call the slots 72, 73, and 74 of the
    /// node. O(k) in the rows of the table.
    ///
    /// # Panics
    ///
    /// If `g` is a symmetric pair and the class overrides `slot`: task B.4.
    pub fn stop_at_pair_slot(&self, g: Id<GNode>, slot: u16) {
        self.stop_at_ladder_set_slot(g, slot);
        if self.g_nodes[g].symmetric_pair.is_none() {
            return;
        }
        if let Some(&(_, name, address)) = SYMMETRIC_PAIR_G_SLOTS.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of a symmetric pair) comes with task B.4");
        }
    }

    /// The active bond of `g` whose d node has the type 40 (`SYMMETRY`), and the graph node of its star partner, in
    /// the first loop of `symmetric_pair_resolvable` (0x920ce0, decompiled lines 98 to 115). O(b) in the active
    /// bonds.
    ///
    /// The result is `None` for a second bond of the type 40, and for a bond of another type whose d node depends on
    /// an inequality (bit 0 of the v node flag word +228, [`DNode::depends_on_inequality`]).
    fn pair_star_bond(&self, g: Id<GNode>) -> Option<(Id<GNode>, Id<DNode>)> {
        let mut found = None;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::SYMMETRY {
                if self.d_nodes[d].depends_on_inequality {
                    return None;
                }
                continue;
            }
            if found.is_some() {
                return None;
            }
            let star = self.star_of_d(d).expect("a type 40 d node has its symmetry star");
            let partner = self
                .star_partner_of(star, g)
                .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)");
            found = Some((partner, d));
        }
        found
    }

    /// The count loop of `symmetric_pair_resolvable` over the active bonds of `node` (decompiled lines 172 to 290 for
    /// `this`, and 294 to 420 for the star partner). `other` is the other end. The result is `false` for a bond that
    /// makes the pair not resolvable. O(b) in the active bonds.
    ///
    /// A d node in `flagged` (the `DCM2_auto_reset_flag` of the original) does not count again. A type 40 bond must
    /// have `other` as its star partner. The types 15, 24, 41, 47, 48, and a d node with bit 0 of +296 give `false`.
    /// An `EQUAL_RADIUS` (12) from a node that is not a fixed-radius circle to `other` does not count. For each other
    /// bond, a d node that depends on an inequality (bit 0 of +228, decompiled lines 199 and 321), a help point (`n_help_points`) with an ellipse at the other end, slot 79 (`a_pgm_loop_spoke_d_node`,
    /// `false` for a d node of the port), and the type 71 give `false`. Then the bond counts and goes on the stack.
    fn pair_count_bonds(
        &self,
        node: Id<GNode>,
        other: Id<GNode>,
        counts: &mut PairCounts,
        stack: &mut Vec<Id<Bond>>,
        flagged: &mut Vec<Id<DNode>>,
    ) -> bool {
        let fixed_radius = self.geometry(node).kind.0 == 12;
        for h in self.active_bonds(node) {
            let d = self.bonds[h].d_node;
            if flagged.contains(&d) {
                continue;
            }
            let t = self.d_nodes[d].kind.0;
            if t == 40 {
                let star = self.star_of_d(d).expect("a type 40 d node has its symmetry star");
                if self.star_partner_of(star, node) != Some(other) {
                    return false;
                }
                continue;
            }
            let rejected = u32::try_from(t).is_ok_and(|b| b <= 41 && REJECTED_TYPES & (1 << b) != 0);
            if rejected || matches!(t, 47 | 48) || self.d_nodes[d].flags & 1 != 0 {
                return false;
            }
            if t == 12 && !fixed_radius && self.other_node(h) == other {
                continue;
            }
            if self.d_nodes[d].depends_on_inequality {
                return false;
            }
            let help = self.d_nodes[d].data.help_points.contains(&true);
            if help && self.geometry(self.other_node(h)).kind.0 == 3 {
                return false;
            }
            if t == 71 {
                return false;
            }
            counts.bonds += 1;
            counts.rows += self.d_nodes[d].rows;
            if matches!(t, 1 | 4 | 5 | 63) {
                counts.angles += 1;
            } else if t == 12 {
                counts.equal_radii += 1;
            }
            stack.push(h);
            flagged.push(d);
        }
        true
    }

    /// Step 2 of [`Self::symmetric_pair_resolvable`] (decompiled lines 127 to 160): `true` if a DISTANCE bond of
    /// `g` makes the pair of the dragged ends not resolvable. O(n + b) in the identicals of `g`.
    ///
    /// `store_all_active(0, stack, null)` (0x5ea880, [`Self::store_active_bonds_of_kind`]) gives the active DISTANCE
    /// bonds of `g`, and the loop reads them from the top of the stack. A bond whose other node has an identity
    /// class (+144) more than 0 and equal to the class of the star partner gives `true` if its d node is not an
    /// internal equal distance, is not renormalised (slot 82, [`Self::d_directed`]), and has no variable (+128).
    /// The tests read no state, thus the sequence of the loop has no effect.
    fn pair_dragged_distance(&self, g: Id<GNode>, partner: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::DISTANCE, None, &mut stack);
        let class = self.g_nodes[partner].identity_class;
        stack.iter().rev().any(|&h| {
            let d = self.bonds[h].d_node;
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0
                && other == class
                && !self.an_internal_equal_distance(d)
                && !self.d_directed(d)
                && !self.dimension_has_variable(d)
        })
    }

    /// `DCM2_g_node::symmetric_pair_resolvable()` (0x920ce0). The result is the code 8 (`symmetric_pair_resolve`), 9
    /// (`position_only_symmetric_pair_resolve`), or 0. O(b) in the active bonds of the two ends.
    ///
    /// 1. The node has one active type 40 bond and no other active bond whose d node depends on an inequality (bit 0
    ///    of +228), and its star partner P (the graph node of slot 277) is movable (slot
    ///    94), has no active cf, and has no type bit of 0x4000380.
    /// 2. If the node or P is dragged directly (`being_dragged_directly(false)`), a DISTANCE bond of the node to the
    ///    identity class of P gives 0 (`pair_dragged_distance`).
    /// 3. The count loop on the node (with P as the other end), then on P (with the node as the other end):
    ///    `pair_count_bonds`. A d node counts one time.
    /// 4. The type 40 d node with one row and the centre component (slot 304) on a line: the counts of the bonds,
    ///    of the rows, and of the angles decrease by 1 (the qword at 0xb89a28 is two dwords −1).
    /// 5. `coupled_constraints` of the util (0x9237e0, `coupled_constraints_of`) gives 0 if it is `true`. Then
    ///    `pair_coupled_angles` of the stack (`DCM2_resolving_util::coupled_angles`, 0x923c00). Measured with `gdb` in
    ///    the CAD model of the seed 838 (size 30): a point with a variable DISTANCE whose variable is in an equation
    ///    gives 0.
    /// 6. More than one angle: the code 9 for a line with one row more than the angles, else 0.
    /// 7. More than one `EQUAL_RADIUS`, a bond with more than one row, or more rows than the freedoms (+136) give 0.
    /// 8. A circle (the types 2 and 12) adds the active radius bonds (+176) of the two ends and their fixed-radius
    ///    circles: the code 8 needs a sum of 1 or less with the `EQUAL_RADIUS` bonds, and of 3 or less with the
    ///    rows. Each other type gives 8.
    #[must_use]
    pub fn symmetric_pair_resolvable(&self, g: Id<GNode>) -> i32 {
        let Some((partner, d40)) = self.pair_star_bond(g) else {
            return 0;
        };
        if self.unmovable(partner) || self.geometry(partner).type_bit & PARTNER_TYPE_BITS != 0 {
            return 0;
        }
        if (self.being_dragged_directly(g, false) || self.being_dragged_directly(partner, false))
            && self.pair_dragged_distance(g, partner)
        {
            return 0;
        }
        let mut counts = PairCounts::default();
        let mut stack = Vec::new();
        let mut flagged = Vec::new();
        if !self.pair_count_bonds(g, partner, &mut counts, &mut stack, &mut flagged)
            || !self.pair_count_bonds(partner, g, &mut counts, &mut stack, &mut flagged)
        {
            return 0;
        }
        let kind = self.geometry(g).kind.0;
        let rigid = self.g_nodes[self.star_of_d(d40).expect("the star of the type 40 d node")]
            .rigid_star
            .expect("a symmetry star is a rigid star");
        if self.d_nodes[d40].rows == 1 && rigid.active_centre() && kind == 1 {
            // The qword at 0xb89a28 is the pair (−1, −1) of dwords.
            counts.bonds -= 1;
            counts.rows -= 1;
            counts.angles -= 1;
        }
        // `load_bonds` (0x922cf0) pushes the bonds from the top of the stack: the util stack has the opposite sequence.
        let util: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        // `DCM2_resolving_util::coupled_constraints` (0x9237e0) of the util reads its bond array from the top.
        if self.coupled_constraints_of(util.iter().rev().copied()) || self.pair_coupled_angles(&util, d40) {
            return 0;
        }
        if counts.angles > 1 {
            return if kind == 1 && counts.rows - counts.angles == 1 {
                9
            } else {
                0
            };
        }
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        if counts.equal_radii > 1 || counts.bonds != counts.rows || freedoms < counts.rows {
            return 0;
        }
        if kind != 12 && kind != 2 {
            return 8;
        }
        let radial = |x: Id<GNode>| {
            let node = &self.g_nodes[x];
            if node.radius_bonds.is_some() {
                node.radius_bond_counts.0[0]
            } else {
                0
            }
        };
        let sum = radial(g) + radial(partner) + i32::from(self.geometry(partner).kind.0 == 12) + i32::from(kind == 12);
        if sum + counts.equal_radii <= 1 && sum + counts.rows <= 3 {
            8
        } else {
            0
        }
    }

    /// `DCM2_g_node::star_set_resolvable(alt)` (0x921840), the first call of `locally_resolvable` (0x9095e0), which
    /// gives its own alt. The result is a resolvable code, or 0. O(n · (n + b)) in the nodes of the ladder.
    ///
    /// 1. An unmovable node (slot 94), a node with an active cf (0 in the port), and a node of a type other than 0, 1,
    ///    2, and 12 give 0 at once.
    /// 2. A code of [`Self::symmetric_pair_resolvable`] that is not 0 writes `g` into the alt, and is the result.
    /// 3. The node E is `g` with no alt. With an alt, E is the end of the chain of `g` ([`Self::end_of_chain`]), which
    ///    goes into the alt.
    /// 4. [`Self::ladder_resolved_set_resolvable`] of E with the kind and the bond type of [`Self::ladder_types`]. A
    ///    code that is not 0 is the result, and E gets the set kind in its set bond type (+292). E of a type other than
    ///    0, 1, 2, and 12 gets no test.
    /// 5. Else [`Self::rigid_star_rearrangement_resolvable`].
    pub fn star_set_resolvable(&mut self, g: Id<GNode>, alt: Option<&mut Id<GNode>>) -> i32 {
        let kind = self.geometry(g).kind.0;
        if self.unmovable(g) || (kind > 2 && kind != 12) {
            return 0;
        }
        let code = self.symmetric_pair_resolvable(g);
        if code != 0 {
            if let Some(a) = alt {
                *a = g;
            }
            return code;
        }
        let (along, set_kind) = self.ladder_types(g);
        let mut alt = alt;
        let end = match alt.as_deref_mut() {
            None => Some(g),
            Some(a) => {
                let end = self.end_of_chain(g, along, set_kind);
                if let Some(e) = end {
                    *a = e;
                }
                end
            }
        };
        // Decompiled lines 125 to 144 and 409 to 448: E of a type other than 0, 1, 2, and 12 gets no ladder test. A
        // ladder code writes the set kind into +292 of E (0x921ec4 with no alt, 0x92201f with an alt).
        let end = end.filter(|&e| matches!(self.geometry(e).kind.0, 0..=2 | 12));
        if let Some(e) = end {
            let (along, set_kind) = self.ladder_types(e);
            let code = self.ladder_resolved_set_resolvable(e, set_kind, along);
            if code != 0 {
                self.g_nodes[e].set_bond_type = set_kind;
                return code;
            }
        }
        self.rigid_star_rearrangement_resolvable(g, alt)
    }

    /// The walk of `DCM2_end_of_chain` in `star_set_resolvable` (0x921840, decompiled lines 146 to 406). The result is
    /// the end of the chain, or `None`. O(n + b) in the nodes of the walk.
    ///
    /// A fixed set of `g` ([`Self::fixed_set_node`]) gives `None`. Else `g` gets the node flag, and the walk is a
    /// stack of items (a node and a count) with `(g, 0)` at the start. The walk pops the top item:
    ///
    /// 1. A fixed set of the node of the item gives `None`. The original asks `fixed_set` of `g` again for the first
    ///    item (0x921ce2).
    /// 2. A found flag of [`Self::find_end_and_update_n_external_bonds`] (with the count of the item) gives its end.
    /// 3. Else the bonds of that function, from the last to the first (decompiled lines 241 to 372): a bond with no
    ///    bond flag whose star (slot 280, `rigid_star_node`) is active (`DCM2_rigid_star_node::active_star`, 0x9319e0:
    ///    the six bonds of the three star d nodes are active) gets the bond flag. Then its star partner
    ///    (`DCM2_h_node::star_partner`) with no node flag gets the node flag, and goes onto the stack with the count
    ///    after step 2.
    ///
    /// An empty stack gives `None`. The flags are reset at the end and have no other effect. O(n + b) in the nodes
    /// and the bonds of the walk.
    ///
    /// # Panics
    ///
    /// For a ladder bond whose d node is not a star d node of a rigid star, and for the panics of
    /// [`Self::find_end_and_update_n_external_bonds`].
    #[must_use]
    pub fn end_of_chain(&self, g: Id<GNode>, along: u32, set_kind: i32) -> Option<Id<GNode>> {
        if self.fixed_set_node(g, None).is_some() {
            return None;
        }
        let mut flagged_nodes = std::collections::HashSet::from([g]);
        let mut flagged_bonds = std::collections::HashSet::new();
        let mut stack = vec![(g, 0)];
        while let Some((node, mut count)) = stack.pop() {
            if self.fixed_set_node(node, None).is_some() {
                return None;
            }
            let (found, end, bonds) = self.find_end_and_update_n_external_bonds(node, along, set_kind, &mut count);
            if found {
                return end;
            }
            for &h in bonds.iter().rev() {
                if flagged_bonds.contains(&h) || !self.active_star(h) {
                    continue;
                }
                flagged_bonds.insert(h);
                let star = self
                    .star_of_d(self.bonds[h].d_node)
                    .expect("a ladder bond is a bond of a star d node (slot 280)");
                let partner = self
                    .star_partner_of(star, self.bonds[h].g_node)
                    .expect("an end of a rigid star has a partner (DCM2_h_node::star_partner)");
                if flagged_nodes.insert(partner) {
                    stack.push((partner, count));
                }
            }
        }
        None
    }

    /// `DCM2_rigid_star_node::active_star()` (0x9319e0) of the star of the d node of `h` (slot 280): the two bonds of
    /// each of the three star d nodes are active (h +52 is 0). O(1).
    ///
    /// # Panics
    ///
    /// If the d node of `h` is not a star d node of a rigid star.
    fn active_star(&self, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let star = self
            .star_of_d(d)
            .filter(|&star| self.g_nodes[star].rigid_star.is_some())
            .unwrap_or_else(|| panic!("active_star (0x9319e0) of the d node {d:?}, which has no rigid star"));
        self.star_d_nodes(star)
            .into_iter()
            .all(|x| self.d_nodes[x].bonds.iter().all(|&b| !self.bonds[b].passive))
    }

    /// `DCM2_resolving_util::coupled_angles(d)` (0x923c00) of the util stack `stack` (the top is the last item).
    /// O(b²) in the bonds.
    ///
    /// 1. A = slot 287 of `d` ([`Self::symmetry_axis`]).
    /// 2. The outer loop reads the stack from the top. A COINCIDENT (6) bond from a point P1 (the type 0) to a line L1
    ///    starts the inner loop on the bonds after it.
    /// 3. The inner loop looks for a COINCIDENT bond from a point P2 to a line L2 that is parallel to L1
    ///    (`DCM2_g_node::parallel`, [`Self::same_parallel_class`]). P2 must not be in the identity class (+144) of P1,
    ///    if that class is more than 0.
    /// 4. For such a bond: if A has no fixed direction ([`Self::fixed_direction`]), the result is `false`. If L1 has
    ///    no fixed direction, or if the absolute dot product of the two directions is more than 0.2 (the qword at
    ///    0xb89f20), the outer loop continues after P1. Else the result is `true`.
    ///
    /// With no such pair, the result is `false` (`xor eax, eax` at 0x923c84).
    ///
    /// # Panics
    ///
    /// If step 4 reads A and `d` has no axis (the original reads a null node).
    pub(crate) fn pair_coupled_angles(&self, stack: &[Id<Bond>], d: Id<DNode>) -> bool {
        let axis = self.symmetry_axis(d);
        let bonds: Vec<Id<Bond>> = stack.iter().rev().copied().collect();
        let point_on_line = |h: Id<Bond>| {
            let (point, line) = (self.bonds[h].g_node, self.other_node(h));
            let found = self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::COINCIDENT
                && self.geometry(point).kind == GeometryKind::POINT
                && self.geometry(line).kind == GeometryKind::LINE;
            found.then_some((point, line))
        };
        let mut i = 0;
        'outer: while i < bonds.len() {
            let h = bonds[i];
            i += 1;
            let Some((p1, l1)) = point_on_line(h) else {
                continue;
            };
            let class = self.g_nodes[p1].identity_class;
            for &h2 in &bonds[i..] {
                let Some((p2, l2)) = point_on_line(h2) else {
                    continue;
                };
                if (class > 0 && class == self.g_nodes[p2].identity_class) || !self.same_parallel_class(l2, l1) {
                    continue;
                }
                let axis = axis.unwrap_or_else(|| {
                    panic!("fixed_direction of the null axis of the d node {d:?} in coupled_angles (0x923c00)")
                });
                let Some(u) = self.fixed_direction(axis) else {
                    return false;
                };
                let Some(v) = self.fixed_direction(l1) else {
                    continue 'outer;
                };
                // `comisd` with `ja` (0x923d9a): a NaN product gives `true`.
                if u.dot(v).abs() > COUPLED_ANGLE_LIMIT {
                    continue 'outer;
                }
                return true;
            }
        }
        false
    }

    /// Slot 287 of a d node (`symmetry_axis`). O(1).
    ///
    /// - A SYMMETRIC d node (`DCM2_symmetric_d_node::symmetry_axis`, 0x269320): the axis (+312).
    /// - Each other d node (`DCM2_d_node::symmetry_axis`, 0x287d00): slot 281 (`star_third_node`), which is the third
    ///   end of the star for a star d node, and null for a plain d node.
    #[must_use]
    pub fn symmetry_axis(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        if self.d_nodes[d].kind == ConstraintKind::SYMMETRIC {
            return self.d_nodes[d].extra[0];
        }
        self.star_of_d(d).map(|star| self.star_third_node(star))
    }

    /// `DCM2_g_node::fixed_direction(&v)` (0x5ed5a0): the direction of a line `g` that has a fixed angle. O(n + b) in
    /// the walk of `angle_to_fixed`.
    ///
    /// `g` must be a line, and F = `angle_to_fixed(null, false)` ([`Self::angle_to_fixed`]) must not be null. If `g`
    /// and F are parallel ([`Self::same_parallel_class`]), the direction is slot 172 of the geometry of F
    /// (`direction(true, true)`). If they are perpendicular (`DCM2_g_node::perpendicular`), the direction (x, y) of F
    /// gives (y, −x). Else `None`.
    #[must_use]
    pub fn fixed_direction(&self, g: Id<GNode>) -> Option<Vec2> {
        if self.geometry(g).kind != GeometryKind::LINE {
            return None;
        }
        let fixed = self.angle_to_fixed(g)?;
        let view = self.bond_globals().view;
        if self.same_parallel_class(g, fixed) {
            return Some(self.bond_geometry(fixed).direction(&view));
        }
        if !self.perpendicular(g, fixed) {
            return None;
        }
        let u = self.bond_geometry(fixed).direction(&view);
        Some(Vec2::new(u.y, -u.x))
    }

    /// `DCM2_g_node::get_symmetric_pair_bonds(stack, &d, a3, a4)` (0x918790). The result is the stack (the top is
    /// the last item) and the last type 40 d node of the active bonds of `g`. O(b) in the active bonds of the two
    /// ends.
    ///
    /// The active bonds of `g` from the head: a type 40 bond gives the d node and the star partner. Each other bond
    /// goes on the stack if `a3` is set or its d node is not an angle (slot 204), and if `a4` is set or its type is
    /// not 12. Then the active bonds of the star partner, with the same tests, and only the bonds that do not go to
    /// `g`. The original reads the active count again after each bond.
    #[must_use]
    pub fn get_symmetric_pair_bonds(&self, g: Id<GNode>, a3: bool, a4: bool) -> (Vec<Id<Bond>>, Option<Id<DNode>>) {
        let keep = |s: &Self, d: Id<DNode>| {
            let t = s.d_nodes[d].kind.0;
            (a3 || !matches!(t, 1 | 4 | 5 | 63)) && (a4 || t != 12)
        };
        let mut stack = Vec::new();
        let (mut d40, mut partner) = (None, None);
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                let star = self.star_of_d(d).expect("a type 40 d node has its symmetry star");
                partner = self.star_partner_of(star, g);
                d40 = Some(d);
            } else if keep(self, d) {
                stack.push(h);
            }
        }
        if let Some(p) = partner {
            for h in self.active_bonds(p) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].kind != ConstraintKind::SYMMETRY && keep(self, d) && self.other_node(h) != g {
                    stack.push(h);
                }
            }
        }
        (stack, d40)
    }

    /// `DCM2_g_node::symmetric_pair_resolve_level()` (0x91c260) for the codes 8 and 9. O(b) in the active bonds,
    /// with a `resolvable` call for each test.
    ///
    /// The stack of [`Self::get_symmetric_pair_bonds`] with `a3` = (+288 ≠ 9) and `a4` = `false`, and the axis A of
    /// the type 40 d node (slot 287, `symmetry_axis`). For each item from the top: the node of the bond, its d node,
    /// and the other node. A support from the star partner P, or to P or to the node itself, makes the item valid,
    /// and a support to P or to the node gets A as its other node. With no valid item, the level is 0.
    ///
    /// One item: the level is 3 if slot 165 (`resolvable(null, null, true, null)`) of the other node or of A is not
    /// 0, else 1. The original asks the two in this sequence and stops at the first that is not 0.
    ///
    /// # Panics
    ///
    /// For two or three items (`bad_symmetric_supports`, `stack_rigid_supports`, and the line tests): task B.4.
    pub fn symmetric_pair_resolve_level(&mut self, g: Id<GNode>) -> i32 {
        let a3 = self.g_nodes[g].resolvable_type != 9;
        let (stack, d40) = self.get_symmetric_pair_bonds(g, a3, false);
        let d40 = d40.expect("symmetric_pair_resolve_level (0x91c260) needs a type 40 bond");
        let star = self.star_of_d(d40).expect("a type 40 d node has its symmetry star");
        let axis = self.star_third_node(star);
        let partner = self
            .star_partner_of(star, g)
            .expect("an end of a symmetry star has a partner");
        let mut valid = false;
        let mut supports = Vec::with_capacity(stack.len());
        for &h in stack.iter().rev() {
            let (own, other) = (self.bonds[h].g_node, self.other_node(h));
            valid |= own == partner;
            let other = if other == partner || other == g {
                valid = true;
                axis
            } else {
                other
            };
            supports.push(PairSupport {
                own,
                d: self.bonds[h].d_node,
                other,
            });
        }
        if !valid {
            return 0;
        }
        match supports[..] {
            [s] => {
                if self.resolvable_code(s.other) != 0 || self.resolvable_code(axis) != 0 {
                    3
                } else {
                    1
                }
            }
            [s0, s1] => self.pair_level_two(g, axis, [s0, s1]),
            [s0, s1, s2] => self.pair_level_three(g, axis, [s0, s1, s2]),
            _ => 0,
        }
    }

    /// The level of [`Self::symmetric_pair_resolve_level`] with three supports (decompiled lines 178 thru 299 and
    /// the label 32). O(b) in the bonds, with a `resolvable` call for each test.
    ///
    /// - A line: the types of the three d nodes (PARALLEL or PERPENDICULAR, and slot 204, `angle`) must agree with
    ///   [`Self::three_line_supports`], and the line must be parallel to the axis A (the parallel classes).
    /// - A circle (the types 2 and 12): no pair of the other nodes may be bad (`bad_symmetric_supports` of the
    ///   supports 0 and 1, 0 and 2, and 1 and 2, [`Self::bad_symmetric_supports`]).
    /// - Each other type gives 0.
    ///
    /// Then the level is 2 − slot 94 (`unmovable`) of A if slot 165 (`resolvable(null, null, true, null)`) of the
    /// three other nodes and of A is 0, and slot 94 of the three other nodes is true (the original asks in this
    /// sequence and stops at the first that fails). Else the level is 2.
    fn pair_level_three(&mut self, g: Id<GNode>, axis: Id<GNode>, s: [PairSupport; 3]) -> i32 {
        let kind = self.geometry(g).kind;
        if kind == GeometryKind::LINE {
            if !self.three_line_supports(g, axis, [s[0].d, s[1].d, s[2].d]) {
                return 0;
            }
        } else if matches!(kind, GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE) {
            for (a, b, own) in [(0, 1, 0), (0, 2, 0), (1, 2, 1)] {
                let flag = !self.pair_same_class(s[own].own, s[b].other);
                if self.bad_symmetric_supports(s[a].other, s[b].other, axis, flag) {
                    return 0;
                }
            }
        } else {
            return 0;
        }
        let o = [s[0].other, s[1].other, s[2].other];
        if self.resolvable_code(o[0]) == 0
            && self.resolvable_code(o[1]) == 0
            && self.resolvable_code(o[2]) == 0
            && self.resolvable_code(axis) == 0
            && o.iter().all(|&x| self.unmovable(x))
        {
            2 - i32::from(self.unmovable(axis))
        } else {
            2
        }
    }

    /// The test of the three d nodes `d` of [`Self::pair_level_three`] for a line `g` (decompiled lines 236 thru
    /// 299). P(d) is a PARALLEL or a PERPENDICULAR (the types 4 and 5), and S(d) is slot 204 (`angle`, the types 1,
    /// 4, 5, and 63). The decompiled flags v30, v31, and v33 follow the original. Three P give `false`. The result is
    /// `true` if v30, v31, and v33 are set at the end and `g` is parallel to the axis (the parallel classes). O(1).
    fn three_line_supports(&self, g: Id<GNode>, axis: Id<GNode>, [d0, d1, d2]: [Id<DNode>; 3]) -> bool {
        /// The labels of the decompiled text after the tests of d0 and d1
        enum Next {
            /// The label 69 (the test of S(d2))
            L69,
            /// The label 77
            L77,
            /// The label 80
            L80,
        }
        let p = |d: Id<DNode>| matches!(self.d_nodes[d].kind.0, 4 | 5);
        let (mut v30, mut v31, mut v33) = (false, false, false);
        let next = if p(d0) {
            v30 = true;
            if p(d1) {
                if p(d2) {
                    return false;
                }
                v33 = true;
                Next::L69
            } else {
                Next::L80
            }
        } else if self.d_angle(d0) {
            // v30 is S(d0), and then 0 on the way to the label 80.
            if p(d1) { Next::L77 } else { Next::L80 }
        } else {
            v31 = true;
            if p(d1) { Next::L77 } else { Next::L80 }
        };
        let l69 = match next {
            Next::L69 => true,
            Next::L80 => {
                v31 |= !self.d_angle(d1);
                if p(d2) {
                    if !v30 {
                        return false;
                    }
                    (v30, v33) = (true, true);
                    false
                } else {
                    v33 = false;
                    true
                }
            }
            Next::L77 => {
                v30 = true;
                if p(d2) {
                    v33 = true;
                    false
                } else {
                    v33 = false;
                    true
                }
            }
        };
        if l69 {
            v31 |= !self.d_angle(d2);
        }
        v33 && v30 && v31 && self.same_parallel_class(g, axis)
    }

    /// The level of [`Self::symmetric_pair_resolve_level`] with two supports (decompiled lines 300 thru 405, then the
    /// rigid supports of [`Self::pair_level_rigid`] and the label 61 of [`Self::pair_level_61`]). O(b) in the bonds.
    ///
    /// 1. `bad_symmetric_supports(O0, O1, A, f)` with f false only if the node of the support 0 and O1 have the same
    ///    positive identity class. If `g`, O0, and O1 are lines, a bad pair is the valid case. Else a bad pair gives 0.
    /// 2. A d node with a variable (+128) or an internal equal dimension gives 2.
    /// 3. A d node whose effective type (slot 155) is not 0: the label 61 if slot 165 of O0, of O1 (if it is not O0),
    ///    or of A is not 0. Else 1.
    /// 4. Else [`Self::pair_level_rigid`].
    fn pair_level_two(&mut self, g: Id<GNode>, axis: Id<GNode>, s: [PairSupport; 2]) -> i32 {
        let (o0, o1) = (s[0].other, s[1].other);
        let flag = !self.pair_same_class(s[0].own, o1);
        let bad = self.bad_symmetric_supports(o0, o1, axis, flag);
        let line = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE;
        let valid = if line(g) && line(o0) && line(o1) { bad } else { !bad };
        if !valid {
            return 0;
        }
        let (d0, d1) = (s[0].d, s[1].d);
        if self.dimension_has_variable(d0)
            || self.dimension_has_variable(d1)
            || self.an_internal_equal_dimension(d0)
            || self.an_internal_equal_dimension(d1)
        {
            return 2;
        }
        if self.d_effective_type(d0) != ConstraintKind::DISTANCE
            || self.d_effective_type(d1) != ConstraintKind::DISTANCE
        {
            let resolvable = self.resolvable_code(o0) != 0
                || (o0 != o1 && self.resolvable_code(o1) != 0)
                || self.resolvable_code(axis) != 0;
            return if resolvable { self.pair_level_61(g, s) } else { 1 };
        }
        self.pair_level_rigid(g, axis, s)
            .unwrap_or_else(|| self.pair_level_61(g, s))
    }

    /// The label 61 of [`Self::symmetric_pair_resolve_level`] with two supports: 3 if O0 and O1 are lines, or if `g`
    /// is a line with two COINCIDENT supports whose nodes have the same positive identity class, or if the d node of
    /// the support 0 is an angle (slot 204). Else 2 plus slot 204 of the d node of the support 1. O(1).
    fn pair_level_61(&self, g: Id<GNode>, s: [PairSupport; 2]) -> i32 {
        let line = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE;
        let coincident = |d: Id<DNode>| self.d_nodes[d].kind == ConstraintKind::COINCIDENT;
        if line(s[0].other) && line(s[1].other) {
            return 3;
        }
        let same = line(g) && coincident(s[0].d) && coincident(s[1].d) && self.pair_same_class(s[0].own, s[1].own);
        if same || self.d_angle(s[0].d) {
            return 3;
        }
        2 + i32::from(self.d_angle(s[1].d))
    }

    /// The rigid supports of [`Self::pair_level_two`] (decompiled lines 406 thru 694). `None` is the label 61. O(n·b)
    /// in the nodes of the two stacks and their bonds, with a `symmetric_to` call for each bond.
    ///
    /// 1. The node of each support gets a flag of its own (F1, F2), then `stack_rigid_supports` of O0 with F1 gives
    ///    S1, and of O1 with F2 gives S2 ([`Self::stack_rigid_supports`]). Then the two nodes lose the flags.
    /// 2. For each X of S1 from the top (only X with the positive identity class of O0, if O0 is a circle with three
    ///    external freedoms): `unmovable` of X sets u1. Each active bond of X whose d node is not an angle, with a
    ///    node Y = `symmetric_to(other node, A, true, null, false, false)` ([`Self::symmetric_to_through_all`]) whose
    ///    status is not 11 and that is in S2 (and has the positive identity class of O1, if O1 is a circle with three
    ///    external freedoms): the d node goes onto a stack E. `unmovable` of a node of S2 sets u2.
    /// 3. E from the top: the first d node D with no variable (+128) that is not an internal equal dimension. For a
    ///    point `g`, a TANGENT D with two COINCIDENT supports gives 1.
    /// 4. For a point `g` (with or without D): two different lines O0 and O1 whose parallel classes a and b and the
    ///    class c of A are not 0, and neither (b, a) = (c, −c) nor (a, b) = (c, −c), give 2.
    /// 5. If O0 or O1 is not unmovable, no D or an end of D is a variable circle, and not u1 and u2 or O0 or O1 is a
    ///    variable circle: the label 61.
    /// 6. Else 1 if slot 165 of O0, O1, and A is 0, and 3 if it is not.
    fn pair_level_rigid(&mut self, g: Id<GNode>, axis: Id<GNode>, s: [PairSupport; 2]) -> Option<i32> {
        let (o0, o1) = (s[0].other, s[1].other);
        let mut f1 = HashSet::from([s[0].own]);
        let mut f2 = HashSet::from([s[1].own]);
        let (mut s1, mut s2) = (Vec::new(), Vec::new());
        self.stack_rigid_supports(o0, &mut f1, &mut s1);
        self.stack_rigid_supports(o1, &mut f2, &mut s2);
        let full_circle =
            |x: Id<GNode>| self.geometry(x).kind == GeometryKind::CIRCLE && self.external_freedoms(x) == 3;
        let (c0, c1) = (full_circle(o0), full_circle(o1));
        let mut u1 = false;
        let mut e = Vec::new();
        for &x in s1.iter().rev() {
            if c0 && !self.pair_same_class(x, o0) {
                continue;
            }
            u1 |= self.unmovable(x);
            for h in self.active_bonds(x) {
                let d = self.bonds[h].d_node;
                if self.d_angle(d) {
                    continue;
                }
                let Some(y) = self.symmetric_to_through_all(self.other_node(h), axis) else {
                    continue;
                };
                if self.s_status(y) != RESOLVED && (!c1 || self.pair_same_class(y, o1)) && s2.contains(&y) {
                    e.push(d);
                }
            }
        }
        let u2 = s2.iter().rev().fold(false, |u, &y| u | self.unmovable(y));
        let found = e
            .iter()
            .rev()
            .copied()
            .find(|&d| !self.dimension_has_variable(d) && !self.an_internal_equal_dimension(d));
        let point = self.geometry(g).kind == GeometryKind::POINT;
        if point {
            let coincident = |d: Id<DNode>| self.d_nodes[d].kind == ConstraintKind::COINCIDENT;
            if found.is_some_and(|d| self.d_nodes[d].kind == ConstraintKind::TANGENT)
                && coincident(s[0].d)
                && coincident(s[1].d)
            {
                return Some(1);
            }
            let line = |x: Id<GNode>| self.geometry(x).kind == GeometryKind::LINE;
            if line(o0) && line(o1) && o0 != o1 {
                let (a, b, c) = (
                    self.g_nodes[o0].classes[0],
                    self.g_nodes[o1].classes[0],
                    self.g_nodes[axis].classes[0],
                );
                let m = c.wrapping_neg();
                if b != 0 && a != 0 && c != 0 && (b != c || a != m) && (a != c || b != m) {
                    return Some(2);
                }
            }
        }
        let ends_variable = found.is_none_or(|d| {
            let h = self.d_nodes[d].bonds[0];
            self.a_variable_circle(self.bonds[h].g_node) || self.a_variable_circle(self.other_node(h))
        });
        if (!self.unmovable(o0) || !self.unmovable(o1))
            && ends_variable
            && (!u1 || !u2 || self.a_variable_circle(o0) || self.a_variable_circle(o1))
        {
            return None;
        }
        let resolvable =
            self.resolvable_code(o0) != 0 || self.resolvable_code(o1) != 0 || self.resolvable_code(axis) != 0;
        Some(if resolvable { 3 } else { 1 })
    }

    /// `true` if the identity class (+144) of `a` is more than 0 and is the class of `b`. O(1).
    fn pair_same_class(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let c = self.g_nodes[a].identity_class;
        c > 0 && self.g_nodes[b].identity_class == c
    }

    /// `DCM2_g_node::external_freedoms()` (0x5e68d0): the freedoms (+136) minus slot 200 (`n_internal_constraints`),
    /// or 0 for negative freedoms. O(r) in the radius bonds.
    fn external_freedoms(&self, g: Id<GNode>) -> i32 {
        i32::try_from(self.g_nodes[g].freedoms).map_or(0, |f| f - self.n_internal_constraints(g))
    }

    /// The static `bad_symmetric_supports(a, b, axis, flag)` (0x91c190): without `flag`, `DCM2_g_node::equivalent(a,
    /// b)`. Else `false` for two geometry types, `true` if `DCM2_g_node::symmetric(a, b, axis, null)`, and else the
    /// equivalence class of `b` is the class of `a` about the axis: `ladder_parallel_class(axis, +148 of a)` for a
    /// line, `ladder_concentric_class(axis, +152 of a)` for a concentric geometry, and 0 for each other type. O(n + b)
    /// in the identicals.
    fn bad_symmetric_supports(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>, flag: bool) -> bool {
        if !flag {
            return self.equivalent(a, b);
        }
        let kind = self.geometry(a).kind;
        if self.geometry(b).kind != kind {
            return false;
        }
        if self.g_symmetric(a, b, axis) {
            return true;
        }
        let class = if kind == GeometryKind::LINE {
            self.ladder_parallel_class(axis, self.g_nodes[a].classes[0])
        } else if super::effectively_fixed::a_concentric_geometry(kind) {
            self.ladder_concentric_class(axis, self.g_nodes[a].classes[1])
        } else {
            0
        };
        self.equivalence_class(b) == class
    }

    /// `DCM2_g_node::symmetric_to(axis, true, null, false, false)` (0xae0730) of `g`: `g` if it is symmetric to itself
    /// about `axis` (slot 261). Else the star partner of the top bond of `store_all_bonds_h_node_query` with the
    /// query `DCM2_symmetry_to_given_axis` (0xae1930: a SYMMETRY d node whose star has no ignored d node and an axis
    /// with the identity class of `axis`), passive bonds also, or `None`. O(n + b) in the identicals.
    pub(crate) fn symmetric_to_through_all(&self, g: Id<GNode>, axis: Id<GNode>) -> Option<Id<GNode>> {
        self.symmetric_to_through_all_with_d(g, axis).0
    }

    /// `DCM2_g_node::symmetric_to(axis, true, &d, false, false)` (0xae0730) of `g`: the result of
    /// [`Self::symmetric_to_through_all`], and the d node that the original writes into `d`. The d node is the d node
    /// of the top bond of the stack. It is `None` if `g` is symmetric to itself or if the stack is empty. The partner
    /// can be `None` with a d node. O(n + b) in the identicals.
    pub(crate) fn symmetric_to_through_all_with_d(
        &self,
        g: Id<GNode>,
        axis: Id<GNode>,
    ) -> (Option<Id<GNode>>, Option<Id<DNode>>) {
        if self.self_symmetric(g, axis) {
            return (Some(g), None);
        }
        let query = |s: &Self, h: Id<Bond>| {
            let d = s.bonds[h].d_node;
            s.d_nodes[d].kind == ConstraintKind::SYMMETRY && s.symmetry_star_about(d, axis)
        };
        let mut stack = Vec::new();
        self.store_all_bonds_query(g, &query, None, &mut stack);
        let Some(&h) = stack.last() else {
            return (None, None);
        };
        let d = self.bonds[h].d_node;
        let star = self
            .symmetry_star_of_d(d)
            .expect("a SYMMETRY d node (the type 40) is a star d node of a symmetry star");
        (self.star_partner_of(star, self.bonds[h].g_node), Some(d))
    }

    /// `DCM2_g_node::symmetric_pair_resolve(R, U)` (0x918b10). The result is `true` if the pair resolves. O(b) in the
    /// bonds of the two ends, with a `resolvable` call for each partner.
    ///
    /// 1. The stack of [`Self::get_symmetric_pair_bonds`] with `(true, true)`, and the star of the type 40 d node
    ///    (slot 288, `symmetry_star`).
    /// 2. The pair: [`Self::make_symmetric_pair`].
    /// 3. [`Self::resolve_pair`]. If it is `true`, the pair (+320) gets the next sequence number of the plan
    ///    (slot 28, the system, +2524). Else slot 21 erases the pair ([`Self::erase_symmetric_pair`]).
    pub fn symmetric_pair_resolve(&mut self, p: Id<Partition>, g: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let (stack, d40) = self.get_symmetric_pair_bonds(g, true, true);
        let d40 = d40.expect("symmetric_pair_resolve (0x918b10) needs a type 40 bond");
        let star = self.star_of_d(d40).expect("a type 40 d node has its symmetry star");
        let pair = self.make_symmetric_pair(p, &stack, star);
        if !self.resolve_pair(p, pair, unknown) {
            self.erase_symmetric_pair(pair);
            return false;
        }
        let partition = &mut self.partitions[p];
        self.g_nodes[pair].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        true
    }

    /// `DCM2_g_node::position_only_symmetric_pair_resolve(R, U, D, a4)` (0x918c30) of the line `g`, the resolve of the
    /// code 9, with D the system dimension list (+144) of `p`. The result is `true` if the pair resolves. O(b) in the
    /// bonds of the two lines, plus the two resolves.
    ///
    /// 1. The first n bonds of `g` from the head, with n the active count (+16): the last bond of the type 40 gives
    ///    its d node (slot 324, `rigid_star_d_node`, the d node itself), and the last bond whose d node is not an
    ///    angle (slot 204, `angle(false)`) gives the bond B. With no type 40 bond or no B, the result is `false`.
    /// 2. P is the star partner of `g` (slot 277 of the d node), and Q the other end of B.
    /// 3. The angular child C of `g` (`DCM2_angular_g_node(g, U)`, the constructor 0x35f0d0). The first n bonds
    ///    of `g` (n read one time) go to C, except B (+536 of C) and the type 40 bond.
    /// 4. The angular child C' of P. The angle bonds of the first n bonds of P (n read one time) go to C'. The last
    ///    type 40 bond is +536 of C'.
    /// 5. If the star of the type 40 d node has its angle component (slot 303, `active_angle_component`): the
    ///    SYMMETRIC of C and C' about the axis of the star (slot 287), and `prune_centre_component` of its new star
    ///    ([`Self::prune_rigid_star_centre_component`]).
    /// 6. The PARALLEL of `g` and C (+544 of C), then of P and C' (+544 of C'), as in [`Self::split_angular`].
    /// 7. If P is not Q: the resolve of P (slot 174), then the resolve of `g`. Else [`Self::symmetric_pair_resolve`].
    ///
    /// Measured with `gdb` in the CAD model of the seed 352 (size 30): the line has three active bonds, and the
    /// function gives 0 in step 1, with no child and no constraint.
    ///
    /// # Panics
    ///
    /// For the constructor of the angular child of a spline or a conic (task B.3), as the makes of the SYMMETRIC and
    /// the PARALLEL, as [`Self::prune_rigid_star_centre_component`], and as the resolves.
    pub fn position_only_symmetric_pair_resolve(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let first_bonds = |s: &Self, x: Id<GNode>| -> Vec<Id<Bond>> {
            let n = usize::try_from(s.g_nodes[x].bond_counts.0[0]).unwrap_or(0);
            nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[x].bonds)
                .into_iter()
                .take(n)
                .collect()
        };
        let (mut h40, mut kept) = (None, None);
        for h in first_bonds(self, g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                h40 = Some(h);
            } else if !self.slot_204_angle(d) {
                kept = Some(h);
            }
        }
        let Some(h40) = h40 else {
            return false;
        };
        let d40 = self.bonds[h40].d_node;
        let star = self.star_of_d(d40).expect("a type 40 d node has its symmetry star");
        let partner = self
            .star_partner_of(star, g)
            .expect("an end of a symmetry star has a partner (slot 277)");
        let Some(kept) = kept else {
            return false;
        };
        let other = self.other_node(kept);
        let list = self.partitions[p].system_dimensions;
        let child = self.new_angular_g_node(p, g, unknown);
        for h in first_bonds(self, g) {
            if h == kept {
                self.angular_data_mut(child).bond = Some(h);
            } else if h != h40 {
                self.move_bond_to_g_node(h, child);
            }
        }
        let partner_child = self.new_angular_g_node(p, partner, unknown);
        for h in first_bonds(self, partner) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                self.angular_data_mut(partner_child).bond = Some(h);
            } else if self.slot_204_angle(d) {
                self.move_bond_to_g_node(h, partner_child);
            }
        }
        let rigid = self.g_nodes[star].rigid_star.expect("a symmetry star is a rigid star");
        if rigid.active_angle() {
            let axis = self.star_third_node(star);
            let d = self.make_symmetric_constraint(child, partner_child, axis, list);
            let new = self.d_nodes[d]
                .star
                .expect("the activate of a SYMMETRIC d node makes its star");
            self.prune_rigid_star_centre_component(new);
        }
        for (parent, c) in [(g, child), (partner, partner_child)] {
            let d = self.make_constraint(parent, c, ConstraintKind::PARALLEL, list);
            self.set_alignment(d);
            self.angular_data_mut(c).parallel = Some(d);
        }
        if partner != other {
            return self.resolve_node(p, partner, unknown) && self.resolve_node(p, g, unknown);
        }
        self.symmetric_pair_resolve(p, g, unknown)
    }

    /// The data of the angular child `g` (+536 and +544). O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not an angular child.
    fn angular_data_mut(&mut self, g: Id<GNode>) -> &mut super::resolve::split_angular::AngularData {
        self.g_nodes[g]
            .angular
            .as_deref_mut()
            .expect("a DCM2_angular_g_node has its data")
    }

    /// The constructor `DCM2_symmetric_pair(globals, MG, stack, star, R)` (0xae4c80) and `initialise_from_h_stack`
    /// (0xae47b0). O(n) in the supports.
    ///
    /// The g node constructor (0x5e4ee0) with no application geometry and the type 23 (`NOT_GEOMETRY`) puts the node
    /// at the head of the resolved list, as the constructor of a resolved set. The class writes +528, +536, +552, and
    /// the bytes +560 and +561 with 0, and +544 with the star.
    ///
    /// `initialise_from_h_stack` takes the items of the stack from the top. An `EQUAL_RADIUS` (12) between gact and
    /// goth goes to +552. The other items go on a second stack, and the supports are that stack from its top: the
    /// order of the pushes of `get_symmetric_pair_bonds`. Then:
    ///
    /// - A line with three supports sets +561.
    /// - Each support between gact and goth sets +560 and goes to the index 0, in the order of the supports. With
    ///   +561, a support that is an angle (slot 204) is not such a support.
    /// - With +561, the last angle support between gact and goth (or the first angle support) goes to the index 2.
    ///
    /// # Panics
    ///
    /// For an empty stack: the original reads the first item of an empty array.
    pub fn make_symmetric_pair(&mut self, p: Id<Partition>, stack: &[Id<Bond>], star: Id<GNode>) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let pair = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, pair, Some(resolved), None);
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let between = |s: &Self, h: Id<Bond>| {
            let (a, b) = (s.bonds[h].g_node, s.other_node(h));
            (a == gact && b == goth) || (a == goth && b == gact)
        };
        let mut equal_radius = None;
        let mut supports = Vec::with_capacity(stack.len());
        for &h in stack {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind == ConstraintKind::EQUAL_RADIUS && between(self, h) {
                equal_radius = Some(d);
            } else {
                supports.push(h);
            }
        }
        let first = *supports
            .first()
            .expect("initialise_from_h_stack (0xae47b0) reads the first support");
        let line_three = self.geometry(self.bonds[first].g_node).kind == GeometryKind::LINE && supports.len() == 3;
        // The loop does not stop at a found support: each support between gact and goth goes to the index 0, thus
        // the last one stays there (decompiled lines 161 to 194).
        let mut found = false;
        for i in 0..supports.len() {
            if !between(self, supports[i]) || (line_three && self.d_angle(self.bonds[supports[i]].d_node)) {
                continue;
            }
            found = true;
            supports.swap(0, i);
        }
        if line_three {
            let mut last = None;
            for (i, &h) in supports.iter().enumerate() {
                if !self.d_angle(self.bonds[h].d_node) {
                    continue;
                }
                let (a, b) = (self.bonds[h].g_node, self.other_node(h));
                if last.is_none() || (a == gact && b == goth) || (a == goth && b == gact) {
                    last = Some(i);
                }
            }
            if let Some(i) = last.filter(|&i| i != 2) {
                supports.swap(i, 2);
            }
        }
        self.g_nodes[pair].symmetric_pair = Some(Box::new(SymmetricPairData {
            supports,
            star,
            equal_radius,
            between: found,
            line_three,
        }));
        pair
    }

    /// `DCM2_symmetric_pair::resolve_pair(U)` (0xae4400). The result is `true` if the pair resolves. O(n) in the
    /// supports, with a `resolvable` call for each partner.
    ///
    /// 1. `calculate_roots(&keep, 0, 0, false)` ([`Self::pair_calculate_roots`]). A negative root gives `false`.
    /// 2. The `EQUAL_RADIUS` d node (+552) gets slot 58 with 11 (`prune_d_node` with `RESOLVED`).
    /// 3. `resolve_common(R)` of gact, its root −1 (`set_root_number`, `DCM2_roots::override_values`), and slot 173
    ///    (`resolve_internal`). Then the same for goth. R is the list of the pair (+8), the resolved list.
    /// 4. `resolve_star(R)` (0x9cd2e0): `resolve_common(R)` of the star, then slot 29 `set_status(11, 0)` of the d node
    ///    of each active bond of the star.
    /// 5. Slot 213 ([`Self::pair_passify_transient_bonds`]), then gact and goth get the pair as their computing
    ///    object (+304).
    /// 6. With `keep` false (a root construction of the solver wrote it): slot 114 (`set_undo_for_dynamic(false)`) of
    ///    the d node of each support, from the index 0, then slot 75 with (false, false, true) of gact and of goth.
    /// 7. For each support: slot 29 `set_status(11, 0)` of its d node, the bond at the other end becomes passive, and
    ///    slot 61 (`free_subgraph`, [`Self::d_free_subgraph`]). Then for each support: slot 63 (`move_dependent`,
    ///    [`Self::d_move_dependent`]) of its d node, and slot 177 of the other node if it is not `RESOLVED`. The two
    ///    slots are virtual (+488 and +504): a support with a public variable makes the cf node of the variable
    ///    passive and moves the variable to U. Measured with `gdb` in `cad_1266_30`: the DISTANCE support of a
    ///    dimension variable gets the two slots, and the variable resolves next with one active cf node.
    /// 8. Slot 177 of the axis (the node of the first bond of the third star d node) if it is not `RESOLVED`.
    /// 9. With +561, the first support and its other bond become passive.
    /// 10. `move_radial_supports` of an end with radius bonds (+176), then slot 29 `set_status(11, 0)` of the pair.
    ///
    /// # Panics
    ///
    /// As `prune_d_node` and `move_radial_supports`.
    pub fn resolve_pair(&mut self, p: Id<Partition>, pair: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let mut keep = true;
        if !self.pair_calculate_roots(pair, &mut keep) {
            return false;
        }
        let data = self.pair_data(pair).clone();
        if let Some(radius) = data.equal_radius {
            let _ = self.prune_d_node(radius, NodeStatus::Resolved);
        }
        let (gact, goth) = (self.gact_node(data.star), self.goth_node(data.star));
        for end in [gact, goth] {
            self.chain_resolve_common(p, end);
            self.g_nodes[end].root_number = -1;
            self.resolve_internal(end);
        }
        self.resolve_star(p, data.star);
        self.pair_passify_transient_bonds(pair);
        self.g_nodes[gact].computing_object = Some(pair);
        self.g_nodes[goth].computing_object = Some(pair);
        if !keep {
            for &h in &data.supports {
                self.set_v_undo_for_dynamic(super::nodes::VNode::D(self.bonds[h].d_node), false);
            }
            self.set_g_undo_for_dynamic(gact, false);
            self.set_g_undo_for_dynamic(goth, false);
        }
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            let other = self.bonds[h].pair.expect("a support has a pair bond");
            self.passify_bond(other);
            self.d_free_subgraph(d);
        }
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            self.d_move_dependent(p, d, unknown);
            let other = self.other_node(h);
            if self.g_status(other) != RESOLVED {
                self.move_now_resolvable_to_unknown_list(p, other, unknown);
            }
        }
        let axis = self.star_third_node(data.star);
        if self.g_status(axis) != RESOLVED {
            self.move_now_resolvable_to_unknown_list(p, axis, unknown);
        }
        if data.line_three {
            let first = data.supports[0];
            self.passify_bond(first);
            let other = self.bonds[first].pair.expect("a support has a pair bond");
            self.passify_bond(other);
        }
        let radial =
            |s: &Self, g: Id<GNode>| s.g_nodes[g].radius_bonds.is_some() && s.g_nodes[g].radius_bond_counts.0[0] > 0;
        for end in [gact, goth] {
            if radial(self, end) {
                self.move_radial_supports(p, end, unknown);
            }
        }
        self.set_node_status(pair, RESOLVED);
        true
    }

    /// `DCM2_star_node::resolve_star(R)` (0x9cd2e0): `resolve_common(R)` of the star, then slot 29
    /// `set_status(11, 0)` of the d node of each active bond of the star, from the head. O(b) in the bonds of the
    /// star.
    pub fn resolve_star(&mut self, p: Id<Partition>, star: Id<GNode>) {
        self.chain_resolve_common(p, star);
        for h in self.active_bonds(star) {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
        }
    }

    /// `DCM2_symmetric_pair::support_h_nodes()` (slot 38, 0xae2f50): a copy of the supports (+528). O(n).
    #[must_use]
    pub fn pair_support_h_nodes(&self, pair: Id<GNode>) -> Vec<Id<Bond>> {
        self.pair_data(pair).supports.clone()
    }

    /// `DCM2_g_node::calculate_roots(&keep, 0, 0, false)` (0x902f60) of a symmetric pair: `DCM2_roots::calculate`
    /// with the slots 38 and 39 of the pair, in the apply-transforms state 0. A negative root gives `false`, and the
    /// pair keeps its root. Else the root goes to the pair. O(n) in the supports.
    ///
    /// Slot 39 (0xae2970) gives `keep` only to the functions of `DCM2_star_set_base`
    /// ([`Self::pair_star_set_root`]). `sym_pair_g_root` and `sym_pair_g_g_root` take no flag. `DCM2_roots::calculate`
    /// writes `false` in the path of the combinations of inequalities also, which the port does not have.
    ///
    /// # Panics
    ///
    /// As [`Self::pair_find_root_number`].
    pub fn pair_calculate_roots(&mut self, pair: Id<GNode>, keep: &mut bool) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let supports = self.pair_support_h_nodes(pair);
        let root = self.pair_find_root_number(pair, &supports, Some(keep), ViewModelMode(0));
        self.globals.apply_state = saved;
        if root < 0 {
            return false;
        }
        self.g_nodes[pair].root_number = root;
        true
    }

    /// `DCM2_symmetric_pair::find_root_number(supports, &ok, mode)` (slot 39, 0xae2970). O(1) plus the root
    /// function.
    ///
    /// The function runs in the state of `DCM2_temp_view_model_mode(mode, true)` (0xb848b0). With +560, n is the
    /// count of the supports:
    ///
    /// - n > 1: the support 1 of the type 12 removes one support. Else, for n = 2, +561 removes one support, and
    ///   without +561 the root is `sym_pair_g_g_root` of the supports 0 and 1. For n > 2, the support 2 of the type
    ///   12 removes one support. Else +561 removes one support, and without +561 the root is −1.
    /// - +561 removes one more support in the paths that do not stop.
    /// - Then n = 1 gives [`Self::sym_pair_g_root`] of the support 0, n = 2 gives `sym_pair_g_g_root`, and each other
    ///   n gives −1.
    ///
    /// Without +560 the root comes from the functions of `DCM2_star_set_base` with the node gact
    /// ([`Self::pair_star_set_root`]). Only these functions give the flag `keep` to their solver.
    ///
    /// # Panics
    ///
    /// As [`Self::sym_pair_g_g_root`] and [`Self::pair_star_set_root`].
    pub fn pair_find_root_number(
        &mut self,
        pair: Id<GNode>,
        supports: &[Id<Bond>],
        keep: Option<&mut bool>,
        mode: ViewModelMode,
    ) -> i32 {
        let data = self.pair_data(pair).clone();
        let saved = self.globals.apply_state;
        self.globals.apply_state = view_state(mode, saved, false, 0);
        if !data.between {
            let root = self.pair_star_set_root(pair, supports, keep);
            self.globals.apply_state = saved;
            return root;
        }
        let kind = |i: usize| self.d_nodes[self.bonds[supports[i]].d_node].kind.0;
        let mut n = supports.len();
        let mut extra = data.line_three;
        let mut stop = None;
        if n > 1 {
            if kind(1) != 12 && (n == 2 || kind(2) != 12) {
                if data.line_three {
                    n -= 1;
                } else {
                    stop = Some(if n == 2 { 2 } else { 0 });
                }
                extra = false;
            } else {
                n -= 1;
            }
        }
        if extra {
            n -= 1;
        }
        let root = match stop.unwrap_or(n) {
            1 => self.sym_pair_g_root(data.star, supports[0]),
            2 => self.sym_pair_g_g_root(data.star, supports[0], supports[1]),
            _ => -1,
        };
        self.globals.apply_state = saved;
        root
    }

    /// `sym_pair_g_root(star, h)` (0xae26a0): the root of a symmetric pair with one support. O(1).
    ///
    /// With M the node of `h`, F the node at the other end, and A the axis (the node of the first bond of the third
    /// star d node): the bond B1 = `DCM2_bond_data(M, F, dim_end(h), 0.0)` (0x2bb7c0) and the bond B2 =
    /// `DCM2_bond_data(M, A, dim_end(h1 of the SYMMETRIC d node), 0.0)`. For a point M, `DCM2_r_sym_pp(B1, B2)`
    /// (0xada980): a copy of B1 gets A as its partner (`load_geom_f`), then `DCM2_r_p_l` of the copy. Its result is
    /// the root. A line M with an angle d node gives `DCM2_r_sym_lla(B1, B2)`
    /// ([`crate::construct::symmetry_star::r_sym_lla`]), with the SYMMETRIC d node of the star (+560). Each other
    /// case gives −1.
    ///
    /// The copy holds a pointer to the dimension data of the d node of `h`, thus `DCM2_r_p_l` writes the root and
    /// the alignment of that d node, not of the SYMMETRIC d node. The port writes the data of the copy back to the d
    /// node of `h`.
    ///
    /// The type test is geometry slot 3 (`alias`, [`GeometryKind::class_alias`]), thus a circle and a fixed radius
    /// circle M take the point path. Measured with `gdb` in the `matrix` seed 621 (the drag of
    /// `DCM_old_transform_and_evaluate2`): the pair of the circles 14 and 12 has one support on the circle 14, and
    /// `DCM2_roots::calculate` gives the root 1. With the raw type, the port gave −1, the pair did not resolve, and
    /// the resolved list had another order.
    ///
    /// # Panics
    ///
    /// If the star has no data.
    pub fn sym_pair_g_root(&mut self, star: Id<GNode>, h: Id<Bond>) -> i32 {
        let d = self.bonds[h].d_node;
        let (own, other, axis) = (self.bonds[h].g_node, self.other_node(h), self.star_third_node(star));
        let first_end = self.d_nodes[d].bonds[0] == h;
        let globals = self.bond_globals();
        let b1 = BondData::with_root(
            Some(self.bond_geometry(own)),
            Some(self.bond_geometry(other)),
            Some(self.d_nodes[d].data),
            first_end,
            0,
            0.0,
            globals,
        );
        match self.geometry(own).kind.class_alias().0 {
            0 => {
                let mut copy = b1;
                copy.load_geom_f(self.bond_geometry(axis));
                let root = r_p_l(&mut copy, None);
                self.store_bond_roots(h, copy.dimension);
                root
            }
            1 if self.d_angle(d) => {
                let origin = self.g_nodes[star]
                    .star
                    .as_ref()
                    .expect("a symmetry star has its data")
                    .origin;
                let b2 = BondData::with_root(
                    Some(self.bond_geometry(own)),
                    Some(self.bond_geometry(axis)),
                    Some(self.d_nodes[origin].data),
                    true,
                    0,
                    0.0,
                    globals,
                );
                crate::construct::symmetry_star::r_sym_lla(&b1, &b2)
            }
            _ => -1,
        }
    }

    /// The three bonds of `sym_pair_g_g_root` (0xae27d0) and of the two-support path of `compute_root` (0xae34b0), in
    /// the present view. O(1).
    ///
    /// With M and F the node of `h1` and its other node, M2 and P the node of `h2` and its other node, and A the axis
    /// (the node of the first bond of the third star d node): B1 = `DCM2_bond_data(M, F, dim_end(h1), v1)`, B2 =
    /// `DCM2_bond_data(M2, P, dim_end(h2), v2)`, and B3 = `DCM2_bond_data(M, A, dim_end(h1 of the SYMMETRIC d node),
    /// 0.0)`. The bonds borrow no spline ([`BondData::detached`]), because the constructions move the geometries.
    fn pair_two_support_bonds(
        &self,
        star: Id<GNode>,
        h: [Id<Bond>; 2],
        values: [f64; 2],
        function: &str,
        address: u32,
    ) -> [BondData<'static>; 3] {
        let globals = self.bond_globals();
        let plain = |g: Id<GNode>| self.bond_geometry(g).detached(function, address, "B.4");
        let bond = |x: Id<Bond>, value: f64| {
            let d = &self.d_nodes[self.bonds[x].d_node];
            BondData::with_root(
                Some(plain(self.bonds[x].g_node)),
                Some(plain(self.other_node(x))),
                Some(d.data),
                d.bonds[0] == x,
                0,
                value,
                globals,
            )
        };
        let origin = self.symmetry_origin(star);
        let axis = BondData::with_root(
            Some(plain(self.bonds[h[0]].g_node)),
            Some(plain(self.star_third_node(star))),
            Some(self.d_nodes[origin].data),
            true,
            0,
            0.0,
            globals,
        );
        [bond(h[0], values[0]), bond(h[1], values[1]), axis]
    }

    /// `sym_pair_g_g_root(star, h1, h2)` (0xae27d0): the root of a symmetric pair with two supports. O(1).
    ///
    /// The bonds B1, B2, and B3 come from `pair_two_support_bonds` with the values 0.0. The alias (slot 3) of M
    /// selects:
    ///
    /// - 0 (a point): `DCM2_r_sym_pp_d(B1, B2, B3)` ([`r_sym_pp_d`]).
    /// - 1 (a line) with an angle d node of `h1` (slot 204): `DCM2_r_sym_lla_d(B1, B2, B3)` ([`r_sym_lla_d`]).
    /// - 1 with a d node of `h1` that is not an angle: `DCM2_r_sym_lld_a(B1, B2, B3)` ([`r_sym_lld_a`]).
    /// - Each other alias: −1.
    ///
    /// The bonds hold pointers to the dimension data of the d nodes, thus the root writes of the constructions go to
    /// the d nodes of `h1` and `h2`. The port copies the data of B1 and B2 back to these d nodes.
    ///
    /// # Panics
    ///
    /// As [`r_sym_pp_d`], [`r_sym_lla_d`], and [`r_sym_lld_a`].
    pub fn sym_pair_g_g_root(&mut self, star: Id<GNode>, h1: Id<Bond>, h2: Id<Bond>) -> i32 {
        let d1 = self.bonds[h1].d_node;
        let angle = self.slot_204_angle(d1);
        let [mut b1, mut b2, b3] =
            self.pair_two_support_bonds(star, [h1, h2], [0.0, 0.0], "sym_pair_g_g_root", 0xae_27d0);
        let root = match b1.moving_alias.0 {
            0 => r_sym_pp_d(&mut b1, &mut b2, &b3),
            1 if angle => r_sym_lla_d(&b1, &mut b2, &b3),
            1 => r_sym_lld_a(&b1, &b2, &b3),
            _ => -1,
        };
        self.store_bond_roots(h1, b1.dimension);
        self.store_bond_roots(h2, b2.dimension);
        root
    }

    /// `DCM2_symmetric_pair::compute(args)` (slot 185, 0xae4080). The result is `true` for a success. O(n) in the
    /// supports, with the construction.
    ///
    /// 1. A pair that is not `RESOLVED` gives `true`.
    /// 2. `the_internal_compute_method(prop, null)`: the `DCM2_computer` loop calls slot 40
    ///    ([`Self::pair_compute_root`]) one time with the supports of slot 38, because no support has an inequality.
    /// 3. gact and goth get the worse t status (`set_worst_t_status`).
    /// 4. Slot 186 ([`Self::pair_restore_graph`]). A failure gives `false`.
    /// 5. With the incremental argument: the pair gets `mark_incremental` if an end is dragged directly, or if the
    ///    transform of the geometry of an end is not the identity with offsets (`am_i_offset_identity` with E and the
    ///    incremental accuracy, g2 globals +96).
    ///
    /// The function does not read the byte "status only" of the arguments.
    pub fn symmetric_pair_compute(&mut self, pair: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        if self.s_status(pair) != RESOLVED {
            return true;
        }
        let supports = self.pair_support_h_nodes(pair);
        let t = self.pair_compute_root(pair, &supports);
        let star = self.pair_data(pair).star;
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        self.set_worst_t_status(gact, t);
        self.set_worst_t_status(goth, t);
        self.pair_restore_graph(pair);
        if t == TStatus::Failed {
            return false;
        }
        if args.incremental {
            let r = self.globals.resolutions;
            let state = self.globals.apply_state;
            let read = |s: &Self, g: Id<GNode>| s.geometry(g).slots.read(state, r.angular, r.relative);
            let (t1, t2) = (read(self, gact), read(self, goth));
            let accuracy = self.globals.incremental_accuracy;
            let dragged = self.drag_status(gact) != 0 || self.drag_status(goth) != 0;
            if dragged
                || !t1.am_i_offset_identity(r.relative, accuracy)
                || !t2.am_i_offset_identity(r.relative, accuracy)
            {
                self.mark_incremental(pair);
            }
        }
        true
    }

    /// `DCM2_symmetric_pair::compute_root(supports, prop, T)` (slot 40, 0xae34b0) for a pair with +560. The result is
    /// the t status. O(n) in the supports, with the construction.
    ///
    /// 1. T1 and T2 are the transforms of the geometries of gact and goth (`DCM2_geometry::transform`). If one of
    ///    them is the identity (`am_i_identity` with E and Lg) and the other is not, the end with the identity
    ///    becomes the reflection of the other end ([`Self::gm_make_symmetric`] with `root(1)` of the dimension data
    ///    of the SYMMETRIC d node).
    /// 2. Two circles with no internal constraint (slot 200) on gact and goth: the radius of goth becomes the
    ///    radius of gact (`make_radii_equal`, `DCM2_gm_make_radii_equal`, 0x5c6e10). Two circles with an internal
    ///    constraint: slot 188 ([`Self::pair_apply_internal`]), whose result 0 is the result, with no step 3. Then,
    ///    with +560, the supports select a construction (`pair_between_supports`).
    /// 3. A result that is not 0 applies the transform of the supports (the identity, because the constructions of
    ///    step 2 apply their transforms themselves) to gact (`DCM2_gm_transform`), and goth becomes the reflection of
    ///    gact (`gm_make_symmetric(goth, gact, A, r)`).
    ///
    /// Without +560, step 2 is [`Self::pair_star_set_compute`] with T from the identity, and step 3 applies T.
    ///
    /// The original does not read `prop` and does not write T.
    ///
    /// Measured with `gdb` (task C.1px) in the `matrix` seed 621: the drag of `DCM_old_transform_and_evaluate2`
    /// resolves the pair of the circles 14 and 12 (`symmetric_pair_resolve`, 0x918b10), and `compute_node` calls
    /// `DCM2_symmetric_pair::compute` (0xae4080) and this function one time. The two circles have internal
    /// constraints, thus slot 188 runs.
    ///
    /// # Panics
    ///
    /// For two circles with no internal constraint, without +560, and with two supports (the flag of
    /// `DCM2_star_set_base_g_g_compute`): task B.4. As `make_radii_equal` and [`Self::pair_apply_internal`]. With +560
    /// as `pair_between_supports`, and without +560 as [`Self::pair_star_set_compute`].
    pub fn pair_compute_root(&mut self, pair: Id<GNode>, supports: &[Id<Bond>]) -> TStatus {
        let data = self.pair_data(pair).clone();
        let (gact, goth, axis) = (
            self.gact_node(data.star),
            self.goth_node(data.star),
            self.star_third_node(data.star),
        );
        let origin = self.symmetry_origin(data.star);
        let (e, lg) = (self.globals.resolutions.relative, self.globals.linear_accuracy);
        let state = self.globals.apply_state;
        let angular = self.globals.resolutions.angular;
        let read = |s: &Self, g: Id<GNode>| s.geometry(g).slots.read(state, angular, e);
        let (id1, id2) = (
            read(self, gact).am_i_identity(e, lg),
            read(self, goth).am_i_identity(e, lg),
        );
        if id1 != id2 {
            let root = self.d_nodes[origin].data.root(1);
            if id1 {
                self.gm_make_symmetric(gact, goth, axis, root);
            } else {
                self.gm_make_symmetric(goth, gact, axis, root);
            }
        }
        // Two circles (the type field +24 of the geometry of gact): with no internal constraint (slot 200) on gact and
        // on goth, the radius of goth becomes the radius of gact (`DCM2_gm_make_radii_equal(goth, gact)`), and the
        // flag `v59` of `DCM2_star_set_base_g_g_compute` is set. Else slot 188 of the pair
        // ([`Self::pair_apply_internal`]) applies the radius node, and its result 0 ends the compute with no transform
        // (decompiled lines 120 thru 131 and `LABEL_25`).
        let mut equalised = false;
        if matches!(self.geometry(gact).kind.0, 2 | 12) {
            if self.n_internal_constraints(gact) == 0 && self.n_internal_constraints(goth) == 0 {
                self.make_radii_equal(goth, gact);
                equalised = true;
            } else if self.pair_apply_internal(pair) == TStatus::Failed {
                return TStatus::Failed;
            }
        }
        if !data.between {
            // The flag goes only to `DCM2_star_set_base_g_g_compute`, the construction of two supports.
            let k = supports.len().saturating_sub(usize::from(data.line_three));
            assert!(
                !(equalised && k == 2),
                "the flag of DCM2_star_set_base_g_g_compute for two circles in compute_root (0xae34b0) comes with task \
                 B.4"
            );
            let mut t = Transform2d::IDENTITY;
            let result = self.pair_star_set_compute(pair, supports, &mut t);
            if result != TStatus::Failed {
                self.gm_transform(gact, &t);
                let root = self.d_nodes[origin].data.root(1);
                self.gm_make_symmetric(goth, gact, axis, root);
            }
            return result;
        }
        let result = self.pair_between_supports(&data, supports, self.g_nodes[pair].root_number);
        if result != TStatus::Failed {
            self.gm_transform(gact, &Transform2d::IDENTITY);
            let root = self.d_nodes[origin].data.root(1);
            self.gm_make_symmetric(goth, gact, axis, root);
        }
        result
    }

    /// `DCM2_symmetric_pair::apply_internal()` (slot 188, 0xae32a0): the radius node of one end goes into the two
    /// circles. O(1), plus the frustum calls of `valid_radius`.
    ///
    /// 1. The radius bond list (+176) of gact with the active count (+16) 1, else that of goth with the count 1.
    ///    With neither, the result is 2 (`Exact`).
    /// 2. R is slot 158 (`effective_value`) of the r node of the head of that list (`DCM2_hr_node::radius_node`).
    /// 3. If `DCM2_g_misc::valid_radius` (0x5d5a20) accepts R for gact and then for goth: each circle gets
    ///    `then_offset_1(R − r)`, with r its radius in the present view (slot 54, `radius(true)`), gact first. The
    ///    result is 2. Else the result is 0 (`Failed`) and no circle changes.
    ///
    /// Unlike `DCM2_g_node::apply_internal` (0x8fd530), the function does not test the status of the r node and has no
    /// failure path for the r node.
    pub fn pair_apply_internal(&mut self, pair: Id<GNode>) -> TStatus {
        let star = self.pair_data(pair).star;
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let single = |s: &Self, g: Id<GNode>| {
            let node = &s.g_nodes[g];
            node.radius_bonds.filter(|_| node.radius_bond_counts.0[0] == 1)
        };
        let Some(list) = single(self, gact).or_else(|| single(self, goth)) else {
            return TStatus::Exact;
        };
        let head = self.radius_bond_lists[list]
            .head()
            .expect("a radius bond list with an active count has a head");
        let r = self.radius_bonds[head].r_node;
        // Slot 158 of a renormalise r node (0x93f750) measures the radius of the circle of its radius freedom.
        let value = self
            .renormalise_effective_value(r)
            .unwrap_or_else(|| self.r_nodes[r].data.value());
        if !(self.valid_radius(gact, value) && self.valid_radius(goth, value)) {
            return TStatus::Failed;
        }
        let view = self.bond_globals().view;
        for g in [gact, goth] {
            let radius = self.bond_geometry(g).radius(&view);
            self.then_offset_1(g, value - radius);
        }
        TStatus::Exact
    }

    /// The SYMMETRIC d node of a symmetry star (+560 of the star). O(1).
    fn symmetry_origin(&self, star: Id<GNode>) -> Id<DNode> {
        self.g_nodes[star]
            .star
            .as_ref()
            .expect("a symmetry star has its data")
            .origin
    }

    /// Step 2 of [`Self::pair_compute_root`] with +560: the construction of the supports of the pair. `root` is the
    /// root number of the pair. O(1).
    ///
    /// With n the count of the supports and S = 2 (`Exact`), the paths of 0xae34b0 are:
    ///
    /// - n > 1 and the support 1 of the type 12, or n > 2 and the support 2 of the type 12: `DCM2_gm_make_radii_equal`
    ///   (task B.4).
    /// - n = 2 without +561: the two supports ([`Self::pair_two_supports`]).
    /// - n > 2 without +561: the status 0.
    /// - Else +561 removes one support. Then one support gives [`Self::pair_one_support`] with the result `worse(s,
    ///   S)`, two supports give [`Self::pair_two_supports`], and each other count gives the status 0.
    ///
    /// # Panics
    ///
    /// For a support of the type 12 (task B.4), and as [`Self::pair_one_support`] and [`Self::pair_two_supports`].
    fn pair_between_supports(&mut self, data: &SymmetricPairData, supports: &[Id<Bond>], root: i32) -> TStatus {
        let n = supports.len();
        let kind = |i: usize| self.d_nodes[self.bonds[supports[i]].d_node].kind.0;
        assert!(
            !((n > 1 && kind(1) == 12) || (n > 2 && kind(2) == 12)),
            "DCM2_gm_make_radii_equal of an EQUAL_RADIUS support in compute_root (0xae34b0) comes with task B.4"
        );
        let count = match (n, data.line_three) {
            (2, false) => Some(2),
            (_, false) if n > 2 => None,
            (_, false) => Some(n),
            (_, true) => n.checked_sub(1),
        };
        match count {
            Some(1) => self
                .pair_one_support(data.star, supports[0], root)
                .worse(TStatus::Exact),
            Some(2) => self.pair_two_supports(data.star, [supports[0], supports[1]], root),
            _ => TStatus::Failed,
        }
    }

    /// Slot 156 (`effective_value`) of the d node of the support `h`, with the circle root 1 and the values of the two
    /// ends in the present view. O(log n) in the renormalised d nodes.
    ///
    /// A renormalised d node gives `DCM2_renormalise_d_node::effective_value` (0x403ae0,
    /// [`Self::renormalised_effective_written`]), and an internal equal distance gives
    /// `DCM2_equal_distance_handler::effective_value` (0x46edb0, [`Self::equal_distance_effective_value`], the type
    /// DISTANCE), which writes the size into the dimension data. `gdb` measured the CAD models of the seeds 1341, 4552,
    /// 31623, and 36317 (0x403ae0) and 26538 (0x46edb0) from `DCM2_symmetric_pair::compute_root` (0xae34b0, task
    /// C.1ih).
    ///
    /// # Panics
    ///
    /// For a renormalised d node whose ring has no active member (0x403c08, task B.4), and as the two slots.
    fn pair_support_value(&mut self, h: Id<Bond>) -> crate::measure::residual::EffectiveValue {
        let d = self.bonds[h].d_node;
        if self.loader_writes(d) {
            if self.split_nodes.renormalised.contains_key(&d) {
                return self.renormalised_effective_written(d).unwrap_or_else(|| {
                    panic!(
                        "DCM2_renormalise_d_node::effective_value (0x403ae0) of a d node whose ring has no active \
                         member (0x403c08) comes with task B.4"
                    )
                });
            }
            let (valid, value) = self.equal_distance_effective_value(d);
            return crate::measure::residual::EffectiveValue {
                kind: ConstraintKind::DISTANCE,
                value,
                valid,
            };
        }
        let dn = &self.d_nodes[d];
        let (e1, e2) = (self.bonds[dn.bonds[0]].g_node, self.bonds[dn.bonds[1]].g_node);
        d_node_effective_value(
            &dn.data,
            CircleRoot(dn.circle_roots[1]),
            &self.value_in_view(e1),
            &self.value_in_view(e2),
            self.bond_globals().linear,
        )
    }

    /// The two-support path of `compute_root` (0xae34b0, LABEL_55) for the supports `h`. `root` is the root number of
    /// the pair. O(1).
    ///
    /// 1. S is the t status of the other node P of `h[1]` (`DCM2_g_node::t_status`).
    /// 2. Slot 155 (`effective_type`) and slot 156 (`effective_value`) of the two d nodes give the types and the
    ///    values v1 and v2. A value that is not valid gives `worse(0, S)`.
    /// 3. The bonds of [`Self::pair_two_support_bonds`] with v1 and v2. The alias (slot 3) of M selects: 0 (a point)
    ///    gives `DCM2_c_sym_pp_d` ([`Self::c_sym_pp_d`]), 1 (a line) with the type 1 (an angle) of `h[0]` gives
    ///    `DCM2_c_sym_lla_d` ([`Self::c_sym_lla_d`]), 1 with another type gives `DCM2_c_sym_lld_a`
    ///    ([`Self::c_sym_lld_a`]), and each other alias gives 0.
    /// 4. The result is the worse of the status of the construction and S.
    ///
    /// # Panics
    ///
    /// As [`Self::pair_support_value`], [`Self::c_sym_pp_d`], [`Self::c_sym_lla_d`], and [`Self::c_sym_lld_a`].
    fn pair_two_supports(&mut self, star: Id<GNode>, h: [Id<Bond>; 2], root: i32) -> TStatus {
        let status = self.t_status(self.other_node(h[1]));
        let (e1, e2) = (self.pair_support_value(h[0]), self.pair_support_value(h[1]));
        if !e1.valid || !e2.valid {
            return TStatus::Failed.worse(status);
        }
        let values = [e1.value, e2.value];
        let result = match self.bond_geometry(self.bonds[h[0]].g_node).alias().0 {
            0 => self.c_sym_pp_d(star, h, values, root),
            1 if e1.kind == ConstraintKind::ANGLE => self.c_sym_lla_d(star, h, values, root),
            1 => self.c_sym_lld_a(star, h, values, root),
            _ => TStatus::Failed,
        };
        result.worse(status)
    }

    /// The end of `DCM2_c_sym_pp_d` (0xadd340) and of `DCM2_c_sym_lla_d` (0xadd620) after the transform `t` of the
    /// node M2 of the second support: M2 moves by `t` (`DCM2_gm_transform`). Then T = the identity, and the other end
    /// E of the pair gets `DCM2_t_make_symmetric(E, M2, A, r, T)` with r = `root(1)` of the SYMMETRIC d node, and moves
    /// by T (geometry slot 38). E is F if M2 is M (the geometries of B1 and B2 that move are the same), else M. O(1).
    fn pair_reflect_second_end(&mut self, star: Id<GNode>, h: [Id<Bond>; 2], t: &mut Transform2d) {
        let (m, f, m2) = (self.bonds[h[0]].g_node, self.other_node(h[0]), self.bonds[h[1]].g_node);
        let axis = self.star_third_node(star);
        self.gm_transform(m2, t);
        t.set_identity();
        let root = self.d_nodes[self.symmetry_origin(star)].data.root(1);
        let end = if m == m2 { f } else { m };
        self.t_make_symmetric(end, m2, axis, root, t);
        self.gm_transform(end, t);
    }

    /// `DCM2_c_sym_pp_d(B1, B2, B3, root)` (0xadd340): the construction of two symmetric points with the support B1
    /// between them and the second support B2. `values` are the values of B1 and B2. O(1).
    ///
    /// 1. A copy of B1 gets the geometry M2 of B2 that moves (`load_geom(M2, false)`), the axis A of B3 as its partner
    ///    (`load_geom_f`), and the value `0.5·v1`: M2 is at the distance `v1/2` from the axis.
    /// 2. T = the identity, and the status is `DCM2_t_2d(copy, B2, root, T, false, false, 0.0)` ([`t_2d`]). The
    ///    status 0 negates the value of the copy and calls `DCM2_t_2d` again with the same T.
    /// 3. A status that is not 0 moves M2 and reflects the other end ([`Self::pair_reflect_second_end`]).
    ///
    /// The copy holds a pointer to the dimension data of B1. The port copies the data of the copy and of B2 back to
    /// the d nodes of `h`.
    ///
    /// # Panics
    ///
    /// As [`t_2d`], and for a spline end ([`BondData::detached`]).
    fn c_sym_pp_d(&mut self, star: Id<GNode>, h: [Id<Bond>; 2], values: [f64; 2], root: i32) -> TStatus {
        let [b1, mut b2, b3] = self.pair_two_support_bonds(star, h, values, "DCM2_c_sym_pp_d", 0xad_d340);
        let mut copy = b1;
        copy.load_geom(*b2.moving(), false);
        copy.load_geom_f(*b3.fixed());
        copy.value = 0.5 * b1.value;
        let mut t = Transform2d::IDENTITY;
        let mut status = t_2d(&mut copy, &mut b2, root, &mut t, false, None);
        if status == TStatus::Failed {
            copy.value = -copy.value;
            status = t_2d(&mut copy, &mut b2, root, &mut t, false, None);
        }
        self.store_bond_roots(h[0], copy.dimension);
        self.store_bond_roots(h[1], b2.dimension);
        if status != TStatus::Failed {
            self.pair_reflect_second_end(star, h, &mut t);
        }
        status
    }

    /// `DCM2_c_sym_lla_d(B1, B2, B3, root)` (0xadd620): the construction of two symmetric lines with the angle support
    /// B1 between them and the second support B2 from the line M2 to a point. `values` are the values of B1 and B2.
    /// O(1).
    ///
    /// 1. s1 = `DCM2_c_sym_lla(B1, B3, root)` ([`Self::c_sym_lla`]) turns M and F.
    /// 2. T = the identity. A partner P of B2 whose alias (slot 3) is not 0 gives s2 = s1. Else s2 =
    ///    `DCM2_t_l_p_translate(B2, T)` ([`t_l_p_translate`]), with the geometries after step 1.
    /// 3. With a status `worse(s1, s2)` that is not 0, M2 moves by T and the other end is reflected
    ///    ([`Self::pair_reflect_second_end`]).
    ///
    /// # Panics
    ///
    /// For a spline end ([`BondData::detached`]).
    fn c_sym_lla_d(&mut self, star: Id<GNode>, h: [Id<Bond>; 2], values: [f64; 2], root: i32) -> TStatus {
        let (name, address) = ("DCM2_c_sym_lla_d", 0xad_d620);
        let [b1, ..] = self.pair_two_support_bonds(star, h, values, name, address);
        let axis = self.star_third_node(star);
        let origin = self.symmetry_origin(star);
        let first = self.c_sym_lla(h[0], b1, axis, origin, root);
        // The bond B2 of the original reads the geometries after the moves of step 1.
        let [_, b2, _] = self.pair_two_support_bonds(star, h, values, name, address);
        let mut t = Transform2d::IDENTITY;
        let second = if b2.gm_alias_f().0 == 0 {
            t_l_p_translate(&b2, &mut t)
        } else {
            first
        };
        let status = first.worse(second);
        if status != TStatus::Failed {
            self.pair_reflect_second_end(star, h, &mut t);
        }
        status
    }

    /// `DCM2_c_sym_lld_a(B1, B2, B3, root)` (0xadd830): the construction of two symmetric lines with the support B1
    /// between them (not an angle) and the second support B2 (an angle) of the line M2. `values` are the values of B1
    /// and B2. O(1).
    ///
    /// 1. A new dimension data of the type 0 (DISTANCE) of M2 (the geometry of B2 that moves) and the axis A (the
    ///    partner of B3): `initialise(true, g2 +138)` and `set_root(root, g2 +138, 0)`. The bond D of M2 and A with
    ///    that data has the order 1 and the value `0.5·v1`: M2 goes to the distance `v1/2` from the axis.
    /// 2. T = the identity, and the status is `DCM2_t_1d_1a(D, B2, T, null)` ([`t_1d_1a`]).
    /// 3. A status that is not 0 moves M2 and reflects the other end ([`Self::pair_reflect_second_end`]).
    ///
    /// The writes of the construction go to the new dimension data, which the original then deletes.
    ///
    /// # Panics
    ///
    /// As [`t_1d_1a`], and for a spline end ([`BondData::detached`]).
    fn c_sym_lld_a(&mut self, star: Id<GNode>, h: [Id<Bond>; 2], values: [f64; 2], root: i32) -> TStatus {
        let [b1, b2, b3] = self.pair_two_support_bonds(star, h, values, "DCM2_c_sym_lld_a", 0xad_d830);
        let globals = b1.globals;
        let mut data = DimensionData::new(
            ConstraintKind::DISTANCE,
            false,
            0.0,
            0,
            None,
            Some((b2.moving_kind, b3.fixed().kind)),
        );
        data.initialise_roots(true);
        data.set_root(root, globals.root_writes, 0);
        let mut d = BondData::with_root(
            Some(*b2.moving()),
            Some(*b3.fixed()),
            Some(data),
            true,
            1,
            0.5 * b1.value,
            globals,
        );
        let mut t = Transform2d::IDENTITY;
        let status = t_1d_1a(&mut d, &b2, &mut t, None);
        if status != TStatus::Failed {
            self.pair_reflect_second_end(star, h, &mut t);
        }
        status
    }

    /// The one-support path of `compute_root` (0xae34b0): the construction of the support `h` with the d node d. O(1).
    ///
    /// Slot 156 of d gives the value v ([`Self::pair_support_value`]). A value that is not valid gives the status 0.
    /// B1 = `DCM2_bond_data(M, F, dim_end(h), v)` with M the node of `h` and F the other node, and B2 =
    /// `DCM2_bond_data(M, A, dim_end(h1 of the SYMMETRIC d node), 0.0)` with A the axis. A point M gives
    /// `DCM2_c_sym_pp` (0xadce80, [`Self::c_sym_pp`]), and a line M with an angle d node (slot 204) gives
    /// `DCM2_c_sym_lla` (0xadd070, [`Self::c_sym_lla`]) with the root number of the pair. Each other type gives 0.
    fn pair_one_support(&mut self, star: Id<GNode>, h: Id<Bond>, root: i32) -> TStatus {
        let d = self.bonds[h].d_node;
        let (own, other, axis) = (self.bonds[h].g_node, self.other_node(h), self.star_third_node(star));
        // Slot 156 writes the dimension data of an internal equal distance, and B1 reads the data after the write.
        let ev = self.pair_support_value(h);
        let dn = &self.d_nodes[d];
        let globals = self.bond_globals();
        if !ev.valid {
            return TStatus::Failed;
        }
        // Geometry slot 3 (`alias`): a circle and a fixed radius circle take the point path.
        let kind = self.geometry(own).kind.class_alias().0;
        let angle = kind == 1 && self.d_angle(d);
        if kind != 0 && !angle {
            return TStatus::Failed;
        }
        // `c_sym_pp` and `c_sym_lla` move the two ends while they keep the bond, thus the bond borrows no spline.
        let (name, address) = if angle {
            ("DCM2_c_sym_lla", 0xad_d070)
        } else {
            ("DCM2_c_sym_pp", 0xad_ce80)
        };
        let plain = |g: Id<GNode>| self.bond_geometry(g).detached(name, address, "B.4");
        let b1 = BondData::with_root(
            Some(plain(own)),
            Some(plain(other)),
            Some(dn.data),
            dn.bonds[0] == h,
            0,
            ev.value,
            globals,
        );
        let origin = self.symmetry_origin(star);
        if angle {
            self.c_sym_lla(h, b1, axis, origin, root)
        } else {
            self.c_sym_pp(h, b1, axis, origin)
        }
    }

    /// `DCM2_c_sym_lla(B1, B2, root)` (0xadd070): the construction of two lines that are symmetric about an axis,
    /// with the angle support `h` between them. B2 gives only the axis A and the dimension data of the SYMMETRIC d node
    /// `origin`: r2 is its `root(1)`. `root` is the root number of the pair (`DCM2_g_node::root_number`). O(1).
    ///
    /// 1. A copy of B1 gets A as its partner (`load_geom_f`).
    /// 2. a = `fmod(v, 2π)` of the value v of B1, plus 2π if a < 0 (`comisd` with `jbe`: a NaN stays). With r2 = 2,
    ///    a = a − π. Then h = a·0.5. With o the order byte of B1 (+40) plus 1, h = h + π if r2 = 2 and
    ///    `root` = o, or if `root` = 2 and r2 = 1. The copy gets the value h: the angle of M to the axis.
    /// 3. T = the identity, `DCM2_t_l_l_a(copy, T, null)` turns the line M of `h`, and M moves by T
    ///    (`DCM2_gm_transform`).
    /// 4. T becomes the identity, `DCM2_t_make_symmetric(F, M, A, r2, T)` gives the move of the other line F onto the
    ///    reflection of M, and F moves by T (geometry slot 38). The result is 2.
    ///
    /// `DCM2_t_l_l_a` writes no root, thus the dimension data of the d node of `h` does not change.
    fn c_sym_lla(&mut self, h: Id<Bond>, b1: BondData, axis: Id<GNode>, origin: Id<DNode>, root: i32) -> TStatus {
        use std::f64::consts::{PI, TAU};
        let (own, other) = (self.bonds[h].g_node, self.other_node(h));
        let r2 = self.d_nodes[origin].data.root(1);
        let mut copy = b1;
        copy.load_geom_f(self.bond_geometry(axis));
        let mut a = d3u::maths::fmod(b1.value, TAU);
        if a < 0.0 {
            a += TAU;
        }
        if r2 == 2 {
            a -= PI;
        }
        let mut half = a * 0.5;
        let order = i32::from(b1.order) + 1;
        if (r2 == 2 && root == order) || (root == 2 && r2 == 1) {
            half += PI;
        }
        copy.value = half;
        let mut t = Transform2d::IDENTITY;
        let _ = crate::construct::points_lines::t_l_l_a(&copy, &mut t, None);
        self.gm_transform(own, &t);
        t.set_identity();
        self.t_make_symmetric(other, own, axis, r2, &mut t);
        self.gm_transform(other, &t);
        TStatus::Exact
    }

    /// `DCM2_c_sym_pp(B1, B2, root)` (0xadce80): the construction of two points that are symmetric about an axis,
    /// with the support `h` between them. B2 gives only the axis A and the dimension data of the SYMMETRIC d node
    /// `origin`. The third argument is not read. O(1).
    ///
    /// 1. A copy of B1 gets A as its partner (`load_geom_f`), the value `0.5·v`, and the root `root(1)` of the
    ///    dimension data of B1 (`set_root`, which writes the two roots of that data).
    /// 2. `DCM2_t_p_l` of the copy gives T: the point M of `h` moves to the distance `0.5·v` from A.
    /// 3. If T is not 0: M moves by T (`DCM2_gm_transform`). Then T becomes the identity, and
    ///    `DCM2_t_make_symmetric(F, M, A, r, T)` with `r` = `root(1)` of the SYMMETRIC data gives the move of the other
    ///    point F onto the reflection of M. F moves by T (geometry slot 38). The result is 2.
    ///
    /// The copy holds a pointer to the dimension data of the d node of `h`. The port writes the data of the copy back
    /// to that d node.
    fn c_sym_pp(&mut self, h: Id<Bond>, b1: BondData, axis: Id<GNode>, origin: Id<DNode>) -> TStatus {
        let (own, other) = (self.bonds[h].g_node, self.other_node(h));
        let mut copy = b1;
        copy.load_geom_f(self.bond_geometry(axis));
        copy.value = 0.5 * b1.value;
        copy.set_root(b1.kept_root());
        // The original writes the roots before `DCM2_t_p_l`. `t_p_l` reads only the copy, thus the order of the two
        // has no effect, and the copy (that borrows the axis) is dead before the write.
        let mut t = Transform2d::IDENTITY;
        let status = t_p_l(&copy, &mut t);
        self.store_bond_roots(h, copy.dimension);
        if status == TStatus::Failed {
            return status;
        }
        self.gm_transform(own, &t);
        t.set_identity();
        let root = self.d_nodes[origin].data.root(1);
        self.t_make_symmetric(other, own, axis, root, &mut t);
        self.gm_transform(other, &t);
        TStatus::Exact
    }

    /// `DCM2_gm_make_symmetric(a, b, axis, root)` (0x5c7150): T = the identity, [`Self::t_make_symmetric`], then
    /// geometry slot 38 of `a` with T (`apply_transform(T, false)`). O(1).
    pub fn gm_make_symmetric(&mut self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>, root: i32) {
        let mut t = Transform2d::IDENTITY;
        self.t_make_symmetric(a, b, axis, root, &mut t);
        self.gm_transform(a, &t);
    }

    /// `DCM2_t_make_symmetric(a, b, axis, root, T)` (0xadccd0): T gets the move of `a` onto the reflection of `b` in
    /// the axis. O(1).
    ///
    /// For a point (the types 0 and 12 of `a`): with p = slot 169 (`value(true, root)`) of `b` and q = slot 169 of
    /// `a`, T gets the translation `DCM2_gm_reflect(p, axis) − q` (`then_translate`). A line gives
    /// [`crate::construct::three_ended::t_make_ll_symmetric`] with the root. A circle (the type 2) gets the translation
    /// of a point, then `DCM2_t_make_radii_equal(a, b, T)` (0xb1f220): `then_offset_1` of T with r(b) − r(a) (slot
    /// 54, in this sequence).
    ///
    /// # Panics
    ///
    /// For an ellipse (`t_make_ee_symmetric`, task B.4), and for a scaled T in `then_offset_1` (task B.5). The type 12
    /// reads the position of a circle, which is the same read.
    pub fn t_make_symmetric(&self, a: Id<GNode>, b: Id<GNode>, axis: Id<GNode>, root: i32, t: &mut Transform2d) {
        self.t_make_symmetric_geometry(
            &self.bond_geometry(a),
            &self.bond_geometry(b),
            &self.bond_geometry(axis),
            root,
            t,
        );
    }

    /// [`Self::t_make_symmetric`] (0xadccd0) of three geometries: the geometry of a node, or a copy. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::t_make_symmetric`].
    pub fn t_make_symmetric_geometry(
        &self,
        a: &BondGeometry<'_>,
        b: &BondGeometry<'_>,
        axis: &BondGeometry<'_>,
        root: i32,
        t: &mut Transform2d,
    ) {
        let view = self.bond_globals().view;
        let reflect = |t: &mut Transform2d| {
            let p = b.value(&view);
            let reflected = super::rigid_star::gm_reflect(p, axis, &view);
            let q = a.value(&view);
            t.then_translate(reflected - q);
        };
        match a.kind.0 {
            0 | 12 => reflect(t),
            1 => crate::construct::three_ended::t_make_ll_symmetric(a, b, axis, root, t, &self.bond_globals()),
            2 => {
                reflect(t);
                // `DCM2_t_make_radii_equal(a, b, T)` (0xb1f220): the radius of `b` (slot 54), then of `a`.
                let rb = b.radius(&view);
                let delta = rb - a.radius(&view);
                crate::construct::circle_centre::then_offset_1(t, delta);
            }
            3 => not_ported("t_make_ee_symmetric", 0xad_ccd0, "B.4"),
            _ => {}
        }
    }

    /// `DCM2_symmetric_pair::restore_graph()` (slot 186, 0xae33c0). O(1).
    ///
    /// 1. A pair with the status `RESOLVED`: slot 29 `set_status(13, 0)` of the pair, gact, goth, and the star.
    /// 2. Slot 214 ([`Self::pair_activate_transient_bonds`]).
    pub fn pair_restore_graph(&mut self, pair: Id<GNode>) {
        let star = self.pair_data(pair).star;
        if self.s_status(pair) == RESOLVED {
            for g in [pair, self.gact_node(star), self.goth_node(star), star] {
                self.set_node_status(g, UNDER_DEF);
            }
        }
        self.pair_activate_transient_bonds(pair);
    }

    /// `DCM2_symmetric_pair::activate_transient_bonds()` (slot 214, 0xae24e0): slot 53 (`make_active`, 0x3ff160) of
    /// the three star d nodes: the first bond, then the second bond of each becomes active. O(1).
    pub fn pair_activate_transient_bonds(&mut self, pair: Id<GNode>) {
        let star = self.pair_data(pair).star;
        for d in self.star_d_nodes(star) {
            let [h1, h2] = self.d_nodes[d].bonds;
            self.activate_bond(h1);
            self.activate_bond(h2);
        }
    }

    /// `DCM2_symmetric_pair::passify_transient_bonds()` (slot 213, 0xae2dd0): `DCM2_d_node::make_passive` of the
    /// three star d nodes of the star (+528, +536, +544 of the star). O(1).
    pub fn pair_passify_transient_bonds(&mut self, pair: Id<GNode>) {
        let star = self.pair_data(pair).star;
        for d in self.star_d_nodes(star) {
            self.make_passive(d);
        }
    }

    /// `DCM2_symmetric_pair::erase()` (slot 21, 0xae2560): the supports array (+528) goes, then `DCM2_g_node::erase`
    /// (0x5fb5b0). O(1).
    ///
    /// `system(true)` of a pair (slot 55, 0xae24c0) gives 1, thus the partition gets no `erasing` call, and the
    /// frustum gets no `erased_node` callback. A pair has no bond and no radius bond of its own.
    ///
    /// # Panics
    ///
    /// If the node is not a symmetric pair, or if it has a bond.
    pub fn erase_symmetric_pair(&mut self, pair: Id<GNode>) {
        assert!(
            self.g_nodes[pair].symmetric_pair.is_some(),
            "erase_symmetric_pair of a node that is not a symmetric pair"
        );
        let list = self.g_nodes[pair].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a symmetric pair with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, pair, None, None);
        let node = self.g_nodes.remove(pair).expect("the pair is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }
}

mod roots;
mod s_index;

#[cfg(test)]
mod tests;
