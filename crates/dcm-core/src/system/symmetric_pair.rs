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

use d3u::geom::Vec2;
use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::resolve::RESOLVED;
use super::{Partition, System};
use crate::construct::bond::BondData;
use crate::construct::geometry::BondGeometry;
use crate::construct::points_lines::{r_p_l, t_p_l};
use crate::measure::residual::d_node_effective_value;
use crate::measure::roots::CircleRoot;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::TStatus;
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
    /// The result is `None` for a second bond of the type 40, and for a bond of another type whose d node has bit 0
    /// of the v node flag word +228. The port keeps no such bit: no writer of the slice sets it.
    fn pair_star_bond(&self, g: Id<GNode>) -> Option<(Id<GNode>, Id<DNode>)> {
        let mut found = None;
        for h in self.active_bonds(g) {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].kind != ConstraintKind::SYMMETRY {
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
    /// bond, a help point (`n_help_points`) with an ellipse at the other end, slot 79 (`a_pgm_loop_spoke_d_node`,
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

    /// `DCM2_g_node::symmetric_pair_resolvable()` (0x920ce0). The result is the code 8 (`symmetric_pair_resolve`), 9
    /// (`position_only_symmetric_pair_resolve`), or 0. O(b) in the active bonds of the two ends.
    ///
    /// 1. The node has one active type 40 bond, and its star partner P (the graph node of slot 277) is movable (slot
    ///    94), has no active cf, and has no type bit of 0x4000380.
    /// 2. A node or a partner that is dragged directly makes the original stack the active bonds with the identity
    ///    class of P (`store_all_active`).
    /// 3. The count loop on the node (with P as the other end), then on P (with the node as the other end):
    ///    `pair_count_bonds`. A d node counts one time.
    /// 4. The type 40 d node with one row and the centre component (slot 304) on a line: the counts of the bonds,
    ///    of the rows, and of the angles decrease by 1 (the qword at 0xb89a28 is two dwords −1).
    /// 5. `coupled_constraints` is `false` (no internal equal dimension and no variable).
    ///    `pair_coupled_angles` of the stack (`DCM2_resolving_util::coupled_angles`, 0x923c00).
    /// 6. More than one angle: the code 9 for a line with one row more than the angles, else 0.
    /// 7. More than one `EQUAL_RADIUS`, a bond with more than one row, or more rows than the freedoms (+136) give 0.
    /// 8. A circle (the types 2 and 12) adds the active radius bonds (+176) of the two ends and their fixed-radius
    ///    circles: the code 8 needs a sum of 1 or less with the `EQUAL_RADIUS` bonds, and of 3 or less with the
    ///    rows. Each other type gives 8.
    ///
    /// # Panics
    ///
    /// For a drag (step 2): task B.4.
    #[must_use]
    pub fn symmetric_pair_resolvable(&self, g: Id<GNode>) -> i32 {
        let Some((partner, d40)) = self.pair_star_bond(g) else {
            return 0;
        };
        if self.unmovable(partner) || self.geometry(partner).type_bit & PARTNER_TYPE_BITS != 0 {
            return 0;
        }
        assert!(
            self.drag_status(g) == 0 && self.drag_status(partner) == 0,
            "store_all_active of a dragged end in symmetric_pair_resolvable (0x920ce0) comes with task B.4"
        );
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
        if self.pair_coupled_angles(&util, d40) {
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
        let end = match alt {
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
        self.rigid_star_rearrangement_resolvable(g)
    }

    /// The walk of `DCM2_end_of_chain` in `star_set_resolvable` (0x921840, decompiled lines 146 to 406). The result is
    /// the end of the chain, or `None`. O(n + b) in the nodes of the walk.
    ///
    /// A fixed set of `g` ([`Self::fixed_set_node`]) gives `None`. Else the first item of the walk is `g` with the count
    /// 0: a fixed set of the item gives `None`, and a found flag of
    /// [`Self::find_end_and_update_n_external_bonds`] gives its end. With no found flag and no bonds, the walk has no
    /// other item, thus the result is `None`.
    ///
    /// # Panics
    ///
    /// For an item with no found flag and a ladder bond: the walk of the star partners (`active_star` of slot 280 and
    /// the flags of the bonds and of the nodes, decompiled lines 241 to 381) comes with task B.4.
    #[must_use]
    pub fn end_of_chain(&self, g: Id<GNode>, along: u32, set_kind: i32) -> Option<Id<GNode>> {
        if self.fixed_set_node(g, None).is_some() || self.fixed_set_node(g, None).is_some() {
            // The original asks `fixed_set` of `g` again for the first item of the walk (0x921ce2).
            return None;
        }
        let mut count = 0;
        let (found, end, bonds) = self.find_end_and_update_n_external_bonds(g, along, set_kind, &mut count);
        if found {
            return end;
        }
        if !bonds.is_empty() {
            not_ported("the walk of the star partners in star_set_resolvable", 0x92_1840, "B.4");
        }
        None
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
        let mut others = Vec::with_capacity(stack.len());
        for &h in stack.iter().rev() {
            let (own, other) = (self.bonds[h].g_node, self.other_node(h));
            valid |= own == partner;
            if other == partner || other == g {
                others.push(axis);
                valid = true;
            } else {
                others.push(other);
            }
        }
        if !valid {
            return 0;
        }
        match others[..] {
            [other] => {
                if self.resolvable_code(other) != 0 || self.resolvable_code(axis) != 0 {
                    3
                } else {
                    1
                }
            }
            [_, _] | [_, _, _] => not_ported(
                "symmetric_pair_resolve_level with two or three supports",
                0x91_c260,
                "B.4",
            ),
            _ => 0,
        }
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
    /// 2. The `EQUAL_RADIUS` d node (+552) gets slot 58 with 11 (task B.4).
    /// 3. `resolve_common(R)` of gact, its root −1 (`set_root_number`, `DCM2_roots::override_values`), and slot 173
    ///    (`resolve_internal`). Then the same for goth. R is the list of the pair (+8), the resolved list.
    /// 4. `resolve_star(R)` (0x9cd2e0): `resolve_common(R)` of the star, then slot 29 `set_status(11, 0)` of the d node
    ///    of each active bond of the star.
    /// 5. Slot 213 ([`Self::pair_passify_transient_bonds`]), then gact and goth get the pair as their computing
    ///    object (+304).
    /// 6. `keep` stays `true`, thus the reset of the supports does not run.
    /// 7. For each support: slot 29 `set_status(11, 0)` of its d node, the bond at the other end becomes passive, and
    ///    slot 61 (`free_subgraph`). Then for each support: slot 63 (`move_dependent`) of its d node, and slot 177 of
    ///    the other node if it is not `RESOLVED`.
    /// 8. Slot 177 of the axis (the node of the first bond of the third star d node) if it is not `RESOLVED`.
    /// 9. With +561, the first support and its other bond become passive.
    /// 10. `move_radial_supports` of an end with radius bonds (+176), then slot 29 `set_status(11, 0)` of the pair.
    ///
    /// # Panics
    ///
    /// For an `EQUAL_RADIUS` d node (step 2) and the radius bonds of step 10: task B.4.
    pub fn resolve_pair(&mut self, p: Id<Partition>, pair: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        if !self.pair_calculate_roots(pair) {
            return false;
        }
        let data = self.pair_data(pair).clone();
        assert!(
            data.equal_radius.is_none(),
            "slot 58 of the EQUAL_RADIUS d node in resolve_pair (0xae4400) comes with task B.4"
        );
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
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            let other = self.bonds[h].pair.expect("a support has a pair bond");
            self.passify_bond(other);
            if let Some(star) = self.star_of_d(d) {
                self.star_free_subgraph(star);
            }
        }
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            if let Some(star) = self.star_of_d(d) {
                self.star_move_dependent(p, star, unknown);
            }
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
        assert!(
            !radial(self, gact) && !radial(self, goth),
            "DCM2_g_node_data::move_radial_supports in resolve_pair (0xae4400) comes with task B.4"
        );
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
    /// `keep` stays `true`, thus the port gives no flag. Slot 39 (0xae2970) gives `keep` only to the functions of
    /// `DCM2_star_set_base`, which stop (task B.4). `sym_pair_g_root` and `sym_pair_g_g_root` take no flag.
    /// `DCM2_roots::calculate` writes `false` only in the path of the combinations of inequalities, which the port does
    /// not have.
    pub fn pair_calculate_roots(&mut self, pair: Id<GNode>) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let supports = self.pair_support_h_nodes(pair);
        let root = self.pair_find_root_number(pair, &supports, ViewModelMode(0));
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
    /// Without +560 the root comes from the functions of `DCM2_star_set_base` with the node gact.
    ///
    /// # Panics
    ///
    /// For `sym_pair_g_g_root` (0xae27d0) and for the functions of `DCM2_star_set_base`: task B.4.
    pub fn pair_find_root_number(&mut self, pair: Id<GNode>, supports: &[Id<Bond>], mode: ViewModelMode) -> i32 {
        let data = self.pair_data(pair).clone();
        let saved = self.globals.apply_state;
        self.globals.apply_state = view_state(mode, saved, false, 0);
        assert!(
            data.between,
            "DCM2_star_set_base_g_root and its two-support and three-support forms in find_root_number (0xae2970) come \
             with task B.4"
        );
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
            2 => not_ported("sym_pair_g_g_root", 0xae_27d0, "B.4"),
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
    /// the root. A line M with an angle d node gives `DCM2_r_sym_lla`. Each other case gives −1.
    ///
    /// The copy holds a pointer to the dimension data of the d node of `h`, thus `DCM2_r_p_l` writes the root and
    /// the alignment of that d node, not of the SYMMETRIC d node. The port writes the data of the copy back to the d
    /// node of `h`.
    ///
    /// # Panics
    ///
    /// For a line with an angle: `DCM2_r_sym_lla` (0xadac20) comes with task B.4.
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
        match self.geometry(own).kind.0 {
            0 => {
                let mut copy = b1;
                copy.load_geom_f(self.bond_geometry(axis));
                let root = r_p_l(&mut copy, None);
                self.store_bond_roots(h, copy.dimension);
                root
            }
            1 if self.d_angle(d) => not_ported("DCM2_r_sym_lla", 0xad_ac20, "B.4"),
            _ => -1,
        }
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
    /// 2. With n the count of the supports and S = 2 (`Exact`): one support follows step 3. A second or third support
    ///    of the type 12 (the radii), +561, and two supports have other paths.
    /// 3. The support h with the d node d: slot 156 (`effective_value`) of d gives the value v. A value that is not
    ///    valid gives the status 0. B1 = `DCM2_bond_data(M, F, dim_end(h), v)` with M the node of h and F the other
    ///    node, and B2 = `DCM2_bond_data(M, A, dim_end(h1 of the SYMMETRIC d node), 0.0)` with A the axis. A point M
    ///    gives `DCM2_c_sym_pp` (0xadce80, `c_sym_pp`). Each other type gives 0 (a line with an angle d node:
    ///    `DCM2_c_sym_lla`).
    /// 4. The result is the worse of the status and S. A result that is not 0 applies the transform of the
    ///    supports (the identity, because the constructions of step 3 apply their transforms themselves) to gact
    ///    (`DCM2_gm_transform`), and goth becomes the reflection of gact (`gm_make_symmetric(goth, gact, A, r)`).
    ///
    /// The original does not read `prop` and does not write T.
    ///
    /// # Panics
    ///
    /// For a pair without +560 (`DCM2_star_set_base_g_compute` and its two-support and three-support forms), for two
    /// circles (`DCM2_gm_make_radii_equal`), for the type 12 supports, +561, two supports (`DCM2_c_sym_pp_d`,
    /// `DCM2_c_sym_lla_d`, `DCM2_c_sym_lld_a`), and a line with an angle (`DCM2_c_sym_lla`): task B.4.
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
        assert!(
            !matches!(self.geometry(gact).kind.0, 2 | 12),
            "DCM2_gm_make_radii_equal of two circles in compute_root (0xae34b0) comes with task B.4"
        );
        assert!(
            data.between,
            "DCM2_star_set_base_g_compute in compute_root (0xae34b0) comes with task B.4"
        );
        assert!(
            supports.len() == 1 && !data.line_three,
            "compute_root (0xae34b0) with {} supports or with +561 comes with task B.4",
            supports.len()
        );
        let status = self.pair_one_support(data.star, supports[0], self.g_nodes[pair].root_number);
        let result = status.worse(TStatus::Exact);
        if result != TStatus::Failed {
            self.gm_transform(gact, &Transform2d::IDENTITY);
            let root = self.d_nodes[origin].data.root(1);
            self.gm_make_symmetric(goth, gact, axis, root);
        }
        result
    }

    /// The SYMMETRIC d node of a symmetry star (+560 of the star). O(1).
    fn symmetry_origin(&self, star: Id<GNode>) -> Id<DNode> {
        self.g_nodes[star]
            .star
            .as_ref()
            .expect("a symmetry star has its data")
            .origin
    }

    /// Step 3 of [`Self::pair_compute_root`]: the construction of one support `h`. O(1).
    fn pair_one_support(&mut self, star: Id<GNode>, h: Id<Bond>, root: i32) -> TStatus {
        let _ = root;
        let d = self.bonds[h].d_node;
        let (own, other, axis) = (self.bonds[h].g_node, self.other_node(h), self.star_third_node(star));
        let dn = &self.d_nodes[d];
        let (e1, e2) = (self.bonds[dn.bonds[0]].g_node, self.bonds[dn.bonds[1]].g_node);
        let globals = self.bond_globals();
        assert!(
            !self.loader_writes(d),
            "slot 156 of a renormalised d node or an internal equal distance in pair_one_support comes with task B.5"
        );
        let ev = d_node_effective_value(
            &dn.data,
            CircleRoot(dn.circle_roots[1]),
            &self.value_in_view(e1),
            &self.value_in_view(e2),
            globals.linear,
        );
        if !ev.valid {
            return TStatus::Failed;
        }
        // `c_sym_pp` moves the two points while it keeps the bond, thus the bond borrows no spline.
        let plain = |g: Id<GNode>| self.bond_geometry(g).detached("DCM2_c_sym_pp", 0xad_ce80, "B.4");
        let b1 = BondData::with_root(
            Some(plain(own)),
            Some(plain(other)),
            Some(dn.data),
            dn.bonds[0] == h,
            0,
            ev.value,
            globals,
        );
        match self.geometry(own).kind.0 {
            0 => self.c_sym_pp(h, b1, axis, self.symmetry_origin(star)),
            1 if self.d_angle(d) => not_ported("DCM2_c_sym_lla", 0xad_d070, "B.4"),
            _ => TStatus::Failed,
        }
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
    /// [`crate::construct::three_ended::t_make_ll_symmetric`] with the root.
    ///
    /// # Panics
    ///
    /// For a circle (`DCM2_t_make_radii_equal`) and an ellipse (`t_make_ee_symmetric`): task B.4. The type 12 reads
    /// the position of a circle, which is the same read.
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
        match a.kind.0 {
            0 | 12 => {
                let view = self.bond_globals().view;
                let p = b.value(&view);
                let reflected = super::rigid_star::gm_reflect(p, axis, &view);
                let q = a.value(&view);
                t.then_translate(reflected - q);
            }
            1 => crate::construct::three_ended::t_make_ll_symmetric(a, b, axis, root, t, &self.bond_globals()),
            2 => not_ported("DCM2_t_make_radii_equal of DCM2_t_make_symmetric", 0xad_ccd0, "B.4"),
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

#[cfg(test)]
mod tests;
