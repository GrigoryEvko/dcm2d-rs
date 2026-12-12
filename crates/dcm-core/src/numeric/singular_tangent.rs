//! The singular tangent rows of a COINCIDENT (task N.3, part n): `DCM2_subdiagram::check_singular_tangent_row`
//! (0x97a920) with `singular_tangent_row` (0x979c00), `find_singular_tangent_row` (0x9798a0), and the static
//! `collect_nodes` (0x9783b0).
//!
//! `d_node_diag_row` (0xac4b50, decompiled lines 63 to 98) and `d_node_overdef_row` (0xac5090) call
//! `check_singular_tangent_row` for a COINCIDENT with none of the bits 0 and 2 of +296. If the first end is a point,
//! the bond is the first bond (+120). If only the second end is a point, the bond is the other bond (+64). If no end
//! is a point, no call occurs.
//!
//! `gdb` on `c8_arc` (step 47) measured this path for the COINCIDENT of a point: `check_singular_tangent_row` (from
//! 0xac4da9) → `find_singular_tangent_row` → `collect_nodes`, which gives 0. `tangent_corresponds` (0x978040),
//! `active_line_point_coi` (0x97bd20), and `find_nodes_in_subdiagram` (0x976200) do not run. The byte "use best
//! code" (manager globals +19) is 0. In `c8_fillet` (step 56) `collect_nodes` continues into `tangent_corresponds`,
//! and `make_singular_tangent_row` (0x976c60) makes a row (refer to [`super::singular_tangent_row`]).

use dcm_frustum::app::Application;

use super::allow_fixed::subdiagram_contains;
use super::singular_tangent_row::SingularRowState;
use super::subdiagram::Subdiagram;
use crate::branch;
use crate::measure::geometries::gm_distance_to_point;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::edit::status_slot;
use crate::system::nodes::{Bond, DNode, GNode, VNode};

/// The key of option 17403 (`FV74_55154`, 1 by default): with the option on, `collect_nodes` calls
/// `find_nodes_in_subdiagram`.
const OPTION_17403: i32 = 17_403;

/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default)
#[cfg(test)]
const OPTION_10510: i32 = 10_510;

/// The type bits of a set (0x4000380)
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The bit 0 of the flags +296 of a d node: an identity
const D_IDENTITY: u32 = 1;

/// The bond type 2 of `DCM2_g_node_util::path_between`: an identity
const IDENTITY_BOND: i32 = 2;

/// `DCM2_sing_tang_data` (72 bytes, constructor 0x975ea0): the nodes of one singular tangent. The manager globals
/// (+0) are not in the port.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct SingTangData {
    /// The bond of the first COINCIDENT at the point (+8, `hcoi1`)
    pub hcoi1: Option<Id<Bond>>,
    /// The bond of the second COINCIDENT at the point (+16, `hcoi2`)
    pub hcoi2: Option<Id<Bond>>,
    /// The point, the first curve, and the second curve (+24, +32, +40)
    pub g: [Option<Id<GNode>>; 3],
    /// The bond of the COINCIDENT of the search (+48)
    pub coincident: Option<Id<Bond>>,
    /// The bond of the other COINCIDENT (+56)
    pub other: Option<Id<Bond>>,
    /// The bond of the TANGENT at the first curve (+64)
    pub tangent: Option<Id<Bond>>,
}

/// The types of g3 that `check_other_constraints` (0x976b80) accepts for a g2 of the types 3 to 6 and 18 to 21: the
/// mask 0x3C107E (the types 1 to 6, 12, and 18 to 21)
const OTHER_PARAMETRIC_MASK: u32 = 0x3C_107E;

/// The constraint type of a symmetry star d node (`DCM2_dimension_type` 40)
const SYMMETRY_STAR: ConstraintKind = ConstraintKind(40);

/// The constraint type of a pattern star d node (`DCM2_dimension_type` 42)
const PATTERN_STAR: ConstraintKind = ConstraintKind(42);

/// The bit 0x8000 of the flag word +488 of a g node, which `DCM2_d_node::ignore` (0x40b290) compares at the two ends
const G_FLAG_8000: u32 = 0x8000;

/// Stop with a named panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// `DCM2_d_node::ignore()` (0x40b290): `true` if the bit 0x8000 of the flag word +488 is not the same at the two
    /// ends. Else, without the bit 1 of +296, `true` if the internal status is 4, 5, or 15. O(1).
    #[must_use]
    pub fn d_ignore(&self, d: Id<DNode>) -> bool {
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first]
            .pair
            .expect("a bond of a d node has the other bond (+64)");
        let bit = |h: Id<Bond>| self.g_nodes[self.bonds[h].g_node].flags & G_FLAG_8000 != 0;
        if bit(pair) != bit(first) {
            return true;
        }
        if self.d_nodes[d].flags & 2 != 0 {
            return false;
        }
        matches!(
            self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)],
            4 | 5 | 15
        )
    }

    /// `DCM2_g_node::store_all_bonds(type, stack, skip)` (0x5ecc80): push the bonds of `g` with the constraint type
    /// `kind` onto `stack`. O(b) in the bonds of `g` and of its identical nodes.
    ///
    /// For each bond h of `g` from the head, passive bonds also, with a d node that is not `skip`:
    ///
    /// 1. A d node that `ignore` ([`Self::d_ignore`]) accepts gives no push.
    /// 2. If the d node has the bit 0 of +296 (an identity) and one of its two bonds is active, the function recurses
    ///    into the other node of h, with the d node of h as `skip`.
    /// 3. Else h goes onto the stack if its type is `kind`, and if the identity class of `g` (+144) is 0 or less or
    ///    is not the class of the other node of h.
    ///
    /// The original reads the stack from the top, thus the caller reads `stack` from its end.
    ///
    /// # Panics
    ///
    /// For a bond with no other bond (+64).
    pub fn store_all_bonds_of_kind(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        skip: Option<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        self.store_all_bonds_of_kinds(g, &[kind], skip, stack);
    }

    /// `DCM2_g_node::store_all_bonds(type1, type2, stack, skip)` (0x5ecf80), and with one type 0x5ecc80: the same walk
    /// as [`Self::store_all_bonds_of_kind`] in one pass, with a push for each bond whose type is in `kinds`. O(b) in
    /// the bonds of `g` and of its identical nodes.
    pub fn store_all_bonds_of_kinds(
        &self,
        g: Id<GNode>,
        kinds: &[ConstraintKind],
        skip: Option<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        self.store_all_bonds_walk(g, kinds, skip, true, stack);
    }

    /// `DCM2_g_node::store_all_bonds_h_node_query(query, stack, skip)` (0x5ea6c0) with the query
    /// `DCM2_dn_is_suitable_for_sing_tan` (vtable 0xd991c0, `is_true` 0x97baf0: the type +236 of the d node is the
    /// type of the query): the walk of [`Self::store_all_bonds_of_kind`] with no `ignore` test of the d nodes. O(b)
    /// in the bonds of `g` and of its identical nodes.
    pub fn store_all_suitable_bonds(
        &self,
        g: Id<GNode>,
        kind: ConstraintKind,
        skip: Option<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        self.store_all_bonds_walk(g, &[kind], skip, false, stack);
    }

    /// The walk of [`Self::store_all_bonds_of_kinds`] and [`Self::store_all_suitable_bonds`]: `ignore_test` is the
    /// test of `DCM2_d_node::ignore` that only `store_all_bonds` makes. O(b) in the bonds.
    fn store_all_bonds_walk(
        &self,
        g: Id<GNode>,
        kinds: &[ConstraintKind],
        skip: Option<Id<DNode>>,
        ignore_test: bool,
        stack: &mut Vec<Id<Bond>>,
    ) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if skip == Some(d) || (ignore_test && self.d_ignore(d)) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if self.d_nodes[d].flags & 1 != 0 && !(self.bonds[h].passive && self.bonds[pair].passive) {
                self.store_all_bonds_walk(other, kinds, Some(d), ignore_test, stack);
                continue;
            }
            let class = self.g_nodes[g].identity_class;
            if (class > 0 && self.g_nodes[other].identity_class == class) || !kinds.contains(&self.d_nodes[d].kind) {
                continue;
            }
            stack.push(h);
        }
    }

    /// The other end of the bond `h`: the g node of the other bond (+64). O(1).
    ///
    /// # Panics
    ///
    /// For a bond with no other bond.
    pub(super) fn far_end(&self, h: Id<Bond>) -> Id<GNode> {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        self.bonds[pair].g_node
    }

    /// The d node of the bond `h` of the sing tang data. O(1).
    ///
    /// # Panics
    ///
    /// For no bond. `field` names the field of the data.
    fn data_d(&self, h: Option<Id<Bond>>, field: &str) -> Id<DNode> {
        self.bonds[h.unwrap_or_else(|| panic!("the sing tang data has no bond {field}"))].d_node
    }

    /// `check_singular_tangent_row` (0x97a920) of `d_node_diag_row` and `d_node_overdef_row` for the bond `h`:
    /// [`Self::singular_tangent_row`] with the d nodes of the second flag of `state`. For a row,
    /// [`Self::make_singular_tangent_row`] (0x976c60) sets the second flag, the row goes into `state`, and the
    /// result is `true`. O(b²) in the bonds of the ends.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::singular_tangent_row`] and [`Self::make_singular_tangent_row`].
    pub fn singular_tangent_check(&self, s: &Subdiagram, h: Id<Bond>, state: &mut SingularRowState) -> bool {
        let Some(data) = self.singular_tangent_row(s, h, &state.flagged) else {
            return false;
        };
        let row = self.make_singular_tangent_row(s, &data, state);
        state.made = Some(row);
        true
    }

    /// `DCM2_subdiagram::check_singular_tangent_row(h, first, flag, flag)` (0x97a920) with `singular_tangent_row`
    /// (0x979c00 for a COINCIDENT, 0x97ab40 for a TANGENT): the sing tang data of a new row, or `None` for no row.
    /// O(b²) in the bonds of the ends.
    ///
    /// The function makes a new flag and calls `singular_tangent_row`, then clears the new flag of each d node on its
    /// stack. `gdb` on `c8_fillet` measured the flags 0x2 and 0x4 of `d_node_diag_row`, and the second COINCIDENT of
    /// a row gives null with no search. Refer to [`Self::singular_tangent_row_from`] for the search.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::singular_tangent_row_from`].
    pub fn singular_tangent_row(&self, s: &Subdiagram, h: Id<Bond>, flagged: &[Id<DNode>]) -> Option<SingTangData> {
        let mut visited = Vec::new();
        self.singular_tangent_row_from(s, h, flagged, &mut visited)
    }

    /// `DCM2_subdiagram::singular_tangent_row(h, first, flag, flag, new flag, stack, shared)` (0x979c00): the sing
    /// tang data of a new row for the bond `h`, or `None`. `visited` holds the d nodes with the new flag (the stack
    /// of the d nodes). O(b²) in the bonds of the ends, for each level of the recursion.
    ///
    /// The d node of `h` gives null if it has the new flag (`visited`) or the second flag of the caller (`flagged`).
    /// Else it gets the new flag, and [`Self::find_singular_tangent_row`] runs. With no row, for a type other than 7
    /// (a tangent), four loops examine the star bonds of the types 40 (a symmetry star) and 42 (a pattern star) of
    /// g1 (the node of `h`) and g2 (the other end). Each loop reads the stars from the top of the shared stack
    /// (`examine`, the last push first). For a star bond b with the star partner P:
    ///
    /// 1. The stars of g1: the image I of g2 is `symmetric_to(axis, true, null, false, false)`
    ///    (`symmetric_to_by_query`) or `patterned_to(pattern, m)` (0x7bf040), with m the multiplier of
    ///    (g of b, P) (slot 293). A pattern star with no partner is ignored. For each COINCIDENT bond hc of P from
    ///    the top: the far node of hc has an identity class (+144) more than 0 that is the class of I, the two ends
    ///    of hc are members (`contains(g, false, true)`, 0xaafea0), and [`Self::find_singular_tangent_row`] of hc
    ///    gives the result.
    /// 2. The stars of g2: g1 must be symmetric to itself about the axis (slot 261, `self_symmetric`) or
    ///    patterned to itself (`self_patterned`, 0x7befe0). The COINCIDENT bonds of P need the class of g1, and
    ///    [`Self::find_singular_tangent_row`] of the other bond of hc (+64) gives the result.
    /// 3. As the loop 1, with the recursion on hc.
    /// 4. As the loop 2, with the recursion on the other bond of hc.
    ///
    /// Each loop and each stack of the COINCIDENT bonds has its own lock of the shared stack, thus the port gives
    /// each one its own vector.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::find_singular_tangent_row`] and of the callees, and for a symmetry star bond with no
    /// star partner (the original reads the bonds of a null node).
    pub fn singular_tangent_row_from(
        &self,
        s: &Subdiagram,
        h: Id<Bond>,
        flagged: &[Id<DNode>],
        visited: &mut Vec<Id<DNode>>,
    ) -> Option<SingTangData> {
        let d = self.bonds[h].d_node;
        if visited.contains(&d) || flagged.contains(&d) {
            return None;
        }
        visited.push(d);
        if let Some(data) = self.find_singular_tangent_row(s, h, flagged) {
            return Some(data);
        }
        if self.d_nodes[d].kind == ConstraintKind::TANGENT {
            return None;
        }
        let (g1, g2) = (self.bonds[h].g_node, self.far_end(h));
        // The image of g2 through a star bond of g1 (the loops 1 and 3).
        let image_of_g2 =
            |b: Id<Bond>, star: Id<GNode>, partner: Option<Id<GNode>>| self.star_image(b, star, partner, g2);
        // g1 if it is symmetric or patterned to itself through a star bond of g2 (the loops 2 and 4).
        let g1_to_itself =
            |b: Id<Bond>, star: Id<GNode>, _: Option<Id<GNode>>| self.star_self_image(b, star, g1).then_some(g1);
        for recurse in [false, true] {
            if let Some(data) = self.star_coincidents(s, g1, false, recurse, flagged, visited, image_of_g2) {
                return Some(data);
            }
            if let Some(data) = self.star_coincidents(s, g2, true, recurse, flagged, visited, g1_to_itself) {
                return Some(data);
            }
        }
        None
    }

    /// The type of the d node of the star bond `b`: 40 or 42. O(1).
    pub(super) fn star_kind(&self, b: Id<Bond>) -> i32 {
        self.d_nodes[self.bonds[b].d_node].kind.0
    }

    /// The star of the star bond `b` (slot 279) and the star partner of its node (`DCM2_h_node::star_partner`,
    /// 0x61dd70). O(log n).
    ///
    /// # Panics
    ///
    /// For a star bond with no star.
    pub(super) fn star_and_partner(&self, b: Id<Bond>) -> (Id<GNode>, Option<Id<GNode>>) {
        let star = self
            .star_of_d(self.bonds[b].d_node)
            .unwrap_or_else(|| panic!("a star bond of the type {} has its star (slot 279)", self.star_kind(b)));
        (star, self.star_partner_of(star, self.bonds[b].g_node))
    }

    /// The image of `g` through the star bond `b` of the star `star`, as `singular_tangent_row` (0x979c00) and
    /// `find_constraint_repeated` (0xaa40d0) read it. O(n + b) in the identicals of `g`.
    ///
    /// - A symmetry star (40): `DCM2_g_node::symmetric_to(axis, true, null, false, false)` (0xae0730), with the axis
    ///   of slot 287 (the third node of the star).
    /// - A pattern star (42): `DCM2_g_node::patterned_to(pattern, m)` (0x7bf040), with the pattern node of slot 290
    ///   (the third node of the star) and m the multiplier of slot 293 for (the node of `b`, `partner`).
    ///
    /// # Panics
    ///
    /// For a pattern star bond with no partner (the callers ignore such a bond first), and for the panics of the
    /// callees.
    pub(super) fn star_image(
        &self,
        b: Id<Bond>,
        star: Id<GNode>,
        partner: Option<Id<GNode>>,
        g: Id<GNode>,
    ) -> Option<Id<GNode>> {
        let third = self.star_third_node(star);
        if self.star_kind(b) == SYMMETRY_STAR.0 {
            return self.symmetric_to_by_query(g, third);
        }
        let origin = self
            .pattern_star_origin(self.bonds[b].d_node)
            .expect("a star d node of a pattern star has its PATTERNED d node");
        let partner = partner.expect("a pattern star bond with no partner gives no image");
        let m = self.signed_pattern_multiplier(origin, self.bonds[b].g_node, partner);
        self.patterned_to_node(g, third, m)
    }

    /// `true` if `g` is its own image through the star bond `b` of the star `star`: slot 261 (`self_symmetric(axis,
    /// true, null)`) for a symmetry star (40), and `self_patterned(pattern)` (0x7befe0) for a pattern star (42).
    /// O(b) in the bonds of `g`.
    ///
    /// # Panics
    ///
    /// For the panics of `self_symmetric`.
    pub(super) fn star_self_image(&self, b: Id<Bond>, star: Id<GNode>, g: Id<GNode>) -> bool {
        let third = self.star_third_node(star);
        if self.star_kind(b) == SYMMETRY_STAR.0 {
            self.self_symmetric(g, third)
        } else {
            self.self_patterned(g, third)
        }
    }

    /// One loop of [`Self::singular_tangent_row_from`] on the star bonds of `g`, from the top. `image` gives the node
    /// I of the star bond b and its star, or `None` for no search. With I, each COINCIDENT bond hc of the star
    /// partner (from the top) whose far node has the identity class of I (more than 0), with its two ends in `s`,
    /// goes to the search. The search takes hc, or with `other_bond` the other bond of hc (+64). With `recurse`, the
    /// search is [`Self::singular_tangent_row_from`], else [`Self::find_singular_tangent_row`]. O(b²) in the bonds
    /// of `g` and of the partners.
    ///
    /// # Panics
    ///
    /// For a star bond with no star (slot 279), and for a symmetry star bond with no star partner.
    #[allow(clippy::too_many_arguments)]
    fn star_coincidents(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        other_bond: bool,
        recurse: bool,
        flagged: &[Id<DNode>],
        visited: &mut Vec<Id<DNode>>,
        image: impl Fn(Id<Bond>, Id<GNode>, Option<Id<GNode>>) -> Option<Id<GNode>>,
    ) -> Option<SingTangData> {
        let mut stars = Vec::new();
        self.store_all_bonds_of_kinds(g, &[SYMMETRY_STAR, PATTERN_STAR], None, &mut stars);
        for &b in stars.iter().rev() {
            let (star, partner) = self.star_and_partner(b);
            if self.star_kind(b) == PATTERN_STAR.0 && partner.is_none() {
                continue;
            }
            let Some(target) = image(b, star, partner) else {
                continue;
            };
            let partner = partner.unwrap_or_else(|| {
                panic!("a symmetry star bond with no star partner in singular_tangent_row (0x979c00)")
            });
            let class = self.g_nodes[target].identity_class;
            let mut coincidents = Vec::new();
            self.store_all_bonds_of_kind(partner, ConstraintKind::COINCIDENT, None, &mut coincidents);
            for &hc in coincidents.iter().rev() {
                let far = self.far_end(hc);
                let c = self.g_nodes[far].identity_class;
                if c <= 0
                    || c != class
                    || !self.contains_member(s, self.bonds[hc].g_node)
                    || !self.contains_member(s, far)
                {
                    continue;
                }
                let next = if other_bond {
                    self.bonds[hc]
                        .pair
                        .expect("a bond of a d node has the other bond (+64)")
                } else {
                    hc
                };
                let found = if recurse {
                    self.singular_tangent_row_from(s, next, flagged, visited)
                } else {
                    self.find_singular_tangent_row(s, next, flagged)
                };
                if found.is_some() {
                    return found;
                }
            }
        }
        None
    }

    /// `DCM2_subdiagram::find_singular_tangent_row(h, first, flag, flag)` (0x9798a0) before its last call,
    /// `make_singular_tangent_row` (0x976c60, [`Self::singular_tangent_check`] makes that call): the sing tang data of
    /// a new row, or `None`. O(b²) in the bonds of the ends.
    ///
    /// 1. A d node with the second flag (`flagged`) gives `None`.
    /// 2. The data gets `h` at +8 and +48 for a COINCIDENT, or at +64 for the other types. [`Self::collect_nodes`]
    ///    must give `true`.
    /// 3. With option 17403 at 0, [`Self::find_nodes_in_subdiagram`] must give `true`.
    /// 4. The d node of +8 must not have the second flag.
    /// 5. [`Self::possible_end_tangent_row`] of the TANGENT (+64) must give `false`. The bonds of the TANGENT have no
    ///    +80 in the port.
    /// 6. With the bits 0x20, 0x40, or 0x80 of +296 on the TANGENT, the result is `None`. With such a bit on the
    ///    COINCIDENT of +48 or +56, that COINCIDENT must not be in the subdiagram. This is the result of the branches
    ///    of the decompiled lines 70 to 115.
    /// 7. [`Self::check_other_constraints`] must give `true`, and [`Self::zero_curvature_line_tangent`] `false`.
    /// 8. The original then gives the result of `make_singular_tangent_row` (0x976c60), which is null for some data
    ///    with an alias parametric curve: [`Self::singular_row_plan`] must give a row.
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn find_singular_tangent_row(
        &self,
        s: &Subdiagram,
        h: Id<Bond>,
        flagged: &[Id<DNode>],
    ) -> Option<SingTangData> {
        let d = self.bonds[h].d_node;
        if flagged.contains(&d) {
            return None;
        }
        let mut data = SingTangData::default();
        if self.d_nodes[d].kind == ConstraintKind::COINCIDENT {
            data.hcoi1 = Some(h);
            data.coincident = Some(h);
        } else {
            data.tangent = Some(h);
        }
        if !self.collect_nodes(s, &mut data) {
            return None;
        }
        if self.globals.options.get(OPTION_17403) == 0 && !self.find_nodes_in_subdiagram(s, &mut data) {
            return None;
        }
        if flagged.contains(&self.data_d(data.hcoi1, "+8")) {
            return None;
        }
        let d48 = self.data_d(data.coincident, "+48");
        let d56 = self.data_d(data.other, "+56");
        let tangent = self.data_d(data.tangent, "+64");
        if self.possible_end_tangent_row(s, tangent) {
            return None;
        }
        let bits = |x: Id<DNode>| self.d_nodes[x].flags & 0xE0;
        if bits(tangent) != 0 || (bits(d48) != 0 && contains_v(s, d48)) || (bits(d56) != 0 && contains_v(s, d56)) {
            return None;
        }
        let [g1, g2, g3] = data.g.map(|g| g.expect("collect_nodes gives the three g nodes"));
        if !self.check_other_constraints(s, g1, g2, g3) || self.zero_curvature_line_tangent(s, tangent) {
            return None;
        }
        // `make_singular_tangent_row` (0x976c60) gives the result, which is null with no row.
        self.singular_row_plan(s, &data).map(|_| data)
    }

    /// `collect_nodes(data, subdiagram)` (0x9783b0): `true` if `data` holds a singular tangent. A data with a
    /// COINCIDENT at +48 goes to [`Self::collect_coincident_nodes`], else the TANGENT of +64 goes to
    /// [`Self::collect_tangent_nodes`]. O(b²) in the bonds of the ends.
    ///
    /// # Panics
    ///
    /// For a data with no bond, and for the panics of the two cases.
    pub fn collect_nodes(&self, s: &Subdiagram, data: &mut SingTangData) -> bool {
        let h = data
            .coincident
            .or(data.tangent)
            .expect("collect_nodes (0x9783b0) of a data with no bond");
        if self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::TANGENT {
            self.collect_tangent_nodes(s, h, data)
        } else {
            self.collect_coincident_nodes(s, h, data)
        }
    }

    /// The TANGENT case of `collect_nodes` (0x9783b0, decompiled lines 205 to 351) for the bond `h`: `true` if a
    /// point is on the two ends of the TANGENT and the two COINCIDENTs are not in the subdiagram. O(b²) in the bonds
    /// of the ends.
    ///
    /// 1. The type classes must be in use ([`System::use_type_classes`]).
    /// 2. The type classes of the two ends (`DCM2_g_node::type_class`) must have the kinds 514 and 514, 514 and 1025,
    ///    or 1025 and 514.
    /// 3. `DCM2_pos_type_class::mutual_coincident` (slot 376, 0xb3d080) of the two classes with the kind 512 must
    ///    find a point. The first entry gives the bonds `h_from_mutual1` and `h_from_mutual2`, which go into the data
    ///    with [`Self::mutual_coincident`].
    /// 4. [`Self::tangent_corresponds`], then (with option 17403 on) [`Self::find_nodes_in_subdiagram`]. The
    ///    COINCIDENT of +8 must not be in the subdiagram, and the result is `true` if the COINCIDENT of +16 is not in
    ///    the subdiagram.
    ///
    /// The port has no type classes. The model gives each geometry its own class: a line has the kind 1025 and a
    /// circle the kind 514 (measured with `gdb` in `c8_fillet` and `o4_tangent_circles`), an ellipse the kind 519, and
    /// a spline the kind 16385. No pair of step 2 accepts the last two.
    ///
    /// # Panics
    ///
    /// For an end that is not a line, a circle, an ellipse, or a spline (the kind of its type class is not measured),
    /// and for
    /// the panics of the steps.
    pub fn collect_tangent_nodes(&self, s: &Subdiagram, h: Id<Bond>, data: &mut SingTangData) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let (a, b) = (self.bonds[h].g_node, self.far_end(h));
        let kind = |g: Id<GNode>| match self.geometry(g).kind.0 {
            1 => 1025,
            2 => 514,
            // Measured with `gdb` in `wide_19533_30`: the type class of an ellipse has the kind 519.
            3 => 519,
            // Measured with `gdb` in `wide_6781_30`: the type class of a spline has the kind 16385.
            5 => 16385,
            other => panic!(
                "the type class of a geometry of the type {other} (collect_nodes, 0x9783b0) is not measured (task N.3, \
                 part s)"
            ),
        };
        if !matches!((kind(a), kind(b)), (514, 514 | 1025) | (1025, 514)) {
            return false;
        }
        let Some((m1, m2)) = self.mutual_coincident(a, b) else {
            return false;
        };
        data.other = Some(m2);
        data.hcoi1 = Some(m1);
        data.hcoi2 = Some(m2);
        data.g = [
            Some(self.bonds[m1].g_node),
            Some(self.far_end(m1)),
            Some(self.far_end(m2)),
        ];
        data.coincident = Some(m1);
        if !self.tangent_corresponds(s, data) {
            return false;
        }
        if self.globals.options.get(OPTION_17403) != 0 && !self.find_nodes_in_subdiagram(s, data) {
            return false;
        }
        !contains_v(s, self.data_d(data.hcoi1, "+8")) && !contains_v(s, self.data_d(data.hcoi2, "+16"))
    }

    /// `DCM2_pos_type_class::mutual_coincident(other, 512, stack, false)` (slot 376, 0xb3d080) in the model with one
    /// type class for each geometry: the bonds at a point P of a COINCIDENT of P and `a` and of a COINCIDENT of P and
    /// `b` (`h_from_mutual1` and `h_from_mutual2` of the first entry). O(b·b′) in the bonds of `a` and of the points.
    ///
    /// `mark_coincidences` (slot 416) flags the point classes of the COINCIDENT bonds of the class of `a`, and
    /// `common_coincidence` keeps those with a COINCIDENT to the class of `b`. Each point class gives one entry (the
    /// flag of `common_coincidence`), and `coincident` (slot 256) takes the first item of the class of `a` to the
    /// point.
    ///
    /// The item list of a type class (+104) has the active bonds of the node in the opposite sequence of its bond
    /// list, then the passive bonds (measured with `gdb` in the CAD model of the seed 690). Thus the walk reads the
    /// active bonds of `a` from the tail, then the passive bonds, and keeps the first bond to each point. In that
    /// model `a` has an active and a passive COINCIDENT to the same point, and the original gives one entry.
    ///
    /// # Panics
    ///
    /// For more than one point: the order of the entries of the stack is not measured.
    #[must_use]
    pub fn mutual_coincident(&self, a: Id<GNode>, b: Id<GNode>) -> Option<(Id<Bond>, Id<Bond>)> {
        let mut found = Vec::new();
        let mut points = Vec::new();
        let list = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a].bonds);
        let (passive, active): (Vec<_>, Vec<_>) = list.into_iter().partition(|&h| self.bonds[h].passive);
        for h in active.into_iter().rev().chain(passive) {
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                continue;
            }
            let p = self.far_end(h);
            if self.geometry(p).kind != GeometryKind::POINT || points.contains(&p) {
                continue;
            }
            points.push(p);
            let on_b = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[p].bonds)
                .into_iter()
                .find(|&x| {
                    self.d_nodes[self.bonds[x].d_node].kind == ConstraintKind::COINCIDENT && self.far_end(x) == b
                });
            if let Some(m2) = on_b {
                let m1 = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                found.push((m1, m2));
            }
        }
        assert!(
            found.len() <= 1,
            "more than one mutual coincident point (DCM2_pos_type_class::mutual_coincident, 0xb3d080): the order of \
             the entries of the stack is not measured (task N.3, part s)"
        );
        found.pop()
    }

    /// The COINCIDENT case of `collect_nodes` (0x9783b0, decompiled lines 352 to 951) for the bond `h` (the data
    /// +48): `true` for a singular tangent. O(b²) in the bonds of the two ends.
    ///
    /// g1 is the node of `h` and g2 is the other end. The function stores the COINCIDENT bonds of g1, and the
    /// TANGENT bonds of g2 and of its original (slot 62, [`Self::split_original`]) if it is different. Then:
    ///
    /// 1. For each COINCIDENT bond hc of g1 and each TANGENT bond ht: the far node of hc has an identity class (+144)
    ///    more than 0, which is the class of the far node g3 of ht. The other bond of ht has no +80 (the port has
    ///    no such field), and the TANGENT does not have the bit 2 of +296. The two bonds of hc are passive, or the
    ///    parent of g3 (slot 48) is not the far node of hc. A g node of the slice is in the list of its partition,
    ///    thus its parent is not a g node. Then the data gets hc (+16, +56), g1, g2, g3, and ht (+64). If
    ///    [`Self::tangent_corresponds`] gives `true` and (with option 17403 on) [`Self::find_nodes_in_subdiagram`]
    ///    gives `true`, the result is `true`.
    /// 2. For each active TANGENT bond whose far node is a line (decompiled lines 483 to 699): if
    ///    [`Self::active_line_point_coi`] of g1 and the line finds a bond, the loop stops. Else
    ///    [`Self::symmetric_line_point_coi`] can find a COINCIDENT hp of the symmetric partner of g1 and the line. Then
    ///    the data gets hp (+16, +56), g1, g2, the line, and ht (+64). If [`Self::tangent_corresponds`] gives `true`
    ///    and (with option 17403 on) [`Self::find_nodes_in_subdiagram`] gives `true`, the result is `true`. Else the
    ///    loop goes to the next TANGENT bond.
    /// 3. For each DISTANCE bond of g2 (`store_all_bonds(0)`, from the top): an internal equal distance continues into
    ///    more tests (decompiled lines 776 to 937, `internal_distance_tangent_nodes`).
    ///
    /// With no such case, the result is `false`.
    ///
    /// The cache of the stacks of `DCM2_find_implied_sing_tangent_row` (+48 thru +64, the index of slot 176 of a node)
    /// keeps the stacks of the bonds between the calls of one `collect_nodes`. The bonds do not change in
    /// `collect_nodes`, thus the port makes each stack again.
    ///
    /// # Panics
    ///
    /// For a far node of hc that is a set (task N.3, part s), and for the case 3 with offset loop constraints (task
    /// C.1mg). With "use best code" (manager globals +19), the stacks come from [`Self::store_all_suitable_bonds`].
    pub fn collect_coincident_nodes(&self, s: &Subdiagram, h: Id<Bond>, data: &mut SingTangData) -> bool {
        // With "use best code" (manager globals +19), the stacks come from `store_all_bonds_h_node_query`, which does
        // not test `ignore`.
        let store = |g, kind, stack: &mut Vec<Id<Bond>>| {
            if self.globals.use_best_code {
                self.store_all_suitable_bonds(g, kind, None, stack);
            } else {
                self.store_all_bonds_of_kind(g, kind, None, stack);
            }
        };
        let (g1, g2) = (self.bonds[h].g_node, self.far_end(h));
        let mut coincidents = Vec::new();
        store(g1, ConstraintKind::COINCIDENT, &mut coincidents);
        let mut tangents = Vec::new();
        store(g2, ConstraintKind::TANGENT, &mut tangents);
        let original = self.split_original(g2);
        if original != g2 {
            store(original, ConstraintKind::TANGENT, &mut tangents);
        }
        for &hc in coincidents.iter().rev() {
            let near = self.far_end(hc);
            let class = self.g_nodes[near].identity_class;
            if class <= 0 {
                continue;
            }
            assert!(
                self.geometry(near).type_bit & SET_TYPE_BITS == 0,
                "the parent of a g node in a set (collect_nodes, 0x9783b0) comes with task N.3 (part s)"
            );
            for &ht in tangents.iter().rev() {
                let g3 = self.far_end(ht);
                if self.g_nodes[g3].identity_class != class || self.d_nodes[self.bonds[ht].d_node].flags & 4 != 0 {
                    continue;
                }
                data.hcoi2 = Some(hc);
                data.g = [Some(g1), Some(g2), Some(g3)];
                data.other = Some(hc);
                data.tangent = Some(ht);
                if self.tangent_corresponds(s, data)
                    && (self.globals.options.get(OPTION_17403) == 0 || self.find_nodes_in_subdiagram(s, data))
                {
                    return true;
                }
            }
        }
        for &ht in tangents.iter().rev() {
            let line = self.far_end(ht);
            if self.bonds[ht].passive || self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            // 0x978acb: a COINCIDENT of g1 to an identical of the line ends the loop of the tangents.
            if self.active_line_point_coi(g1, line).is_some() {
                break;
            }
            if let Some(hp) = self.symmetric_line_point_coi(g1, line) {
                data.hcoi2 = Some(hp);
                data.g = [Some(g1), Some(g2), Some(line)];
                data.other = Some(hp);
                data.tangent = Some(ht);
                if self.tangent_corresponds(s, data)
                    && (self.globals.options.get(OPTION_17403) == 0 || self.find_nodes_in_subdiagram(s, data))
                {
                    return true;
                }
            }
        }
        let mut distances = Vec::new();
        self.store_all_bonds_of_kind(g2, ConstraintKind::DISTANCE, None, &mut distances);
        if s.offset_loops && !distances.is_empty() {
            not_ported(
                "the DISTANCE walk of collect_nodes with offset loop constraints (the byte +365)",
                0x97_8c73,
                "C.1mg",
            );
        }
        for &hd in distances.iter().rev() {
            if self.internal_distance_tangent_nodes(s, hd, [g1, g2], &coincidents, data) {
                return true;
            }
        }
        false
    }

    /// The case 3 of `collect_nodes` (0x9783b0, decompiled lines 776 thru 937) for the DISTANCE bond `hd` of g2:
    /// `true` for a singular tangent. `coincidents` is the stack of the COINCIDENT bonds of g1, in the sequence of the
    /// pushes. O(t·b·c) in the TANGENT bonds of the far node, the DISTANCE bonds of their far nodes, and `coincidents`.
    ///
    /// 1. The d node D of `hd` must be an internal equal distance. A D with a passive bond also needs
    ///    `within_set`, the bit 1 of +296, or `in_parallel_with_dependence(false)` (0x408ab0). The far node X of `hd`
    ///    has the geometry type of g2, and the subdiagram contains D (`DCM2_subdiagram::contains`, 0xab0370).
    /// 2. Each TANGENT bond ht of X (`store_all_bonds(7)`, from the top) that has an active bond, with the far node Y:
    ///    each DISTANCE bond of Y (`store_all_bonds(0)`, from the top) with an active bond whose d node E is an
    ///    internal equal distance of the equal size of D (slot 274) in the subdiagram. Its far node Z must not be in
    ///    the identity class of g2 (+144, more than 0).
    /// 3. Each COINCIDENT bond hc of g1, from the top, whose far node is in the identity class of Z (more than 0),
    ///    gives the data hc (+16, +56), g1, g2, Z, and ht (+64). If [`Self::tangent_corresponds`] and
    ///    [`Self::find_nodes_in_subdiagram`] give `true` (with no test of option 17403), the result is `true`.
    ///
    /// # Panics
    ///
    /// For a TANGENT with offset loop constraints (the byte +365, the slot 129 test of the bit 1 of +296): task C.1mg.
    fn internal_distance_tangent_nodes(
        &self,
        s: &Subdiagram,
        hd: Id<Bond>,
        [g1, g2]: [Id<GNode>; 2],
        coincidents: &[Id<Bond>],
        data: &mut SingTangData,
    ) -> bool {
        let d = self.bonds[hd].d_node;
        let [b1, b2] = self.d_nodes[d].bonds;
        let passive = self.bonds[b1].passive || self.bonds[b2].passive;
        let kept = self.within_set(d) || self.d_nodes[d].flags & 2 != 0 || self.in_parallel_with_dependence(d);
        if (passive && !kept) || !self.an_internal_equal_distance(d) {
            return false;
        }
        let x = self.far_end(hd);
        if self.geometry(g2).kind != self.geometry(x).kind || !subdiagram_contains(s, self, d) {
            return false;
        }
        let both_passive = |h: Id<Bond>| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            self.bonds[h].passive && self.bonds[pair].passive
        };
        let size = self.equal_size_of_d(d);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let mut tangents = Vec::new();
        self.store_all_bonds_of_kind(x, ConstraintKind::TANGENT, None, &mut tangents);
        for &ht in tangents.iter().rev() {
            if s.offset_loops {
                not_ported(
                    "the TANGENT walk of the internal equal distance of collect_nodes with offset loop constraints",
                    0x97_8c73,
                    "C.1mg",
                );
            }
            if both_passive(ht) {
                continue;
            }
            let y = self.far_end(ht);
            let mut others = Vec::new();
            self.store_all_bonds_of_kind(y, ConstraintKind::DISTANCE, None, &mut others);
            for &he in others.iter().rev() {
                let e = self.bonds[he].d_node;
                if both_passive(he)
                    || !self.an_internal_equal_distance(e)
                    || self.equal_size_of_d(e) != size
                    || !subdiagram_contains(s, self, e)
                {
                    continue;
                }
                let z = self.far_end(he);
                if class(z) > 0 && class(z) == class(g2) {
                    continue;
                }
                for &hc in coincidents.iter().rev() {
                    let c = class(self.far_end(hc));
                    if c <= 0 || c != class(z) {
                        continue;
                    }
                    data.hcoi2 = Some(hc);
                    data.g = [Some(g1), Some(g2), Some(z)];
                    data.other = Some(hc);
                    data.tangent = Some(ht);
                    if self.tangent_corresponds(s, data) && self.find_nodes_in_subdiagram(s, data) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// `DCM2_find_implied_sing_tangent_row::active_line_point_coi(a1, a2)` (0x97bd20): the first bond, from the top
    /// of the stack of the active COINCIDENT bonds of `a1` (`store_all_active(6)`, 0x5ea880), whose far node has an
    /// identity class (+144) more than 0 that is the class of `a2`. `None` for the null result. O(b) in the bonds of
    /// `a1` and of its identicals.
    #[must_use]
    pub fn active_line_point_coi(&self, a1: Id<GNode>, a2: Id<GNode>) -> Option<Id<Bond>> {
        let mut stack = Vec::new();
        self.store_active_bonds_of_kind(a1, ConstraintKind::COINCIDENT, None, &mut stack);
        let class = self.g_nodes[a2].identity_class;
        stack.iter().rev().copied().find(|&h| {
            let far = self.g_nodes[self.far_end(h)].identity_class;
            far > 0 && far == class
        })
    }

    /// The symmetry star part of the case 2 of `collect_nodes` (0x97901a thru 0x978c2a): a COINCIDENT of the
    /// symmetric partner of `g1` and `line`. O(s·b) in the stars of `g1` and the bonds of the partners.
    ///
    /// The active symmetry star bonds of `g1` (`store_all_active(40)`, 0x5ea880) go from the top of the stack. For
    /// each one, the star of its d node (slot 279, `star_node`) gives its axis (the end of the third star d node,
    /// +544). If the axis is perpendicular to `line` (`DCM2_g_node::perpendicular`, 0x978bc7), and
    /// [`System::partner_to_identical`] of the star and `g1` gives a partner (0x978bd6), the result is
    /// [`Self::active_line_point_coi`] of the partner and `line`, if it is not `None`. Else the next star. The
    /// original keeps the stack of each node between the calls of one `collect_nodes`. The bonds do not change there,
    /// thus the port makes the stack again.
    ///
    /// # Panics
    ///
    /// For a star bond whose d node has no symmetry star (the original calls the base `star_node`, which stops).
    #[must_use]
    pub fn symmetric_line_point_coi(&self, g1: Id<GNode>, line: Id<GNode>) -> Option<Id<Bond>> {
        let mut stars = Vec::new();
        self.store_active_bonds_of_kind(g1, SYMMETRY_STAR, None, &mut stars);
        stars.iter().rev().find_map(|&hs| {
            let star = self
                .symmetry_star_of_d(self.bonds[hs].d_node)
                .expect("a d node of the type 40 is a star d node of a symmetry star");
            if !self.perpendicular(self.star_third_node(star), line) {
                return None;
            }
            let partner = self.partner_to_identical(star, g1)?;
            self.active_line_point_coi(partner, line)
        })
    }

    /// `tangent_corresponds(subdiagram, data)` (0x978040): `true` if the TANGENT of the data can touch the curves at
    /// the point. O(1).
    ///
    /// The p nodes of g3 come first ([`Self::tangent_equal_para`]). The +80 of the two bonds (the `DCM2_tc_h_node`)
    /// come next: the port has no such field. Then the types of g2 and g3 decide:
    ///
    /// - g2 a line: `true` for g3 of the types 2, 3, and 12.
    /// - g2 a circle (the types 2 and 12): `true` for g3 of the types 1, 2, and 12.
    /// - g2 an ellipse (the type 3): `true` for a line g3.
    /// - The other pairs of the types 1 to 6 and 18 to 21 go to the three variants. All other pairs give `false`.
    ///   For a parametric g2 and a line or a circle g3, the variant gets the copy of
    ///   [`Self::swapped_sing_tang_data`], with the line or the circle as g2.
    ///
    /// # Panics
    ///
    /// For the two variants
    /// `tangent_corresponds_c_pa` (0x977ce0) and `tangent_corresponds_pa_pa` (0x977830), which need the parametric
    /// curves (task N.3, part s), and for the panics of [`Self::tangent_corresponds_l_pa`].
    #[must_use]
    pub fn tangent_corresponds(&self, s: &Subdiagram, data: &SingTangData) -> bool {
        let [_, g2, g3] = data
            .g
            .map(|g| g.expect("tangent_corresponds (0x978040) of a data with three g nodes"));
        let (k2, k3) = (self.geometry(g2).kind.0, self.geometry(g3).kind.0);
        if self.tangent_equal_para(data) {
            return true;
        }
        let variant = |name: &str, address: u32| -> bool { not_ported(name, address, "N.3 (part s)") };
        match k2 {
            1 => match k3 {
                12 => true,
                0..=3 => k3 > 1,
                4..=6 | 18..=21 => self.tangent_corresponds_l_pa(s, data),
                _ => false,
            },
            2 | 12 => match k3 {
                12 => true,
                0..=2 => k3 != 0,
                3..=6 | 18..=21 => variant("tangent_corresponds_c_pa", 0x97_7ce0),
                _ => false,
            },
            3..=6 | 18..=21 => match k3 {
                1 if k2 == 3 => true,
                1 => self.tangent_corresponds_l_pa(s, &self.swapped_sing_tang_data(data)),
                2 | 12 => variant("tangent_corresponds_c_pa", 0x97_7ce0),
                3..=6 | 18..=21 => variant("tangent_corresponds_pa_pa", 0x97_7830),
                _ => false,
            },
            _ => false,
        }
    }

    /// The first test of `tangent_corresponds` (0x978040): `true` if g3 has a p node for the d node of the other
    /// COINCIDENT (+56) and for the d node of the TANGENT (+64) (`DCM2_g_node::parameter_node`,
    /// [`Self::existing_p_node`]), and `find_equal_para(g3, g1, p₁, false)` and `find_equal_para(g3, g2, p₂, false)`
    /// ([`Self::find_equal_para`]) give two equal sizes of the same class (+544). A line and a circle have no p node.
    /// O(b) in the bonds of g3.
    #[must_use]
    pub fn tangent_equal_para(&self, data: &SingTangData) -> bool {
        let [g1, g2, g3] = data
            .g
            .map(|g| g.expect("tangent_corresponds (0x978040) of a data with three g nodes"));
        // A data with no bond (only in the unit tests) has no p node.
        let p_of = |h: Option<Id<Bond>>| h.and_then(|h| self.existing_p_node(g3, self.bonds[h].d_node));
        let Some(p1) = p_of(data.other) else {
            return false;
        };
        let Some(p2) = p_of(data.tangent) else {
            return false;
        };
        let first = self.find_equal_para(g3, g1, p1, false);
        let second = self.find_equal_para(g3, g2, p2, false);
        match (first, second) {
            (Some(a), Some(b)) => self.equal_size(a).class == self.equal_size(b).class,
            _ => false,
        }
    }

    /// The copy of the data that `tangent_corresponds` (0x978040) gives to a variant for a parametric g2: the two
    /// COINCIDENTs change places (+8 with +16, and +48 with +56), the two curves change places (+32 with +40), and
    /// the TANGENT is the other bond of the TANGENT (+64 of the bond). Thus g2 of the copy is the line or the circle.
    /// O(1).
    ///
    /// Measured with `gdb` in the `wide` sessions 1340, 4415, and 10582: `tangent_corresponds` gets the point, the
    /// spline, and the line, and `tangent_corresponds_l_pa` gets the point, the line, and the spline, with the
    /// other bond of the TANGENT.
    ///
    /// # Panics
    ///
    /// For a data with no TANGENT, and for a TANGENT bond with no other bond.
    #[must_use]
    pub fn swapped_sing_tang_data(&self, data: &SingTangData) -> SingTangData {
        let tangent = data
            .tangent
            .expect("tangent_corresponds (0x978040) reads the TANGENT (+64)");
        SingTangData {
            hcoi1: data.hcoi2,
            hcoi2: data.hcoi1,
            g: [data.g[0], data.g[2], data.g[1]],
            coincident: data.other,
            other: data.coincident,
            tangent: Some(
                self.bonds[tangent]
                    .pair
                    .expect("a bond of a d node has the other bond (+64)"),
            ),
        }
    }

    /// `tangent_corresponds_l_pa(subdiagram, data)` (0x977a90, static) for a line and a parametric curve. O(1) plus
    /// the evaluations of the curve.
    ///
    /// 1. P1 is the help point of the d node of the other COINCIDENT (+56) and P2 the help point of the d node of the
    ///    TANGENT (+64), on their parametric ends ([`Self::parametric_help_pt`] with `false`). In the port, each
    ///    result is 1 (the help point exists, or the function stops).
    /// 2. If |P2 − P1| divided by the box side of the subdiagram (+264, [`super::scales::SubdiagramSize::box_side`])
    ///    is not 0.05 or more (`comisd`, thus a NaN gives `true`), the result is `true`.
    /// 3. Else the two points again with `true` (`parametric_point`, 0x977670), and the result is the compare of
    ///    |P2 − P1| with the double +88 of the object +64 of the first curve (+32).
    ///
    /// Measured with `gdb` in the `wide` session 1340 (a spline and a line): each call takes the help points of the
    /// dimension data in step 1, and gives `true` in step 2.
    ///
    /// # Panics
    ///
    /// For step 3 and for a d node with no help point on its parametric end: `parametric_point` (0x977670) with
    /// `DCM2_dm_get_help_points` comes with task N.3 (part s). For a subdiagram with no size (`estimate_size`).
    #[must_use]
    pub fn tangent_corresponds_l_pa(&self, s: &Subdiagram, data: &SingTangData) -> bool {
        let other = self.data_d(data.other, "+56");
        let tangent = self.data_d(data.tangent, "+64");
        let (p1, p2) = (self.parametric_help_pt(other), self.parametric_help_pt(tangent));
        let side = s
            .size
            .expect("tangent_corresponds_l_pa (0x977a90) reads the size +264 of estimate_size")
            .box_side;
        if (p2 - p1).length() / side >= 0.05 {
            not_ported(
                "the second pass of tangent_corresponds_l_pa (parametric_point with DCM2_dm_get_help_points)",
                0x97_7670,
                "N.3 (part s)",
            );
        }
        true
    }

    /// `parametric_help_pt(d, &v, false)` (0x977980, static): the help point of the d node `d` on its parametric end.
    /// O(1) plus the evaluation of the curve.
    ///
    /// The parametric end is the node of the first bond (+120) if it is an alias parametric, else the node of the
    /// other bond. `DCM2_dimension_data::help_point_available` of its geometry: with a help object of the data on that
    /// geometry (slot 16, `enquire_help_point`, the end that `matches_fp` selects), the result is slot 3 of the help
    /// object (`vector(true)`). A help parameter of a spline gives P at its parameter
    /// ([`crate::construct::spline_root::help_parameter_point`]), and of an ellipse or an offset ellipse
    /// ([`crate::construct::ellipse::help_parameter_point`]).
    ///
    /// # Panics
    ///
    /// With no help point: `parametric_point` (0x977670) with `DCM2_dm_get_help_points` comes with task N.3 (part s).
    /// For a help parameter of a different curve type (task N.3, part s).
    #[must_use]
    pub fn parametric_help_pt(&self, d: Id<DNode>) -> d3u::geom::Vec2 {
        let [b0, b1] = self.d_nodes[d].bonds;
        let (n0, n1) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        let curve = if self.an_alias_parametric(n0) { n0 } else { n1 };
        let kind = self.geometry(curve).kind;
        let geometry = self.g_nodes[curve].geometry;
        let end = [n0, n1]
            .iter()
            .position(|&e| self.matches_fp(self.g_nodes[e].geometry, geometry))
            .filter(|&end| self.d_nodes[d].data.help_points[end]);
        let available = crate::measure::dimension_points::help_point_available(&self.d_nodes[d].data, kind);
        let Some(end) = end.filter(|_| available) else {
            not_ported(
                "parametric_point of parametric_help_pt with no help point (DCM2_dm_get_help_points)",
                0x97_7670,
                "N.3 (part s)",
            );
        };
        let globals = self.bond_globals();
        let data = &self.d_nodes[d].data;
        if let Some(vector) = &data.vectors[end] {
            return vector.vector(globals.view.state, true);
        }
        let help = &data.parameters[end]
            .as_ref()
            .expect("a help point of an end is a help vector or a help parameter")
            .help;
        let g = self.bond_geometry(curve);
        match kind {
            GeometryKind::SPLINE => crate::construct::spline_root::help_parameter_point(&g, help, &globals.view),
            GeometryKind::ELLIPSE | GeometryKind::OFFSET_ELLIPSE => {
                crate::construct::ellipse::help_parameter_point(&g, help, &globals.view)
            }
            _ => not_ported(
                "slot 3 of the help parameter of a parametric curve in parametric_help_pt",
                0x97_7980,
                "N.3 (part s)",
            ),
        }
    }

    /// `DCM2_subdiagram::find_nodes_in_subdiagram(data)` (0x976200): `true` if the nodes of the data have
    /// equivalents in the subdiagram. The data then gets those nodes. O(n·b) in the records and the bonds.
    ///
    /// 1. [`Self::find_identical`] of the three g nodes must give three nodes.
    /// 2. The byte +376 of the subdiagram (`use_t_nodes`, written by the constructor 0xabd7d0) tests the types 3 to 6
    ///    of the second and third node: a type 4 to 6 gives `false`, and an ellipse gives `false` if the other bond of
    ///    its COINCIDENT (+48 or +56) has a t node (+80). With the byte clear, the step has no effect. `gdb` measured
    ///    the byte 0 in 42 calls of eight `wide` sessions with an ellipse.
    /// 3. [`Self::find_repeated_constraint`] of the COINCIDENT (+48) gives v20, which goes to `found_active_hcoi1`:
    ///    with "use best code" clear, +8 and +48 get v20. The TANGENT (+64) gives v21, which goes into +64, because
    ///    the bonds have no +80 and "use best code" is clear. The other COINCIDENT (+56) gives v22. If v22 is not
    ///    v20, it goes to `found_active_hcoi2`, which writes +16 and +56. A search of a COINCIDENT that fails (or a
    ///    v22 that is v20) keeps the bond, and [`Self::implied_in_subdiagram`] of the bond of the data must give
    ///    `true`. Else the result is `false`.
    /// 4. One of the d nodes of v20, v22, and v21 must have a v record (slot 824, `numeric_v`).
    /// 5. The data gets the three g nodes of step 1.
    ///
    /// `gdb` on `c8_fillet` measured: the three nodes are the nodes themselves, and the three searches give `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::find_identical`] and [`Self::find_repeated_constraint`], and of
    /// [`Self::implied_in_subdiagram`].
    pub fn find_nodes_in_subdiagram(&self, s: &Subdiagram, data: &mut SingTangData) -> bool {
        let [g1, g2, g3] = data
            .g
            .map(|g| g.expect("find_nodes_in_subdiagram (0x976200) of a data with three g nodes"));
        let (Some(i1), Some(i2), Some(i3)) = (
            self.find_identical(s, g1),
            self.find_identical(s, g2),
            self.find_identical(s, g3),
        ) else {
            return false;
        };
        // The byte +376 of the subdiagram is `use_t_nodes` of its partition (the constructor 0xabd7d0). An ellipse
        // gives `false` if the pair of the COINCIDENT of the data (+48 for i2, +56 for i3) has a t node (+80).
        if self.subdiagram_t_nodes(s) {
            for (g, h) in [(i2, data.coincident), (i3, data.other)] {
                match self.geometry(g).kind.0 {
                    3 => {
                        let h = h.expect("find_nodes_in_subdiagram (0x976200) of a data with its two COINCIDENT bonds");
                        let pair = self.bonds[h].pair.expect("a bond of a d node has a pair");
                        if self.bonds[pair].t_node.is_some() {
                            return false;
                        }
                    }
                    4..=6 => return false,
                    _ => {}
                }
            }
        }
        // The byte +381 of the subdiagram is clear (refer to `process_for_compute`). Thus a bond that the subdiagram does
        // not repeat must be implied in the subdiagram, and the test of its v record has no effect.
        let coincident = data.coincident.expect("the data has a COINCIDENT (+48)");
        let v20 = match self.find_repeated_constraint(s, coincident) {
            Some(r) => {
                data.hcoi1 = Some(r);
                data.coincident = Some(r);
                r
            }
            None if self.implied_in_subdiagram(s, coincident) => coincident,
            None => return false,
        };
        let tangent = data.tangent.expect("the data has a TANGENT (+64)");
        let v21 = match self.find_repeated_constraint(s, tangent) {
            Some(r) => {
                data.tangent = Some(r);
                r
            }
            None => {
                if self.an_alias_parametric(i2) || self.an_alias_parametric(i3) {
                    return false;
                }
                tangent
            }
        };
        let other = data.other.expect("the data has a second COINCIDENT (+56)");
        // A failed search keeps the bond of +56 as v22.
        let v22 = match self.find_repeated_constraint(s, other) {
            Some(r) if r != v20 => {
                data.hcoi2 = Some(r);
                data.other = Some(r);
                r
            }
            found => {
                if !self.implied_in_subdiagram(s, other) {
                    return false;
                }
                found.unwrap_or(other)
            }
        };
        if [v20, v22, v21].iter().all(|&x| !contains_v(s, self.bonds[x].d_node)) {
            return false;
        }
        data.g = [Some(i1), Some(i2), Some(i3)];
        true
    }

    /// `DCM2_subdiagram::implied_in_subdiagram(h)` (0xabaeb0), a thunk of `implied_in_subdiagram_case_1` (0xabab00):
    /// `true` if a fixed point on the circle and a fixed point at its centre imply the COINCIDENT `h` of a point and a
    /// circle in the subdiagram. O(b·v) in the bonds of the circle and the v records.
    ///
    /// 1. Without `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more than 0), the
    ///    result is `false`. The d node of `h` must be a COINCIDENT (+236 is 6), and its two ends must be a circle
    ///    C (the type 2 or 12) and a point P (the type 0), in each sequence. Each other pair gives `false`.
    /// 2. F1 = [`Self::get_constrained_fixed_point`] of C with DISTANCE (2), and F2 the same with COINCIDENT (6). If
    ///    one of the two is null, the result is `false`.
    /// 3. `DCM2_type_class::common_sets` (0xb3b2c0) of the classes of F1 and P, the walk of the common sets for a set
    ///    of a g record of the subdiagram, and the two measured distances follow.
    ///
    /// Measured with `gdb`: in the CAD seed 7703, each of the 26 calls has a point and a line, and gives 0. In the CAD
    /// seeds 1124 (6 calls) and 13916 (15 calls), each call has a point and a circle, and step 2 gives no F1.
    ///
    /// # Panics
    ///
    /// For two constrained fixed points: step 3 (`common_sets`, `DCM2_type_class::gnode_in_set` with the local types
    /// tables of a set, and `DCM2_geometry::measured_distance`) comes with task N.3 (part s). Also as
    /// [`Self::get_constrained_fixed_point`].
    #[must_use]
    pub fn implied_in_subdiagram(&self, s: &Subdiagram, h: Id<Bond>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let d = self.bonds[h].d_node;
        if self.d_nodes[d].kind != ConstraintKind::COINCIDENT {
            return false;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let kinds = [h, pair].map(|b| self.geometry(self.bonds[b].g_node).kind.0);
        let circle = |k: i32| k == 2 || k == 12;
        let c = if circle(kinds[0]) && kinds[1] == 0 {
            self.bonds[h].g_node
        } else if kinds[0] == 0 && circle(kinds[1]) {
            self.bonds[pair].g_node
        } else {
            return false;
        };
        if self
            .get_constrained_fixed_point(s, c, ConstraintKind::DISTANCE)
            .is_none()
            || self
                .get_constrained_fixed_point(s, c, ConstraintKind::COINCIDENT)
                .is_none()
        {
            return false;
        }
        not_ported(
            "common_sets, gnode_in_set, and the measured distances of implied_in_subdiagram_case_1 with two \
             constrained fixed points",
            0xab_ab00,
            "N.3 (part s)",
        )
    }

    /// `DCM2_subdiagram::get_constrained_fixed_point(g, type)` (0xaba8e0): a fixed point with a bond of the type
    /// `kind` to `g` in the subdiagram, or `None`. O(b·v) in the bonds of `g` and the v records.
    ///
    /// `store_all_bonds(type, stack, null)` of `g` ([`Self::store_all_bonds_of_kind`]), read from the top. For each
    /// bond whose other end P is a point (the type 0), and whose d node the subdiagram contains (the v records, also
    /// an internal d node of an equal derivative of the d node, refer to `subdiagram_contains`):
    ///
    /// - P with the fixed state 0 (+140) is the result.
    /// - Else the class of P for the component 512 (slot 334 with the active tt) must exist and have the state 3
    ///   (fixed, `fc_state`), and its first member with the global fixed state 0
    ///   (`DCM2_type_class::fixed_member(false, null, NOT_GEOMETRY)`, 0xb33e10) is the result. With no such member,
    ///   the walk goes to the next bond.
    ///
    /// # Panics
    ///
    /// If the types tables of the active tt are not complete ([`crate::system::type_classes::TypeClasses::type_class`]).
    #[must_use]
    pub fn get_constrained_fixed_point(&self, s: &Subdiagram, g: Id<GNode>, kind: ConstraintKind) -> Option<Id<GNode>> {
        use crate::system::type_classes::{FcState, GComp};
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, kind, None, &mut stack);
        let tt = self.active_tt(self.partition_of(g));
        stack.iter().rev().find_map(|&h| {
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let point = self.bonds[pair].g_node;
            if self.geometry(point).kind != GeometryKind::POINT
                || !super::allow_fixed::subdiagram_contains(s, self, self.bonds[h].d_node)
            {
                return None;
            }
            if self.g_nodes[point].fixed.0 == 0 {
                return Some(point);
            }
            let class = self.type_classes.type_class(point, GComp::POSITION, tt)?;
            let class = self.type_classes.class(class);
            if class.state != FcState::Fixed {
                return None;
            }
            class.members.iter().copied().find(|&m| self.global_fixed_state(m) == 0)
        })
    }

    /// `DCM2_subdiagram::find_identical(g)` (0xaac9d0): `g` if it has a record in the subdiagram (+296), else a
    /// record node of the identity class of `g` with a path of bonds to `g`. O(n) in the records.
    ///
    /// The manager globals byte +370 is 0 and "use best code" is clear (measured with `gdb` in `c8_fillet`). Thus the
    /// walk of the members and of the fixed neighbours tests the identity class (+144) and
    /// `DCM2_g_node_util::path_between(g, x, 2)`.
    ///
    /// The result is the first fixed neighbour (+88, for the count +80) whose node has the identity class of `g` (a
    /// class more than 0) and a path of identity bonds to `g` ([`Self::path_between`] with the bond type 2 and no d
    /// node to skip). If no fixed neighbour gives a result, the first member (+56, for the count +48) with the same
    /// tests gives it. A second match changes the result only if it is `g` itself, and `g` has no record. `gdb`
    /// measured the CAD seed 17603: each of the 9 calls of `path_between` (all from the member loop) gives 0.
    #[must_use]
    pub fn find_identical(&self, s: &Subdiagram, g: Id<GNode>) -> Option<Id<GNode>> {
        if s.record_of(g).is_some() {
            return Some(g);
        }
        let class = self.g_nodes[g].identity_class;
        s.fixed.iter().chain(&s.g).map(|r| r.node).find(|&x| {
            let own = self.g_nodes[x].identity_class;
            own > 0 && own == class && self.path_between(g, x, IDENTITY_BOND, None)
        })
    }

    /// `DCM2_g_node_util::path_between(a1, a2, bond_type, a4)` (0x60df00): `true` if a walk along the bonds of `a1`
    /// whose d node is of the type `bond_type` ([`Self::am_i_of_type`]) goes from `a1` to `a2`. O(n + b) in the g
    /// nodes and the bonds of the walk.
    ///
    /// The walk uses a stack (128 entries, then the heap) and a new `DCM2_auto_reset_flag`. `a1` gets the flag and
    /// goes onto the stack. Each pop compares the node with `a2`. Else each bond of the list +168 of the node, from
    /// the head, for the count +16 (the active bonds), is a candidate if its d node (+56) is not `a4` and is of the
    /// type. The node of the other bond (+64) gets the flag and goes onto the stack if it does not have the flag.
    /// `DCM2_pre_resolve_general::are_constrained` calls it with the types 1 and 3. Slot 18 (`set_flag`)
    /// of each g node class is the base `DCM2_node::set_flag` (0x263c20): only the classes of the lists, of the
    /// symmetry loop, and of `DCM2_sing_tang_data` override it. The flag clears at the end, thus the visited nodes
    /// are a local list.
    #[must_use]
    pub fn path_between(&self, a1: Id<GNode>, a2: Id<GNode>, bond_type: i32, a4: Option<Id<DNode>>) -> bool {
        let mut flagged = vec![a1];
        let mut stack = vec![a1];
        while let Some(g) = stack.pop() {
            if g == a2 {
                return true;
            }
            for h in self.active_bonds(g) {
                let d = self.bonds[h].d_node;
                if Some(d) == a4 || !self.am_i_of_type(d, bond_type) {
                    continue;
                }
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                let other = self.bonds[pair].g_node;
                if !flagged.contains(&other) {
                    flagged.push(other);
                    stack.push(other);
                }
            }
        }
        false
    }

    /// `DCM2_d_node::am_i_of_type(bond_type)` (0x406300) of `d`. O(1). The identity is the bit 0 of +296, the type is
    /// +236, and the end is the g node of the first bond (+120):
    ///
    /// - 0: an identity, or a DISTANCE of two lines
    /// - 1: a CONCENTRIC, or an identity with an end of a concentric type ([`Self::am_i_concentric`])
    /// - 2: an identity
    /// - 3: a PARALLEL or a PERPENDICULAR, or an identity with an alias parametric end
    /// - 4: an EQUAL_RADIUS, or an identity with an end of the type 2 or 12
    /// - 5 and 6: an EQUAL_MAJOR_RADIUS (5) or an EQUAL_MINOR_RADIUS (6), or an identity with an ellipse end
    /// - 7: an EQUAL_T
    /// - each other type: `false`.
    #[must_use]
    pub fn am_i_of_type(&self, d: Id<DNode>, bond_type: i32) -> bool {
        let node = &self.d_nodes[d];
        let identity = node.flags & D_IDENTITY != 0;
        let end = |i: usize| self.bonds[node.bonds[i]].g_node;
        let end_kind = |i: usize| self.geometry(end(i)).kind;
        match bond_type {
            0 => {
                identity
                    || (end_kind(0) == GeometryKind::LINE
                        && end_kind(1) == GeometryKind::LINE
                        && node.kind == ConstraintKind::DISTANCE)
            }
            1 => self.am_i_concentric(d),
            2 => identity,
            3 => {
                matches!(node.kind, ConstraintKind::PARALLEL | ConstraintKind::PERPENDICULAR)
                    || (identity && self.an_alias_parametric(end(0)))
            }
            4 => {
                node.kind == ConstraintKind::EQUAL_RADIUS
                    || (identity && matches!(end_kind(0), GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE))
            }
            5 | 6 => {
                let kind = if bond_type == 5 {
                    ConstraintKind::EQUAL_MAJOR_RADIUS
                } else {
                    ConstraintKind::EQUAL_MINOR_RADIUS
                };
                node.kind == kind || (identity && end_kind(0) == GeometryKind::ELLIPSE)
            }
            7 => node.kind == ConstraintKind::EQUAL_T,
            _ => false,
        }
    }

    /// `DCM2_subdiagram::possible_end_tangent_row(first, d, list, row)` (0x457bb0), the gates before the first
    /// `dm_parametric_dimension_point`: `false` if the d node cannot have an end tangent row. O(k) in the knots of a
    /// spline end.
    ///
    /// 1. `use_t_nodes` of the partition, the byte +368, a type other than 7 (a TANGENT), or the byte +448 give
    ///    `false`. The byte +368 is [`Subdiagram::foa`], and the byte +448 is [`Subdiagram::fixed_hp_pass`].
    /// 2. With no alias parametric end, the result is `false`.
    /// 3. If only one end is an alias parametric, the other end must be a line or a circle (the types 1, 2, and 12).
    /// 4. Slot 66 (`parametric_limits`) of each alias end must give `true`: an ellipse writes 2π and 0.0 and gives
    ///    `false` (refer to [`Self::help_parameter_limits`]), thus an ellipse end always gives `false`.
    ///
    /// The steps 3 and 4 have no side effect, thus their order does not change the result.
    ///
    /// 5. The dimension points, `find_common_coi` (0x456e20), and `end_tangent` (0x4576e0): refer to
    ///    `end_tangent_tests` of the module `end_tangent`. A `true` result is a `DCM2_end_tangent_row` (0x6e0450)
    ///    for a caller that asks for the row: [`Self::special_parametric_row`] stops there.
    ///
    /// # Panics
    ///
    /// For an alias end that is not an ellipse or a spline (the panic of [`Self::help_parameter_limits`]), and for
    /// the panics of step 5.
    #[must_use]
    pub fn possible_end_tangent_row(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        if self.use_t_nodes(self.subdiagram_partition(s))
            || s.foa
            || s.fixed_hp_pass
            || self.d_nodes[d].kind != ConstraintKind::TANGENT
        {
            return false;
        }
        let first = self.d_nodes[d].bonds[0];
        let ends = [self.bonds[first].g_node, self.far_end(first)];
        let alias = ends.map(|g| self.an_alias_parametric(g));
        if !alias[0] && !alias[1] {
            return false;
        }
        let line_or_circle = |g: Id<GNode>| matches!(self.geometry(g).kind.0, 1 | 2 | 12);
        for i in 0..2 {
            if alias[i] {
                if !self
                    .help_parameter_limits(ends[i], "possible_end_tangent_row (0x457bb0)")
                    .limited
                {
                    return false;
                }
            } else if !line_or_circle(ends[i]) {
                return false;
            }
        }
        self.end_tangent_tests(d, ends, alias)
    }

    /// `DCM2_subdiagram::zero_curvature_line_tangent(d)` (0xac5db0): `true` if the TANGENT `d` between a line L and a
    /// parametric C of the types 4 to 6 has a zero curvature section of C between two points on L. O(b·n) in the bonds
    /// of C and of the points.
    ///
    /// 1. A d node that is not a TANGENT gives `false`. The second end (the g node of the pair of the first bond) is L
    ///    if it is a line. Else the first end must be a line, and the ends change places. C must have the type 4, 5, or
    ///    6.
    /// 2. The d nodes of the v records of the subdiagram (the count +64, the array +72) get a new flag.
    /// 3. Each bond of C (the list +168 from the head, also the passive bonds) with a flagged COINCIDENT d node whose
    ///    two bonds are not both passive, and whose other end P is a point: if the d node of `coincident_to(P, L)`
    ///    (`coincident_d_node` of the chains) has the flag, the original reads slot 199 of the geometry of C, the help
    ///    parameters of the two COINCIDENTs, and `DCM2_g_misc::zero_curvature_section`.
    /// 4. Else the result is `false`.
    ///
    /// # Panics
    ///
    /// For the reads of step 3 (task N.3, part s).
    #[must_use]
    pub fn zero_curvature_line_tangent(&self, s: &Subdiagram, d: Id<DNode>) -> bool {
        if self.d_nodes[d].kind != ConstraintKind::TANGENT {
            return false;
        }
        let first = self.d_nodes[d].bonds[0];
        let (g1, g2) = (self.bonds[first].g_node, self.far_end(first));
        let line = |g: Id<GNode>| self.geometry(g).kind == GeometryKind::LINE;
        let (curve, line_node) = if line(g2) {
            (g1, g2)
        } else if line(g1) {
            (g2, g1)
        } else {
            return false;
        };
        if !(4..=6).contains(&self.geometry(curve).kind.0) {
            return false;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[curve].bonds) {
            let c = self.bonds[h].d_node;
            if self.d_nodes[c].kind != ConstraintKind::COINCIDENT || !contains_v(s, c) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            if self.bonds[h].passive && self.bonds[pair].passive {
                continue;
            }
            let point = self.bonds[pair].g_node;
            if self.geometry(point).kind != GeometryKind::POINT {
                continue;
            }
            if self
                .coincident_d_node(point, line_node)
                .is_some_and(|x| contains_v(s, x))
            {
                not_ported(
                    "slot 199 of the parametric and DCM2_g_misc::zero_curvature_section of zero_curvature_line_tangent",
                    0xac_5db0,
                    "N.3 (part s)",
                );
            }
        }
        false
    }

    /// `DCM2_subdiagram::check_other_constraints(g1, g2, g3)` (0x976b80): `true` if no other constraint prevents
    /// the singular tangent row. O(n·b) in the records and the bonds.
    ///
    /// - A line g2: a circle g3 (the types 2 and 12) goes to [`Self::check_line_circle`]. The types 3 to 6 and 18 to
    ///   21 give `true`, and the other types `false`.
    /// - A circle g2: a line g3 goes to [`Self::check_line_circle`] with the line before the circle, and a circle g3
    ///   to [`Self::check_circle_circle`]. The types 3 to 6 and 18 to 21 give `true`, and the other types `false`.
    /// - A g2 of the types 3 to 6 and 18 to 21: the bit of the type of g3 in the mask 0x3C107E (the types 1 to 6,
    ///   12, and 18 to 21).
    /// - The other types of g2 give `false`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::check_line_circle`] and [`Self::check_circle_circle`].
    #[must_use]
    pub fn check_other_constraints(&self, s: &Subdiagram, g1: Id<GNode>, g2: Id<GNode>, g3: Id<GNode>) -> bool {
        let (k2, k3) = (self.geometry(g2).kind.0, self.geometry(g3).kind.0);
        let parametric = |k: i32| matches!(k, 3..=6 | 18..=21);
        match k2 {
            1 => match k3 {
                2 | 12 => self.check_line_circle(s, g1, g2, g3),
                _ => parametric(k3),
            },
            2 | 12 => match k3 {
                1 => self.check_line_circle(s, g1, g3, g2),
                2 | 12 => self.check_circle_circle(g1, g2, g3),
                _ => parametric(k3),
            },
            _ if parametric(k2) => u32::try_from(k3).is_ok_and(|k| k <= 21 && (OTHER_PARAMETRIC_MASK >> k) & 1 != 0),
            _ => false,
        }
    }

    /// `DCM2_subdiagram::collect_coincidents_onto(g, stack)` (0xaac620): the COINCIDENT bonds of the records that
    /// are concentric with `g` (`DCM2_g_node::concentric`, 0x48d0f0). The result is in the order of the pushes, thus the top of the
    /// stack of the original is the end. O(n·b) in the records and their bonds.
    ///
    /// The walk goes along the fixed neighbours from the last to the first, then along the members from the first.
    /// Each bond of the list of a concentric record, also a passive bond, with a COINCIDENT d node goes onto the
    /// stack if the record is a point, or if the record is a circle (the types 2 and 12) and
    /// [`Self::to_circle_centre`] gives `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::to_circle_centre`].
    #[must_use]
    pub fn collect_coincidents_onto(&self, s: &Subdiagram, g: Id<GNode>) -> Vec<Id<Bond>> {
        let mut stack = Vec::new();
        for r in s.fixed.iter().rev().chain(&s.g) {
            let x = r.node;
            if !self.concentric(x, g) {
                continue;
            }
            let kind = self.geometry(x).kind.0;
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[x].bonds) {
                if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::COINCIDENT {
                    continue;
                }
                let push = match kind {
                    0 => true,
                    2 | 12 => self.to_circle_centre(h),
                    _ => false,
                };
                if push {
                    stack.push(h);
                }
            }
        }
        stack
    }

    /// `DCM2_g_node_util::fixed_radius(g, &r)` (0x6057f0): the radius of the first active radius bond (g node
    /// +176, the count at its +16) whose r node is not a system r node (slot 129, `DCM2_r_node::system`). The value
    /// is slot 95 of the r node (`DCM2_r_node::solved_value`). O(r) in the radius bonds.
    #[must_use]
    pub fn fixed_radius(&self, g: Id<GNode>) -> Option<f64> {
        let node = &self.g_nodes[g];
        let list = node.radius_bonds?;
        let active = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(active)
            .map(|hr| self.radius_bonds[hr].r_node)
            .find(|&r| !self.r_node_system(r))
            .map(|r| self.r_solved_value(r))
    }

    /// `DCM2_subdiagram::check_line_circle(point, line, circle)` (0x976510): `false` if other constraints fix the
    /// tangent of the line and the circle at the point. O(n·b) in the records and the bonds.
    ///
    /// 1. A is [`Self::collect_coincidents_onto`] of the point, and B of the line. For each bond of B from its top:
    ///    if its far node x is a line perpendicular to the circle (`DCM2_g_node::perpendicular`) and A is not empty, a
    ///    bond of A whose far node has the identity class (+144, more than 0) of x gives `false`.
    /// 2. The walk of the fixed neighbours (+80, +88): a point of the identity class of the point, and a circle (the
    ///    types 2 and 12) of the identity class of the circle, set two flags. Each other angular node
    ///    ([`Self::an_angular_geometry`]) that is parallel ([`Self::g_parallel`]) or perpendicular to the line sets a
    ///    third flag. The three flags give `false`.
    /// 3. The point and the line must have fixed sets ([`Self::fixed_set_node`]), the circle a fixed radius
    ///    ([`Self::fixed_radius`]), and the subdiagram v records. Else the result is `true`.
    /// 4. For each v record of a TANGENT with an end of the identity class of the circle: if the other end is a line
    ///    perpendicular to the line with a fixed set F, d is `DCM2_gm_distance_to_point` of the fixed point to F. If
    ///    the linear resolution is more than `||d| − r|` (`comisd` with `jbe`), the result is `false`.
    ///
    /// `gdb` on `c8_fillet` (step 56) measured the calls 1 and 2: A has two bonds, and B is empty. The walk gives the
    /// angular node 2 (not parallel, perpendicular) and the line 1 (parallel), but no circle. The TANGENT 11 gives
    /// d = 0.79939267290052651, and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::collect_coincidents_onto`].
    #[must_use]
    pub fn check_line_circle(&self, s: &Subdiagram, point: Id<GNode>, line: Id<GNode>, circle: Id<GNode>) -> bool {
        let onto_point = self.collect_coincidents_onto(s, point);
        let onto_line = self.collect_coincidents_onto(s, line);
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        for &h in onto_line.iter().rev() {
            let x = self.far_end(h);
            if !self.perpendicular(x, circle) || self.geometry(x).kind != GeometryKind::LINE || onto_point.is_empty() {
                continue;
            }
            let same = |hp: &Id<Bond>| {
                let c = class(self.far_end(*hp));
                c > 0 && class(x) == c
            };
            if onto_point.iter().rev().any(same) {
                return false;
            }
        }
        if !s.fixed.is_empty() && self.fixed_neighbours_fix_the_tangent(s, point, line, circle) {
            return false;
        }
        let (Some(fixed_point), Some(_)) = (self.fixed_set_node(point, None), self.fixed_set_node(line, None)) else {
            return true;
        };
        let Some(radius) = self.fixed_radius(circle) else {
            return true;
        };
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        for v in &s.v {
            let VNode::D(d) = v.node else {
                continue;
            };
            if self.d_nodes[d].kind != ConstraintKind::TANGENT {
                continue;
            }
            let first = self.d_nodes[d].bonds[0];
            let (a, b) = (self.bonds[first].g_node, self.far_end(first));
            let at_circle = |g: Id<GNode>| class(g) > 0 && class(g) == class(circle);
            let other = if at_circle(a) {
                b
            } else if at_circle(b) {
                a
            } else {
                continue;
            };
            if self.geometry(other).kind != GeometryKind::LINE || !self.perpendicular(other, line) {
                continue;
            }
            let Some(fixed_line) = self.fixed_set_node(other, None) else {
                continue;
            };
            let p = self.bond_geometry(fixed_point).value(&view);
            let distance = gm_distance_to_point(p, &self.bond_geometry(fixed_line), &view);
            let off = (distance.abs() - radius).abs();
            if !branch::jbe(linear, off) {
                return false;
            }
        }
        true
    }

    /// The walk of the fixed neighbours of [`Self::check_line_circle`] (0x976510, decompiled lines 64 to 122):
    /// `true` if the walk finds a point of the identity class of `point`, a circle of the identity class of
    /// `circle`, and an angular node parallel or perpendicular to `line`. O(n) in the fixed neighbours.
    fn fixed_neighbours_fix_the_tangent(
        &self,
        s: &Subdiagram,
        point: Id<GNode>,
        line: Id<GNode>,
        circle: Id<GNode>,
    ) -> bool {
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same = |x: Id<GNode>, g: Id<GNode>| class(x) > 0 && class(x) == class(g);
        let (mut angular, mut circle_found, mut point_found) = (false, false, false);
        for r in &s.fixed {
            let x = r.node;
            match self.geometry(x).kind.0 {
                0 if same(x, point) => {
                    point_found = true;
                    continue;
                }
                2 | 12 if same(x, circle) => {
                    circle_found = true;
                    continue;
                }
                _ => {}
            }
            if self.an_angular_geometry(x) && (self.g_parallel(x, line) || self.perpendicular(x, line)) {
                angular = true;
            }
        }
        circle_found && point_found && angular
    }

    /// `DCM2_subdiagram::check_circle_circle(point, c2, c3)` (0x976990): `false` if a line with a COINCIDENT to the
    /// point has two COINCIDENTs onto the centres of the two circles. O(b²) in the bonds.
    ///
    /// For each active COINCIDENT bond of the point (`DCM2_g_node::store_all_active`, 0x5ea880) with
    /// a line at its far end, the walk of all the COINCIDENT bonds of the line ([`Self::store_all_bonds_of_kind`])
    /// asks `DCM2_g_node::concentric` of each far node with `c2`, else with `c3`. The two answers give `false`.
    #[must_use]
    pub fn check_circle_circle(&self, point: Id<GNode>, c2: Id<GNode>, c3: Id<GNode>) -> bool {
        let mut active = Vec::new();
        self.store_active_bonds_of_kind(point, ConstraintKind::COINCIDENT, None, &mut active);
        for &h in active.iter().rev() {
            let line = self.far_end(h);
            if self.geometry(line).kind != GeometryKind::LINE {
                continue;
            }
            let mut all = Vec::new();
            self.store_all_bonds_of_kind(line, ConstraintKind::COINCIDENT, None, &mut all);
            let (mut on_c2, mut on_c3) = (false, false);
            for &x in all.iter().rev() {
                let y = self.far_end(x);
                if self.concentric(y, c2) {
                    on_c2 = true;
                } else if self.concentric(y, c3) {
                    on_c3 = true;
                }
            }
            if on_c2 && on_c3 {
                return false;
            }
        }
        true
    }
}

/// `DCM2_subdiagram::contains(v)` and slot 824 (`numeric_v`) of a d node: `true` if `d` has a v record in `s`. O(v)
/// in the v records.
fn contains_v(s: &Subdiagram, d: Id<DNode>) -> bool {
    s.v.iter().any(|v| v.node == VNode::D(d))
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::numeric::subdiagram::{NumericG, NumericV};
    use crate::system::test_app::{Shape, TestApp};

    /// A point 1 on a circle 2 (the COINCIDENT 10), and a line 3. `tangent` adds the TANGENT 11 of the circle and the
    /// line, and `on_line` adds the COINCIDENT 12 of the point and the line. The result gives the g nodes 1 to 3 and
    /// the d nodes in their order.
    fn point_on_circle(tangent: bool, on_line: bool) -> (System<TestApp>, [Id<GNode>; 3], Vec<Id<DNode>>) {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([1.0, 1.0])),
            (2, Shape::Circle([0.0, 1.0], 1.0)),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
        ]);
        let mut dims = vec![(10, DType::Coincident, 1, 2)];
        if tangent {
            dims.push((11, DType::Tangent, 2, 3));
        }
        if on_line {
            dims.push((12, DType::Coincident, 1, 3));
        }
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d = dims
            .iter()
            .map(|&(a, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        (s, [g[0], g[1], g[2]], d)
    }

    /// The walk of `path_between` goes only through the d nodes of the bond type. The identity bit (bit 0 of +296) on
    /// the COINCIDENT 10 and 12 makes a path from the circle 2 to the line 3 through the point 1, and the skipped d
    /// node `a4` stops it. The TANGENT 11 is not of the bond types 2 and 3.
    #[test]
    fn path_between_walks_the_bonds_of_the_type() {
        let (mut s, [p, c, l], d) = point_on_circle(true, true);
        assert!(s.path_between(c, c, IDENTITY_BOND, None));
        assert!(!s.path_between(c, l, IDENTITY_BOND, None));
        assert!(!s.am_i_of_type(d[1], 3) && !s.am_i_of_type(d[1], IDENTITY_BOND));
        s.d_nodes[d[0]].flags |= D_IDENTITY;
        s.d_nodes[d[2]].flags |= D_IDENTITY;
        assert!(s.path_between(c, l, IDENTITY_BOND, None));
        assert!(s.path_between(l, p, IDENTITY_BOND, None));
        assert!(!s.path_between(c, l, IDENTITY_BOND, Some(d[2])));
    }

    /// A second COINCIDENT 13 of the point 1 and the line 3, with passive bonds, gives no second entry: the point
    /// class gives one entry, with the active COINCIDENT 12 (the passive items come last in the class).
    #[test]
    fn mutual_coincident_gives_one_entry_for_a_point_with_two_coincidents() {
        let (mut s, [p, c, l], d) = point_on_circle(true, true);
        s.app.dimensions.insert(13, (DType::Coincident, 0.0));
        let extra = s.add_d(AppPtr::from_addr(13), p, l).expect("a second COINCIDENT");
        for h in s.d_nodes[extra].bonds {
            s.bonds[h].passive = true;
        }
        let (m1, m2) = s.mutual_coincident(l, c).expect("the point 1");
        assert_eq!(s.bonds[m1].d_node, d[2]);
        assert_eq!(s.bonds[m1].g_node, p);
        assert_eq!(s.bonds[m2].d_node, d[0]);
    }

    #[test]
    fn store_all_bonds_of_kind_takes_the_bonds_of_one_type() {
        let (s, [p, c, l], d) = point_on_circle(true, true);
        let mut stack = Vec::new();
        s.store_all_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut stack);
        let mut found: Vec<Id<DNode>> = stack.iter().map(|&h| s.bonds[h].d_node).collect();
        found.sort_unstable_by_key(|x| d.iter().position(|y| y == x));
        assert_eq!(found, [d[0], d[2]]);
        stack.clear();
        s.store_all_bonds_of_kind(c, ConstraintKind::TANGENT, None, &mut stack);
        assert_eq!(stack.len(), 1);
        assert_eq!(s.bonds[stack[0]].d_node, d[1]);
        // `skip` takes out one d node.
        stack.clear();
        s.store_all_bonds_of_kind(l, ConstraintKind::COINCIDENT, Some(d[2]), &mut stack);
        assert!(stack.is_empty());
    }

    #[test]
    fn ignore_compares_the_flag_8000_of_the_ends_and_the_status() {
        let (mut s, [p, ..], d) = point_on_circle(false, false);
        assert!(!s.d_ignore(d[0]));
        s.g_nodes[p].flags |= G_FLAG_8000;
        assert!(s.d_ignore(d[0]));
        s.g_nodes[p].flags &= !G_FLAG_8000;
        let slot = status_slot(s.globals.apply_state.0);
        s.d_nodes[d[0]].s_status[slot] = 15;
        assert!(s.d_ignore(d[0]));
        // The bit 1 of +296 keeps the d node.
        s.d_nodes[d[0]].flags |= 2;
        assert!(!s.d_ignore(d[0]));
        let mut stack = Vec::new();
        s.d_nodes[d[0]].flags &= !2;
        s.store_all_bonds_of_kind(p, ConstraintKind::COINCIDENT, None, &mut stack);
        assert!(stack.is_empty(), "an ignored d node gives no bond");
    }

    /// The system, the subdiagram, the g nodes 1 to 5, and the d nodes 10 to 15 of [`fillet`]
    type Fillet = (System<TestApp>, Subdiagram, [Id<GNode>; 5], Vec<Id<DNode>>);

    /// The model of `c8_fillet`: the fixed lines 1 and 2, the circle 3 tangent to the two lines (the TANGENTs 10 and
    /// 11), the point 4 on the line 1 and on the circle (the COINCIDENTs 12 and 13), and the point 5 on the line 2
    /// and on the circle (14 and 15). The g nodes get the identity classes that `gdb` measured (1, 2, 5, 4, 3). The
    /// subdiagram has the circle and the point 4 as members, the two lines as fixed neighbours, and the v records of
    /// the TANGENTs and of the COINCIDENT 13.
    fn fillet() -> Fillet {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Line([4.0, 0.0], [0.0, 1.0])),
            (3, Shape::Circle([3.4, 0.6], 0.45)),
            (4, Shape::Point([3.5, 0.05])),
            (5, Shape::Point([3.95, 0.5])),
        ]);
        let dims = [
            (10, DType::Tangent, 1, 3),
            (11, DType::Tangent, 2, 3),
            (12, DType::Coincident, 4, 1),
            (13, DType::Coincident, 4, 3),
            (14, DType::Coincident, 5, 2),
            (15, DType::Coincident, 5, 3),
        ];
        app.dimensions.extend(dims.iter().map(|&(a, t, _, _)| (a, (t, 0.0))));
        app.dimensions.insert(16, (DType::Radius, 0.45));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=5)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let d: Vec<Id<DNode>> = dims
            .iter()
            .map(|&(a, _, g1, g2)| {
                s.add_d(AppPtr::from_addr(a), g[g1 - 1], g[g2 - 1])
                    .expect("a dimension")
            })
            .collect();
        for (&x, class) in g.iter().zip([1, 2, 5, 4, 3]) {
            s.g_nodes[x].identity_class = class;
        }
        let mut sub = Subdiagram::new(g[2], false);
        sub.g = vec![NumericG::new(g[2]), NumericG::new(g[3])];
        sub.fixed = vec![NumericG::new(g[0]), NumericG::new(g[1])];
        sub.v = [d[0], d[1], d[3]].map(|x| NumericV::new(VNode::D(x))).to_vec();
        (s, sub, [g[0], g[1], g[2], g[3], g[4]], d)
    }

    #[test]
    fn a_coincident_with_no_tangent_gives_no_singular_tangent_row() {
        let (s, [p, ..], d) = point_on_circle(false, false);
        let sub = Subdiagram::new(p, false);
        let h = s.d_nodes[d[0]].bonds[0];
        assert_eq!(s.bonds[h].g_node, p);
        let mut data = SingTangData::default();
        assert!(!s.collect_coincident_nodes(&sub, h, &mut data));
        assert_eq!(data, SingTangData::default());
        assert_eq!(s.singular_tangent_row(&sub, h, &[]), None);
        // A flagged d node gives no search.
        assert_eq!(s.singular_tangent_row(&sub, h, &[d[0]]), None);
    }

    /// `get_constrained_fixed_point` takes the fixed point of a bond of the type only if the subdiagram has the d node
    /// as a v record. A point that is not fixed needs a fixed class, and the system has no type classes.
    #[test]
    fn a_constrained_fixed_point_needs_the_v_record_and_a_fixed_point() {
        let (mut s, [p, c, _], d) = point_on_circle(false, false);
        let mut sub = Subdiagram::new(c, false);
        s.g_nodes[p].fixed.0 = 0;
        assert_eq!(s.get_constrained_fixed_point(&sub, c, ConstraintKind::COINCIDENT), None);
        sub.v = vec![NumericV::new(VNode::D(d[0]))];
        assert_eq!(
            s.get_constrained_fixed_point(&sub, c, ConstraintKind::COINCIDENT),
            Some(p)
        );
        assert_eq!(s.get_constrained_fixed_point(&sub, c, ConstraintKind::DISTANCE), None);
        s.g_nodes[p].fixed.0 = 2;
        assert_eq!(s.get_constrained_fixed_point(&sub, c, ConstraintKind::COINCIDENT), None);
    }

    /// An active TANGENT of the circle to a line, with no symmetry star at the point, goes to the next TANGENT. Thus
    /// the COINCIDENT gives no row.
    #[test]
    fn an_active_tangent_to_a_line_with_no_star_gives_no_row() {
        let (s, [p, _, l], d) = point_on_circle(true, false);
        assert_eq!(s.active_line_point_coi(p, l), None);
        let mut state = SingularRowState::default();
        let h = s.d_nodes[d[0]].bonds[0];
        assert!(!s.singular_tangent_check(&Subdiagram::new(p, false), h, &mut state));
        assert!(state.made.is_none());
    }

    /// `active_line_point_coi` finds the COINCIDENT of the point to the line only if the line has an identity class.
    /// The bond goes from the point. Then the loop of the TANGENTs stops, and the COINCIDENT gives no row.
    #[test]
    fn active_line_point_coi_finds_the_coincident_to_a_line_with_a_class() {
        let (mut s, [p, _, l], d) = point_on_circle(true, true);
        assert_eq!(s.active_line_point_coi(p, l), None);
        s.g_nodes[l].identity_class = 7;
        let h = s
            .active_line_point_coi(p, l)
            .expect("the COINCIDENT of the point and the line");
        assert_eq!((s.bonds[h].d_node, s.bonds[h].g_node), (d[2], p));
        let mut state = SingularRowState::default();
        let coincident = s.d_nodes[d[0]].bonds[0];
        assert!(!s.singular_tangent_check(&Subdiagram::new(p, false), coincident, &mut state));
    }

    #[test]
    fn the_fillet_corner_gives_the_data_of_the_measured_row() {
        let (s, sub, [l1, _, c3, p4, _], d) = fillet();
        let h = s.d_nodes[d[3]].bonds[0];
        assert_eq!(s.bonds[h].g_node, p4);
        let mut data = SingTangData {
            hcoi1: Some(h),
            coincident: Some(h),
            ..SingTangData::default()
        };
        assert!(s.collect_nodes(&sub, &mut data));
        let at_p4 = s.d_nodes[d[2]].bonds[0];
        let at_c3 = s.d_nodes[d[0]].bonds[1];
        assert_eq!(s.bonds[at_c3].g_node, c3);
        assert_eq!(
            data,
            SingTangData {
                hcoi1: Some(h),
                hcoi2: Some(at_p4),
                g: [Some(p4), Some(c3), Some(l1)],
                coincident: Some(h),
                other: Some(at_p4),
                tangent: Some(at_c3),
            }
        );
        assert!(!s.possible_end_tangent_row(&sub, d[0]));
        assert!(!s.zero_curvature_line_tangent(&sub, d[0]));
        assert!(!s.zero_curvature_line_tangent(&sub, d[3]));
    }

    /// The subdiagram of the calls 1 and 2 of `process_for_resolve` in `c8_fillet` (step 56), as `gdb` measured it:
    /// the fixed neighbours line 2, line 1, and point 4, the member circle 3, and four v records. The two lines and
    /// the point are fixed, the lines are perpendicular, the point is concentric with itself, and the circle has the
    /// radius 0.45.
    fn fillet_call_1() -> Fillet {
        let (mut s, mut sub, g, d) = fillet();
        let [l1, l2, c3, p4, _] = g;
        for x in [l1, l2, p4] {
            s.fix(x);
        }
        s.g_nodes[l1].classes[0] = 1;
        s.g_nodes[l2].classes[0] = -1;
        s.g_nodes[p4].classes[1] = 4;
        s.add_r(AppPtr::from_addr(16), c3).expect("a radius");
        sub.g = vec![NumericG::new(c3)];
        sub.fixed = [l2, l1, p4].map(NumericG::new).to_vec();
        sub.v = [d[1], d[0], d[3], d[2]].map(|x| NumericV::new(VNode::D(x))).to_vec();
        (s, sub, g, d)
    }

    #[test]
    fn check_line_circle_of_the_calls_1_and_2_gives_true() {
        let (mut s, sub, [l1, l2, c3, p4, _], _) = fillet_call_1();
        assert_eq!(s.collect_coincidents_onto(&sub, p4).len(), 2);
        assert!(s.collect_coincidents_onto(&sub, l1).is_empty());
        assert!(!s.fixed_neighbours_fix_the_tangent(&sub, p4, l1, c3));
        assert_eq!(s.fixed_set_node(p4, None), Some(p4));
        assert_eq!(s.fixed_radius(c3), Some(0.45));
        // The TANGENT 11 gives the distance |3.5 − 4| of the point 4 to the line 2, which is not the radius.
        let view = s.bond_globals().view;
        let p = s.bond_geometry(p4).value(&view);
        assert_eq!(gm_distance_to_point(p, &s.bond_geometry(l2), &view), 0.5);
        assert!(s.check_line_circle(&sub, p4, l1, c3));
        assert!(s.check_other_constraints(&sub, p4, c3, l1));
        assert!(s.check_other_constraints(&sub, p4, l1, c3));
        // A radius that is the distance gives `false`.
        let r = s.g_nodes[c3].radius_bonds.expect("a radius bond");
        let first = nodes_of(&s.radius_bonds, &s.radius_bond_lists, r)[0];
        let n = s.radius_bonds[first].r_node;
        s.r_nodes[n].data.set_value(0.5);
        assert!(!s.check_line_circle(&sub, p4, l1, c3));
    }

    #[test]
    fn the_fillet_corner_of_the_calls_1_and_2_makes_a_row() {
        let (s, sub, [_, _, c3, p4, _], d) = fillet_call_1();
        let mut state = SingularRowState::default();
        assert!(s.singular_tangent_check(&sub, s.d_nodes[d[3]].bonds[0], &mut state));
        // The second flag goes onto the two COINCIDENTs, thus the COINCIDENT 12 gives no search.
        assert_eq!(state.flagged, [d[3], d[2]]);
        let made = state.made.take().expect("a row");
        assert_eq!(made.g[..2], [p4, c3]);
        assert!(made.in_configuration.get() && !made.safe.get());
        assert!(!s.singular_tangent_check(&sub, s.d_nodes[d[2]].bonds[0], &mut state));
        assert!(state.made.is_none());
        // The row attaches to the v record of the COINCIDENT 13 (+48), with one row number.
        let row = s.singular_matrix_row(&sub, made, 2);
        assert_eq!((row.v, row.d, row.numbers.clone()), (2, VNode::D(d[3]), vec![2]));
        let reader = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| row.d_node("the test")));
        assert!(reader.is_err());
    }

    /// Slot 448 of the row of the fillet corner (0x6cfc40): only the level 3 adds the row.
    #[test]
    fn only_the_level_3_adds_the_row_of_the_fillet_corner() {
        use crate::numeric::solve::RowAt;
        let (s, mut sub, _, d) = fillet_call_1();
        let mut state = SingularRowState::default();
        assert!(s.singular_tangent_check(&sub, s.d_nodes[d[3]].bonds[0], &mut state));
        let row = s.singular_matrix_row(&sub, state.made.take().expect("a row"), 0);
        sub.rows.push(row);
        let at = RowAt::Matrix(sub.rows.len() - 1);
        let omitted: Vec<bool> = (0..5)
            .map(|level| s.omit_from_solve_constraints(&sub, at, level))
            .collect();
        assert_eq!(omitted, [true, true, true, false, true]);
    }

    /// `implied_in_subdiagram` (0xabab00) of a point on a line gives `false`, and without the type classes each bond
    /// gives `false`.
    #[test]
    fn a_point_on_a_line_is_not_implied_in_the_subdiagram() {
        let (mut s, sub, _, d) = fillet_call_1();
        assert!(s.use_type_classes());
        assert!(!s.implied_in_subdiagram(&sub, s.d_nodes[d[2]].bonds[0]));
        let _ = s.globals.options.set_key(10_510, 0, || false);
        assert!(!s.use_type_classes());
        assert!(!s.implied_in_subdiagram(&sub, s.d_nodes[d[3]].bonds[0]));
    }

    /// The slots of the row of the fillet corner: the residual, the solved test, the checks before and after an
    /// iteration, and the iq of the diagnostic mode.
    #[test]
    fn the_row_of_the_fillet_corner_writes_its_residual_and_its_tests() {
        use crate::numeric::singular_tangent_row::singular_tangent_residual;
        use d3u::geom::Vec2;
        let (s, mut sub, _, d) = fillet_call_1();
        let mut state = SingularRowState::default();
        assert!(s.singular_tangent_check(&sub, s.d_nodes[d[3]].bonds[0], &mut state));
        let row = s.singular_matrix_row(&sub, state.made.take().expect("a row"), 0);
        let st = row.singular.as_ref().expect("a singular tangent row");
        sub.scales.scales[0] = 0.25;
        let mut r = vec![0.0];
        s.write_singular_residual(&sub, &row, &mut r);
        let relative = s.globals.resolutions.relative;
        let (p, c, dir) = (Vec2::new(3.5, 0.05), Vec2::new(3.4, 0.6), Vec2::new(1.0, 0.0));
        let (expected, error) = singular_tangent_residual(p, c, dir, relative, 0.25);
        assert_eq!((r[0], st.error()), (expected, error));
        // The error and tol2 decide, not tol1.
        assert!(s.singular_row_solved(&sub, &row, &r, 0.0, 1.0));
        assert!(!s.singular_row_solved(&sub, &row, &r, 1.0, 0.0));
        // With the safe equation, tol1 decides.
        sub.flag_373 = true;
        st.safe.set(true);
        assert!(s.use_safe_equation(&sub, st));
        assert!(s.singular_row_solved(&sub, &row, &r, 1.0, 0.0));
        st.safe.set(false);
        // The point is near the line and far from the far side of the circle: no change to the safe equation.
        let root = crate::measure::roots::CircleRoot(s.d_nodes[d[3]].circle_roots[1]).is_minimum_distance();
        assert_eq!(s.safe_equations_possible(st), i32::from(root));
        assert!(!s.singular_pre_iteration_check(&sub, &row));
        sub.flag_373 = false;
        assert!(!s.singular_pre_iteration_check(&sub, &row));
        assert!(!s.singular_post_iteration_check(&row));
        st.in_configuration.set(false);
        assert!(s.singular_post_iteration_check(&row) && st.in_configuration.get());
        // The diagnostic mode gives the iq to the v record of the COINCIDENT 13.
        s.store_singular_iq(&mut sub, st);
        assert!(sub.v.iter().all(|v| v.singular_iq.is_none()));
        sub.diagnostic = true;
        s.store_singular_iq(&mut sub, st);
        assert_eq!(sub.v[2].singular_iq, Some([d[3], d[2], d[0]]));
    }

    /// The two orders of the curves: the COINCIDENT 13 gives the circle before the line, and the COINCIDENT 12 the
    /// line before the circle. In the two rows, the derivatives of each node go to the columns of that node.
    #[test]
    fn the_derivatives_of_the_two_orders_go_to_the_columns_of_their_nodes() {
        use crate::numeric::singular_tangent_row::singular_tangent_derivatives;
        use d3u::geom::Vec2;
        use dcm_matrix::Matrix;
        let (s, mut sub, [l1, _, c3, p4, _], d) = fillet_call_1();
        sub.scales.scales[0] = 0.25;
        for r in sub.g.iter_mut().chain(sub.fixed.iter_mut()) {
            let k = s.n_freedoms(r.node);
            let base = [(p4, 0), (l1, 2), (c3, 4)]
                .iter()
                .find(|x| x.0 == r.node)
                .map_or(-1, |x| x.1);
            r.columns = (0..k)
                .map(|c| base + i32::try_from(c).expect("a small count"))
                .collect();
            r.fixed = vec![i32::from(base < 0); k];
        }
        let record = |g| sub.g.iter().chain(&sub.fixed).find(|r| r.node == g).expect("a record");
        let [np, nl, nc] = [p4, l1, c3].map(|g| s.numeric_geometry(record(g)));
        let (p, c, dir) = (Vec2::new(3.5, 0.05), Vec2::new(3.4, 0.6), Vec2::new(1.0, 0.0));
        let r = &s.globals.resolutions;
        let [dp, dl, dc] =
            singular_tangent_derivatives(p, c, dir, [&np, &nl, &nc], r.linear, r.angular, r.relative, 0.25);
        for (coincident, g2) in [(d[3], c3), (d[2], l1)] {
            let mut state = SingularRowState::default();
            assert!(s.singular_tangent_check(&sub, s.d_nodes[coincident].bonds[0], &mut state));
            let row = s.singular_matrix_row(&sub, state.made.take().expect("a row"), 0);
            assert_eq!(row.singular.as_ref().expect("a singular tangent row").g[1], g2);
            let mut j = Matrix::zeros(1, 7);
            let mut limits = vec![f64::MAX; 7];
            s.write_singular_derivative(&sub, &row, &mut j, &mut limits);
            let got: Vec<f64> = (0..7).map(|k| j.get(0, k).expect("in J")).collect();
            let expected = [
                dp.values[0],
                dp.values[1],
                dl.values[0],
                dl.values[1],
                dc.values[0],
                dc.values[1],
                0.0,
            ];
            assert_eq!(got, expected);
        }
    }

    #[test]
    fn check_line_circle_finds_the_fixed_point_and_circle_and_an_angular_neighbour() {
        let (mut s, mut sub, [l1, _, c3, p4, _], _) = fillet_call_1();
        // A fixed circle of the identity class of the circle 3 completes the three flags of the walk.
        sub.fixed.push(NumericG::new(c3));
        assert!(s.fixed_neighbours_fix_the_tangent(&sub, p4, l1, c3));
        assert!(!s.check_line_circle(&sub, p4, l1, c3));
        // With no angular neighbour, the walk does not decide.
        s.g_nodes[l1].classes[0] = 0;
        assert!(!s.fixed_neighbours_fix_the_tangent(&sub, p4, l1, c3));
    }

    #[test]
    fn check_other_constraints_reads_the_table_of_the_types() {
        let (s, sub, [l1, l2, c3, p4, _], _) = fillet();
        assert!(!s.check_other_constraints(&sub, p4, l1, l2));
        assert!(!s.check_other_constraints(&sub, p4, c3, p4));
        assert!(!s.check_other_constraints(&sub, p4, p4, c3));
        // Two circles: no line with a COINCIDENT to the point has two COINCIDENTs onto the circles.
        assert!(s.check_circle_circle(p4, c3, c3));
        assert!(s.check_other_constraints(&sub, p4, c3, c3));
    }

    #[test]
    fn a_tangent_with_its_coincidents_in_the_subdiagram_gives_no_row() {
        let (mut s, sub, [l1, l2, c3, p4, p5], d) = fillet();
        let first = s.d_nodes[d[0]].bonds[0];
        assert_eq!(s.bonds[first].g_node, l1);
        let (m1, m2) = s
            .mutual_coincident(l1, c3)
            .expect("the point 4 is on the line 1 and on the circle");
        assert_eq!((s.bonds[m1].g_node, s.far_end(m1), s.far_end(m2)), (p4, l1, c3));
        // The COINCIDENT 12 is not in the subdiagram, but the COINCIDENT 13 is.
        assert_eq!(s.singular_tangent_row(&sub, first, &[]), None);
        // The point 5 has no record and no node of its identity class.
        assert_eq!(s.find_identical(&sub, p5), None);
        assert_eq!(s.find_identical(&sub, l2), Some(l2));
        assert_eq!(s.singular_tangent_row(&sub, s.d_nodes[d[1]].bonds[0], &[]), None);
        // With option 10510 at 0 and option 1038100 off, no type class step occurs.
        let _ = s.globals.options.set_key(OPTION_10510, 0, || false);
        let mut data = SingTangData::default();
        assert!(!s.collect_tangent_nodes(&sub, first, &mut data));
        assert_eq!(data, SingTangData::default());
    }

    /// The copy for a parametric g2 exchanges the two COINCIDENTs and the two curves, and takes the other bond of the
    /// TANGENT.
    #[test]
    fn the_swapped_data_exchanges_the_coincidents_and_the_curves() {
        let (s, _, [l1, _, c3, p4, _], d) = fillet();
        let [b12, _] = s.d_nodes[d[2]].bonds;
        let [b13, _] = s.d_nodes[d[3]].bonds;
        let [t0, t1] = s.d_nodes[d[0]].bonds;
        let data = SingTangData {
            hcoi1: Some(b13),
            hcoi2: Some(b12),
            g: [Some(p4), Some(c3), Some(l1)],
            coincident: Some(b13),
            other: Some(b12),
            tangent: Some(t1),
        };
        let swapped = s.swapped_sing_tang_data(&data);
        assert_eq!(
            swapped,
            SingTangData {
                hcoi1: Some(b12),
                hcoi2: Some(b13),
                g: [Some(p4), Some(l1), Some(c3)],
                coincident: Some(b12),
                other: Some(b13),
                tangent: Some(t0),
            }
        );
    }

    #[test]
    fn tangent_corresponds_reads_the_types_of_the_two_curves() {
        let (s, sub, [l1, l2, c3, p4, _], _) = fillet();
        let data = |g2, g3| SingTangData {
            g: [Some(p4), Some(g2), Some(g3)],
            ..SingTangData::default()
        };
        assert!(s.tangent_corresponds(&sub, &data(c3, l1)));
        assert!(s.tangent_corresponds(&sub, &data(l1, c3)));
        assert!(s.tangent_corresponds(&sub, &data(c3, c3)));
        assert!(!s.tangent_corresponds(&sub, &data(l1, l2)));
        assert!(!s.tangent_corresponds(&sub, &data(c3, p4)));
        assert!(!s.tangent_corresponds(&sub, &data(p4, c3)));
    }

    #[test]
    fn find_repeated_constraint_keeps_a_bond_with_two_active_bonds() {
        let (s, sub, _, d) = fillet();
        let h = s.d_nodes[d[2]].bonds[1];
        assert_eq!(s.find_repeated_constraint(&sub, h), Some(h));
    }

    /// The passive COINCIDENT 14 of the point 5 and the fixed line 2: the line is a fixed record, the point is not.
    /// Out of the diagnostic mode, a passive line end is sufficient, and else only the identity classes of the two
    /// ends in the fixed records, or bit 1 of +296, make the bond acceptable.
    #[test]
    fn acceptable_bond_reads_the_passive_end_and_the_fixed_records() {
        let (mut s, mut sub, [_, l2, _, _, p5], d) = fillet();
        let coi = d[4];
        let [b0, b1] = s.d_nodes[coi].bonds;
        assert_eq!((s.bonds[b0].g_node, s.bonds[b1].g_node), (p5, l2));
        assert!(s.acceptable_bond(&sub, coi));
        // Only the bond on the line is passive: the line is a fixed record.
        s.bonds[b1].passive = true;
        assert!(s.acceptable_bond(&sub, coi));
        sub.diagnostic = true;
        assert!(!s.acceptable_bond(&sub, coi));
        // A fixed record with the identity class of the point.
        let class = s.g_nodes[p5].identity_class;
        s.g_nodes[sub.fixed[0].node].identity_class = class;
        assert!(s.acceptable_bond(&sub, coi));
        s.g_nodes[sub.fixed[0].node].identity_class = 1;
        s.d_nodes[coi].flags |= 2;
        assert!(s.acceptable_bond(&sub, coi));
    }

    /// The passive COINCIDENT 14 with no other COINCIDENT between the classes of its ends: `flag_rung` flags its d
    /// node, and `find_direct` tests the bond itself. `find_coi_implied_by_pnodes` needs a COINCIDENT of the point to
    /// a parametric curve, and `between_effectively_fixed_case` a symmetry star of the point. Thus the result is
    /// `None`.
    #[test]
    fn find_repeated_constraint_of_a_passive_bond_with_no_repeat_gives_none() {
        let (mut s, mut sub, _, d) = fillet();
        sub.diagnostic = true;
        let coi = d[4];
        let [b0, b1] = s.d_nodes[coi].bonds;
        s.bonds[b0].passive = true;
        s.bonds[b1].passive = true;
        assert!(!s.acceptable_bond(&sub, coi));
        assert_eq!(s.find_repeated_constraint(&sub, b0), None);
    }

    /// The point 1 is on the line 4, and the points 1 and 2 are symmetric about the fixed line 3. The SYMMETRY star
    /// bond of the point gives the loops 1 and 3 of `singular_tangent_row`: the line 4 has no star and is not
    /// symmetric to itself, thus no image and no row. The line 4 has no star bond for the loops 2 and 4.
    #[test]
    fn a_symmetry_star_with_no_image_gives_no_row() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.extend([
            (1, Shape::Point([0.5, 1.0])),
            (2, Shape::Point([0.5, -1.0])),
            (3, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (4, Shape::Line([0.5, 1.0], [1.0, 1.0])),
        ]);
        s.app
            .dimensions
            .extend([(10, (DType::Coincident, 0.0)), (11, (DType::Symmetric, 0.0))]);
        let g: Vec<Id<GNode>> = (1..=4)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let coincident = s.add_d(AppPtr::from_addr(10), g[0], g[3]).expect("a coincident");
        let symmetric = s
            .add_d3(AppPtr::from_addr(11), g[0], g[1], g[2])
            .expect("two points and an axis");
        s.fix(g[2]);
        s.prepare_symmetric_for_resolve(symmetric, true);
        s.g_nodes[g[2]].identity_class = 3;
        let mut stars = Vec::new();
        s.store_all_bonds_of_kinds(g[0], &[SYMMETRY_STAR, PATTERN_STAR], None, &mut stars);
        assert_eq!(stars.len(), 1, "the point has one SYMMETRY star bond");
        let h = s.d_nodes[coincident].bonds[0];
        assert_eq!(s.bonds[h].g_node, g[0]);
        let sub = Subdiagram::new(g[0], false);
        let mut visited = Vec::new();
        assert_eq!(s.singular_tangent_row_from(&sub, h, &[], &mut visited), None);
        assert_eq!(visited, [coincident]);
        // A d node with the new flag gives null with no search.
        assert_eq!(s.singular_tangent_row_from(&sub, h, &[], &mut visited), None);
        assert_eq!(visited, [coincident]);
    }
}
