//! The walk of `DCM2_local_subdiagram::collect_members` (slot 96, 0x686440): `DCM2_g_node::collect_local_subdiagram`
//! (0x684c40) from the seed, `DCM2_variable_g_node::collect_local_subdiagram` (0xb7efd0) for a bond with a variable,
//! and the counts of `DCM2_local_data` (vtable 0xd96bf0).
//!
//! The local data holds three flagged node lists: the members (+32), the fixed neighbours (+1128), and the v nodes
//! (+2224). A push adds a node only if the node does not have the flag of the list. Each list is a stack that grows
//! down, and `init_members` (0x683f10) copies it from its top. Thus each array of the subdiagram is in the reverse
//! order of the pushes (measured with `gdb` in `x2_comsol_params`, step 130: the point 9 and then the variable 48 go
//! onto the members, and the array is the variable 48, then the point 9).
//!
//! The constructor of `DCM2_local_subdiagram` (0x683910) gives these arguments of the walk: the set bond type (+3680)
//! is 3 for a line seed and 1 for each other seed, the bytes +3674 and +3678 are 0, and the stack is null. The walk
//! does not read the byte +3675 (`V > 0` of `locally_numerical_resolvable`, 0x909090): only `collect_members` copies
//! it into the local data (+17), and only the other collectors of a regenerating seed read it.

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::system::System;
use crate::system::e_node::ENode;
use crate::system::nodes::{DNode, GNode, VNode};
use crate::system::variable_solve::Cf;

/// The type bits of a set geometry (0x4000380): the walk keeps such a node as a fixed neighbour.
pub(super) const SET_TYPE_BITS: u32 = 0x0400_0380;
/// The bit 2 of the flag word (+296) of a d node: the walk skips the bond.
const D_FLAG_2: u32 = 2;
/// The bit 4 of the flag word (+296) of a d node: the partner of the bond is not a fixed neighbour.
const D_FLAG_4: u32 = 4;
/// The geometry type 15 of a star node: the walk also keeps the two other nodes of the star.
const STAR_TYPE: i32 = 15;

/// The two arguments of `collect_local_subdiagram` (0x684c40) that stay the same in the walk: the set bond type (a2)
/// and the symmetric pairs (a3).
#[derive(Clone, Copy, Debug)]
struct LocalStep {
    /// The set bond type (+3680 of the subdiagram)
    kind: i32,
    /// The byte +3678 of the subdiagram: the walk goes through the symmetric pairs
    pairs: bool,
}

/// A v node of the local data (+2224): a d node or an r node (the v records of the subdiagram), or an e node (the
/// e records, which the port keeps in `Subdiagram::equations`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum LocalV {
    /// A d node or an r node
    V(VNode),
    /// An e node
    E(Id<ENode>),
}

/// `DCM2_local_data` (vtable 0xd96bf0): the state of the walk. Each field gives its offset.
#[derive(Clone, Default, Debug, PartialEq, Eq)]
pub struct LocalData {
    /// The dword +20: the sum of the freedoms (+136) of the members
    pub freedoms: i32,
    /// The dword +24: the sum of the rows of the v nodes (`count_v`)
    pub rows: i32,
    /// The members (+32), in the order of the pushes
    pub members: Vec<Id<GNode>>,
    /// The fixed neighbours (+1128), in the order of the pushes
    pub fixed: Vec<Id<GNode>>,
    /// The v nodes (+2224), in the order of the pushes
    pub v: Vec<LocalV>,
}

impl LocalData {
    /// `DCM2_flagged_nodes_base::push(g)` (0x500660) on the members: `true` if the node is new. O(n).
    pub(crate) fn push_member(&mut self, g: Id<GNode>) -> bool {
        push_new(&mut self.members, g)
    }

    /// `push(g)` on the fixed neighbours (+1128): `true` if the node is new. O(n).
    pub(crate) fn push_fixed(&mut self, g: Id<GNode>) -> bool {
        push_new(&mut self.fixed, g)
    }

    /// `push(v)` on the v nodes (+2224): `true` if the node is new. O(n).
    fn push_v(&mut self, v: LocalV) -> bool {
        push_new(&mut self.v, v)
    }

    /// `true` if `g` has the flag of the members. O(n).
    #[must_use]
    pub fn is_member(&self, g: Id<GNode>) -> bool {
        self.members.contains(&g)
    }
}

/// Push `item` at the end of `list` if the list does not hold it. The result is `true` for a new item. O(n): the lists
/// of a local subdiagram have a small number of items, thus a linear search is sufficient.
fn push_new<T: PartialEq>(list: &mut Vec<T>, item: T) -> bool {
    if list.contains(&item) {
        return false;
    }
    list.push(item);
    true
}

/// Panic for a path of the original that the scenarios do not reach.
fn not_in_slice(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// The walk of `DCM2_local_subdiagram::collect_members(null)` (slot 96, 0x686440) for a local subdiagram of the
    /// constructor 0x683910: `collect_local_subdiagram(seed, data, kind, false, false, null, 0, null, null)`. The
    /// result is the local data, or `None` if the walk fails (then the subdiagram gets no member). O(n²) in the nodes
    /// and bonds that the walk gets to, because of the linear search of the pushes.
    ///
    /// The kind (+3680) is 3 for a line seed and 1 for each other seed.
    ///
    /// # Panics
    ///
    /// For the panics of the walk.
    #[must_use]
    pub fn collect_local_data(&self, seed: Id<GNode>) -> Option<LocalData> {
        let kind = if self.geometry(seed).kind.0 == 1 { 3 } else { 1 };
        self.collect_local_data_of_kind(seed, kind)
    }

    /// The walk of [`Self::collect_local_data`] with the set bond type `kind` (+3680) of the constructor 0x6839b0.
    /// The two bytes +3674 and +3678 of that constructor are 0 for its only caller (`calculate_s_index`, 0x910b33),
    /// thus the walk is the walk of the constructor 0x683910 with a different kind. O(n²) as the walk.
    ///
    /// The kind 0 (the CONCENTRIC sets) gives the limit 3 for each node of the walk. Measured with `gdb` in
    /// `x2_comsol_model1` (step 762): the circle with the kind 0 gives the members (the centre point, the circle) and
    /// three fixed neighbours (two lines, a point).
    ///
    /// An alias parametric seed (`an_alias_parametric`, 0x591380) gets a freedom counter at 0 (the argument a7 of the
    /// walk, 0x6864e8 of `collect_members`). Then the limit of each node of the walk is the sum of the freedoms of
    /// the members up to that node (step 3 of the walk, `collect_local_subdiagram`). The ellipse seed is measured (the
    /// generated CAD model of seed 12854), and the spline seed (the CAD seeds 2932 and 13271, the code 0).
    ///
    /// # Panics
    ///
    /// For an alias parametric seed that is not an ellipse or a spline (the types 4, 6, and 18 to 21, task N.3), and as
    /// [`Self::collect_local_data`].
    #[must_use]
    pub fn collect_local_data_of_kind(&self, seed: Id<GNode>, kind: i32) -> Option<LocalData> {
        self.collect_local_data_walk(seed, kind, false)
    }

    /// The walk of [`Self::collect_local_data_of_kind`] with the byte +3678 of the constructor 0x6839b0 set: the walk
    /// goes through the symmetric pairs (`calculate_symmetric_pair_s_index`, 0x91d3f0): the SYMMETRY bonds put the
    /// star onto the members and its axis onto the fixed neighbours, and the walk goes on to the star partners. O(n²)
    /// as the walk.
    ///
    /// # Panics
    ///
    /// As [`Self::collect_local_data_of_kind`].
    #[must_use]
    pub fn collect_local_data_with_pairs(&self, seed: Id<GNode>, kind: i32) -> Option<LocalData> {
        self.collect_local_data_walk(seed, kind, true)
    }

    /// The walk of `collect_members` (0x686440) from the seed with the kind and the byte +3678 (`pairs`). O(n²).
    fn collect_local_data_walk(&self, seed: Id<GNode>, kind: i32, pairs: bool) -> Option<LocalData> {
        let alias_parametric = self.an_alias_parametric(seed);
        assert!(
            !alias_parametric || matches!(self.geometry(seed).kind.0, 3 | 5),
            "DCM2_g_node::collect_local_subdiagram (0x684c40) of an alias parametric seed of the type {} comes with \
             task N.3",
            self.geometry(seed).kind.0
        );
        let mut data = LocalData::default();
        let mut counter = alias_parametric.then_some(0);
        let step = LocalStep { kind, pairs };
        self.local_walk(seed, seed, &mut data, step, 0, None, &mut counter)
            .then_some(data)
    }

    /// `DCM2_collect_ellipse_sing_tan_subdiagram::collect()` (0x2f8460) of the ellipse `seed`: the collect of
    /// `collect_members` (0x686440) for a local subdiagram with the byte +3677 (an ellipse with more than five
    /// constraints). The result is `false`, thus `init_members` does not run and the subdiagram gets no member.
    /// O(b) in the bonds of the seed.
    ///
    /// 1. `count_g` of the seed, then its freedoms (+136) add to the count of the collector (+24). These counts are
    ///    not read for the result `false`.
    /// 2. `n_offsets` not 0 gives `false`. The port has no offset curve (the type 19 stops in the prepare).
    /// 3. `collect_singular_tangent` (0x2f8070) walks the bond list (g +168) from its head. A passive bond (h +52) gives
    ///    `false`. A bond with no t node (h +80) goes to the next bond, and the end of the list gives `false`. The
    ///    port has no t node (task B.2), thus each bond goes to the next bond.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 13115 and 2382: the result is `false`, and
    /// `init_members` is not called.
    pub(crate) fn collect_ellipse_singular_tangent(&self, seed: Id<GNode>) -> bool {
        let list = self.g_nodes[seed].bonds;
        for h in nodes_of(&self.bonds, &self.bond_lists, list) {
            if self.bonds[h].passive {
                return false;
            }
            // h +80 is null: the type class test of the t node (0x2f80d4) and the t star bonds are not reached.
        }
        false
    }

    /// The walk of the offsets of `g` in `collect_local_subdiagram` (0x684c40, `LABEL_119`): each offset of the offset
    /// list (+192, from its head: the newest offset first) takes [`Self::local_walk`] with the arguments of the walk of
    /// `g`. The first walk that fails gives `false`. O(n²) for the walks below the offsets.
    #[allow(clippy::too_many_arguments)]
    fn local_walk_offsets(
        &self,
        seed: Id<GNode>,
        g: Id<GNode>,
        data: &mut LocalData,
        step: LocalStep,
        a6: i32,
        from: Option<Id<DNode>>,
        counter: &mut Option<i32>,
    ) -> bool {
        self.g_nodes[g]
            .offsets
            .iter()
            .rev()
            .all(|&o| self.local_walk(seed, o, data, step, a6, from, counter))
    }

    /// `DCM2_g_node::collect_local_subdiagram(data, kind, false, false, null, a6, a7, from)` (0x684c40) of the
    /// node `g`. `seed` is the seed of the subdiagram (the local data +8), `a6` is the count of the rows of the
    /// caller, `from` is the d node of the bond of the caller, and `counter` is the freedom counter a7 (`None` for
    /// null). The result is `false` if the rows of the bonds are more than the limit of the node. O(n²) for the walk
    /// below the node.
    ///
    /// 1. A set geometry (the type bits 0x4000380) or an unmovable node (slot 94) goes onto the fixed neighbours,
    ///    and the result is `true`. A node in a set (`my_set`) is not in the port.
    /// 2. The node goes onto the members. A node that is a member gives `false` (slot 12 of the node data, which is
    ///    `false` for a node with no offset).
    /// 3. The limit v95 is the freedoms (+136), or 3 for the kind 0. The freedoms add to the dword +20. With a
    ///    counter, the freedoms add to the counter first, and the limit is the new value of the counter (also for the
    ///    kind 0).
    /// 4. The first (active count) bonds, from the head, except the bonds whose d node has the bit 2 at +296:
    ///    - A bond inside the set of the kind (`internal_to_resolvable_set` gives 1) to a movable partner adds no
    ///      rows. A d node with a variable, from its first bond (d +120), calls the walk of its variable.
    ///    - Else a d node with a variable adds the angle rows (v86) to a6 only for the first level (`from` is
    ///      null), and adds no rows of its own. Each other d node adds its rows (`n_constraints`) to a6. In the first
    ///      level, the rows of an angle d node (slot 204) go to v86, and v95 minus the angular freedoms must not be
    ///      less than a6 while v86 is more than 0. A6 must not become more than v95.
    ///    - The partner goes onto the fixed neighbours, if the d node has no bit 4 at +296. Then the walk of the
    ///      variable of the d node, or with a regenerating seed, the variable goes onto the fixed neighbours.
    ///    - The d node goes onto the v nodes, and its rows add to the dword +24 (`count_v`).
    /// 5. The first (active count) radius bonds: the r node goes onto the v nodes (one row). An r node with a variable
    ///    (r +128) calls the walk of its variable. Each other r node adds 1 to a6.
    /// 6. The first (`n_active_cf`) cf nodes: a new e node goes onto the v nodes, and adds 1 to a6.
    /// 7. The first (active count) bonds again: a bond that is not passive, has no bit 2 at +296, and is not the
    ///    bond of the caller, goes on to its partner if the d node is a set bond of the kind, or if it is inside the
    ///    set of the kind and the partner is not a member. A walk that fails gives `false`.
    ///
    /// # Panics
    ///
    /// For the paths that the scenarios do not reach: a variable of a chain. A partner of the star type 15 also puts
    /// the other two nodes of the star d node onto the fixed neighbours (refer to [`Self::star_other_two_nodes`]).
    /// An internal equal dimension (d +288) adds its equal size: refer to
    /// [`Self::local_walk_equal_size`]. The port has no FOA solve (`solving_for_foa` is false), thus the walk does not
    /// test it.
    ///
    /// The offset curves (the decompiled lines 135 thru 210): an offset node (slot 12 of the node data) with the status
    /// 11 walks only its offsets ([`Self::local_walk_offsets`]) and gives `true`. An offset node that is a member
    /// gives `true`. With no counter, the limit of an offset node is the freedoms of the base of its tree (slot 13),
    /// and the angular freedoms (v82) are always those of the base. After step 3, the offsets of the node take the
    /// walk with the same arguments. Measured with `gdb` in the matrix model of the seed 2397: without the offsets,
    /// the local subdiagram of the spline 0xdc00120 missed its offset 0xdc00170, and the spline got the code 4 in
    /// place of 23.
    ///
    /// With the symmetric pairs (`step.pairs`, the argument a3 of the original), the walk has three more steps:
    ///
    /// - After step 3, the star partners (`DCM2_h_node::star_partner`) of the active SYMMETRY bonds (the type 40) of
    ///   the node. A point or a circle (the types 0, 2, and 12) reads them with `store_active_along(1, 40)` (the walk of
    ///   the along bonds of the bond type 1), each other node with `store_all_active(40)`.
    /// - In step 4, a SYMMETRY bond puts the other node (the star) onto the members, with its freedoms, and the axis
    ///   of the star (slot 287) onto the fixed neighbours. It adds no rows. A bond whose partner is equivalent by the
    ///   bond type of the kind (`equivalent_by_bond_type`) to one of the star partners takes the path of a bond inside
    ///   the set (`LABEL_88`).
    /// - In step 7, a SYMMETRY bond goes on to its star partner with the symmetric pairs, from the other type 40 d
    ///   node of its star (+528 or +536).
    #[allow(clippy::too_many_arguments)]
    fn local_walk(
        &self,
        seed: Id<GNode>,
        g: Id<GNode>,
        data: &mut LocalData,
        step: LocalStep,
        a6: i32,
        from: Option<Id<DNode>>,
        counter: &mut Option<i32>,
    ) -> bool {
        let kind = step.kind;
        if self.geometry(g).type_bit & SET_TYPE_BITS != 0 || self.unmovable(g) {
            data.push_fixed(g);
            return true;
        }
        // Slot 12 of the node data (`offset_node`) and slot 13 (`offset_base`, the root of the offset tree).
        let offset_node = self.g_nodes[g].offset_parent.is_some();
        let base = self.offset_root(g);
        if offset_node && self.g_status(g) == super::super::resolve::RESOLVED {
            // The decompiled lines 136 thru 145: a resolved offset node walks only its own offsets.
            return self.local_walk_offsets(seed, g, data, step, a6, from, counter);
        }
        if !data.push_member(g) {
            return offset_node;
        }
        let freedoms = i32::try_from(self.g_nodes[g].freedoms).unwrap_or(i32::MAX);
        data.freedoms += freedoms;
        let limit = match counter {
            Some(sum) => {
                *sum += freedoms;
                *sum
            }
            None if offset_node => i32::try_from(self.g_nodes[base].freedoms).unwrap_or(i32::MAX),
            None if kind == 0 => 3,
            None => freedoms,
        };
        // v82 is slot 83 of the base of the offset tree (the decompiled line 173), the node itself for a node that is
        // not an offset.
        let angular = super::super::resolve::angular_freedoms(self.geometry(base).kind);
        if !self.local_walk_offsets(seed, g, data, step, a6, from, counter) {
            return false;
        }
        let star_partners = if step.pairs {
            self.local_star_partners(g)
        } else {
            Vec::new()
        };
        let bonds = self.active_bonds(g);
        let mut a6 = a6;
        let mut angle_rows = 0;
        let mut first_level = from.is_none();
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_FLAG_2 != 0 {
                continue;
            }
            let partner = self.other_node(h);
            let variable = self.local_variable_of(d);
            let inside = self.internal_to_resolvable_set(d, kind) == 1;
            if step.pairs && self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                // The decompiled lines 293 thru 298, then `LABEL_44`: the star and the axis of the star.
                if data.push_member(partner) {
                    data.freedoms += i32::try_from(self.g_nodes[partner].freedoms).unwrap_or(i32::MAX);
                }
                let axis = self
                    .symmetry_axis(d)
                    .expect("slot 287 of a SYMMETRY d node gives the axis of its star");
                data.push_fixed(axis);
            } else if (step.pairs
                && star_partners
                    .iter()
                    .any(|&q| self.equivalent_by_bond_type(partner, q, kind)))
                || (inside && !self.unmovable(partner))
            {
                // `LABEL_88`: only the first bond of the d node (d +120) goes to the variable.
                if let Some(v) = variable
                    && self.d_nodes[d].bonds[0] == h
                {
                    self.local_walk_variable(v, data);
                }
            } else {
                // `an_internal_equal_dimension` (d +288): an internal distance or an internal equal derivative.
                if limit <= 0 || variable.is_some() || self.an_internal_equal_dimension(d) {
                    if first_level {
                        a6 += angle_rows;
                        if a6 > limit {
                            return false;
                        }
                        first_level = false;
                    }
                } else {
                    let rows = self.d_rows(d);
                    if first_level {
                        if self.d_angle(d) {
                            angle_rows += rows;
                        } else {
                            a6 += rows;
                        }
                        if angle_rows > 0 && limit - angular < a6 {
                            return false;
                        }
                    } else {
                        a6 += rows;
                    }
                    if a6 > limit {
                        return false;
                    }
                }
                if self.d_nodes[d].flags & D_FLAG_4 == 0 {
                    data.push_fixed(partner);
                }
                if self.geometry(partner).kind.0 == STAR_TYPE {
                    let (a, b) = self.star_other_two_nodes(d);
                    data.push_fixed(a);
                    data.push_fixed(b);
                }
                if let Some(v) = variable {
                    if self.currently_regenerating(seed) {
                        data.push_fixed(v);
                    } else {
                        self.local_walk_variable(v, data);
                    }
                }
            }
            if data.push_v(LocalV::V(VNode::D(d))) {
                self.count_d_rows(data, d);
            }
            if self.an_internal_equal_dimension(d) {
                self.local_walk_equal_size(d, data);
            }
        }
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let active = usize::try_from(self.g_nodes[g].radius_bond_counts.0[0]).unwrap_or(0);
            for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(active)
            {
                let r = self.radius_bonds[h].r_node;
                // Slot 3 (`a_d_node`) of an r node is the base function, which gives `false`: one row.
                if data.push_v(LocalV::V(VNode::R(r))) {
                    data.rows += 1;
                }
                // An r node with a variable (+128, `DCM_add_vr`) calls the walk of its variable and adds nothing to a6.
                if let Some(v) = self.r_nodes[r].variable {
                    self.local_walk_variable(v, data);
                } else if limit > 0 {
                    a6 += 1;
                    if a6 > limit {
                        return false;
                    }
                }
            }
        }
        let cf = self.n_active_cf(g);
        if cf > 0 {
            let equation = self.geometry_term_equation(g);
            for _ in 0..cf {
                if let Some(e) = equation
                    && data.push_v(LocalV::E(e))
                {
                    data.rows += 1;
                    a6 += 1;
                }
                if limit > 0 && a6 > limit {
                    return false;
                }
                // `solving_for_foa` (0x535d80): slot 69 (`actual_e_node`) of the e node is the e node itself, and the
                // walk pushes the g nodes of its bond stack (+240) onto the set +1128 of the local data.
                if equation.is_some() && self.solving_for_foa(self.partition_of(g)) {
                    crate::system::foa::not_ported(
                        "DCM2_g_node::collect_local_subdiagram of the terms of an e node with solving_for_foa",
                        0x68_4c40,
                    );
                }
            }
        }
        for &h in &bonds {
            let d = self.bonds[h].d_node;
            let [h1, h2] = self.d_nodes[d].bonds;
            // `DCM2_d_node::passive` (slot 106): the two bonds of the d node are passive.
            if (self.bonds[h1].passive && self.bonds[h2].passive)
                || self.d_nodes[d].flags & D_FLAG_2 != 0
                || from == Some(d)
            {
                continue;
            }
            if step.pairs && self.d_nodes[d].kind == ConstraintKind::SYMMETRY {
                // The decompiled lines 569 thru 577: the star partner, from the other type 40 d node of the star.
                let star = self.other_node(h);
                let [d1, d2, _] = self.star_d_nodes(star);
                let other = if d1 == d { d2 } else { d1 };
                let next = self.star_partner(h);
                if !self.local_walk(seed, next, data, step, a6, Some(other), counter) {
                    return false;
                }
                continue;
            }
            let partner = self.other_node(h);
            let inside = self.internal_to_resolvable_set(d, kind) == 1 && !data.is_member(partner);
            // `resolvable_set_bond(kind, false)` (0x406ac0) of the kinds 3 and 4 is false for a d node with a
            // variable (d +128). The port function of `sets.rs` takes no variable, thus the walk tests it here.
            let set_bond = self.resolvable_set_bond(d, kind, false)
                && !(matches!(kind, 3 | 4) && self.local_variable_of(d).is_some());
            if (set_bond || inside) && !self.local_walk(seed, partner, data, step, a6, Some(d), counter) {
                return false;
            }
        }
        true
    }

    /// The star partners of the walk with the symmetric pairs (the decompiled lines 211 thru 276 of 0x684c40): the
    /// star partner of each active SYMMETRY bond of `g`. A point or a circle (the types 0, 2, and 12) reads the bonds
    /// with `store_active_along(1, 40)` (0x5eb6d0): the bonds of the type 40 that are not along bonds of the bond type 1,
    /// of `g` and of the nodes of its along bonds. Each other node reads them with `store_all_active(40)`. The walk
    /// only tests if a partner is in the result, thus the sequence is not kept. O(n + b) in the nodes of the walk.
    fn local_star_partners(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let kind = self.geometry(g).kind.0;
        let bonds = if (kind & !2) != 0 && kind != 12 {
            self.active_stack(g, ConstraintKind::SYMMETRY)
        } else {
            self.store_active_along(g, 1, false)
                .into_iter()
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::SYMMETRY)
                .collect()
        };
        bonds.into_iter().map(|h| self.star_partner(h)).collect()
    }

    /// `DCM2_star_d_node::other_two_nodes(&a, &b)` (0x9cbf10) of the star d node `d`, which is slot 324 of `d`
    /// (`DCM2_rigid_star_d_node::rigid_star_d_node`, 0x9cad00, gives the d node itself for each class of star d node).
    /// O(1).
    ///
    /// The star is slot 279 of `d` (`star_node`). If the end of `d` (the g node of its first bond) is the third node of
    /// the star (+544), the result is the two ends of the star (`gact_node` and `goth_node`). Else the result is the
    /// other end of the star (`DCM2_star_node::partner`, 0x9ccee0) and the third node.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node, and for the panic of `star_partner_of` (an end that is a split child, task B.4).
    pub(crate) fn star_other_two_nodes(&self, d: Id<DNode>) -> (Id<GNode>, Id<GNode>) {
        let star = self
            .star_of_d(d)
            .expect("slot 324 of a d node with a star partner is a star d node");
        let own = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let third = self.star_third_node(star);
        if own == third {
            return (self.gact_node(star), self.goth_node(star));
        }
        let other = self
            .star_partner_of(star, own)
            .expect("the end of a star d node that is not the third node is an end of the star");
        (other, third)
    }

    /// The variable of the d node `d` (`DCM2_v_node::variable_g`, the cf node at d +128), or `None`. O(1) for a
    /// public variable, O(n) in the g nodes for the test of a chain variable.
    ///
    /// # Panics
    ///
    /// For the variable of a chain (task N.3).
    pub(super) fn local_variable_of(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        if let Some(&v) = self.dimension_variables.get(&d) {
            return Some(v);
        }
        if self.dimension_has_variable(d) {
            not_in_slice(
                "DCM2_variable_g_node::collect_local_subdiagram of a chain variable",
                0xb7_efd0,
                "N.3",
            );
        }
        None
    }

    /// `DCM2_variable_g_node::collect_local_subdiagram(data)` (0xb7efd0): `count_g` of the variable (it goes onto the
    /// members, and its freedoms add to +20), then `count_v` of each e node of its first (active count) cf nodes,
    /// from the head. The cf node of the d node is not an e node (slot 4, `an_e_node`). O(t·n) in the cf nodes.
    fn local_walk_variable(&self, v: Id<GNode>, data: &mut LocalData) {
        if data.push_member(v) {
            data.freedoms += i32::try_from(self.g_nodes[v].freedoms).unwrap_or(i32::MAX);
        }
        for cf in self.active_cfs(v) {
            if let Cf::Equation(e) = cf {
                self.count_v(data, LocalV::E(e));
            }
        }
    }

    /// The equal size step of `collect_local_subdiagram` (0x6850f9 thru 0x6854e2) for a bond with an internal equal
    /// dimension `d` (d +288). O(n) in the pushed nodes.
    ///
    /// The equal size of `d` (slot 77) goes onto the fixed neighbours if it is unmovable (slot 94 with 0), has active
    /// radius bonds (+176), or has active bonds (+168). Else it goes onto the members, and a new member adds its
    /// freedoms (+136) to the dword +20. Measured with `gdb` in the step 362 of `x2_comsol_polygon`: the equal size of
    /// the points 4, 8, 2, and 16 is not unmovable and has no bonds, thus it becomes a member.
    fn local_walk_equal_size(&self, d: Id<DNode>, data: &mut LocalData) {
        let size = self
            .equal_size_of_d(d)
            .expect("an internal equal dimension has an equal size");
        let node = &self.g_nodes[size];
        let radius = node.radius_bonds.is_some() && node.radius_bond_counts.0[0] > 0;
        if self.unmovable(size) || radius || node.bond_counts.0[0] > 0 {
            data.push_fixed(size);
        } else if data.push_member(size) {
            data.freedoms += i32::try_from(node.freedoms).unwrap_or(i32::MAX);
        }
    }

    /// `DCM2_local_data::count_v(v)` (0x684ad0): push the v node. A new d node adds its rows, and a new e node adds 1
    /// to the dword +24. The result is `true` for a new node. O(n).
    pub(crate) fn count_v(&self, data: &mut LocalData, v: LocalV) -> bool {
        if !data.push_v(v) {
            return false;
        }
        match v {
            LocalV::V(VNode::D(d)) => self.count_d_rows(data, d),
            LocalV::V(VNode::R(_)) | LocalV::E(_) => data.rows += 1,
        }
        true
    }

    /// The part of `count_v` for a new d node (0x683520): the rows of the d node (`n_constraints`, slot 64) add to the
    /// dword +24. O(1).
    ///
    /// A star d node (slot 279, `star_node`, is not null) adds its rows only if its first end (the g node of its first
    /// bond) is slot 282 of the d node (`DCM2_star_d_node::star_orig_gact`, 0x9cadf0, the `gact_node` of the star, for
    /// each class of star d node). Thus the three star d nodes of a star add the rows of one of them.
    pub(super) fn count_d_rows(&self, data: &mut LocalData, d: Id<DNode>) {
        if let Some(star) = self.star_of_d(d)
            && self.bonds[self.d_nodes[d].bonds[0]].g_node != self.gact_node(star)
        {
            return;
        }
        data.rows += self.d_rows(d);
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The model of the point 9 of `x2_comsol_params` (step 130): the point 1 with a DISTANCE 3 with a variable to the
    /// circle 2, a DISTANCE 6 to the point 4, and a DISTANCE 8 to the point 7. Each d node has one row.
    struct PointModel {
        s: System<TestApp>,
        point: Id<GNode>,
        circle: Id<GNode>,
        others: [Id<GNode>; 2],
        variable: Id<GNode>,
        d: [Id<DNode>; 3],
    }

    fn point_model() -> PointModel {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([2.3, 1.1]));
        app.shapes.insert(2, Shape::Circle([0.9, 0.6], 0.3));
        app.shapes.insert(4, Shape::Point([3.0, 1.1]));
        app.shapes.insert(7, Shape::Point([2.3, 2.0]));
        app.dimensions.insert(3, (DType::Distance, 0.0));
        app.dimensions.insert(6, (DType::Distance, 0.7));
        app.dimensions.insert(8, (DType::Distance, 0.9));
        app.dimension_points.borrow_mut().insert((3, 2), [0.0, 0.0]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let point = s.add_g(AppPtr::from_addr(1)).expect("point 1");
        let circle = s.add_g(AppPtr::from_addr(2)).expect("circle 2");
        let p4 = s.add_g(AppPtr::from_addr(4)).expect("point 4");
        let p7 = s.add_g(AppPtr::from_addr(7)).expect("point 7");
        let d3 = s.add_d(AppPtr::from_addr(3), point, circle).expect("distance 3");
        let variable = s.add_dimension_variable(AppPtr::from_addr(5), d3);
        let d6 = s.add_d(AppPtr::from_addr(6), point, p4).expect("distance 6");
        let d8 = s.add_d(AppPtr::from_addr(8), point, p7).expect("distance 8");
        for d in [d3, d6, d8] {
            s.d_nodes[d].rows = 1;
        }
        PointModel {
            s,
            point,
            circle,
            others: [p4, p7],
            variable,
            d: [d3, d6, d8],
        }
    }

    /// The walk of the point gives the measured shape of the point 9: the members are the point and the variable, the
    /// partners are fixed neighbours, and the bonds from the head (the newest first) are the v nodes. The variable
    /// adds no row to a6, thus the two other rows are not more than the two freedoms.
    #[test]
    fn the_walk_of_a_point_with_a_variable_bond_keeps_the_variable_as_a_member() {
        let m = point_model();
        let [d3, d6, d8] = m.d;
        let [p4, p7] = m.others;
        let data = m.s.collect_local_data(m.point).expect("the walk succeeds");
        assert_eq!(data.members, vec![m.point, m.variable]);
        assert_eq!(data.fixed, vec![p7, p4, m.circle]);
        let v = |d| LocalV::V(VNode::D(d));
        assert_eq!(data.v, vec![v(d8), v(d6), v(d3)]);
        assert_eq!((data.freedoms, data.rows), (3, 3));
        assert!(data.is_member(m.variable) && !data.is_member(m.circle));
    }

    /// With a third row of its own, the rows of the point are more than its freedoms, thus the walk fails (the circle
    /// 12 of `x2_comsol_params` fails at its fourth bond in the same way).
    #[test]
    fn the_walk_fails_when_the_rows_are_more_than_the_freedoms() {
        let mut m = point_model();
        let [d3, ..] = m.d;
        m.s.dimension_variables.remove(&d3);
        assert!(m.s.collect_local_data(m.point).is_none());
    }

    /// The kind 0 of the constructor 0x6839b0 gives the limit 3 for each node. Thus the point with three rows of its own
    /// fails with the kind 1 (its two freedoms) and succeeds with the kind 0. A subdiagram of that kind walks with it.
    #[test]
    fn the_kind_0_gives_the_limit_3() {
        let mut m = point_model();
        let [d3, d6, d8] = m.d;
        m.s.dimension_variables.remove(&d3);
        assert!(m.s.collect_local_data_of_kind(m.point, 1).is_none());
        let data =
            m.s.collect_local_data_of_kind(m.point, 0)
                .expect("the walk with the limit 3 succeeds");
        let v = |d| LocalV::V(VNode::D(d));
        assert_eq!(
            (data.members.clone(), data.v.clone()),
            (vec![m.point], vec![v(d8), v(d6), v(d3)])
        );
        let mut sub = super::super::new_local_subdiagram_of_kind(m.point, 0);
        m.s.collect_local_members(&mut sub);
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (1, 3, 3));
        let mut plain = super::super::new_local_subdiagram(m.point);
        m.s.collect_local_members(&mut plain);
        assert!(plain.g.is_empty() && plain.local_kind.is_none());
    }

    /// A fixed partner is a fixed neighbour, and a fixed seed gives no member.
    #[test]
    fn a_fixed_partner_and_a_fixed_seed_are_fixed_neighbours() {
        let mut m = point_model();
        let [p4, _] = m.others;
        m.s.fix(p4);
        let data = m.s.collect_local_data(m.point).expect("the walk succeeds");
        assert!(data.fixed.contains(&p4) && !data.is_member(p4));
        m.s.fix(m.point);
        let data =
            m.s.collect_local_data(m.point)
                .expect("the walk of a fixed seed succeeds");
        assert_eq!((data.members.len(), data.fixed.clone()), (0, vec![m.point]));
    }

    /// The point model with the points 11 and 12 and a MIDPOINT 13 of the point 1 and the point 11 with the centre 12,
    /// after slot 89 of the midpoint. The result is the model, the two points, and the three star d nodes.
    fn midpoint_model() -> (PointModel, [Id<GNode>; 2], [Id<DNode>; 3]) {
        let mut m = point_model();
        m.s.app.shapes.insert(11, Shape::Point([4.3, 0.1]));
        m.s.app.shapes.insert(12, Shape::Point([3.3, 0.6]));
        m.s.app.dimensions.insert(13, (DType::Midpoint, 0.0));
        let [p11, p12] = [11, 12].map(|a| m.s.add_g(AppPtr::from_addr(a)).expect("a point"));
        let d =
            m.s.add_d3(AppPtr::from_addr(13), m.point, p11, p12)
                .expect("a midpoint");
        m.s.prepare_midpoint_for_resolve(d, true);
        let star = m.s.d_nodes[d].star.expect("the midpoint has its star");
        let data = m.s.g_nodes[star].star.clone().expect("the star has its data");
        let ds = data.d_nodes.map(|x| x.expect("three star d nodes"));
        (m, [p11, p12], ds)
    }

    /// From reading `other_two_nodes` (0x9cbf10): an end star d node gives the other end and the centre, and the
    /// centre star d node gives the two ends. From reading `count_v` (0x683520): only the star d node of `gact_node`
    /// adds its rows.
    #[test]
    fn a_star_d_node_gives_the_other_two_nodes_and_one_star_d_node_counts_its_rows() {
        let (mut m, [p11, p12], [d1, d2, d3]) = midpoint_model();
        assert_eq!(m.s.star_other_two_nodes(d1), (p11, p12));
        assert_eq!(m.s.star_other_two_nodes(d2), (m.point, p12));
        assert_eq!(m.s.star_other_two_nodes(d3), (m.point, p11));
        for d in [d1, d2, d3] {
            m.s.d_nodes[d].rows = 2;
        }
        let mut data = LocalData::default();
        for d in [d1, d2, d3] {
            m.s.count_d_rows(&mut data, d);
        }
        assert_eq!(data.rows, 2, "only the star d node of gact adds its rows");
    }

    /// From reading the walk (0x684c40, decompiled lines 362 thru 368): a partner of the type 15 (the star) puts the
    /// other two nodes of the star d node onto the fixed neighbours, after the star itself.
    #[test]
    fn the_walk_puts_the_other_two_nodes_of_a_star_partner_onto_the_fixed_neighbours() {
        let (mut m, [p11, p12], [d1, ..]) = midpoint_model();
        // No rows for the star d node: the two distances of the point use its two freedoms.
        m.s.d_nodes[d1].rows = 0;
        let star = m.s.star_of_d(d1).expect("a star d node");
        let data = m.s.collect_local_data(m.point).expect("the walk succeeds");
        let at = |g: Id<GNode>| data.fixed.iter().position(|&x| x == g);
        let (s, a, b) = (at(star), at(p11), at(p12));
        assert!(
            s.is_some() && a == s.map(|k| k + 1) && b == s.map(|k| k + 2),
            "{:?}",
            data.fixed
        );
        assert!(data.v.contains(&LocalV::V(VNode::D(d1))));
    }

    /// `count_v` counts a new node one time, and `currently_regenerating` is false with no dependence bond.
    #[test]
    fn count_v_adds_the_rows_of_a_new_node_only() {
        let m = point_model();
        let [d3, ..] = m.d;
        let mut data = LocalData::default();
        assert!(m.s.count_v(&mut data, LocalV::V(VNode::D(d3))));
        assert!(!m.s.count_v(&mut data, LocalV::V(VNode::D(d3))));
        assert_eq!(data.rows, 1);
        assert!(!m.s.currently_regenerating(m.point));
    }

    /// The local subdiagram of the point gives the counts (0, 0, 0, 1) and the code 23, as the point 9 of
    /// `x2_comsol_params`. With V = 0, a point gives 0.
    #[test]
    fn the_point_with_a_variable_bond_gives_the_code_23() {
        let m = point_model();
        assert_eq!(m.s.locally_numerical_resolvable(m.point, 1), 23);
        assert_eq!(m.s.locally_numerical_resolvable(m.point, 0), 0);
        let mut sub = super::super::new_local_subdiagram(m.point);
        let counts = m.s.locate_subdiagram(&mut sub).expect("a member");
        let measured = super::super::LocateCounts {
            angular: 0,
            other: 0,
            internal: 0,
            plain: 1,
        };
        assert_eq!(counts, measured);
        assert_eq!((sub.g.len(), sub.v.len(), sub.fixed.len()), (2, 3, 3));
        assert_eq!(sub.g[0].node, m.variable);
    }

    /// The variable member gets a record with one column, the angle scale 1.0, and no reference point
    /// (`init_numeric_g`, 0xab7f00), and `remove_equivalence_with` of a variable record changes nothing (0xabfc60).
    #[test]
    fn the_variable_record_has_one_column_and_no_equivalence() {
        let mut m = point_model();
        let mut sub = super::super::new_local_subdiagram(m.point);
        m.s.collect_local_members(&mut sub);
        m.s.estimate_size(&mut sub);
        m.s.init_numerics(&mut sub);
        let r = &sub.g[0];
        assert_eq!(r.node, m.variable);
        assert_eq!((r.index, r.columns.clone(), r.fixed.clone()), (1, vec![1], vec![0]));
        assert_eq!((r.angle_scale, r.reference.x, r.reference.y), (1.0, 0.0, 0.0));
        let before = sub.clone();
        let record = crate::numeric::children::Record::Member(0);
        assert_eq!(m.s.remove_equivalence_with(&mut sub, record, 1, false), (false, 0.0));
        assert_eq!(sub, before);
    }

    /// A linear equation of the variable is an e record of the walk of the variable, and it subtracts 1 from a2. Thus
    /// the code is 0, as for the points of `x2_comsol_fillet` (step 1135).
    #[test]
    fn a_linear_equation_of_the_variable_gives_the_code_0() {
        let mut m = point_model();
        m.s.app.equations.insert(10, (0, 0.2));
        m.s.app.coefficients.insert(11, 1.0);
        let e = m.s.add_equation(AppPtr::from_addr(10)).expect("a linear equation");
        assert_eq!(m.s.add_term(AppPtr::from_addr(11), e, m.variable), 1);
        let data = m.s.collect_local_data(m.point).expect("the walk succeeds");
        assert!(data.v.contains(&LocalV::E(e)));
        assert_eq!(data.rows, 4);
        let mut sub = super::super::new_local_subdiagram(m.point);
        let counts = m.s.locate_subdiagram(&mut sub).expect("a member");
        assert_eq!((counts.other, sub.equations.clone()), (-1, vec![e]));
        assert_eq!(m.s.locally_numerical_resolvable(m.point, 1), 0);
    }
}
