//! `DCM2_last_chance_subdiag::add_dependants` (0x6701f0) and the walk of its visitor `DCM2_last_chance_data`
//! (vtable 0xde7130) with `DCM2_g_node_util::all_connected` (0x60cc00).
//!
//! The visitor pushes the nodes that depend on the members onto the four stacks of `collect` ([`LcStacks`]). It
//! reads two flags of `collect` ([`LcFlags`]): the flag A (`v137`) marks each node of the stacks, and the flag B
//! (`v140`) marks each g node that `g_hit` accepted. Each walk also has its own flag (+8 of the visitor), which a
//! new `DCM2_flag` gives for each member.
//!
//! The slots of the visitor (read with `gdb` from the live vtable): `g_hit` (slot 3, 0x674540), `d_hit` (slot 4,
//! 0x675e20), `r_hit` (slot 5, 0x66d8a0), `parent_hit` (slot 10, 0x66eae0), `child_hit` (slot 11, 0x66e920),
//! `renormalised_bond_hit` (slot 12, 0x66e650), slot 13 (0x269b00, gives 0), `computing_object_hit` (slot 14,
//! 0x66d500), `hes_hit` (slot 16, 0x66e4a0), `leaving_equal_size` (slot 17, 0x674370), `offset_g_hit` (slot 18,
//! 0x66e350), `abort` (slot 21, the base 0x269aa0 gives 0), and `flag_equal_size` (slot 22, 0x67d2b0, gives 0).
//! `extraordinary_propagation` (slot 2) is the base, thus a node that `g_hit` rejects stops the walk at once.
//!
//! The walk does not use `large_all_connected` (0x60cde0), which starts when the stack budget at +2672 of the system
//! becomes negative. The graphs of the scenarios are too small for that (as in `numeric/subdiagram.rs`).
//!
//! The functions of the walk are generic over the slots of the visitor ([`LcVisitor`]). The query walk of
//! `DCM2_lc_sub_dependants::build` (the submodule `build`) uses the same functions with the visitor
//! `DCM2_lc_query_dep_data`.
//!
//! Measured with `gdb` in `x2_comsol_polygon` (step 633, the last chance calls at the aborts 473 and 577): the
//! hits `g_hit`, `d_hit`, `child_hit`, `parent_hit`, `renormalised_bond_hit`, slot 13, `computing_object_hit`,
//! `hes_hit`, `leaving_equal_size`, and `flag_equal_size` occur. `r_hit`, `offset_g_hit`, `set_hit`, `e_hit`, and the
//! cf hits do not occur. The CAD sessions with a circle radius give `r_hit` (refer to [`System::lc_r_hit`]).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;

use super::{LastChance, not_ported};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::numeric::subdiagram::VRecord;
use crate::system::directed::DirectedClass;
use crate::system::e_node::ENode;
use crate::system::edit::status_slot;
use crate::system::equal_distance::EqualLink;
use crate::system::nodes::{Bond, DNode, GNode, RNode, RadiusBond, VNode};
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

/// The node status `UNDER_DEFINED` (13): `d_hit` and the other hits follow a bond to such a node
const UNDER_DEFINED: i32 = 13;
/// The node status 12: the hits follow a bond to such a node as to an under-defined node
const STATUS_12: i32 = 12;
/// The geometry type 15 (a star)
const STAR: i32 = 15;
/// The constraint type 25 (`CURVE_LENGTH`): `all_con_hn` reads the solve object of such a d node on one node
const CURVE_LENGTH: i32 = 25;
/// Bit 14 (the bit 0x40 of the byte +489) of the g node flag word +488: `d_hit` does not follow a bond of such a node
pub(super) const NO_LC_BOND: u32 = 0x4000;
/// Bit 21 (the bit 0x20 of the byte +490) of the g node flag word +488: `g_hit` reads it in the drag mode 2
const DRAG_BIT_21: u32 = 0x20_0000;
/// Bit 0 of the d node flag word +296: `direction_irrelevant` reads it with two equal sizes
const D_BIT_0: u32 = 1;
/// Bit 17 of the d node flag word +296: `double_passive_allowed` gives `true` for such a d node
const D_BIT_17: u32 = 0x2_0000;
/// The computing object types that `computing_object_hit` (0x66d500) accepts: the set bits of 0x6CE1 (0, 5, 6, 7, 10,
/// 11, 13, and 14)
const LC_COMPUTING_OBJECT_TYPES: u64 = 0x6CE1;

/// The four stacks of `collect` (0x67b480) after `add_supports`. Each one starts as the copy of a stack of the
/// subdiagram: the members (+3688, `v131`), the d nodes (+5800, `v134`), the renormalised d nodes (+6856, `v133`), and
/// the fixed supports (+4744, `v132`). The copy loop reads each stack from its top and pushes each item, thus each
/// copy has the reverse order. The last item of each `Vec` is the top.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct LcStacks {
    /// The g nodes to solve (`v131`)
    pub g: Vec<Id<GNode>>,
    /// The v nodes (`v134`): the d nodes that are not renormalised, the r nodes, and the e nodes
    pub v: Vec<VRecord>,
    /// The renormalised d nodes (`v133`)
    pub d: Vec<Id<DNode>>,
    /// The fixed supports (`v132`)
    pub fixed: Vec<Id<GNode>>,
}

impl LcStacks {
    /// The copies of the stacks of `lc` (decompiled lines 285 thru 489 of `collect`). O(n) in the items.
    #[must_use]
    pub fn copy_of(lc: &LastChance) -> Self {
        Self {
            g: lc.members.iter().rev().copied().collect(),
            v: lc.dimensions.iter().rev().copied().collect(),
            d: lc.renormalised.iter().rev().copied().collect(),
            fixed: lc.fixed.iter().rev().copied().collect(),
        }
    }

    /// `DCM2_lc_sub_dependants::build_empty(g, v, d, fixed, g', v', d', fixed')` (0x673120): the new stacks for
    /// `process` with no filter. Each item of the g stack and then of the fixed stack, from the top, goes onto the
    /// related new stack, then each item of the v stack and of the d stack, from the top. Thus each new stack is the
    /// reversed copy of its input stack. The stack of the sub-dependants does not change. O(n) in the items.
    #[must_use]
    pub fn build_empty(&self) -> Self {
        Self {
            g: self.g.iter().rev().copied().collect(),
            v: self.v.iter().rev().copied().collect(),
            d: self.d.iter().rev().copied().collect(),
            fixed: self.fixed.iter().rev().copied().collect(),
        }
    }
}

/// The flags A (`v137`) and B (`v140`) of `collect` (0x67b480). Each one is a `DCM2_flag` of the flag controller of
/// the global data (+140), and the port keeps the flagged nodes in sets.
#[derive(Debug, Default, Clone)]
pub struct LcFlags {
    /// The g nodes with the flag A: the nodes of the stacks
    pub a_g: BTreeSet<Id<GNode>>,
    /// The d nodes with the flag A: the d nodes of the stacks
    pub a_d: BTreeSet<Id<DNode>>,
    /// The g nodes with the flag B: the nodes that `g_hit` accepted
    pub b_g: BTreeSet<Id<GNode>>,
    /// The r nodes with the flag A: the r nodes of the v stack
    pub a_r: BTreeSet<Id<RNode>>,
    /// The e nodes with the flag A: the e nodes of the v stack
    pub a_e: BTreeSet<Id<ENode>>,
}

impl LcFlags {
    /// The flag A on each item of the four stacks (`set_flag` in each copy loop of `collect`). O(n log n).
    #[must_use]
    pub fn of(stacks: &LcStacks) -> Self {
        let mut flags = Self::default();
        flags.a_g.extend(stacks.g.iter().chain(&stacks.fixed));
        for &v in &stacks.v {
            match v {
                VRecord::V(VNode::D(d)) => flags.a_d.insert(d),
                VRecord::V(VNode::R(r)) => flags.a_r.insert(r),
                VRecord::E(e) => flags.a_e.insert(e),
            };
        }
        flags.a_d.extend(&stacks.d);
        flags
    }

    /// `true` if `v` has the flag A. O(log n).
    #[must_use]
    pub fn a_v(&self, v: VRecord) -> bool {
        match v {
            VRecord::V(VNode::D(d)) => self.a_d.contains(&d),
            VRecord::V(VNode::R(r)) => self.a_r.contains(&r),
            VRecord::E(e) => self.a_e.contains(&e),
        }
    }
}

/// The slots of a visitor (`DCM2_all_connected_data`) that the walk of the last chance reads. Each method gives the
/// result of its slot. The walk calls the slots in the sequence of the original, thus a hit with a side effect
/// (a push, or a byte of the visitor) occurs at the same point.
pub(super) trait LcVisitor {
    /// The g nodes with the flag of the walk (+8 of the visitor)
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>>;
    /// The e nodes with the flag of the walk (+8 of the visitor), which `DCM2_e_node::all_connected` (0x458b10) sets
    fn walked_e(&mut self) -> &mut BTreeSet<Id<ENode>>;
    /// Slot 6 (`e_hit`) of the e node `e`: `true` if `DCM2_e_node::all_connected` goes on to the terms of `e`
    fn e_hit<F: Application>(&mut self, s: &System<F>, e: Id<ENode>) -> bool;
    /// Slot 21 (`abort`): each class walk (`all_connected` of a node, a resolved set, and an equal size) stops at its
    /// start when it gives `true`
    fn abort(&self) -> bool;
    /// Slot 3 (`g_hit`): `true` if the walk continues through the node
    fn g_hit<F: Application>(&mut self, s: &System<F>, g: Id<GNode>) -> bool;
    /// Slot 4 (`d_hit`) of the bond `h`: `true` if the walk goes to the node of the other bond
    fn d_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> bool;
    /// Slot 5 (`r_hit`) of the r node of the radius bond `h`: `true` if `all_con_hr` goes on to the variable and the
    /// equal size of the r node
    fn r_hit<F: Application>(&mut self, s: &System<F>, h: Id<RadiusBond>) -> bool;
    /// Slot 11 (`child_hit`) of the split child `c`
    fn child_hit<F: Application>(&mut self, s: &System<F>, c: Id<GNode>) -> bool;
    /// Slot 10 (`parent_hit`) of the split parent `parent` of the walked node
    fn parent_hit<F: Application>(&mut self, s: &System<F>, parent: Id<GNode>) -> bool;
    /// Slot 14 (`computing_object_hit`) of the walked node `g`
    fn computing_object_hit<F: Application>(&mut self, s: &System<F>, g: Id<GNode>) -> bool;
    /// Slot 9 (`set_hit`) of the set `set` of the walked node (`my_set`): `true` if the walk goes on to the set
    fn set_hit<F: Application>(&mut self, s: &System<F>, set: Id<GNode>) -> bool;
    /// Slot 12 (`renormalised_bond_hit`) of the bond `h` of a renormalised d node: the next node, or `None`
    fn renormalised_bond_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> Option<Id<GNode>>;
    /// Slot 15 (`renormalised_radius_hit`) of the renormalise r node `r`: `true` if the walk goes to the circle of
    /// the next r node of the radius freedom
    fn renormalised_radius_hit<F: Application>(&mut self, s: &System<F>, r: Id<RNode>) -> bool;
    /// Slot 16 (`hes_hit`) of the hes node of the d node `d` in the equal size `size`
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool;
    /// Slot 17 (`leaving_equal_size`) of the hes node of the d node `d`
    fn leaving_equal_size<F: Application>(&mut self, s: &System<F>, d: Id<DNode>) -> bool;
    /// Slot 7 (`variable_v_hit`) of the cf node (+128) of the v node `owner` (a d node in `all_con_hn`, an r node in
    /// `all_con_hr`), whose variable g node is `v`: `true` if the walk goes on to the variable
    fn variable_v_hit<F: Application>(&mut self, s: &System<F>, owner: VNode, v: Id<GNode>) -> bool;
    /// Slot 8 (`v_hit`) of the cf node `cf` of the cf list (+344) of the g node `v`: `true` if `all_connected` goes
    /// on to the owner of the cf node (+56)
    fn v_hit<F: Application>(&mut self, s: &System<F>, v: Id<GNode>, cf: LcCf) -> bool;
}

/// A cf node of the cf list (+344) of a variable g node: the owner (+56) and the passive dword (+52).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcCf {
    /// The owner of the cf node (+56): an e node (a term) or the d node of a dimension variable
    pub owner: Cf,
    /// The dword +52 is 1: the cf node is passive
    pub passive: bool,
    /// The index of the term in the e node, for the cf node (`DCM2_gcf_node`) of a g node term. A geometry has one cf
    /// node for each component that a term of an equation reads. `None` for a cf node of a variable, which has one
    /// term in each e node.
    pub term: Option<usize>,
}

/// The state of one walk: the `DCM2_last_chance_data` object of `add_dependants` (0x6701f0, decompiled lines 99 thru
/// 139). Each field gives its offset in the object.
struct LcWalk<'a> {
    /// The stacks (+32 thru +56)
    stacks: &'a mut LcStacks,
    /// The flags A (+64) and B (+88)
    flags: &'a mut LcFlags,
    /// The g nodes with the flag of the walk (+8)
    walked: BTreeSet<Id<GNode>>,
    /// The byte +144: a hit found a node that the last chance cannot solve
    fail: bool,
    /// The byte +145: a hit went to a node of a split. `add_dependants` then sets +21768 and +21769.
    split: bool,
    /// The byte +146: `child_hit` or `parent_hit` occurred. `add_dependants` then sets +21768.
    family: bool,
    /// The byte +147: the byte +21769 of the subdiagram at the start of the walk
    towards: bool,
    /// The byte +148: the collect argument +8 (the first pass of the loop of `execute`)
    first: bool,
    /// The byte +149: an artificially fixed support went onto the fixed stack
    artificial: bool,
    /// The byte +150: the byte +21770 of the subdiagram at the start of the walk (`execute` sets it to free an
    /// inequality variable of the fixed records)
    free_inequalities: bool,
    /// The root of the subdiagram (+160)
    root: Id<GNode>,
    /// The drag minimum-distance mode (the dword at the pointer +152, the subdiagram +26056): a minimum d node of
    /// `d_hit` writes 1 into a 0
    drag_mode: &'a mut i32,
    /// The g nodes with the auto-reset flag `fl_dragged` of `execute` (the pointer +136): the drag marks of `g_hit`
    dragged: &'a mut Vec<Id<GNode>>,
    /// The partition of the last chance: its state (+2800) gives the drag marks of `g_hit`
    partition: Id<Partition>,
    /// The e nodes with the flag of the walk (+8)
    walked_e: BTreeSet<Id<ENode>>,
    /// The d nodes with the flag C of the subdiagram (a copy of the `DCM2_flag` with the value +20688), which `d_hit`
    /// gives to `direction_irrelevant`
    sympatt: &'a BTreeSet<Id<DNode>>,
}

/// The slots of `DCM2_last_chance_data` (vtable 0xde7130). `abort` is the base (0x269aa0), which gives 0.
impl LcVisitor for LcWalk<'_> {
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>> {
        &mut self.walked
    }
    fn walked_e(&mut self) -> &mut BTreeSet<Id<ENode>> {
        &mut self.walked_e
    }
    fn e_hit<F: Application>(&mut self, s: &System<F>, e: Id<ENode>) -> bool {
        s.lc_e_hit(self, e)
    }
    fn abort(&self) -> bool {
        false
    }
    fn g_hit<F: Application>(&mut self, s: &System<F>, g: Id<GNode>) -> bool {
        s.lc_g_hit(self, g)
    }
    fn set_hit<F: Application>(&mut self, s: &System<F>, set: Id<GNode>) -> bool {
        s.lc_set_hit(self, set)
    }
    fn d_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> bool {
        s.lc_d_hit(self, h)
    }
    fn r_hit<F: Application>(&mut self, s: &System<F>, h: Id<RadiusBond>) -> bool {
        s.lc_r_hit(self, h)
    }
    fn child_hit<F: Application>(&mut self, s: &System<F>, c: Id<GNode>) -> bool {
        s.lc_family_hit(self, c)
    }
    fn parent_hit<F: Application>(&mut self, s: &System<F>, parent: Id<GNode>) -> bool {
        s.lc_family_hit(self, parent)
    }
    fn computing_object_hit<F: Application>(&mut self, s: &System<F>, g: Id<GNode>) -> bool {
        s.lc_computing_object_hit(self, g)
    }
    fn renormalised_bond_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> Option<Id<GNode>> {
        s.lc_renormalised_bond_hit(self, h)
    }
    fn renormalised_radius_hit<F: Application>(&mut self, s: &System<F>, r: Id<RNode>) -> bool {
        s.lc_renormalised_radius_hit(self, r)
    }
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool {
        s.lc_hes_hit(self, size, d)
    }
    fn leaving_equal_size<F: Application>(&mut self, s: &System<F>, d: Id<DNode>) -> bool {
        s.lc_leaving_equal_size(self, d)
    }
    fn variable_v_hit<F: Application>(&mut self, s: &System<F>, owner: VNode, v: Id<GNode>) -> bool {
        let _ = owner;
        s.lc_variable_v_hit(self, v)
    }
    fn v_hit<F: Application>(&mut self, s: &System<F>, v: Id<GNode>, cf: LcCf) -> bool {
        let _ = v;
        s.lc_v_hit(self, cf)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::add_dependants(g, v, d, fixed, A, B, fl_dragged, first, af, drag_mode)` (0x6701f0).
    /// In the original, the result is `false` if a walk found a node that the last chance cannot solve. O(n·b) in the
    /// nodes and the bonds that the walks get to.
    ///
    /// The loop goes from the top of the g stack to its bottom, through the items that were on the stack at the
    /// start: the walk pushes each new node at the top, and the loop index increases by the number of new nodes. A
    /// member with an equal size (slot 267, `equal_size`) gets no walk. Each other member gets a walk with a new
    /// visitor. After a walk with no failure, the byte +145 sets +21768 and +21769, the byte +146 sets +21768, and
    /// the byte +149 sets the byte `af` of the collect argument.
    ///
    /// A walk that sets the byte +144 makes the original give `false` at once (the walk data are deleted with no flag),
    /// and then `collect` gives `false` and `execute` gives the code 3. The port stops there by name. Measured with
    /// `gdb` in the `ineq` session 226 (a breakpoint after each of the two calls in `collect`, 0x67b9ad and 0x67c501):
    /// the 130 calls of the original give `true`. The walk of the port set the byte +144 at an equally local pair,
    /// which `g_hit` accepts at once in the original (refer to `lc_g_hit`).
    ///
    /// # Panics
    ///
    /// For a walk that sets the byte +144 (task N.6, part b), and where the hits of the walk panic.
    pub(crate) fn lc_add_dependants(
        &self,
        p: Id<Partition>,
        lc: &mut LastChance,
        stacks: &mut LcStacks,
        flags: &mut LcFlags,
    ) -> bool {
        for position in (0..stacks.g.len()).rev() {
            let g = stacks.g[position];
            if self.lc_equal_size_slot(g).is_some() {
                continue;
            }
            let mut walk = LcWalk {
                stacks: &mut *stacks,
                flags: &mut *flags,
                walked: BTreeSet::new(),
                fail: false,
                split: false,
                family: false,
                towards: lc.flag_21769,
                first: lc.first,
                artificial: false,
                free_inequalities: lc.flag_21770,
                root: lc.root,
                drag_mode: &mut lc.drag_mode,
                dragged: &mut lc.dragged,
                partition: p,
                walked_e: BTreeSet::new(),
                sympatt: &lc.sympatt,
            };
            self.lc_next(&mut walk, g, None);
            if walk.fail {
                not_ported(
                    "add_dependants after a walk that sets the byte +144 (the code 3 of execute)",
                    0x67_01f0,
                    "N.6 (part b)",
                );
            }
            if walk.split {
                lc.flag_21768 = true;
                lc.flag_21769 = true;
            }
            if walk.family {
                lc.flag_21768 = true;
            }
            if walk.artificial {
                lc.artificial_support = true;
            }
        }
        true
    }

    /// Slot 267 (`equal_size`) of a g node: the node itself for an equal size (`DCM2_equal_size::equal_size`,
    /// 0x47f780), and null for a plain node and a resolved set (the base 0x277500, measured with `gdb` in the
    /// vtables). O(1).
    pub(super) fn lc_equal_size_slot(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.g_nodes[g].equal_size.is_some().then_some(g)
    }

    /// `DCM2_depth_first_recursive_search::next(g, arriving)` (0x26b490): slot 36 (`all_connected`) of `g`. A
    /// resolved set has `DCM2_resolved_set::all_connected` (0x2695d0), an equal size has
    /// `DCM2_equal_size::all_connected` (0x269950), and each other node has `DCM2_g_node_data::all_connected`
    /// (0x5df9b0). O(n + b) for the walk below the node.
    ///
    /// The split children (`DCM2_angular_g_node`, `DCM2_position_g_node`, and `DCM2_radius_g_node`), a variable g
    /// node (`DCM2_variable_g_node`, vtable 0xde12b8), the stars, the pattern nodes, the part children, the numeric
    /// nodes, the symmetric pairs, the ladder resolved sets, the split markers, and the chains
    /// (`DCM2_chain_g_node`, vtable 0xda3ed8) have the base slot 36 (0x2834a0, read from the vtables of the file).
    /// Thus the walk goes through them as through a plain node. The slots of a chain that `g_hit` reads are the
    /// base slots 120 thru 122, 168, 222, and 252, and slot 58 (`computing_object_type`, 0x2d9f20) gives 10.
    pub(super) fn lc_next<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        if self.g_nodes[g].set.is_some() {
            self.lc_set_walk(w, g);
        } else if self.is_app_set(g) {
            self.lc_app_set_walk(w, g);
        } else if self.g_nodes[g].equal_size.is_some() {
            self.lc_equal_size_walk(w, g, None);
        } else {
            self.lc_node_walk(w, g, arriving);
        }
    }

    /// `DCM2_g_node_data::all_connected(search, arriving)` (0x5df9b0) with `DCM2_last_chance_data`. O(b) in the bonds
    /// of the node, plus the walk below each neighbour.
    ///
    /// Slot 21 of the visitor (`abort`) that gives `true`, or a node with the flag of the walk, stops. Else the node
    /// gets the flag, and `g_hit` decides. With `true`:
    ///
    /// 1. `all_con_hn` ([`Self::lc_hn`]).
    /// 2. Each split child (`child(i)` from the index 0) that `child_hit` accepts.
    /// 3. The parent (slot 48) if `parent_hit` accepts.
    /// 4. The position-only partner (slot 59): slot 13 of the two visitors of the last chance is 0x269b00, which
    ///    gives 0, thus the walk does not go there.
    /// 5. The computing object (+304) if `computing_object_hit` accepts.
    /// 6. The set of a member (`my_set(false)`) if `set_hit` (slot 9) accepts. Measured with `gdb` in the wide model
    ///    15823 (the last chance subdiagram at the call 277 of `d_node_row`): the walk goes from the point 13 to its set
    ///    of the type 10, and from there to the other members of the set.
    /// 7. `all_con_hr` ([`Self::lc_hr`]): the radius bonds.
    /// 8. Each bond of the list +168, from the head, whose d node is renormalised (slot 82): the node that
    ///    `renormalised_bond_hit` gives.
    /// 9. The renormalise r nodes (slot 159) of the radius bonds of the list +176 ([`Self::lc_renormalised_radii`]).
    /// 10. The cf list (+344, [`Self::lc_cf_walk`]).
    ///
    /// The list +192 gives the offset nodes between the steps 9 and 10. The port has no such nodes.
    fn lc_node_walk<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        if w.abort() || !w.walked().insert(g) {
            return;
        }
        if !w.g_hit(self, g) {
            return;
        }
        self.lc_hn(w, g, arriving);
        let children = self.split_nodes.children.get(&g).cloned().unwrap_or_default();
        for c in children {
            if w.child_hit(self, c) {
                self.lc_next(w, c, None);
            }
        }
        if let Some(parent) = self.split_parent(g)
            && w.parent_hit(self, parent)
        {
            self.lc_next(w, parent, None);
        }
        if let Some(object) = self.g_nodes[g].computing_object
            && w.computing_object_hit(self, g)
        {
            self.lc_next(w, object, None);
        }
        if let Some(set) = self.my_set(g)
            && w.set_hit(self, set)
        {
            self.lc_next(w, set, None);
        }
        self.lc_hr(w, g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_directed(self.bonds[h].d_node)
                && let Some(next) = w.renormalised_bond_hit(self, h)
            {
                self.lc_next(w, next, None);
            }
        }
        self.lc_renormalised_radii(w, g);
        self.lc_cf_walk(w, g);
    }

    /// The loop of the radius bonds (+176) of `g` in `DCM2_g_node_data::all_connected` (0x5df9b0, decompiled lines
    /// 139 thru 169). O(r) in the radius bonds, plus the walk below each circle.
    ///
    /// The loop reads the first n bonds from the head, with n the counter +16 of the list (the active bonds, which
    /// `activate` keeps at the head). For each one, slot 159 of its r node gives the renormalise r node, or null for
    /// each other r node class. With a renormalise r node, slot 15 of the visitor (`renormalised_radius_hit`) decides.
    /// With `true`, the walk goes to the circle of the r node of the next hren node (`*(hren +16)`, the next node of
    /// the circular hren list of the radius freedom), with no arriving bond.
    fn lc_renormalised_radii<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let bonds = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
        let active = bonds.iter().filter(|&&h| !self.radius_bonds[h].passive).count();
        for &h in bonds.iter().take(active) {
            let r = self.radius_bonds[h].r_node;
            if !self.r_renormalised(r) || !w.renormalised_radius_hit(self, r) {
                continue;
            }
            let next = self.radius_bond_owner(self.lc_next_hren(r));
            self.lc_next(w, next, None);
        }
    }

    /// The r node of the next hren node (`*(hren +16)`) after the hren node (+256) of the renormalise r node `r` in
    /// the circular hren list of its radius freedom. O(r) in the list.
    ///
    /// # Panics
    ///
    /// If `r` has no radius freedom or no hren node.
    pub(super) fn lc_next_hren(&self, r: Id<RNode>) -> Id<RNode> {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        let hren = &self.radius_freedom_data(freedom).hren;
        let index = hren
            .iter()
            .position(|x| x.r == r)
            .expect("a renormalise r node has its hren node (+256)");
        hren[(index + 1) % hren.len()].r
    }

    /// `DCM2_last_chance_data::renormalised_radius_hit(rr)` (0x66e420): the circle of the next r node of the radius
    /// freedom ([`Self::lc_next_hren`]) must be under-defined (13), have the status 12, be unmovable (slot 94 with
    /// 0), or be `lc_fixed`. Then the byte +145 becomes 1 and the result is `true`. Else `false`. O(r) in the hren
    /// list.
    ///
    /// Measured with `gdb` in the CAD session 11232 (the third `execute`): two calls give 1, the byte +21769 becomes
    /// 1 after the first `add_dependants`, and `add_fixed_supports` does not occur.
    fn lc_renormalised_radius_hit(&self, w: &mut LcWalk<'_>, r: Id<RNode>) -> bool {
        let circle = self.radius_bond_owner(self.lc_next_hren(r));
        if !self.lc_support_like(circle) {
            return false;
        }
        w.split = true;
        true
    }

    /// The cf list (+344) of `g` in `DCM2_g_node_data::all_connected` (0x5df9b0): for each cf node from the head, also
    /// the passive ones, `v_hit` (slot 8) of the visitor, and with `true` `next(v_node)` (0x26d8b0) of the owner of
    /// the cf node (+56). O(t) in the cf nodes, plus the walk below each owner.
    ///
    /// `next(v_node)` calls slot 36 of the owner with no arriving cf node. A d node (`DCM2_d_node::all_connected`,
    /// 0x3fe1c0) gives `next` of the node of its first bond, and then of the node of its second bond, each with no
    /// arriving bond. An r node (`DCM2_r_node::all_connected`, 0x93ddc0) gives `next` of the node of its radius bond
    /// (+120), with no arriving bond. An e node gives [`Self::lc_e_walk`]. The push of `next` onto the stack +1048 of
    /// the search has no reader in the port.
    fn lc_cf_walk<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>) {
        for cf in self.lc_cf_list(g) {
            if !w.v_hit(self, g, cf) {
                continue;
            }
            match cf.owner {
                Cf::Dimension(d) => {
                    let [b0, b1] = self.d_nodes[d].bonds;
                    self.lc_next(w, self.bonds[b0].g_node, None);
                    self.lc_next(w, self.bonds[b1].g_node, None);
                }
                Cf::Equation(e) => self.lc_e_walk(w, e),
                Cf::Radius(r) => self.lc_next(w, self.radius_bond_owner(r), None),
            }
        }
    }

    /// `DCM2_e_node::all_connected(search, null)` (0x458b10) with a visitor of the last chance. O(t) in the terms of
    /// `e`, plus the walk below each term.
    ///
    /// An e node with the flag of the walk gives nothing. Else it gets the flag, and `e_hit` (slot 6) decides. With
    /// `true`, each term of the stack (+240) from the top gives `next` with no arriving bond: slot 309
    /// (`variable_g`) of the g node of the term gives the variable itself, and null for a geometry term, which then
    /// gives the geometry.
    fn lc_e_walk<V: LcVisitor>(&self, w: &mut V, e: Id<ENode>) {
        if !w.walked_e().insert(e) || !w.e_hit(self, e) {
            return;
        }
        for t in &self.e_nodes[e].terms {
            self.lc_next(w, t.variable, None);
        }
    }

    /// `DCM2_last_chance_data::e_hit(e)` (0x66e730). O(t) in the terms of `e`.
    ///
    /// 1. A passive term (+52 is 1, from the top of the stack +240) whose g node is not under-defined (13), has not
    ///    the status 12, is not unmovable (slot 94), and is not `lc_fixed` gives `false`.
    /// 2. An e node with no flag A gets it and goes onto the v stack (+48, [`LcStacks::v`]). The result is `true`.
    ///
    /// Slot 18 (`set_flag`) of an e node is the base `DCM2_node::set_flag`, thus the flag A has no notify.
    ///
    /// Measured with `gdb` in the CAD session 1357 (three `execute` calls): `e_hit` occurs two times for the e node
    /// 16 in each collect, and the records of the `compute` (0x678490) entry are the g records 10 6 20 19 7 17 16 8 5,
    /// the v records d7 r8 d6 e16 d15 d24 d35 d45 d10 d31 d17, and the fixed records 2 3 1. The port gives the same
    /// records. In the CAD session 13744, the walks of `set_increm` (`DCM2_lc_get_dep_data`) go through e nodes, and
    /// the records of the two `compute` entries also agree.
    fn lc_e_hit(&self, w: &mut LcWalk<'_>, e: Id<ENode>) -> bool {
        let rejects = |g: Id<GNode>| {
            let status = self.s_status(g);
            status != UNDER_DEFINED && status != STATUS_12 && !self.unmovable(g) && !self.lc_fixed(g)
        };
        if self.e_nodes[e].terms.iter().any(|t| t.passive && rejects(t.variable)) {
            return false;
        }
        if w.flags.a_e.insert(e) {
            w.stacks.v.push(VRecord::E(e));
        }
        true
    }

    /// The cf list (+344) of the g node `v`, from the head. O(t) in the terms, and O(e·t) for a geometry.
    ///
    /// The constructor of a cf node and `DCM2_ap_node::activate` (0x61dab0) put the cf node at the head of the list of
    /// a public variable, and `DCM2_ap_node::passify` (0x61da80) moves it to the tail ([`Self::public_cf_list`]).
    /// Measured with `gdb` in
    /// the generated CAD model of seed 588: `initialise_equations` activates the cf node of the d node after the cf
    /// node of the e node, thus the d node goes onto the v stack first. The variable of a chain has the cf node of its d
    /// node, which is active. A geometry has one cf node (`DCM2_gcf_node`) for each g node term of an equation: the
    /// port gives one item for each term, the e node with the newest creation number first (as the walk of the
    /// decomposition, `search_cf_list`). The variable of an r node (`DCM_add_vr`, and the internal radius variable of
    /// an arc length) has the cf node of its r node in the same list ([`Self::public_cf_list`]).
    pub(super) fn lc_cf_list(&self, v: Id<GNode>) -> Vec<LcCf> {
        let node = &self.g_nodes[v];
        if !self.is_variable_g(v) {
            let mut terms: Vec<(i32, LcCf)> = self
                .e_nodes
                .iter()
                .flat_map(|(e, node)| {
                    node.terms
                        .iter()
                        .enumerate()
                        .filter(|(_, t)| t.variable == v)
                        .map(move |(i, t)| {
                            (
                                node.creation_number,
                                LcCf {
                                    owner: Cf::Equation(e),
                                    passive: t.passive,
                                    term: Some(i),
                                },
                            )
                        })
                })
                .collect();
            terms.sort_by_key(|&(number, _)| std::cmp::Reverse(number));
            return terms.into_iter().map(|(_, cf)| cf).collect();
        }
        if node.public_variable.is_none() {
            return node
                .variable
                .as_ref()
                .map(|chain| LcCf {
                    owner: Cf::Dimension(chain.d_node),
                    passive: false,
                    term: None,
                })
                .into_iter()
                .collect();
        }
        self.public_cf_list(v)
            .into_iter()
            .map(|(owner, passive)| LcCf {
                owner,
                passive,
                term: None,
            })
            .collect()
    }

    /// `DCM2_last_chance_data::variable_v_hit(cf)` (0x66e9f0) of the cf node (+528) of the variable g node `v` (slot
    /// 309 of the g node of the cf node). The owner of the cf node is a d node or an r node. O(1).
    ///
    /// 1. A variable with bit 14 of +488 gives `false`.
    /// 2. A passive cf node (+52 is 1) without the byte +147 gives `false`: slot 78 (`var_para_d_node`) of the owner
    ///    is the base 0x270ba0 for each d node class of the port, and for the four r node classes (read with `gdb` in
    ///    the vtables of `DCM2_r_node`, `DCM2_lock_r_node`, `DCM2_directed_r_node`, and `DCM2_renormalise_r_node`).
    ///    An inequality variable (`inequality_variable`, 0xb7e380) with the byte +150 goes on.
    /// 3. A variable that is under-defined (13), has the status 12, is unmovable, or is `lc_fixed` gives `true`.
    fn lc_variable_v_hit(&self, w: &LcWalk<'_>, v: Id<GNode>) -> bool {
        if self.g_nodes[v].flags & NO_LC_BOND != 0 {
            return false;
        }
        assert!(
            !self.is_var_para_variable(v),
            "variable_v_hit (0x66ec40) of the variable of a DCM2_var_para_d_node comes with task B.2 (part p, the p \
             nodes on curves)"
        );
        let free = self.inequality_variable(v) && w.free_inequalities;
        if self.dimension_cf_passive(v) && !w.towards && !free {
            return false;
        }
        self.lc_support_like(v)
    }

    /// `DCM2_last_chance_data::v_hit(cf)` (0x66ec40). O(1).
    ///
    /// An active cf node (+52 is 0) without the byte +147 gives `false`. For a d node (slot 65, `actual_d_node`, gives
    /// the d node, and null for an e node), the nodes of its two bonds must be under-defined (13), have the status
    /// 12, be unmovable, or be `lc_fixed`. Slot 67 (`actual_r_node`) gives null for a d node and an e node
    /// (0xb85430), and the node itself for an r node (0x93de10, and slot 65 gives null for it: read with `gdb` in the
    /// vtables of the four r node classes). The node of the radius bond (+120) of the r node must also be
    /// under-defined, have the status 12, be unmovable, or be `lc_fixed`. Then the result is `true`.
    fn lc_v_hit(&self, w: &LcWalk<'_>, cf: LcCf) -> bool {
        if !cf.passive && !w.towards {
            return false;
        }
        match cf.owner {
            Cf::Dimension(d) => {
                let [b0, b1] = self.d_nodes[d].bonds;
                self.lc_support_like(self.bonds[b0].g_node) && self.lc_support_like(self.bonds[b1].g_node)
            }
            Cf::Equation(_) => true,
            Cf::Radius(r) => self.lc_support_like(self.radius_bond_owner(r)),
        }
    }

    /// `DCM2_g_node_data::all_con_hr(search)` (0x5df600) with a visitor of the last chance: for each radius bond of
    /// the list +176, from the head, also the passive bonds, `r_hit` of the visitor. O(r) in the radius bonds.
    ///
    /// After an `r_hit` that gives `true`, an r node with a variable (+128) gives the cf node of the variable
    /// (`cf_of_variable_v`, +528 of the variable g node) to `variable_v_hit` (slot 7). With `true`, the variable g node
    /// is the next node, with no arriving bond. Then the equal size of the r node (slot 77) would be the next node.
    /// Slot 77 of each r node class of the port (`DCM2_r_node`, `DCM2_lock_r_node`, `DCM2_directed_r_node`, and
    /// `DCM2_renormalise_r_node`) is the base `DCM2_v_node::equal_size` (0x287490), which the original does not call
    /// (measured with `gdb` in the vtables). Thus only the variable can give a next node.
    fn lc_hr<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            if !w.r_hit(self, h) {
                continue;
            }
            let r = self.radius_bonds[h].r_node;
            if let Some(v) = self.v_variable_g(VNode::R(r))
                && w.variable_v_hit(self, VNode::R(r), v)
            {
                self.lc_next(w, v, None);
            }
        }
    }

    /// `DCM2_last_chance_data::r_hit(r)` (0x66d8a0) of the r node of the radius bond `h`. O(1).
    ///
    /// 1. A lock r node (slot 153, `lock_r_node`, gives the node only for `DCM2_lock_r_node`) gives `false`.
    /// 2. A passive bond (+52) gives `false`, unless the computing object type (slot 58) of the node of the bond is 5
    ///    or 6.
    /// 3. Without the byte +147, the result is `true`.
    /// 4. With the byte +147, an r node with no flag A gets it and goes onto the v stack (+48). The result is `true`.
    ///
    /// Measured with `gdb` in the CAD sessions 4420, 3909, 10201, 18560, 2552, and 634 (96 calls): each call has a
    /// `DCM2_r_node` of the type 3 with an active bond, no variable, and no byte +147, and gives 1.
    ///
    /// Step 4 sets the flag A (+64 of the visitor) with the base `DCM2_node::set_flag` (slot 18, 0x263c20, of each
    /// r node class), thus the flag has no notify, and pushes onto the stack +48 (`v134`, [`LcStacks::v`]).
    ///
    /// # Panics
    ///
    /// Where [`Self::lc_computing_object_type`] panics.
    fn lc_r_hit(&self, w: &mut LcWalk<'_>, h: Id<RadiusBond>) -> bool {
        let bond = &self.radius_bonds[h];
        let r = bond.r_node;
        if self.r_nodes[r].lock.is_some() {
            return false;
        }
        if bond.passive && !matches!(self.lc_computing_object_type(bond.g_node), 5 | 6) {
            return false;
        }
        if w.towards && w.flags.a_r.insert(r) {
            w.stacks.v.push(VRecord::V(VNode::R(r)));
        }
        true
    }

    /// `DCM2_g_node_data::all_con_hn(search, arriving)` (0x5df770) with a visitor of the last chance: for each bond of
    /// the node from the head, except the arriving bond. O(b) in the bonds, plus the walk below each neighbour.
    ///
    /// The loop has no test of `abort`: after a find of the query walk, the original continues to call `d_hit` for
    /// the remaining bonds (measured with `gdb` in `x2_comsol_polygon`, step 633), and only the next node stops.
    ///
    /// A bond of [`Self::all_con_hn_skips`] (a d node inside a set, slot 262) is skipped. `d_hit` decides if the walk
    /// goes to the node of the other bond. Then an internal equal dimension takes the walk to its equal size (slot
    /// 77), with its hes node (slot 76) as the arriving node.
    ///
    /// A d node with a variable (the cf node +128) asks `variable_v_hit` (slot 7) after the visit of the other node.
    /// With `true`, the variable g node is the next node, with no arriving bond.
    ///
    /// # Panics
    ///
    /// For a bond of a node to itself (task N.6, part b).
    fn lc_hn<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.v_variable_g(VNode::D(d)).is_some();
            if self.all_con_hn_skips(g, d, variable) {
                continue;
            }
            if !w.d_hit(self, h) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if other == g {
                let kind = if self.d_nodes[d].kind.0 == CURVE_LENGTH {
                    "all_con_hn of a curve length on one node"
                } else {
                    "all_con_hn of a bond of a node to itself"
                };
                not_ported(kind, 0x5d_f770, "N.6 (part b)");
            }
            self.lc_next(w, other, Some(pair));
            if let Some(v) = self.v_variable_g(VNode::D(d)) {
                // LABEL_10: `variable_v_hit` (slot 7) of the cf node, and then the variable (slot 309 of the g node
                // of the cf node). A d node with a variable does not go to its equal size.
                if w.variable_v_hit(self, VNode::D(d), v) {
                    self.lc_next(w, v, None);
                }
                continue;
            }
            if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has an equal size (slot 77)");
                self.lc_equal_size_walk(w, size, Some(d));
            }
        }
    }

    /// `DCM2_resolved_set::all_connected(search, arriving)` (0x2695d0): `DCM2_g_node::second_visit` (0x269380), then
    /// the node of each support (+528, from the first) with no arriving node. O(s) in the supports, plus the walk
    /// below each one.
    ///
    /// `second_visit`: slot 21 (`abort`) that gives `true`, or a node with the flag of the walk, stops. Else the node
    /// gets the flag, and a `g_hit` that gives `false` stops. `g_hit` of `DCM2_last_chance_data` gives `true` for a
    /// resolved set (slot 120).
    fn lc_set_walk<V: LcVisitor>(&self, w: &mut V, set: Id<GNode>) {
        if w.abort() || !w.walked().insert(set) || !w.g_hit(self, set) {
            return;
        }
        for h in self.set_data(set).supports.clone() {
            self.lc_next(w, self.bonds[h].g_node, None);
        }
    }

    /// `DCM2_set_g_node::all_connected(search, arriving)` (0x269640) with a visitor of the last chance: the set of the
    /// application `set`. O(m) in the members, plus the walk below each one.
    ///
    /// 1. `DCM2_g_node::second_visit` (0x269380): slot 21 (`abort`) that gives `true`, or a set with the flag of the
    ///    walk, stops. Else the set gets the flag, and a `g_hit` that gives `false` stops.
    /// 2. `set_members_hit` (slot 19) is 0x269ae0, which gives 1, in the three visitors of the last chance (read from
    ///    the vtables 0xde7130, 0xde72d0, and 0xde73a0). Thus each member, from the head of the member list, gets
    ///    `next` with no arriving bond.
    /// 3. Each split child that `child_hit` accepts, and the split parent if `parent_hit` accepts.
    fn lc_app_set_walk<V: LcVisitor>(&self, w: &mut V, set: Id<GNode>) {
        if w.abort() || !w.walked().insert(set) || !w.g_hit(self, set) {
            return;
        }
        for m in self.set_members(set) {
            self.lc_next(w, m, None);
        }
        let children = self.split_nodes.children.get(&set).cloned().unwrap_or_default();
        for c in children {
            if w.child_hit(self, c) {
                self.lc_next(w, c, None);
            }
        }
        if let Some(parent) = self.split_parent(set)
            && w.parent_hit(self, parent)
        {
            self.lc_next(w, parent, None);
        }
    }

    /// `DCM2_equal_size::all_connected(search, arriving)` (0x269950) with a visitor of the last chance. `hes` is the d
    /// node of the arriving hes node, or `None` if the walk does not arrive through a hes node. O(h) in the hes nodes,
    /// plus the walk below each one.
    ///
    /// 1. Slot 21 (`abort`) that gives `true` stops.
    /// 2. `second_visit` (0x269860): a node with the flag of the walk asks slot 22 (`flag_equal_size`), which gives 0
    ///    for the two visitors of the last chance (0x67d2b0 and 0x67d360), thus the walk continues. Else the node gets
    ///    the flag. Then `hes_hit` of the arriving hes node (slot 28 of a hes node, `DCM2_hes_node::hes_node`, gives
    ///    the node itself), or `g_hit` of the equal size with no hes node, decides.
    /// 3. For each hes node of the list +528, from the head, that `leaving_equal_size` accepts: the nodes of the
    ///    two bonds of its d node (`DCM2_hes_node::dimension_node`), with no arriving node.
    /// 4. `all_con_hn` and `all_con_hr` of the equal size.
    fn lc_equal_size_walk<V: LcVisitor>(&self, w: &mut V, size: Id<GNode>, hes: Option<Id<DNode>>) {
        if w.abort() {
            return;
        }
        w.walked().insert(size);
        let go = match hes {
            Some(d) => w.hes_hit(self, size, d),
            None => w.g_hit(self, size),
        };
        if !go {
            return;
        }
        for d in self.equal_size(size).hes.clone() {
            if w.leaving_equal_size(self, d) {
                let [b0, b1] = self.d_nodes[d].bonds;
                self.lc_next(w, self.bonds[b0].g_node, None);
                self.lc_next(w, self.bonds[b1].g_node, None);
            }
        }
        self.lc_hn(w, size, None);
        self.lc_hr(w, size);
    }

    /// A node that a hit follows: the status 13 or 12, unmovable (slot 94), or `lc_fixed`. O(1).
    pub(super) fn lc_support_like(&self, g: Id<GNode>) -> bool {
        let status = self.s_status(g);
        status == UNDER_DEFINED || status == STATUS_12 || self.unmovable(g) || self.lc_fixed(g)
    }

    /// `DCM2_last_chance_data::g_hit(g)` (0x674540). The result is `true` if the walk continues through the node.
    /// O(1).
    ///
    /// 1. A node with the flag B gives `false`.
    /// 2. A resolved set (slot 120, 0x9136b0), a symmetric pair (slot 121, `my_symmetric_pair`, 0xae4d60), a
    ///    ladder resolved set (slot 122, `my_ladder_resolved_set`, 0xae7ef0), and an equally local pair (slot 168,
    ///    `DCM2_equally_local_pair::equally_local_pair`, 0x47c370, which gives the node) give `true` with no push.
    ///    Each other class of the port has the base slots 120 thru 122 and 168, which give null, and slot 252
    ///    (`partial_resolve_node`, 0x799330) gives 0 (read from the vtables of the file). Measured with `gdb` in the
    ///    `ineq` session 226: no `add_dependants` of the original gives `false` (130 calls), and the walk of the port
    ///    got to an equally local pair (the type 23), whose slot 222 is the base slot.
    /// 3. A node for which `ok_for_last_chance_subdiag` (slot 222) is `false`, or that is a fixed support
    ///    (`fixed_lc_support`) and an illegal support, sets the byte +144 and gives `false`.
    /// 4. A node with no flag A goes onto the fixed stack if `fixed_lc_support` gives `true` (an artificially fixed
    ///    support also sets +149), and else onto the g stack. In the drag mode 2, a node with `fl_dragged` and with
    ///    bit 21 of +488 clear goes onto the g stack with no test. Then it gets the flag A.
    /// 5. The drag marks ([`Self::lc_drag_mark`]): a node with no flag `fl_dragged` gets it if the drag mode is 0.
    /// 6. The node gets the flag B and the result is `true`.
    fn lc_g_hit(&self, w: &mut LcWalk<'_>, g: Id<GNode>) -> bool {
        if w.flags.b_g.contains(&g) {
            return false;
        }
        let node = &self.g_nodes[g];
        if node.set.is_some()
            || node.symmetric_pair.is_some()
            || node.ladder_set.is_some()
            || node.equally_local_pair.is_some()
        {
            return true;
        }
        let ok = self.lc_ok(g);
        if !ok || (self.fixed_lc_support(g, w.root, w.first).0 && self.lc_illegal_support(g)) {
            w.fail = true;
            return false;
        }
        if !w.flags.a_g.contains(&g) {
            let dragged_in_mode_2 =
                self.g_nodes[g].flags & DRAG_BIT_21 == 0 && *w.drag_mode == 2 && w.dragged.contains(&g);
            let (fixed, af) = if dragged_in_mode_2 {
                (false, false)
            } else {
                self.fixed_lc_support(g, w.root, w.first)
            };
            if fixed {
                w.stacks.fixed.push(g);
                w.artificial |= af;
            } else {
                w.stacks.g.push(g);
            }
            w.flags.a_g.insert(g);
        }
        if self.lc_drag_mark(w.partition, g) && !w.dragged.contains(&g) && *w.drag_mode == 0 {
            w.dragged.push(g);
        }
        w.flags.b_g.insert(g);
        true
    }

    /// `DCM2_last_chance_data::set_hit(set)` (0x674110): the set of a walked member. The result is `true`. O(1).
    ///
    /// A set with the flag A gives `true` at once. Else the set goes onto the fixed stack if `fixed_lc_support`
    /// gives `true` (with the byte +148, an artificially fixed set that is not the root; the byte +149 does not
    /// change), and else onto the g stack. Then it gets the flag A.
    fn lc_set_hit(&self, w: &mut LcWalk<'_>, set: Id<GNode>) -> bool {
        if w.flags.a_g.contains(&set) {
            return true;
        }
        if self.fixed_lc_support(set, w.root, w.first).0 {
            w.stacks.fixed.push(set);
        } else {
            w.stacks.g.push(set);
        }
        w.flags.a_g.insert(set);
        true
    }

    /// `DCM2_last_chance_data::d_hit(h)` (0x675e20). The result is `true` if the walk goes to the node of the other
    /// bond. O(1).
    ///
    /// 1. A node of the two bonds with bit 14 of +488, or a d node that a directed d node replaces (`replaced_by`,
    ///    +272), gives `false`.
    /// 2. A d node that is not renormalised (slot 82) gets the direction test ([`Self::lc_d_hit_direction`]).
    /// 3. If the node of the bond is not a star, the other node must be under-defined (13), have the status 12, be
    ///    unmovable or `lc_fixed`, or have the flag A.
    /// 4. The star (slot 279, `star_node`) of a star d node, if it is not the node of the bond, gives the star test
    ///    ([`Self::lc_d_hit_star`]).
    /// 5. Slot 119 (`ok_for_last_chance_subdiag`) gives `true` for each d node class (0x66d390, and 0x6f05b0 for the
    ///    star d nodes).
    /// 6. A d node with no flag A gets it and goes onto the d stack if it is renormalised, and else onto the v stack.
    ///    Then a minimum d node (slot 122, `is_a_minimum`, `DCM2_minimum_d_node` 0x6f2670) writes 1 into the drag
    ///    mode (the dword at the pointer +152) if it is 0.
    ///
    /// The slots 82, 106, 119, 122, and 279 of the d node classes, read from the vtables of the file: only the star d
    /// nodes (`DCM2_star_d_node`, `DCM2_midstar_d_node`, `DCM2_pattern_d_node`, `DCM2_symmetry_d_node`,
    /// `DCM2_rigid_star_d_node`, `DCM2_patt2d_star_d_node`, `DCM2_ert_d_node`, and the t, tcl, and ted star d nodes)
    /// replace 119 and 279, only `DCM2_minimum_d_node` replaces 122, and only `DCM2_renormalise_d_node` replaces 82.
    /// Slot 106 is the base `DCM2_d_node::passive` (0x281430) for each class.
    fn lc_d_hit(&self, w: &mut LcWalk<'_>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let replaced = matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Original { .. }));
        if self.g_nodes[this].flags & NO_LC_BOND != 0 || self.g_nodes[other].flags & NO_LC_BOND != 0 || replaced {
            return false;
        }
        if !self.d_directed(d) && !self.lc_d_hit_direction(w, h) {
            return false;
        }
        let accepted = |g: Id<GNode>| self.lc_support_like(g) || w.flags.a_g.contains(&g);
        if self.geometry(this).kind.0 != STAR && !accepted(other) {
            return false;
        }
        if let Some(star) = self.star_of_d(d)
            && star != this
            && !self.lc_d_hit_star(star, d, this, &accepted)
        {
            return false;
        }
        if w.flags.a_d.insert(d) {
            if self.d_directed(d) {
                w.stacks.d.push(d);
            } else {
                w.stacks.v.push(VRecord::V(VNode::D(d)));
            }
            if self.is_a_minimum(d) && *w.drag_mode == 0 {
                *w.drag_mode = 1;
            }
        }
        true
    }

    /// The direction test of `DCM2_last_chance_data::d_hit` (0x675e20, decompiled lines 50 thru 90) for the bond `h`
    /// of a d node that is not renormalised. O(1).
    ///
    /// 1. Two passive bonds (+52) give `double_passive_allowed(h, true)`.
    /// 2. With two active bonds, a d node with a variable (+128) goes on (LABEL_10). With one passive bond, a d node
    ///    whose variable is an inequality variable (`inequality_variable`, 0xb7e380) goes on (LABEL_12).
    /// 3. Else (LABEL_14) `direction_irrelevant(h, C, false)` goes on, or the direction of `d_towards_this`: −1 goes
    ///    on, and 1 goes on only with the byte +147.
    ///
    /// Measured with `gdb` in the generated CAD models of the seeds 13188 and 7206 (d nodes with a variable): the
    /// records at the entry of `compute` (0x678490) are the same in the port (13188: g 3 6 1, v 6 3 19 87 123 2,
    /// fixed 4 52 10, and the second call), and so is the residual of `solve_numerically` (0x3f596b94813ac232).
    fn lc_d_hit_direction(&self, w: &LcWalk<'_>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let [first, second] = self.d_nodes[d].bonds;
        let (p1, p2) = (self.bonds[first].passive, self.bonds[second].passive);
        if p1 && p2 {
            return self.lc_double_passive_allowed(h, true);
        }
        let variable = self.v_variable_g(VNode::D(d));
        if !p1 && !p2 && variable.is_some() {
            return true;
        }
        if p1 != p2 && variable.is_some_and(|v| self.inequality_variable(v)) {
            return true;
        }
        if self.lc_direction_irrelevant(h, w.sympatt, false) {
            return true;
        }
        let towards = self.d_towards_this(h);
        towards == -1 || (towards == 1 && w.towards)
    }

    /// The star test of `DCM2_last_chance_data::d_hit` (0x675e20, decompiled lines 102 thru 146) for the star d node
    /// `d` of the star `star` from the node `this`. `accepted` is the test of a node: under-defined (13), the status
    /// 12, unmovable, `lc_fixed`, or the flag A. The result is `false` if a node of the star is not accepted. O(1).
    ///
    /// For the third star d node (+544), the gact node and then the goth node of the star must be accepted. For each
    /// other star d node, the partner of `this` (`DCM2_star_node::partner`, 0x9ccee0) and then the third node (the
    /// node of the first bond of the d node +544) must be accepted.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 10160 (two pattern stars): the g, v, and fixed records
    /// at the entry of the two calls of `compute` (0x678490), by the creation numbers (g 6 11 10 12 4 2 5 1, v 12 2 8
    /// 10 4 33 9 13 14 11 43 3 22 1, fixed 3), and the residuals of `solve_numerically` (0x39c1ec8000000000 and
    /// 0x39d0990000000000) are the same in the port.
    fn lc_d_hit_star(
        &self,
        star: Id<GNode>,
        d: Id<DNode>,
        this: Id<GNode>,
        accepted: &dyn Fn(Id<GNode>) -> bool,
    ) -> bool {
        let third = self.g_nodes[star].star.as_ref().and_then(|data| data.d_nodes[2]);
        let (first, second) = if third == Some(d) {
            (self.gact_node(star), self.goth_node(star))
        } else {
            let partner = self
                .star_partner_of(star, this)
                .expect("the node of a star d node is an end of its star (DCM2_star_node::partner, 0x9ccee0)");
            (partner, self.star_third_node(star))
        };
        accepted(first) && accepted(second)
    }

    /// Slot 58 (`computing_object_type`) of a g node. O(k) in the length of the chain of the computing objects.
    ///
    /// The classes with their own slot 58 (read from the vtables of the file, each one `mov eax, N`): a resolved set
    /// (`DCM2_resolved_set`, 0x9136c0) gives 5, a ladder resolved set (0xae7ee0) 7, a numeric node
    /// (`DCM2_numerical_g_node`, 0x361190) 3, a partly over-defined node (`DCM2_part_od_sub_g_node`, 0x361200) 4, a
    /// chain (`DCM2_chain_g_node`, 0x2d9f20) 10, a symmetric pair (`DCM2_symmetric_pair`, 0xae4d50) 6, and a scalable g
    /// node (`DCM2_scalable_g_node`, 0x361120) 1. The other classes with their own slot 58 (the affine, part, min
    /// dist, and arc height nodes, the equally local pairs, the spline and equal t resolved sets, and the equal
    /// distance chains) are not made in the port. Each other class has the base (0x5e5380): slot 58 of the
    /// computing object (+304), or 0 with no computing object.
    pub(crate) fn lc_computing_object_type(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        if node.scalable.is_some() {
            1
        } else if node.affine.is_some() {
            // `DCM2_affine_g_node::computing_object_type` (0x361170).
            2
        } else if node.set.is_some() {
            5
        } else if node.ladder_set.is_some() {
            7
        } else if node.subdiagram.is_some() {
            3
        } else if node.part_od.is_some() {
            4
        } else if node.chain.is_some() {
            10
        } else if node.symmetric_pair.is_some() {
            6
        } else if node.equally_local_pair.is_some() {
            // `DCM2_equally_local_pair::computing_object_type` (slot 58, 0x47f6a0).
            11
        } else {
            node.computing_object
                .map_or(0, |object| self.lc_computing_object_type(object))
        }
    }

    /// `DCM2_lc_util::direction_irrelevant(h, C, star)` (0x675540): `true` if the direction of the d node does not
    /// limit the walk. `DCM2_last_chance_data::d_hit` gives `star` = `false`, and `DCM2_lc_query_dep_data::d_hit`
    /// gives `true`. O(1).
    ///
    /// A renormalised d node, a d node with the flag C (`sympatt`, the flag +20680 of the subdiagram, which
    /// `flag_sympatt_res_sets` gives to the d nodes of the supports of the ladder resolved sets), a d node that
    /// defines its equal size, and a d node whose equal size has no defining hes node give `true`. With `star`, an
    /// other node of the type 15 (a star) gives `true`. Then the position-only partners (slot 59) and bit 0 of +296 with two equal sizes (slot 266) give `true`. `my_set` is null in the port. A fixed end on
    /// the passive side gives `false`. At last a node with a computing object type from 1 thru 7, but not 4, gives
    /// `true`, and the partial resolve nodes (+464, null in the port) give `false`.
    pub(super) fn lc_direction_irrelevant(&self, h: Id<Bond>, sympatt: &BTreeSet<Id<DNode>>, star: bool) -> bool {
        let d = self.bonds[h].d_node;
        if self.d_directed(d) || sympatt.contains(&d) || self.lc_defining_equal_size(d) {
            return true;
        }
        if let Some(size) = self.equal_size_of_d(d)
            && self.equal_size_defining(size).is_none()
        {
            return true;
        }
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        if star && self.geometry(other).kind.0 == STAR {
            return true;
        }
        if self.position_only_partner(this) == Some(other) || self.position_only_partner(other) == Some(this) {
            return true;
        }
        let both_sizes = self.g_nodes[this].equal_size.is_some() && self.g_nodes[other].equal_size.is_some();
        if self.d_nodes[d].flags & D_BIT_0 != 0 && both_sizes {
            return true;
        }
        let fixed = |g: Id<GNode>| self.unmovable(g) || self.lc_fixed(g);
        let (this_passive, other_passive) = (self.bonds[h].passive, self.bonds[pair].passive);
        if (!this_passive && other_passive && fixed(other)) || (this_passive && !other_passive && fixed(this)) {
            return false;
        }
        let computed = |g: Id<GNode>| {
            let t = self.lc_computing_object_type(g);
            (1..=7).contains(&t) && t != 4
        };
        computed(this) || computed(other)
    }

    /// `DCM2_lc_util::double_passive_allowed(h, strict)` (0x6752c0) for a d node with two passive bonds.
    /// `DCM2_last_chance_data::d_hit` gives `strict` = `true`, and `DCM2_lc_query_dep_data::d_hit` gives `false`. O(1).
    ///
    /// A node with a computing object type from 1 thru 3 goes to the type-3 test: `true` if an end with the type 3 is
    /// a star (slot 130, `star_node`, is not null), else `false`. Bit 17 of +296 gives `true`. The
    /// computing object type 5 of one node gives `!strict` (0x675411). Measured with `gdb` in `x2_comsol_polygon`
    /// (step 633, the query walk from the node 7 in `build`): the EQUAL_DISTANCE d node 53 from 7 to 5, with two
    /// passive bonds, gives 1 without `strict`.
    ///
    /// # Panics
    ///
    /// Where the type 6 ([`Self::lc_double_passive_symmetric_pair`]) panics.
    ///
    /// The type 6 (a symmetric pair) on one end goes to [`Self::lc_double_passive_symmetric_pair`]. Else the type 11
    /// on one end gives `true` if the d node has no bit 0 of +296 and its status is not 14. No class of the port gives
    /// the type 11. A d node that defines its equal size and is an internal equal dimension gives the inverse of the
    /// byte +32 (pruned) of its handler.
    pub(super) fn lc_double_passive_allowed(&self, h: Id<Bond>, strict: bool) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let (t1, t2) = (
            self.lc_computing_object_type(this),
            self.lc_computing_object_type(other),
        );
        if (1..=3).contains(&t1) || (1..=3).contains(&t2) {
            // LABEL_4: an end with the type 3 gives slot 130 (`star_node`). `DCM2_star_node::star_node` (0x5991e0)
            // gives the node itself, and the base `DCM2_g_node::star_node` (0x277330) gives null. The star classes
            // (also the rigid stars) are subclasses of `DCM2_star_node`.
            let star = |g: Id<GNode>| self.g_nodes[g].star.is_some() || self.g_nodes[g].rigid_star.is_some();
            return (t1 == 3 && star(this)) || (t2 == 3 && star(other));
        }
        if self.d_nodes[d].flags & D_BIT_17 != 0 {
            return true;
        }
        if t1 == 5 || t2 == 5 {
            return !strict;
        }
        if t1 == 6 || t2 == 6 {
            return self.lc_double_passive_symmetric_pair(h, this, other);
        }
        if t1 == 11 || t2 == 11 {
            // `DCM2_s_node::status` (0x9d6f90) of the d node in the present state.
            let status = self.d_nodes[d].s_status[status_slot(self.globals.apply_state.0)];
            return self.d_nodes[d].flags & D_BIT_0 == 0 && status != 14;
        }
        if self.lc_defining_equal_size(d)
            && let Some(
                EqualLink::Handler { pruned, .. }
                | EqualLink::Derivative { pruned, .. }
                | EqualLink::Parameter { pruned, .. },
            ) = self.d_nodes[d].equal
        {
            // The byte +32 of the equal handler (+288): `prune` (0x46e940) sets it.
            return !pruned;
        }
        false
    }

    /// The computing object type 6 (a symmetric pair) of `double_passive_allowed` (0x6752c0, decompiled lines 52 thru
    /// 77) for the bond `h` from `this` to `other`. O(1).
    ///
    /// 1. The pair of each end: slot 121 (`my_symmetric_pair`) of its computing object (+304). Slot 121 gives the
    ///    node itself for a `DCM2_symmetric_pair` (0xae4d60), and null for each other class (the base). An end with
    ///    no computing object gives null with no call.
    /// 2. With no computing object on the two ends, the d node must be an `EQUAL_RADIUS` (12), else the original
    ///    stops (`BUG`), and the result is `true`.
    /// 3. The same pair on the two ends and an `EQUAL_RADIUS` d node give `true`.
    /// 4. Else the pair of `this`, or the pair of `other` if that one is null, decides: if `h` is its first support
    ///    (the array +528), the result is the byte +561 of the pair (`line_three`), and else `false`.
    ///
    /// # Panics
    ///
    /// For the `BUG` of step 2, and for a null pair in step 4 (the original reads the null pointer).
    fn lc_double_passive_symmetric_pair(&self, h: Id<Bond>, this: Id<GNode>, other: Id<GNode>) -> bool {
        let equal_radius = self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::EQUAL_RADIUS;
        let (o1, o2) = (
            self.g_nodes[this].computing_object,
            self.g_nodes[other].computing_object,
        );
        if o1.is_none() && o2.is_none() {
            assert!(
                equal_radius,
                "double_passive_allowed (0x6752c0) stops (BUG) for two ends with no computing object and a d node \
                 that is not an EQUAL_RADIUS"
            );
            return true;
        }
        let pair_of = |object: Option<Id<GNode>>| object.filter(|&o| self.g_nodes[o].symmetric_pair.is_some());
        let (p1, p2) = (pair_of(o1), pair_of(o2));
        if p1 == p2 && equal_radius {
            return true;
        }
        let pair = p1
            .or(p2)
            .expect("double_passive_allowed (0x6752c0) reads the supports (+528) of a null symmetric pair");
        let data = self.pair_data(pair);
        data.supports.first() == Some(&h) && data.line_three
    }

    /// `DCM2_v_node::defining_equal_size()` (0xb864e0): `true` if the d node has an equal size (slot 77) and its hes
    /// node (slot 76: the hes node of the equal handler +288, null for an EQUAL_DISTANCE d node, measured with `gdb` in
    /// the vtable) is the defining hes node of the equal size. O(h + b) in the hes nodes and the bonds of the size.
    pub(super) fn lc_defining_equal_size(&self, d: Id<DNode>) -> bool {
        let Some(size) = self.equal_size_of_d(d) else {
            return false;
        };
        let hes = self.an_internal_equal_dimension(d).then_some(d);
        hes == self.equal_size_defining(size)
    }

    /// `DCM2_last_chance_data::child_hit(c)` (0x66e920) and `parent_hit` (0x66eae0) of the node `g` (the child, or
    /// the parent of the walked node). O(1).
    ///
    /// A node that is not fixed with the status 1, 2, 3, 10, or 6 thru 9 sets +144 and gives `false`. Else the byte
    /// +146 becomes 1, and a node that is under-defined, has the status 12, or is fixed gives `true` and sets +145.
    fn lc_family_hit(&self, w: &mut LcWalk<'_>, g: Id<GNode>) -> bool {
        let fixed = self.unmovable(g) || self.lc_fixed(g);
        let status = self.s_status(g);
        if !fixed && ((1..=3).contains(&status) || status == 10 || (6..=9).contains(&status)) {
            w.fail = true;
            return false;
        }
        w.family = true;
        if !self.lc_support_like(g) {
            return false;
        }
        w.split = true;
        true
    }

    /// `DCM2_last_chance_data::computing_object_hit(g)` (0x66d500): `false` if the node or one of its sets has a
    /// computing object type from 1 thru 3. A type that is not one of 0, 5, 6, 7, 10, 11, 13, and 14 sets +144 and
    /// gives `false`. O(1), because `my_set` is null in the port.
    fn lc_computing_object_hit(&self, w: &mut LcWalk<'_>, g: Id<GNode>) -> bool {
        let t = self.lc_computing_object_type(g);
        if (1..=3).contains(&t) {
            return false;
        }
        let accepted = u32::try_from(t).is_ok_and(|t| t <= 14 && (LC_COMPUTING_OBJECT_TYPES >> t) & 1 != 0);
        if !accepted {
            w.fail = true;
        }
        accepted
    }

    /// `DCM2_last_chance_data::renormalised_bond_hit(h)` (0x66e650): the node of the first bond of the partner of the
    /// renormalised d node of `h` (slot 162, `renormalise_partner`), if the two nodes of the partner are under-defined,
    /// have the status 12, or are fixed. Then the byte +145 becomes 1. O(1).
    fn lc_renormalised_bond_hit(&self, w: &mut LcWalk<'_>, h: Id<Bond>) -> Option<Id<GNode>> {
        let partner = self.split_nodes.renormalised[&self.bonds[h].d_node].partner;
        let [b0, b1] = self.d_nodes[partner].bonds;
        let (a, b) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        if !self.lc_support_like(a) || !self.lc_support_like(b) {
            return None;
        }
        w.split = true;
        Some(a)
    }

    /// `DCM2_last_chance_data::hes_hit(hes)` (0x66e4a0) of the hes node of the d node `d` in the equal size `size`.
    /// O(h + b) in the hes nodes and the bonds of the size (`defining`).
    ///
    /// With no defining hes node, the defining hes node itself, or the byte +147: an equal size with no flag A gets
    /// it and goes onto the fixed stack if it is unmovable or `lc_fixed`, and else onto the g stack. The result is
    /// `true`. Else the result is the byte +147, which is 0.
    fn lc_hes_hit(&self, w: &mut LcWalk<'_>, size: Id<GNode>, d: Id<DNode>) -> bool {
        let defining = self.equal_size_defining(size);
        if defining.is_some() && defining != Some(d) && !w.towards {
            return false;
        }
        if w.flags.a_g.insert(size) {
            if self.unmovable(size) || self.lc_fixed(size) {
                w.stacks.fixed.push(size);
            } else {
                w.stacks.g.push(size);
            }
        }
        true
    }

    /// `DCM2_last_chance_data::leaving_equal_size(hes)` (0x674370) of the hes node of the d node `d`. The result is
    /// `true` if the walk goes to the two nodes of `d`. O(h + b) in the hes nodes and the bonds of the size.
    ///
    /// A d node that defines its equal size gives `false` without the byte +147. Two passive bonds give `false`. With
    /// the first bond active, the node of the first bond is the near node, and the node of the second bond is the far
    /// node. A passive first bond exchanges them. The near node must be under-defined, have the status 12, or be
    /// fixed. With two active bonds, the far node must be the same. An illegal far node sets +144 and gives `false`.
    fn lc_leaving_equal_size(&self, w: &mut LcWalk<'_>, d: Id<DNode>) -> bool {
        if self.lc_defining_equal_size(d) && !w.towards {
            return false;
        }
        let [b0, b1] = self.d_nodes[d].bonds;
        let (p0, p1) = (self.bonds[b0].passive, self.bonds[b1].passive);
        if p0 && p1 {
            return false;
        }
        let (g0, g1) = (self.bonds[b0].g_node, self.bonds[b1].g_node);
        let (far, near) = if p0 { (g0, g1) } else { (g1, g0) };
        if !self.lc_support_like(near) {
            return false;
        }
        if p0 == p1 && !self.lc_support_like(far) {
            return false;
        }
        if self.lc_illegal_support(far) {
            w.fail = true;
            return false;
        }
        true
    }
}
