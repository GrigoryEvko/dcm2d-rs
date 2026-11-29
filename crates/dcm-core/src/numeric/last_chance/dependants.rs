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
use crate::system::directed::DirectedClass;
use crate::system::nodes::{Bond, DNode, GNode, RNode, RadiusBond, VNode};
use crate::system::{Partition, System};

/// The node status `UNDER_DEFINED` (13): `d_hit` and the other hits follow a bond to such a node
const UNDER_DEFINED: i32 = 13;
/// The node status 12: the hits follow a bond to such a node as to an under-defined node
const STATUS_12: i32 = 12;
/// The geometry type 15 (a star)
const STAR: i32 = 15;
/// The geometry type 12, which `g_hit` treats as a circle for the drag marks
const TYPE_12: i32 = 12;
/// The constraint type 25 (`CURVE_LENGTH`): `all_con_hn` reads the solve object of such a d node on one node
const CURVE_LENGTH: i32 = 25;
/// The constraint type 46: `all_con_hn` reads the parameter node of such a d node inside a set
const TYPE_46: i32 = 46;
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
    /// The v nodes (`v134`): the d nodes that are not renormalised, and the r nodes
    pub v: Vec<VNode>,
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
}

impl LcFlags {
    /// The flag A on each item of the four stacks (`set_flag` in each copy loop of `collect`). O(n log n).
    #[must_use]
    pub fn of(stacks: &LcStacks) -> Self {
        let mut flags = Self::default();
        flags.a_g.extend(stacks.g.iter().chain(&stacks.fixed));
        for &v in &stacks.v {
            match v {
                VNode::D(d) => flags.a_d.insert(d),
                VNode::R(r) => flags.a_r.insert(r),
            };
        }
        flags.a_d.extend(&stacks.d);
        flags
    }

    /// `true` if `v` has the flag A. O(log n).
    #[must_use]
    pub fn a_v(&self, v: VNode) -> bool {
        match v {
            VNode::D(d) => self.a_d.contains(&d),
            VNode::R(r) => self.a_r.contains(&r),
        }
    }
}

/// The slots of a visitor (`DCM2_all_connected_data`) that the walk of the last chance reads. Each method gives the
/// result of its slot. The walk calls the slots in the sequence of the original, thus a hit with a side effect
/// (a push, or a byte of the visitor) occurs at the same point.
pub(super) trait LcVisitor {
    /// The name of the class of the visitor, for the named stops of the walk
    const NAME: &'static str;
    /// The name of the function that makes the walk, for the named stops of the walk
    const CALLER: &'static str;
    /// The g nodes with the flag of the walk (+8 of the visitor)
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>>;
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
    /// Slot 12 (`renormalised_bond_hit`) of the bond `h` of a renormalised d node: the next node, or `None`
    fn renormalised_bond_hit<F: Application>(&mut self, s: &System<F>, h: Id<Bond>) -> Option<Id<GNode>>;
    /// Slot 16 (`hes_hit`) of the hes node of the d node `d` in the equal size `size`
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool;
    /// Slot 17 (`leaving_equal_size`) of the hes node of the d node `d`
    fn leaving_equal_size<F: Application>(&mut self, s: &System<F>, d: Id<DNode>) -> bool;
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
    /// The root of the subdiagram (+160)
    root: Id<GNode>,
    /// The drag minimum-distance mode (the dword at the pointer +152)
    drag_mode: i32,
    /// The partition of the last chance: its state (+2800) gives the drag marks of `g_hit`
    partition: Id<Partition>,
}

/// The slots of `DCM2_last_chance_data` (vtable 0xde7130). `abort` is the base (0x269aa0), which gives 0.
impl LcVisitor for LcWalk<'_> {
    const NAME: &'static str = "DCM2_last_chance_data";
    const CALLER: &'static str = "add_dependants";
    fn walked(&mut self) -> &mut BTreeSet<Id<GNode>> {
        &mut self.walked
    }
    fn abort(&self) -> bool {
        false
    }
    fn g_hit<F: Application>(&mut self, s: &System<F>, g: Id<GNode>) -> bool {
        s.lc_g_hit(self, g)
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
    fn hes_hit<F: Application>(&mut self, s: &System<F>, size: Id<GNode>, d: Id<DNode>) -> bool {
        s.lc_hes_hit(self, size, d)
    }
    fn leaving_equal_size<F: Application>(&mut self, s: &System<F>, d: Id<DNode>) -> bool {
        s.lc_leaving_equal_size(self, d)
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
    /// A walk that sets the byte +144 makes the original give `false`, and then `execute` gives the code 3. No
    /// scenario was measured on that path, thus the port stops there by name. Thus the port result is always `true`.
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
                root: lc.root,
                drag_mode: lc.drag_mode,
                partition: p,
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

    /// Stop for a node of a class that the walk of the port does not have. The walk has a plain node (also a split
    /// child or parent, whose class is `DCM2_g_node`, measured with `gdb`), a resolved set, and an equal size. O(1).
    ///
    /// The angular, position, and radius split children (`DCM2_angular_g_node`, `DCM2_position_g_node`, and
    /// `DCM2_radius_g_node`) have the base slot 36 (`all_connected`), read with `gdb` in the vtables by the
    /// coordinator of the port. Thus the walk goes through them as through a plain node.
    fn lc_walk_class<V: LcVisitor>(&self, g: Id<GNode>) {
        let node = &self.g_nodes[g];
        let other = node.subdiagram.is_some()
            || node.variable.is_some()
            || node.public_variable.is_some()
            || node.star.is_some()
            || node.rigid_star.is_some()
            || node.symmetric_pair.is_some()
            || node.ladder_set.is_some()
            || node.chain.is_some()
            || node.part_parent.is_some()
            || node.pattern.is_some()
            || node.pattern_2d.is_some()
            || self.is_split_marker(g);
        if other {
            not_ported(
                &format!("the walk of {} through a node class", V::NAME),
                0x60_cc00,
                "N.6 (part b)",
            );
        }
    }

    /// `DCM2_depth_first_recursive_search::next(g, arriving)` (0x26b490): slot 36 (`all_connected`) of `g`. A
    /// resolved set has `DCM2_resolved_set::all_connected` (0x2695d0), an equal size has
    /// `DCM2_equal_size::all_connected` (0x269950), and each other node has `DCM2_g_node_data::all_connected`
    /// (0x5df9b0). O(n + b) for the walk below the node.
    pub(super) fn lc_next<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        self.lc_walk_class::<V>(g);
        if self.g_nodes[g].set.is_some() {
            self.lc_set_walk(w, g);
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
    /// 6. `my_set` is null in the port.
    /// 7. `all_con_hr` ([`Self::lc_hr`]): the radius bonds.
    /// 8. Each bond of the list +168, from the head, whose d node is renormalised (slot 82): the node that
    ///    `renormalised_bond_hit` gives.
    ///
    /// The radius bonds of the list +176 also give the renormalised radius nodes (slot 159), and the lists +192 and
    /// +344 give the offset nodes and the constraint frames. The port has no such nodes.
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
        self.lc_hr(w, g);
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.d_directed(self.bonds[h].d_node)
                && let Some(next) = w.renormalised_bond_hit(self, h)
            {
                self.lc_next(w, next, None);
            }
        }
    }

    /// `DCM2_g_node_data::all_con_hr(search)` (0x5df600) with a visitor of the last chance: for each radius bond of
    /// the list +176, from the head, also the passive bonds, `r_hit` of the visitor. O(r) in the radius bonds.
    ///
    /// After an `r_hit` that gives `true`, the variable of the r node (+128) goes to `cf_hit` (slot 7) of its cf
    /// node, and then the equal size of the r node (slot 77) is the next node. Slot 77 of each r node class of the
    /// port (`DCM2_r_node`, `DCM2_lock_r_node`, `DCM2_directed_r_node`, and `DCM2_renormalise_r_node`) is the base
    /// `DCM2_v_node::equal_size` (0x287490), which the original does not call (measured with `gdb` in the vtables).
    /// Thus only the variable can give a next node.
    ///
    /// # Panics
    ///
    /// For an r node with a variable: the port makes no such variable (`DCM_add_vr`, task B.2).
    fn lc_hr<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>) {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        for h in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            if w.r_hit(self, h) && self.v_variable_g(VNode::R(self.radius_bonds[h].r_node)).is_some() {
                not_ported(
                    &format!("all_con_hr of an r node with a variable in {} (cf_hit)", V::CALLER),
                    0x5d_f600,
                    "B.2",
                );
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
            w.stacks.v.push(VNode::R(r));
        }
        true
    }

    /// `DCM2_g_node_data::all_con_hn(search, arriving)` (0x5df770) with a visitor of the last chance: for each bond of
    /// the node from the head, except the arriving bond. O(b) in the bonds, plus the walk below each neighbour.
    ///
    /// The loop has no test of `abort`: after a find of the query walk, the original continues to call `d_hit` for
    /// the remaining bonds (measured with `gdb` in `x2_comsol_polygon`, step 633), and only the next node stops.
    ///
    /// A d node inside a set (slot 262, `internal_to_set`) with no variable and no equal handler is skipped. `d_hit`
    /// decides if the walk goes to the node of the other bond. Then an internal equal dimension takes the walk to its
    /// equal size (slot 77), with its hes node (slot 76) as the arriving node. `in_scalable_set` is `false` in the port
    /// (refer to `system/spline_resolve.rs`).
    ///
    /// # Panics
    ///
    /// For a d node of the type 46 inside a set, a bond of a node to itself, and a d node with a variable (task N.6,
    /// part b).
    fn lc_hn<V: LcVisitor>(&self, w: &mut V, g: Id<GNode>, arriving: Option<Id<Bond>>) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if Some(h) == arriving {
                continue;
            }
            let d = self.bonds[h].d_node;
            let variable = self.v_variable_g(VNode::D(d)).is_some();
            if !variable && !self.an_internal_equal_dimension(d) && self.internal_to_set(d) {
                if self.d_nodes[d].kind.0 != TYPE_46 {
                    continue;
                }
                not_ported(
                    "all_con_hn of a d node of the type 46 in a set (parameter_node)",
                    0x5d_f770,
                    "N.6 (part b)",
                );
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
            if variable {
                not_ported(
                    "all_con_hn of a d node with a variable (v_hit)",
                    0x5d_f770,
                    "N.6 (part b)",
                );
            }
            if self.an_internal_equal_dimension(d) {
                let size = self
                    .equal_size_of_d(d)
                    .expect("an internal equal dimension has an equal size (slot 77)");
                self.lc_walk_class::<V>(size);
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
    /// 2. A resolved set (slot 120) gives `true` with no push. The slots 121 (`my_symmetric_pair`), 122
    ///    (`my_ladder_resolved_set`), and 168 (`equally_local_pair`) give null for the classes of the walk, and slot
    ///    252 (`partial_resolve_node`, 0x799330) gives 0 (measured with `gdb` in the vtables).
    /// 3. A node for which `ok_for_last_chance_subdiag` (slot 222) is `false`, or that is a fixed support
    ///    (`fixed_lc_support`) and an illegal support, sets the byte +144 and gives `false`.
    /// 4. A node with no flag A goes onto the fixed stack if `fixed_lc_support` gives `true` (an artificially fixed
    ///    support also sets +149), and else onto the g stack. Then it gets the flag A.
    /// 5. The node gets the flag B and the result is `true`.
    ///
    /// # Panics
    ///
    /// For the drag mode 2, and for the drag marks of a point, a circle, or the type 12 in the states 3 and 5 (task
    /// N.6, part b).
    fn lc_g_hit(&self, w: &mut LcWalk<'_>, g: Id<GNode>) -> bool {
        if w.flags.b_g.contains(&g) {
            return false;
        }
        if self.g_nodes[g].set.is_some() {
            return true;
        }
        let ok = self.lc_ok(g);
        if !ok || (self.fixed_lc_support(g, w.root, w.first).0 && self.lc_illegal_support(g)) {
            w.fail = true;
            return false;
        }
        if !w.flags.a_g.contains(&g) {
            if self.g_nodes[g].flags & DRAG_BIT_21 == 0 && w.drag_mode == 2 {
                not_ported(
                    "g_hit of DCM2_last_chance_data in the drag mode 2",
                    0x67_4540,
                    "N.6 (part b)",
                );
            }
            let (fixed, af) = self.fixed_lc_support(g, w.root, w.first);
            if fixed {
                w.stacks.fixed.push(g);
                w.artificial |= af;
            } else {
                w.stacks.g.push(g);
            }
            w.flags.a_g.insert(g);
        }
        let kind = self.geometry(g).kind.0;
        let drag = matches!(self.partitions[w.partition].last_command, 3 | 5);
        if drag && (kind & !2 == 0 || kind == TYPE_12) {
            not_ported(
                "the drag marks of DCM2_last_chance_data::g_hit",
                0x67_4540,
                "N.6 (part b)",
            );
        }
        w.flags.b_g.insert(g);
        true
    }

    /// `DCM2_last_chance_data::d_hit(h)` (0x675e20). The result is `true` if the walk goes to the node of the other
    /// bond. O(1).
    ///
    /// 1. A node of the two bonds with bit 14 of +488, or a d node that a directed d node replaces (`replaced_by`,
    ///    +272), gives `false`.
    /// 2. A d node that is not renormalised (slot 82) gets the direction test. Slot 106 (`passive`) is the base
    ///    function for each d node class of the port (measured with `gdb` in the vtables). Two passive bonds need
    ///    `double_passive_allowed`. Else `direction_irrelevant` or the direction of `d_towards_this` decides: −1 goes
    ///    on, and 1 goes on only with the byte +147.
    /// 3. If the node of the bond is not a star, the other node must be under-defined (13), have the status 12, be
    ///    unmovable or `lc_fixed`, or have the flag A.
    /// 4. Slot 279 (`star_node`, 0x269300) gives null, and slot 119 (`ok_for_last_chance_subdiag`, 0x66d390) gives
    ///    `true`.
    /// 5. A d node with no flag A gets it and goes onto the d stack if it is renormalised, and else onto the v stack.
    ///
    /// # Panics
    ///
    /// For a d node with a variable, a d node of a class that is not measured ([`Self::lc_d_walk_class`]), and a
    /// minimum d node, which writes the drag mode (task N.6, part b).
    fn lc_d_hit(&self, w: &mut LcWalk<'_>, h: Id<Bond>) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let replaced = matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Original { .. }));
        if self.g_nodes[this].flags & NO_LC_BOND != 0 || self.g_nodes[other].flags & NO_LC_BOND != 0 || replaced {
            return false;
        }
        if self.v_variable_g(VNode::D(d)).is_some() {
            not_ported(
                "d_hit of DCM2_last_chance_data of a d node with a variable",
                0x67_5e20,
                "N.6 (part b)",
            );
        }
        self.lc_d_walk_class(d, "d_hit of DCM2_last_chance_data of a d node class", 0x67_5e20);
        if !self.d_directed(d) {
            let [first, second] = self.d_nodes[d].bonds;
            if self.bonds[first].passive && self.bonds[second].passive {
                if !self.lc_double_passive_allowed(h, true) {
                    return false;
                }
            } else if !self.lc_direction_irrelevant(h, false) {
                let towards = self.d_towards_this(h);
                if towards != -1 && (towards != 1 || !w.towards) {
                    return false;
                }
            }
        }
        let accepted =
            self.geometry(this).kind.0 == STAR || self.lc_support_like(other) || w.flags.a_g.contains(&other);
        if !accepted {
            return false;
        }
        if w.flags.a_d.insert(d) {
            if self.d_directed(d) {
                w.stacks.d.push(d);
            } else {
                w.stacks.v.push(VNode::D(d));
            }
            if self.is_a_minimum(d) {
                not_ported(
                    "d_hit of DCM2_last_chance_data of a minimum d node (the drag mode)",
                    0x67_5e20,
                    "N.6 (part b)",
                );
            }
        }
        true
    }

    /// Stop for a d node of a class whose slots 82, 106, 119, 122, and 279 are not measured. The measured classes
    /// (read with `gdb` in the vtables): `DCM2_d_node`, `DCM2_copy_d_node`, `DCM2_renormalise_d_node`, and
    /// `DCM2_equal_distance_d_node`. `DCM2_directed_d_node` replaces only slot 166 (refer to [`Self::d_directed`]).
    /// The other classes: a midpoint or a symmetric d node (a star), a `DCM2_directed_support_d_node`, and a d node
    /// with a third geometry that is not an EQUAL_DISTANCE. `function` and `address` name the stop. O(1).
    pub(super) fn lc_d_walk_class(&self, d: Id<DNode>, function: &str, address: u32) {
        let node = &self.d_nodes[d];
        let other = node.star.is_some()
            || matches!(node.directed_class, Some(DirectedClass::Support { .. }))
            || (node.extra.iter().any(Option::is_some) && node.kind != ConstraintKind::EQUAL_DISTANCE);
        if other {
            not_ported(function, address, "N.6 (part b)");
        }
    }

    /// Slot 58 (`computing_object_type`) of a g node: 5 for a resolved set (0x9136c0), 7 for a ladder resolved set
    /// (0xae7ee0), else slot 58 of the computing object (+304) of the base (0x5e5380), or 0 with no computing object.
    /// Slot 58 of a numeric node (`DCM2_numerical_g_node`, 0x361190) gives 3. O(1).
    ///
    /// # Panics
    ///
    /// For a computing object that is not a resolved set or a numeric node (task N.6, part b).
    fn lc_computing_object_type(&self, g: Id<GNode>) -> i32 {
        if self.g_nodes[g].set.is_some() {
            return 5;
        }
        if self.g_nodes[g].ladder_set.is_some() {
            return 7;
        }
        if self.g_nodes[g].subdiagram.is_some() {
            return 3;
        }
        match self.g_nodes[g].computing_object {
            None => 0,
            Some(object) if self.g_nodes[object].set.is_some() => 5,
            Some(object) if self.g_nodes[object].subdiagram.is_some() => 3,
            Some(_) => not_ported(
                "computing_object_type of a computing object that is not a resolved set",
                0x5e_5380,
                "N.6 (part b)",
            ),
        }
    }

    /// `DCM2_lc_util::direction_irrelevant(h, C, star)` (0x675540): `true` if the direction of the d node does not
    /// limit the walk. `DCM2_last_chance_data::d_hit` gives `star` = `false`, and `DCM2_lc_query_dep_data::d_hit`
    /// gives `true`. O(1).
    ///
    /// A renormalised d node, a d node with the flag C (+20680, which `flag_sympatt_res_sets` gives to no d node in
    /// the port), a d node that defines its equal size, and a d node whose equal size has no defining hes node give
    /// `true`. With `star`, an other node of the type 15 (a star) gives `true`. Then the position-only partners (slot
    /// 59) and bit 0 of +296 with two equal sizes (slot 266) give `true`. `my_set` is null in the port. A fixed end on
    /// the passive side gives `false`. At last a node with a computing object type from 1 thru 7, but not 4, gives
    /// `true`, and the partial resolve nodes (+464, null in the port) give `false`.
    ///
    /// # Panics
    ///
    /// With `star`, for an other node of the type 15: no scenario measured the query walk to a star (task N.6, part
    /// b).
    pub(super) fn lc_direction_irrelevant(&self, h: Id<Bond>, star: bool) -> bool {
        let d = self.bonds[h].d_node;
        if self.d_directed(d) || self.lc_defining_equal_size(d) {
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
            not_ported(
                "direction_irrelevant of the query walk to a star",
                0x67_55de,
                "N.6 (part b)",
            );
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
    /// A node with a computing object type from 1 thru 3 goes to the type-3 test. Bit 17 of +296 gives `true`. The
    /// computing object type 5 of one node gives `!strict` (0x675411). Measured with `gdb` in `x2_comsol_polygon`
    /// (step 633, the query walk from the node 7 in `build`): the EQUAL_DISTANCE d node 53 from 7 to 5, with two
    /// passive bonds, gives 1 without `strict`.
    ///
    /// # Panics
    ///
    /// For the computing object types 3, 6, and 11, and for a d node that defines its equal size (the byte +32 of the
    /// equal handler): task N.6, part b.
    pub(super) fn lc_double_passive_allowed(&self, h: Id<Bond>, strict: bool) -> bool {
        let d = self.bonds[h].d_node;
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let (t1, t2) = (
            self.lc_computing_object_type(this),
            self.lc_computing_object_type(other),
        );
        if (1..=3).contains(&t1) || (1..=3).contains(&t2) {
            // LABEL_4: an end with the type 3 gives slot 130 (`star_node`), which only a star node can give.
            let star = |g: Id<GNode>| self.g_nodes[g].star.is_some() || self.g_nodes[g].rigid_star.is_some();
            if (t1 == 3 && star(this)) || (t2 == 3 && star(other)) {
                not_ported(
                    "double_passive_allowed of the computing object type 3 on a star (slot 130)",
                    0x67_52c0,
                    "N.6 (part b)",
                );
            }
            return false;
        }
        if self.d_nodes[d].flags & D_BIT_17 != 0 {
            return true;
        }
        if t1 == 5 || t2 == 5 {
            return !strict;
        }
        if t1 == 6 || t2 == 6 || t1 == 11 || t2 == 11 {
            not_ported(
                "double_passive_allowed of the computing object types 6 and 11",
                0x67_52c0,
                "N.6 (part b)",
            );
        }
        if self.lc_defining_equal_size(d) && self.an_internal_equal_dimension(d) {
            not_ported(
                "double_passive_allowed of a defining equal dimension (the handler byte +32)",
                0x67_52c0,
                "N.6 (part b)",
            );
        }
        false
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
