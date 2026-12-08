//! The last chance: `DCM2_last_chance_subdiag` (constructor 0x676810, `execute` 0x67c830, destructor 0x676cf0).
//!
//! `try_last_chance` (0x64ab50) makes a last-chance subdiagram on the stack for a node that failed in the walk, and
//! calls `execute`. `execute` collects the failed node (the root, +3680) and its neighbourhood into stacks, and then
//! solves the stacks numerically. The port has the path up to `compute` (0x678490) of the first collect:
//!
//! 1. `add_internal_bonds` (0x678f70) and `flag_sympatt_res_sets` (0x677500). In the slice, `add_internal_bonds`
//!    does nothing (measured: the stack +8936 stays empty, also for the renormalised d nodes and the split markers of
//!    `x2_comsol_polygon`). `flag_sympatt_res_sets` gives the flag C to the support d nodes of the ladder resolved sets.
//! 2. `collect` (0x67b480): `enter_lc_subdiag` (g node slot 221) of the root, then `add_supports` (0x66f690).
//! 3. `add_supports`: `lc_stack_immediate_supports` (g node slot 219) of each new member, then `wont_solve` (0x66f2f0)
//!    in the first collect. A `wont_solve` that gives `true` stops the collect, and `execute` gives the code 3.
//! 4. The copies of the four stacks, and `add_dependants` (0x6701f0) one or two times (the submodule
//!    `dependants`), `constrain_circle_radii` (0x67af30), and the stop byte of the result.
//! 5. `DCM2_lc_sub_dependants::build` (0x671b30, the submodule `build`): the new stacks without the nodes that the
//!    subdiagram does not solve.
//! 6. `process` (0x67a4b0, the submodule `process`): the stacks of the records of the subdiagram.
//! 7. `flag_extra` (0x66fb30) and the arrays of the subdiagram (`initialise_arrays`, 0xaa67c0).
//! 8. In `execute`: the count of the members that are not identical, `estimate_size` (0xac2a30), and
//!    `re_order_nodes` (0xaa94b0) with "use best code".
//! 9. `compute` (0x678490, the submodule `compute`): `DCM2_subdiagram::compute` with slot 6 of the subdiagram
//!    (`lc_modify_transforms`, 0x679c70, the submodule `modify`), the tests `satisfied` of the v records, and
//!    `set_increm` (0x677ed0, the submodule `increm`).
//! 10. The loop of `execute` goes to the next collect, or after a solve to the end of `execute` (the submodule
//!     `tail`): `erase_radius_garbage`, `DCM2_lc_sub_dependants::compute`, and `lc_compute_flagged`.
//!
//! The port keeps the subdiagram as a [`LastChance`] value. The original flags (the auto-reset flag +17416) and
//! stacks are fields of the value, thus the drop of the value is the flag reset of the destructor. The destructor
//! also pops seven stacks: the flagged nodes (+11048), the internal bonds (+8936), the stacks +13160 and +14216, the
//! bonds to activate (+15272) and to passify (+17384), and the ap nodes to activate (+16328). On the path of the port
//! the seven stacks are empty (measured with `gdb` on `o4_not_consistent` and `c8_over_defined`).

use std::collections::BTreeSet;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

pub use self::dependants::{LcCf, LcFlags, LcStacks};
use self::drag::MD_CIRCLE;
pub use self::process::LcRecords;
use super::subdiagram::{NumericG, NumericV, Subdiagram, VRecord};
use crate::construct::geometry::{BondGeometry, ViewContext};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::view::ApplyState;
use crate::system::directed::DirectedClass;
use crate::system::e_node::ENode;
use crate::system::nodes::{Bond, DNode, FixedState, GNode, RNode, RadiusBond, VNode};
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

/// The node status `RESOLVED` (11)
const RESOLVED: i32 = 11;
/// The geometry type 15 (a star): `d_towards_this` points a bond to it
const STAR: i32 = 15;
/// The geometry type 23 (`DCM2_resolved_set`): `DCM2_g_node::ok_for_last_chance_subdiag` (0x671670) rejects it
const RESOLVED_SET: i32 = 23;
/// The start value of the cost limit (+26060)
const COST_LIMIT: i32 = 2_000_000;
/// The geometry type 2 (a circle): `constrain_circle_radii` reads only such nodes
const CIRCLE: i32 = 2;
/// The geometry type 12, which `constrain_circle_radii` reads as a circle
const TYPE_12: i32 = 12;
/// The geometry type 10 of a set: a split child in such a set stops `constrain_circle_radii`
const SET_TYPE_10: i32 = 10;
/// The geometry type 22 (a chain, `DCM2_chain_g_node`): `collect` sets the stop byte of the result for it
const CHAIN: i32 = 22;
/// Bit 0 of the d node flag word +296: the d node is an identity (`set_flag_on_identicals`, 0x5efc50)
const D_IDENTITY: u32 = 1;

/// Stop for a function that this port does not have yet.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// `DCM2_LC_return`: the 12 bytes at rsp+0x14 of `try_last_chance` (0x64ab50). `try_last_chance` writes the count 0,
/// the code 3, and the byte 0 before the first `execute`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LcReturn {
    /// The dword +0: the collect count at the start of `execute`. A failed `DCM2_lc_sub_dependants::compute` writes
    /// the loop count into it.
    pub count: i32,
    /// The dword +4, the result: 0 is a solve, 1 is a failure of the dependants, 2 is a failure of
    /// `lc_compute_flagged` or of the subdiagram compute, and 3 is no subdiagram
    pub code: i32,
    /// The byte +8: a value that is not 0 stops the second `execute` after the code 1
    pub stop: bool,
}

impl Default for LcReturn {
    fn default() -> Self {
        Self {
            count: 0,
            code: 3,
            stop: false,
        }
    }
}

/// The data of a `DCM2_last_chance_subdiag` that the port uses (constructor 0x676810).
///
/// Each stack of the original pushes at its top. The port pushes at the end of each `Vec`, thus the last item is the
/// top, and the item i from the top is the item `len − 1 − i`.
#[derive(Debug)]
pub struct LastChance {
    /// The failed node (+3680)
    pub root: Id<GNode>,
    /// The members (the stack +3688): the g nodes that the subdiagram solves
    pub members: Vec<Id<GNode>>,
    /// The fixed supports (the stack +4744)
    pub fixed: Vec<Id<GNode>>,
    /// The v nodes (the stack +5800): the d nodes that are not renormalised, the r nodes of the radius bonds, and the
    /// e nodes of the active cf nodes (`DCM2_e_node::lc_stack_as_support`, 0x6714a0)
    pub dimensions: Vec<VRecord>,
    /// The renormalised d nodes (the stack +6856): `DCM2_v_node::lc_stack_as_support` (0x66d580) pushes slot 65
    /// (`actual_d_node`) of a renormalised d node there, not onto the stack +5800
    pub renormalised: Vec<Id<DNode>>,
    /// The g nodes with the flag of the auto-reset flag +17416
    pub flagged_g: Vec<Id<GNode>>,
    /// The d nodes with the flag of the auto-reset flag +17416
    pub flagged_d: Vec<Id<DNode>>,
    /// The collect count (+21760)
    pub collects: i32,
    /// The member count at the last `add_supports` (+21764)
    pub stacked: i32,
    /// The drag minimum-distance mode (+26056). The constructor writes 0.
    pub drag_mode: i32,
    /// The cost limit (+26060). The constructor writes 2000000.
    pub cost_limit: i32,
    /// The cost (+26064). `execute` writes 0.
    pub cost: i32,
    /// The byte of the collect argument +0 (`execute` rsp+0xA0): a support was added
    pub added: bool,
    /// The byte of the collect argument +16 (`execute` rsp+0x9E): an artificially fixed support was added
    pub artificial_support: bool,
    /// The byte of the collect argument +8: the first pass of the loop of `execute`
    pub first: bool,
    /// The byte of the collect argument +40 (`execute` rsp+0x9F). `execute` writes 0, and only the steps of task
    /// N.6, part b, write it.
    pub repeat: bool,
    /// The g nodes of the auto-reset flag `fl_dragged` of `execute` (rsp+0x4E0). Only a drag adds nodes.
    pub dragged: Vec<Id<GNode>>,
    /// The `DCM2_subdiagram` part of the object (+0). The constructor calls `DCM2_subdiagram(system, root, false)`
    /// (0xabd7d0), thus the seed (+40) is the root. The first `enter_lc_subdiag` (slot 221) writes the seed again: the
    /// root, or the node of the first support of a resolved set. `collect` writes the arrays of the records
    /// (`initialise_arrays`, 0xaa67c0).
    pub sub: Subdiagram,
    /// The nodes of the stack +11048 with the flag +18496: `flag_extra` (0x66fb30) pushes the split markers whose
    /// child or parent must move again, and `execute` gives the stack to `lc_compute_flagged` (0x671790) after the
    /// solve. The last item is the top.
    pub extra: Vec<Id<GNode>>,
    /// The stack of the members (+24944) that `compute` (0x678490) fills from the g record 0. The last item is the
    /// top. `lc_modify_transforms`, `set_increm`, and the t statuses read it from the top.
    pub member_stack: Vec<Id<GNode>>,
    /// The stack of the v nodes (+23888) that `compute` (0x678490) fills from the v record 0, also the e records. The
    /// last item is the top. `activate_passive` and `passify_active` read it from the top.
    pub v_stack: Vec<VRecord>,
    /// The byte +21768: a walk of `add_dependants` went to a split child, a split parent, or a renormalised partner.
    /// The constructor writes 0.
    pub flag_21768: bool,
    /// The byte +21769: a walk of `add_dependants` went to a node of a split. Then the walks also follow the d nodes
    /// that point to the walked node, and `collect` calls `add_dependants` a second time. The constructor writes 0.
    pub flag_21769: bool,
    /// The byte +21770: `execute` sets it for an inequality variable of the fixed records. The constructor writes 0.
    pub flag_21770: bool,
    /// The stack of the sub-dependants (`DCM2_lc_sub_dependants` at +21776, the stack +0 thru +1055): the nodes that
    /// the subdiagram does not solve, and that `DCM2_lc_sub_dependants::compute` (0x673760) computes after the
    /// solve. Each node of the stack has the flag +1056 of the object, and no other node has it.
    pub sub_dependants: Vec<Id<GNode>>,
    /// The r nodes with the flag of the auto-reset flag +17416
    pub flagged_r: Vec<Id<RNode>>,
    /// The g nodes with the auto-reset flag +19600: `compute` (0x678490) gives it to the two ends of a d node of the
    /// type 7 whose circle root changes. `lc_modify_transforms` reads its bits (+19608).
    pub circle_roots: Vec<Id<GNode>>,
    /// The stack of the cf nodes (+26000) that `compute` (0x678490) fills from the cf lists (+344) of the members:
    /// the member and its cf node. The last item is the top. `activate_passive` and `passify_active` read it from
    /// the top.
    pub cf_stack: Vec<(Id<GNode>, LcCf)>,
    /// The e nodes with the flag of the auto-reset flag +17416
    pub flagged_e: Vec<Id<ENode>>,
    /// The d nodes with the flag C (the auto-reset flag +20680): `flag_sympatt_res_sets` (0x677500) gives it to the
    /// d nodes of the supports of each ladder resolved set. `direction_irrelevant` (0x675540) reads it.
    pub sympatt: BTreeSet<Id<DNode>>,
    /// The r node +3672: `constrain_circle_radii` (0x67af30) makes it for the one circle whose radius is free, and
    /// `erase_radius_garbage` (0x66ed90) deletes it. The constructor writes null.
    pub radius: Option<Id<RNode>>,
    /// The stack +13160: the new points of the drag mode 2 (`add_drag_partner` and `change_drag_partner_bond`). The
    /// destructor erases them (slot 21) from the top. The last item is the top.
    pub new_g: Vec<Id<GNode>>,
    /// The stack +14216: the new d nodes of the drag mode 2 (the minimum d nodes and the constraints of the new
    /// points). The destructor deletes the minimum-distance configurations of their ends and erases them (slot 21)
    /// from the top, before the new points. The last item is the top.
    pub new_d: Vec<Id<DNode>>,
    /// The stack +15272: the bonds that `change_drag_partner_bond` passifies. The destructor activates them from the
    /// top. The last item is the top.
    pub to_activate: Vec<Id<Bond>>,
    /// The stack +16328: the radius bonds that `add_drag_partner` passifies. The destructor activates them
    /// (`DCM2_ap_node::activate`) from the top. The last item is the top.
    pub radius_to_activate: Vec<Id<RadiusBond>>,
    /// The stack +17384: the passive bonds of inequalities that `reactivate_passive_inequalities` (0x66b550)
    /// activates. The destructor passifies them from the top. The last item is the top.
    pub to_passify: Vec<Id<Bond>>,
    /// The dword +64 of the collect argument (`execute` rsp+0x0, the low dword of `inserted`): the step of the drag
    /// mode 2. `execute` writes 1 with the drag mode 2, and increments it after each compute that fails.
    pub drag_step: i32,
    /// The count of the dragged nodes (`fl_dragged`) when `execute` writes the drag mode 2 (`v71`). A drag step
    /// that is more than this count stops `execute` with the code 3.
    pub drag_count: i32,
    /// The byte +40 of the argument that `add_supports` (0x66f690) makes for each member: 0 at the start of each
    /// slot 219 call. Only the branch of the circle configuration of `lc_stack_immediate_supports` (0x674a10)
    /// writes it.
    pub support_all_fixed: bool,
}

impl LastChance {
    /// `DCM2_last_chance_subdiag::DCM2_last_chance_subdiag(system, node)` (0x676810): empty stacks and flags, the
    /// root at +3680, the collect counts 0, and the cost limit 2000000.
    #[must_use]
    pub const fn new(root: Id<GNode>) -> Self {
        Self {
            root,
            sub: Subdiagram::new_last_chance(root),
            extra: Vec::new(),
            member_stack: Vec::new(),
            v_stack: Vec::new(),
            members: Vec::new(),
            fixed: Vec::new(),
            dimensions: Vec::new(),
            renormalised: Vec::new(),
            flagged_g: Vec::new(),
            flagged_d: Vec::new(),
            collects: 0,
            stacked: 0,
            drag_mode: 0,
            cost_limit: COST_LIMIT,
            cost: 0,
            added: false,
            artificial_support: false,
            first: true,
            repeat: false,
            dragged: Vec::new(),
            flag_21768: false,
            flag_21769: false,
            flag_21770: false,
            sub_dependants: Vec::new(),
            flagged_r: Vec::new(),
            circle_roots: Vec::new(),
            cf_stack: Vec::new(),
            flagged_e: Vec::new(),
            sympatt: BTreeSet::new(),
            radius: None,
            new_g: Vec::new(),
            new_d: Vec::new(),
            to_activate: Vec::new(),
            radius_to_activate: Vec::new(),
            to_passify: Vec::new(),
            drag_step: 0,
            drag_count: 0,
            support_all_fixed: false,
        }
    }

    /// The member i from the top of the stack +3688.
    fn member_from_top(&self, i: usize) -> Id<GNode> {
        self.members[self.members.len() - 1 - i]
    }

    /// `true` if `g` has the flag +17416. O(n) in the flagged g nodes.
    fn g_flagged(&self, g: Id<GNode>) -> bool {
        self.flagged_g.contains(&g)
    }

    /// `true` if `d` has the flag +17416. O(n) in the flagged d nodes.
    fn d_flagged(&self, d: Id<DNode>) -> bool {
        self.flagged_d.contains(&d)
    }
}

/// The argument `DCM2_lc_gn_supports_arg` of slot 219 (`lc_stack_immediate_supports`) and of the slots
/// `lc_stack_as_support` of the g nodes (slot 220) and of the d nodes (slot 120): the flag (+0), the four stacks
/// (+8 thru +32), the byte +40, the byte `added` (+48), the first pass (+56), the artificial support (+64), and the
/// root (+72).
pub(super) trait SupportArg {
    /// `true` if `g` has the flag (+0)
    fn g_flagged(&self, g: Id<GNode>) -> bool;
    /// `true` if `d` has the flag (+0)
    fn d_flagged(&self, d: Id<DNode>) -> bool;
    /// The flag (+0) on `g`
    fn flag_g(&mut self, g: Id<GNode>);
    /// The flag (+0) on `d`
    fn flag_d(&mut self, d: Id<DNode>);
    /// `true` if `r` has the flag (+0)
    fn r_flagged(&self, r: Id<RNode>) -> bool;
    /// The flag (+0) on `r`
    fn flag_r(&mut self, r: Id<RNode>);
    /// A push onto the stack of the members (+8)
    fn push_member(&mut self, g: Id<GNode>);
    /// `true` if `e` has the flag (+0)
    fn e_flagged(&self, e: Id<ENode>) -> bool;
    /// The flag (+0) on `e`
    fn flag_e(&mut self, e: Id<ENode>);
    /// A push onto the stack of the v nodes (+16)
    fn push_dimension(&mut self, v: VRecord);
    /// A push onto the stack of the renormalised d nodes (+24)
    fn push_renormalised(&mut self, d: Id<DNode>);
    /// A push onto the stack of the fixed supports (+32), and the byte at the pointer +64 with `af`
    fn push_fixed(&mut self, g: Id<GNode>, af: bool);
    /// The byte at the pointer +48 becomes 1
    fn set_added(&mut self);
    /// The byte +40: each support that is not a star or an equal size goes onto the fixed stack
    fn all_fixed(&self) -> bool;
    /// A write of the byte +40
    fn set_all_fixed(&mut self, all: bool);
    /// The root (+72) and the first pass (+56)
    fn root_and_first(&self) -> (Id<GNode>, bool);
    /// The g nodes of the auto-reset flag `fl_dragged` (the pointer +80) and the drag mode (the dword at the pointer
    /// +88, the subdiagram +26056)
    fn drag(&mut self) -> (&mut Vec<Id<GNode>>, &mut i32);
}

/// The argument of `add_supports` (0x66f690): the stacks and the flag +17416 of the subdiagram, and the byte +40 is 0.
impl SupportArg for LastChance {
    fn g_flagged(&self, g: Id<GNode>) -> bool {
        Self::g_flagged(self, g)
    }
    fn d_flagged(&self, d: Id<DNode>) -> bool {
        Self::d_flagged(self, d)
    }
    fn flag_g(&mut self, g: Id<GNode>) {
        self.flagged_g.push(g);
    }
    fn flag_d(&mut self, d: Id<DNode>) {
        self.flagged_d.push(d);
    }
    fn r_flagged(&self, r: Id<RNode>) -> bool {
        self.flagged_r.contains(&r)
    }
    fn flag_r(&mut self, r: Id<RNode>) {
        self.flagged_r.push(r);
    }
    fn e_flagged(&self, e: Id<ENode>) -> bool {
        self.flagged_e.contains(&e)
    }
    fn flag_e(&mut self, e: Id<ENode>) {
        self.flagged_e.push(e);
    }
    fn push_member(&mut self, g: Id<GNode>) {
        self.members.push(g);
    }
    fn push_dimension(&mut self, v: VRecord) {
        self.dimensions.push(v);
    }
    fn push_renormalised(&mut self, d: Id<DNode>) {
        self.renormalised.push(d);
    }
    fn push_fixed(&mut self, g: Id<GNode>, af: bool) {
        self.fixed.push(g);
        self.artificial_support |= af;
    }
    fn set_added(&mut self) {
        self.added = true;
    }
    fn all_fixed(&self) -> bool {
        self.support_all_fixed
    }
    fn set_all_fixed(&mut self, all: bool) {
        self.support_all_fixed = all;
    }
    fn root_and_first(&self) -> (Id<GNode>, bool) {
        (self.root, self.first)
    }
    fn drag(&mut self) -> (&mut Vec<Id<GNode>>, &mut i32) {
        (&mut self.dragged, &mut self.drag_mode)
    }
}

/// The argument of `add_fixed_supports` (0x66f8e0): the four stacks of `collect` and its flag A, the byte +40 is 1,
/// and the pointers +48 (a local byte) and +64 (null) do not reach the subdiagram. The pointers +80 and +88 are the
/// collect argument +48 and +56: `fl_dragged` and the drag mode of the subdiagram.
struct FixedSupportArg<'a> {
    /// The byte +40: 1 at the start of each slot 219 call (`add_fixed_supports` makes a new argument for each node)
    all_fixed: bool,
    /// The stacks of `collect`
    stacks: &'a mut LcStacks,
    /// The flag A of `collect`
    flags: &'a mut LcFlags,
    /// The root (+72, the subdiagram +3680)
    root: Id<GNode>,
    /// The first pass (+56, the collect argument +8)
    first: bool,
    /// The g nodes of `fl_dragged` (+80)
    dragged: &'a mut Vec<Id<GNode>>,
    /// The drag mode (+88)
    drag_mode: &'a mut i32,
}

impl SupportArg for FixedSupportArg<'_> {
    fn g_flagged(&self, g: Id<GNode>) -> bool {
        self.flags.a_g.contains(&g)
    }
    fn d_flagged(&self, d: Id<DNode>) -> bool {
        self.flags.a_d.contains(&d)
    }
    fn flag_g(&mut self, g: Id<GNode>) {
        self.flags.a_g.insert(g);
    }
    fn flag_d(&mut self, d: Id<DNode>) {
        self.flags.a_d.insert(d);
    }
    fn r_flagged(&self, r: Id<RNode>) -> bool {
        self.flags.a_r.contains(&r)
    }
    fn flag_r(&mut self, r: Id<RNode>) {
        self.flags.a_r.insert(r);
    }
    fn e_flagged(&self, e: Id<ENode>) -> bool {
        self.flags.a_e.contains(&e)
    }
    fn flag_e(&mut self, e: Id<ENode>) {
        self.flags.a_e.insert(e);
    }
    fn push_member(&mut self, g: Id<GNode>) {
        self.stacks.g.push(g);
    }
    fn push_dimension(&mut self, v: VRecord) {
        self.stacks.v.push(v);
    }
    fn push_renormalised(&mut self, d: Id<DNode>) {
        self.stacks.d.push(d);
    }
    fn push_fixed(&mut self, g: Id<GNode>, af: bool) {
        let _ = af;
        self.stacks.fixed.push(g);
    }
    fn set_added(&mut self) {}
    fn all_fixed(&self) -> bool {
        self.all_fixed
    }
    fn set_all_fixed(&mut self, all: bool) {
        self.all_fixed = all;
    }
    fn root_and_first(&self) -> (Id<GNode>, bool) {
        (self.root, self.first)
    }
    fn drag(&mut self) -> (&mut Vec<Id<GNode>>, &mut i32) {
        (&mut *self.dragged, &mut *self.drag_mode)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_last_chance_subdiag::execute(normal, prop, incremental, first, result)` (0x67c830) on a new subdiagram
    /// for the failed node `root`, then the destructor (0x676cf0). O(n) in the nodes of the partition.
    ///
    /// The steps: `add_internal_bonds`, `flag_sympatt_res_sets`, the auto-reset flag `fl_dragged`, the cost 0, and the
    /// loop of the collects. A cost limit less than 0 or a collect that gives `false` writes the code 3.
    ///
    /// Each pass of the loop (the index `pass`, from 0) does a collect. Then:
    ///
    /// 1. A pass after the first one whose collect added nothing goes to [`Self::lc_quiet_pass`]: `None` gives the
    ///    code 3. Else LABEL_72: `erase_radius_garbage` ([`Self::lc_erase_radius_garbage`]), the code 3 if the cost
    ///    (+26064) is more than the cost limit (+26060), and the next pass with the collect argument byte +24 of the
    ///    result.
    /// 2. The count of the members that are not identical ([`Self::lc_identical_members`]). A count of more than 250
    ///    gives the code 3.
    /// 3. If the counts of the g records or the v records are not the counts of the last pass that went to LABEL_17
    ///    (0 and 0 at the start), the compute occurs if the start count of `result` is not more than `pass`, and if
    ///    the v records are not more or the cost is not more than half the cost limit. If only the count of the fixed
    ///    records changed, the compute occurs if the start count is not more than `pass`. With the same three
    ///    counts, LABEL_72 and the next pass with no byte +24 (the drag mode 2: refer to [`Self::lc_execute`]).
    /// 4. A compute with no g record does not occur. The compute: `estimate_size`, `re_order_nodes` if the manager
    ///    globals byte +19 ("use best code") is set, and `compute` (0x678490). The result 2 gives the code 3. The
    ///    result 0 gives [`Self::lc_execute_solved`] after `erase_radius_garbage`. The result 3 gives the code 3 if
    ///    the cost is more than the cost limit, and else LABEL_17.
    /// 5. With no compute or the result 1 (LABEL_15): `erase_radius_garbage`, the code 3 if the cost limit is less
    ///    than the cost, and else LABEL_17: the three counts are kept, and the next pass with no byte +24.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the two calls of `try_last_chance` at the aborts 3401 and
    /// 3505, and the two calls at the aborts 4046 and 4692): each `execute` does one collect and one `compute`. The
    /// byte +19 is 0, thus `re_order_nodes` does not occur. The first `execute` has the arguments (0, 1, 0, 1), and
    /// the second one (1, 1, 0, 1).
    ///
    /// # Panics
    ///
    /// Where the collect, `compute`, and the steps after the compute panic.
    ///
    /// The destructor removes the new nodes of the drag mode 2 ([`Self::lc_destroy_drag`]).
    pub(crate) fn last_chance_execute(
        &mut self,
        p: Id<Partition>,
        root: Id<GNode>,
        flags: [bool; 4],
        result: &mut LcReturn,
    ) {
        self.note_subdiagram();
        let mut lc = LastChance::new(root);
        // The base constructor (0xabd7d0) reads the byte +388 (`Subdiagram::with_simplex`).
        lc.sub.linear_inequalities = self.simplex();
        lc.sub.partition = Some(p);
        self.lc_execute(p, &mut lc, flags, result);
        self.lc_destroy_drag(&mut lc);
    }

    /// The body of `execute` (0x67c830) on the last chance `lc`. Refer to [`Self::last_chance_execute`]. O(n) in the
    /// nodes of the partition for each pass.
    ///
    /// With the drag mode 2 (+26056), the pass with the same three counts goes to the compute if the start count of
    /// `result` is not more than `pass`, and else to LABEL_64. A pass with no compute or the compute result 1 also
    /// goes to LABEL_64: the drag step increments, and a step that is more than the count of the dragged nodes
    /// gives the code 3 after `erase_radius_garbage`. Else LABEL_16: `erase_radius_garbage`, the code 3 if the cost
    /// limit is less than the cost, and the next pass with the three counts kept (LABEL_17).
    ///
    /// # Panics
    ///
    /// Where the collect, `compute`, and the steps after the compute panic.
    fn lc_execute(&mut self, p: Id<Partition>, lc: &mut LastChance, flags: [bool; 4], result: &mut LcReturn) {
        self.lc_add_internal_bonds(p);
        self.lc_flag_sympatt_res_sets(p, lc);
        let start = result.count;
        lc.cost = 0;
        if lc.cost_limit < 0 {
            result.code = 3;
            return;
        }
        let [normal, propagate, incremental, build] = flags;
        // The loop index (v12), the collect argument byte +24 (v13), and the record counts of the last pass that
        // went to LABEL_17 (v60, v67, and v68).
        let (mut pass, mut reset) = (0, false);
        let mut last = (0, 0, 0);
        loop {
            lc.added = false;
            if !self.lc_collect(p, lc, build, reset, result) {
                result.code = 3;
                return;
            }
            let quiet = pass != 0 && !lc.added;
            if quiet {
                let Some(next) = self.lc_quiet_pass(lc, reset) else {
                    result.code = 3;
                    self.lc_erase_radius_garbage(lc);
                    return;
                };
                self.lc_erase_radius_garbage(lc);
                if lc.cost_limit < lc.cost {
                    result.code = 3;
                    return;
                }
                pass += 1;
                reset = next;
                continue;
            }
            if self.lc_identical_members(lc) > 250 {
                result.code = 3;
                self.lc_erase_radius_garbage(lc);
                return;
            }
            let counts = (
                lc.sub.g.len(),
                lc.sub.v.len() + lc.sub.equations.len(),
                lc.sub.fixed.len(),
            );
            let compute = if counts.0 != last.0 || counts.1 != last.1 {
                start <= pass && (last.1 >= counts.1 || lc.cost <= lc.cost_limit / 2)
            } else if counts.2 != last.2 || lc.drag_mode == 2 {
                start <= pass
            } else {
                // LABEL_72
                self.lc_erase_radius_garbage(lc);
                if lc.cost_limit < lc.cost {
                    result.code = 3;
                    return;
                }
                pass += 1;
                reset = false;
                continue;
            };
            if compute && counts.0 != 0 {
                self.estimate_size_in_view_mode(&mut lc.sub);
                if self.globals.use_best_code {
                    self.re_order_nodes(&mut lc.sub);
                }
                let computed = self.lc_compute(p, lc, normal, propagate, incremental);
                if computed == 2 {
                    result.code = 3;
                    self.lc_erase_radius_garbage(lc);
                    return;
                }
                if computed != 1 {
                    self.lc_erase_radius_garbage(lc);
                    if computed == 0 {
                        self.lc_execute_solved(p, lc, [normal, incremental], pass, result);
                        return;
                    }
                    if lc.cost > lc.cost_limit {
                        result.code = 3;
                        return;
                    }
                    last = counts;
                    pass += 1;
                    reset = false;
                    continue;
                }
            }
            // LABEL_15, and LABEL_64 with the drag mode 2
            if lc.drag_mode == 2 {
                lc.drag_step += 1;
                if lc.drag_step > lc.drag_count {
                    self.lc_erase_radius_garbage(lc);
                    result.code = 3;
                    return;
                }
            }
            // LABEL_16
            self.lc_erase_radius_garbage(lc);
            if lc.cost_limit < lc.cost {
                result.code = 3;
                return;
            }
            last = counts;
            pass += 1;
            reset = false;
        }
    }

    /// A pass of the loop of `execute` (0x67c830, decompiled lines 153 thru 207) after the first pass, whose collect
    /// added nothing. The result is the collect argument byte +24 of the next pass (`v15`), or `None` for the code 3
    /// (LABEL_62). `reset` is the byte +24 of this pass (`v13`). O(f) in the fixed records.
    ///
    /// 1. In the first pass mode (the collect argument +8) with an artificially fixed support (the byte +16), the mode
    ///    ends, and the next collect gets the byte +24.
    /// 2. Else, with the drag mode not 0, no dragged node, or no `last_chance_solve_drag` (option 10080) of the value
    ///    2 and a manager that is not configuring: with the byte +21770 set, or with no fixed record whose variable g
    ///    node (slot 309) is an inequality variable that is not unmovable and not `lc_fixed`, the result is `None`.
    ///    Else the byte +21770 becomes 1, and the next collect gets the byte +24 (`v15` is the result 1 of
    ///    `inequality_variable`, 0xb7e380). Slot 309 (vtable offset 2472) is `variable_g`: the node itself for a
    ///    public variable, else null.
    /// 3. Else (the drag mode 0, a dragged node, and the option or a configuring manager): the drag mode becomes 2,
    ///    the drag step (the collect argument dword +64) becomes 1, and the count of the dragged nodes goes into the
    ///    drag count (`v71`). The next collect gets the byte +24 of this pass. Slot 21 of the manager
    ///    (`configuring_state`) is the base function in the port.
    fn lc_quiet_pass(&self, lc: &mut LastChance, reset: bool) -> Option<bool> {
        /// `last_chance_solve_drag` (`FRESOLVE_NOT_CONSISTENT_DRAG`)
        const SOLVE_DRAG: i32 = 10080;
        if lc.first && lc.artificial_support {
            lc.first = false;
            return Some(true);
        }
        if lc.drag_mode == 0 && !lc.dragged.is_empty() && self.globals.options.get(SOLVE_DRAG) == 2 {
            lc.drag_step = 1;
            lc.drag_mode = 2;
            lc.drag_count = i32::try_from(lc.dragged.len()).expect("the count of fl_dragged fits an i32");
            return Some(reset);
        }
        if lc.flag_21770 {
            return None;
        }
        let movable_inequality = lc.sub.fixed.iter().any(|r| {
            let v = r.node;
            self.is_public_variable(v) && self.inequality_variable(v) && !self.lc_fixed(v)
        });
        if !movable_inequality {
            return None;
        }
        lc.flag_21770 = true;
        Some(true)
    }

    /// The count of `execute` (0x67c830, decompiled lines 209 thru 235): each g record from the record 0 whose node
    /// has no flag increments the count, and `set_flag_on_identicals(flag, null, null, false)` (0x5efc50) gives the
    /// flag to the node and to its identicals. Thus the count is the number of members that are not identical. O(n +
    /// b) in the members and their bonds.
    fn lc_identical_members(&self, lc: &LastChance) -> i32 {
        let mut flag = BTreeSet::new();
        let mut count = 0;
        for r in &lc.sub.g {
            if !flag.contains(&r.node) {
                count += 1;
                self.lc_set_flag_on_identicals(r.node, None, &mut flag);
            }
        }
        count
    }

    /// `DCM2_g_node::set_flag_on_identicals(flag, null, from, false)` (0x5efc50): a node with no flag gets the flag.
    /// Then each active bond of the node from the head, other than `from`, whose d node has the identity bit (bit 0 of
    /// +296) gives the call to its other node if that node has no flag. O(n + b) in the identicals.
    pub(crate) fn lc_set_flag_on_identicals(
        &self,
        g: Id<GNode>,
        from: Option<Id<Bond>>,
        flag: &mut BTreeSet<Id<GNode>>,
    ) {
        if !flag.insert(g) {
            return;
        }
        for h in self.active_bonds(g) {
            if Some(h) == from || self.d_nodes[self.bonds[h].d_node].flags & D_IDENTITY == 0 {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            if !flag.contains(&other) {
                self.lc_set_flag_on_identicals(other, Some(pair), flag);
            }
        }
    }

    /// `DCM2_last_chance_subdiag::add_internal_bonds()` (0x678f70). O(n·b) in the nodes and their bonds.
    ///
    /// 1. For each node g of `resolved_list` of the type 0, 1, or 12, and for each bond of g whose two bonds are not
    ///    both passive (+52): a renormalised d node (slot 82, [`Self::d_directed`]) with no flag +18520, whose other
    ///    end h is of the type 0, 1, or 12, goes on, unless g has an identity class (+144) that h has too. Then the
    ///    original set ([`Self::lc_original_set`]) of the original (slot 62) of g decides. Null goes to the next bond.
    /// 2. For each node of `resolved_list` with a split marker (slot 50, [`Self::lc_split_marker`]): a two-point marker
    ///    (slot 376, `two_point`, 0x9b4ac0, gives 1) goes to the next node. The child (slot 373, `get_child_node`,
    ///    0x9b4a10: +544) of a one-point marker (`two_point`, 0x9b4a40, gives 0) with no set (`my_set`) also goes to
    ///    the next node.
    /// 3. The d nodes of the stack +8936 become passive (`DCM2_h_node::passify` of the second bond).
    ///
    /// Only the steps after the tests of step 1 and step 2 give the flag +18520 and push the stacks +8936 and +9992.
    /// Thus no d node has the flag in the port, and the two stacks stay empty.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the calls at the aborts 473 and 577): in each call, slot
    /// 82 gives `true` at twenty bonds, the two bonds of each of ten renormalised d nodes. Each one gets to the test of
    /// the original set, and the original set of the original of g is null each time. The resolved list has seven
    /// markers: six two-point markers and one one-point marker, whose child has no set. `make_constraint` and
    /// `identity_path_between` do not occur.
    ///
    /// # Panics
    ///
    /// For an original set that is not null in step 1, and for the child of a one-point marker in a set in step 2: the
    /// internal constraints (`make_constraint` of the types 8 and 4, 0x5f12d0) come with task N.6, part b.
    fn lc_add_internal_bonds(&self, p: Id<Partition>) {
        let list = self.partitions[p].resolved;
        let internal = |kind: i32| kind <= 1 || kind == 12;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !internal(self.geometry(g).kind.0) {
                continue;
            }
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
                let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                let both_passive = self.bonds[h].passive && self.bonds[pair].passive;
                if both_passive || !self.d_directed(self.bonds[h].d_node) {
                    continue;
                }
                let other = self.bonds[pair].g_node;
                if !internal(self.geometry(other).kind.0) {
                    continue;
                }
                let class = self.g_nodes[g].identity_class;
                if class > 0 && class == self.g_nodes[other].identity_class {
                    continue;
                }
                if self.lc_original_set(self.split_original(g)).is_some() {
                    not_ported(
                        "add_internal_bonds of a renormalised d node in an original set",
                        0x67_9093,
                        "N.6 (part b)",
                    );
                }
            }
        }
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.lc_split_marker(g) || self.split_nodes.markers.contains_key(&g) {
                continue;
            }
            let child = self.split_nodes.one_point_markers[&g].child;
            if self.my_set(child).is_some() {
                not_ported(
                    "add_internal_bonds of the child of a one-point marker in a set",
                    0x67_9182,
                    "N.6 (part b)",
                );
            }
        }
    }

    /// `DCM2_g_node::original_set()` (0x5e3d40): the qword +24 of the node data (+120) of slot 63 (`original`) of `g`.
    /// O(1).
    ///
    /// Two functions write that qword: `DCM2_g_node_data::initialise` (0x5de470) writes `my_set` of the node, and
    /// `DCM2_g_node::move_to_set` (0x5fc060) writes the set of the application. The port has no set list (refer to
    /// [`Self::my_set`]), and its `DCM_move_to_set` puts no node into a set. Thus the result is `my_set` of the
    /// original.
    #[must_use]
    pub(crate) fn lc_original_set(&self, g: Id<GNode>) -> Option<Id<GNode>> {
        self.my_set(self.split_original(g))
    }

    /// `DCM2_g_node::split_marker()` (slot 50): the base (0x277150) gives null. Only `DCM2_marker_g_node` (0x655f30)
    /// and `DCM2_split_marker_g_node` (0x9b49e0) give a marker. The port makes no instance marker, thus the result is
    /// `true` for a two-point or a one-point marker of the split. O(log n).
    #[must_use]
    pub(crate) fn lc_split_marker(&self, g: Id<GNode>) -> bool {
        self.is_split_marker(g)
    }

    /// Slot 82 (+656) of a d node: `renormalised() const`. The port name `d_directed` comes from the symbol of the
    /// base, which is not the name of the slot. O(1).
    ///
    /// The vtables of `gdb` (task B.4, part q) give the name: slot 82 is `DCM2_v_node::renormalised` (0x45bdd0) in
    /// the v node vtable, `DCM2_r_node::renormalised` (0x93dd40) in the r node vtable, and
    /// `DCM2_renormalise_d_node::renormalised` (0x3fe3a0, `mov eax, 1`) in the renormalise d node vtable. The d node
    /// vtable (0xdb7590) and the vtables of 30 other d node classes (also `DCM2_directed_d_node`) give 0x3fe240 (`xor
    /// eax, eax`). The symbol of
    /// 0x3fe240 is `DCM2_d_node::directed() const`, because identical functions share one address: slot 166
    /// (+1328, `directed`) of the d node vtable has the same address. `DCM2_directed_d_node` (vtable 0xdb94e0)
    /// replaces only slot 166, with 0x3fe3a0. Thus slot 82 gives `false` also for a directed d node. The slot 166 test
    /// is `System::d_is_directed` (module `system::directed`). Thus the result is `true` only for a renormalised d
    /// node (the vtable 0xdbbe90, slot 82 is 0x3fe3a0, read with `gdb` in task B.4, part r). O(log n) in the
    /// renormalised d nodes.
    #[must_use]
    pub(crate) fn d_directed(&self, d: Id<DNode>) -> bool {
        self.split_nodes.renormalised.contains_key(&d)
    }

    /// `DCM2_last_chance_subdiag::flag_sympatt_res_sets()` (0x677500): the d nodes of each ladder resolved set
    /// (g node slot 122, [`Self::lc_ladder_resolved_set`]) of `resolved_list`, from the head, get the flag C (+20680,
    /// [`LastChance::sympatt`]). O(n + s) in the nodes of the list and the supports.
    ///
    /// The d node (+56) of each support bond (the array +544, the count +536), from the index 0, gets the flag
    /// (slot 18, the base `DCM2_node::set_flag` for each d node class) and goes onto the stack +12104. Only the
    /// destructor reads that stack (it frees the array), thus the port does not keep it.
    fn lc_flag_sympatt_res_sets(&self, p: Id<Partition>, lc: &mut LastChance) {
        let list = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if !self.lc_ladder_resolved_set(g) {
                continue;
            }
            for &h in &self.ladder_set_data(g).supports {
                lc.sympatt.insert(self.bonds[h].d_node);
            }
        }
    }

    /// `DCM2_g_node::my_ladder_resolved_set()` (slot 122): the base (0x2772b0) gives null, and only
    /// `DCM2_ladder_resolved_set` (0xae7ef0) gives the set itself. O(1).
    #[must_use]
    pub(crate) fn lc_ladder_resolved_set(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].ladder_set.is_some()
    }

    /// `DCM2_last_chance_subdiag::collect(arg)` (0x67b480), up to the end of `add_supports`. O(n·b) in the members
    /// and their bonds.
    ///
    /// The stack of the sub-dependants (+21776, the pointers at +22800) is popped, and its nodes lose the flag +1056.
    /// The collect count +21760 increases. The first collect calls `enter_lc_subdiag` (slot 221) of the root with the
    /// seed (+40), and a `false` gives `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the aborts 473 and 577) after `add_supports`: four
    /// members (the two nodes of the supports of the resolved set root, then one support of each), no fixed support,
    /// no d node on the stack +5800, three renormalised d nodes on the stack +6856, and the seed is the node of the
    /// first support. The port has the same stacks in the same sequence.
    /// The drag mode 2 calls `change_drag_configuration` ([`Self::lc_change_drag_configuration`]) and not
    /// `add_supports`, and a `false` gives `false`. Else the second collect with the byte +40 of the argument
    /// ([`LastChance::repeat`]) only sets the byte `added`. Each other collect calls `add_supports` with the argument
    /// byte +24 (`reset`), and a `false` gives `false`.
    ///
    /// After `add_supports`, the four stacks get copies, and the dependants go onto the copies
    /// ([`Self::lc_collect_dependants`]). The first collect asks `constrain_circle_radii`
    /// ([`Self::lc_constrain_circle_radii`]), and a `true` sets the byte +40 of the argument. A node of the g stack
    /// with chains (+248) or of the type 22 (a chain) sets the byte `stop` of `result` (the argument +32). Then the
    /// argument byte +25 (`build`, the fourth argument of `execute`) selects `DCM2_lc_sub_dependants::build` (0x671b30,
    /// [`Self::lc_build`]), or `build_empty` (0x673120, [`LcStacks::build_empty`]) without it.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633): `constrain_circle_radii` gives 0, and `build` occurs.
    ///
    /// Then `process` ([`Self::lc_process`]) gives the stacks of the records. The result is the result of
    /// `flag_extra` ([`Self::lc_flag_extra`]). With `true`, the arrays of the subdiagram get the records
    /// ([`Self::lc_initialise_arrays`]). The arrays of the first collect are empty, thus no record goes.
    ///
    /// # Panics
    ///
    /// Where `change_drag_configuration`, `build`, `process`, and `flag_extra` panic.
    pub(crate) fn lc_collect(
        &mut self,
        p: Id<Partition>,
        lc: &mut LastChance,
        build: bool,
        reset: bool,
        result: &mut LcReturn,
    ) -> bool {
        lc.sub_dependants.clear();
        lc.collects += 1;
        if lc.collects == 1 && !self.enter_lc_subdiag(lc.root, lc, true) {
            return false;
        }
        if lc.drag_mode == 2 {
            if !self.lc_change_drag_configuration(p, lc) {
                return false;
            }
        } else if lc.collects == 2 && lc.repeat {
            lc.added = true;
        } else if !self.lc_add_supports(p, lc, reset) {
            return false;
        }
        let mut stacks = LcStacks::copy_of(lc);
        let mut flags = LcFlags::of(&stacks);
        if !self.lc_collect_dependants(p, lc, &mut stacks, &mut flags) {
            return false;
        }
        if lc.collects == 1 && self.lc_constrain_circle_radii(lc, &mut stacks) {
            lc.repeat = true;
        }
        let chained = |g: &Id<GNode>| !self.g_nodes[*g].chains.is_empty() || self.geometry(*g).kind.0 == CHAIN;
        if stacks.g.iter().any(chained) {
            result.stop = true;
        }
        let built = if build {
            self.lc_build(lc, &stacks)
        } else {
            stacks.build_empty()
        };
        let records = self.lc_process(&built, &flags);
        if !self.lc_flag_extra(p, lc, &flags) {
            return false;
        }
        Self::lc_initialise_arrays(lc, &records);
        true
    }

    /// `DCM2_last_chance_subdiag::flag_extra(A)` (0x66fb30) with the flag A of `flags`: the split markers of
    /// `resolved_list` whose child or parent must move again go onto the stack +11048 ([`LastChance::extra`]). The
    /// result is `false` if `check_repos_ok` (0x66f9e0) gives `false`. O(n) in the nodes of the list.
    ///
    /// For each node of the list, from the head:
    ///
    /// 1. A variable g node (slot 309) that is not resolved (11) and has no flag A reads its v node (`variable_v`,
    ///    0xb7c3c0). No v node goes to the next node. For a d node (slot 65), if its first bond is passive and the
    ///    node of its first bond or of its second bond has the flag A, and its second bond is also passive, the
    ///    variable goes onto the stack +11048 with the flag +18496.
    /// 2. A node with no split marker (slot 50) goes to the next node. A marker with the status 11 that is not the
    ///    root (+3680) also goes to the next node.
    /// 3. Each other marker reads its child (slot 373) and the parent of the child (slot 48 or slot 316) with the flag
    ///    A, and can call `check_repos_ok` and push the marker ([`Self::lc_flag_extra_marker`]).
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the call at the abort 3401): no node of the list is a
    /// variable g node, and the seven markers (six two-point markers and one one-point marker) have the status 11.
    /// No marker is the root. Thus the result is 1, and the stack stays empty. The calls at the aborts 3505, 4046,
    /// and 4692 also give 1 with an empty stack (their branches were not traced).
    ///
    /// # Panics
    ///
    /// Where [`Self::lc_flag_extra_marker`] panics.
    fn lc_flag_extra(&self, p: Id<Partition>, lc: &mut LastChance, flags: &LcFlags) -> bool {
        let list = self.partitions[p].resolved;
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.is_variable_g(g) && self.s_status(g) != RESOLVED && !flags.a_g.contains(&g) {
                let Some(v) = self.lc_variable_v(g) else {
                    continue;
                };
                if let VNode::D(d) = v {
                    let [b0, b1] = self.d_nodes[d].bonds;
                    let flagged = |h: Id<Bond>| flags.a_g.contains(&self.bonds[h].g_node);
                    if self.bonds[b0].passive && (flagged(b0) || flagged(b1)) && self.bonds[b1].passive {
                        lc.extra.push(g);
                    }
                }
            }
            if !self.lc_split_marker(g) || (self.s_status(g) == RESOLVED && g != lc.root) {
                continue;
            }
            match self.lc_flag_extra_marker(g, flags) {
                Some(true) => lc.extra.push(g),
                Some(false) => {}
                None => return true,
            }
        }
        true
    }

    /// Step 3 of `flag_extra` (0x66fb30, decompiled lines 103 thru 224) for the split marker `marker`: `Some(true)`
    /// if the marker goes onto the stack +11048, `Some(false)` for the next node, and `None` if `flag_extra` gives 1
    /// at once. O(1).
    ///
    /// 1. The child (slot 373, `get_child_node`): the child a (+552) of a two-point marker with the byte +568, else
    ///    the child b (+560) with the byte +569 (0x9b0ab0), and the child +544 of a one-point marker (0x9b4a10).
    /// 2. The parent of the child (slot 48). With no parent, a base slot 316 (`part_parent`, 0x277730) gives `None`,
    ///    and else slot 316 gives the parent. A parent that is the child gives `None`.
    /// 3. With no flag A on the child and on the parent: the next node. Else slot 377 (`split_d_node`) and slot 162
    ///    of its result read the flag +18520, which `add_internal_bonds` gives to no d node in the port: thus go on.
    /// 4. With the flag A on one of the two: `check_repos_ok` gives 1 at once (one of the two has no flag A), and the
    ///    marker goes onto the stack.
    /// 5. With the flag A on the two: if the parent has a set (`my_set`) or the child has none, `check_repos_ok`, and
    ///    the marker goes onto the stack only if one of the two has a set. Else (the child has a set and the parent
    ///    none), slot 376 (`two_point`) that gives `false` goes to the next node, and else `check_repos_ok` and the
    ///    push.
    ///
    /// `check_repos_ok(child, A, byte +528)` (0x66f9e0) gives 1 at once if the child or its parent has no flag A, or
    /// if their two sets are the same. Else it walks from the child with a visitor (vtable 0xde7470).
    ///
    /// # Panics
    ///
    /// For a two-point marker with no split child, and for the walk of `check_repos_ok` (two flagged nodes with
    /// different sets): task N.6 (part b).
    fn lc_flag_extra_marker(&self, marker: Id<GNode>, flags: &LcFlags) -> Option<bool> {
        let child = if let Some(m) = self.split_nodes.markers.get(&marker) {
            if m.split_a {
                m.a
            } else if m.split_b {
                m.b
            } else {
                not_ported(
                    "flag_extra of a two-point marker with no split child",
                    0x9b_0ab0,
                    "N.6 (part b)",
                )
            }
        } else {
            self.split_nodes.one_point_markers[&marker].child
        };
        let parent = match self.split_parent(child) {
            Some(parent) => parent,
            None => self.g_nodes[child].part_parent?,
        };
        if parent == child {
            return None;
        }
        let (a, b) = (flags.a_g.contains(&child), flags.a_g.contains(&parent));
        if !a && !b {
            return Some(false);
        }
        let (set_c, set_p) = (self.my_set(child), self.my_set(parent));
        let check_repos_ok = || {
            if a && b && set_c != set_p {
                not_ported(
                    "the walk of check_repos_ok (two flagged nodes with different sets)",
                    0x66_f9e0,
                    "N.6 (part b)",
                );
            }
        };
        if !(a && b) {
            check_repos_ok();
            return Some(true);
        }
        if set_p.is_some() || set_c.is_none() {
            check_repos_ok();
            return Some(set_c.is_some() || set_p.is_some());
        }
        if !self.split_nodes.markers.contains_key(&marker) {
            return Some(false);
        }
        check_repos_ok();
        Some(true)
    }

    /// `DCM2_variable_g_node::variable_v()` (0xb7c0c0) of the variable g node `v`: the owner of the first active cf
    /// node that is not an e node (slot 4, `an_e_node`). Else null if the variable has no v node (+528), and else
    /// the owner of the first passive cf node that is not an e node and not the v node, or at the end the v node.
    /// O(t) in the cf nodes.
    ///
    /// In the port, the only cf node that is not an e node is the cf node of the d node (the v node of a public
    /// variable, or the d node of a chain). Thus the result is that d node, or `None`.
    fn lc_variable_v(&self, v: Id<GNode>) -> Option<VNode> {
        let node = &self.g_nodes[v];
        match (node.public_variable.as_ref(), node.variable.as_ref()) {
            (Some(public), _) => public.dimension,
            (None, Some(chain)) => Some(VNode::D(chain.d_node)),
            (None, None) => None,
        }
    }

    /// `DCM2_subdiagram::initialise_arrays(g, v, fixed)` (0xaa67c0) and the fill of the arrays in `collect`
    /// (0x67b480, decompiled lines 735 thru 830). O(n) in the records.
    ///
    /// The arrays get new records (`DCM2_numeric_g`, 0x74ce90, and `DCM2_numeric_v::set_v_node`). The record `i` of
    /// each array gets the item `i` from the top of the related stack of `process`. The renormalised d nodes (+96) do
    /// not change.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the calls at the aborts 3401 and 3505):
    /// `initialise_arrays(22, 18, 2)`, the g records 8 86 10 4 66 65 68 85 84 87 6 7 60 59 79 78 61 5 9 64 and the
    /// two equal sizes, the v records 43 8 7 4 10 138 9 25 3 99 118 137 104 5 6 101 102 103 (the d nodes 138, 118, and
    /// 137 are `DCM2_copy_d_node`), and the fixed records 57 and 12.
    fn lc_initialise_arrays(lc: &mut LastChance, records: &LcRecords) {
        let s = &mut lc.sub;
        s.g = records.g.iter().rev().map(|&g| NumericG::new(g)).collect();
        (s.v, s.equations, s.equation_slots) = (Vec::new(), Vec::new(), Vec::new());
        for &v in records.v.iter().rev() {
            match v {
                VRecord::V(v) => s.v.push(NumericV::new(v)),
                VRecord::E(e) => {
                    s.equations.push(e);
                    s.equation_slots.push(s.v.len());
                }
            }
        }
        s.fixed = records.fixed.iter().rev().map(|&g| NumericG::new(g)).collect();
    }

    /// `DCM2_last_chance_subdiag::constrain_circle_radii(g, v)` (0x67af30) for the g stack of `collect`. The result
    /// is `true` if the function adds a radius to the one circle of the stack whose radius is free. O(n·b) in the
    /// items and the bonds of the circles.
    ///
    /// For each node of the g stack from the top, a circle (the types 2 and 12) is a candidate, unless one of these
    /// tests gives `true`, in this sequence:
    ///
    /// 1. The list of the radius bonds (+176) has a node (`DCM2_node_list::node_count`, 0x7308e0, which counts the
    ///    active and the passive bonds).
    /// 2. `my_set` gives a set.
    /// 3. The fixed state (+140) is 0 (fixed by the application).
    /// 4. The type is 12.
    /// 5. Slot 115 (`centre_only`, 0x35cfb0 for each g node class, read from the vtables of the file).
    /// 6. `effectively_fixed_radius(g, true)` ([`Self::effectively_fixed_radius`]).
    ///
    /// A candidate with a split child (`child(i)` from the index 0) in a set of the type 10 gives `false`. A second
    /// candidate also gives `false`. With no candidate, the result is `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633): the stack has no circle, and the result is 0.
    ///
    /// For one candidate, the result is `true`:
    ///
    /// 1. The radius r of the candidate. With `main_compute` (0x634bc0: the apply state is 1 or 4), no bit 5 of +488,
    ///    and no `being_dragged_directly(false)`: the transform T of the geometry in the apply state 1, its inverse
    ///    (`set_inverse` with the tolerance of the manager globals +104), and the radius of a `DCM2_copy_geometry`
    ///    of the geometry after `apply_transform(inverse, false)` (0x5da760) in the apply state of the caller. Its
    ///    `circle_radius(true)` (0x5b8a20) is the raw radius of the original (slot 54 with `false`) with the offset
    ///    1 of the transform of the copy. Else slot 54 (`circle_radius(true)`) of the geometry. Measured with `gdb`
    ///    in the CAD model 2724 (apply state 4): the new r node gets 0x3fe999999999999a (0.8). In the COMSOL model
    ///    33853 (apply state 4) the value of the new r node is the raw radius 0x3fe4f49712e588a7, and the sum of the
    ///    offset 1 of the inverse and the present radius gives `…88a0`.
    /// 2. A new `DCM2_dimension(3, 0.0, NON_RIGID)` with the value r, and a new `DCM2_r_node` of the type 3 (RADIUS)
    ///    with a null application pointer at the head of the system radius list (+152) of the partition of the
    ///    candidate ([`LastChance::radius`]).
    /// 3. `make_readout` (0xb853f0, empty) and slot 51 (`DCM2_r_node::initialise(false, true, false)`, 0x943780).
    /// 4. The r node goes onto the v stack of `collect`.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 15709: the two branches of the radius occur, and the
    /// new r node is the v record 0 of the `compute` (0x678490) entry.
    fn lc_constrain_circle_radii(&mut self, lc: &mut LastChance, stacks: &mut LcStacks) -> bool {
        let mut candidate = None;
        for &g in stacks.g.iter().rev() {
            let kind = self.geometry(g).kind.0;
            if kind != CIRCLE && kind != TYPE_12 {
                continue;
            }
            let node = &self.g_nodes[g];
            let has_radius = node
                .radius_bonds
                .is_some_and(|list| !nodes_of(&self.radius_bonds, &self.radius_bond_lists, list).is_empty());
            let skip = has_radius
                || self.my_set(g).is_some()
                || node.fixed == FixedState::FIXED
                || kind == TYPE_12
                || self.centre_only(g)
                || self.effectively_fixed_radius(g, true);
            if skip {
                continue;
            }
            let children = self.split_nodes.children.get(&g).map_or(&[][..], Vec::as_slice);
            let in_set_10 = |c: &Id<GNode>| {
                self.my_set(*c)
                    .is_some_and(|set| self.geometry(set).kind.0 == SET_TYPE_10)
            };
            if children.iter().any(in_set_10) || candidate.is_some() {
                return false;
            }
            candidate = Some(g);
        }
        let Some(g) = candidate else {
            return false;
        };
        let state = self.globals.apply_state.0;
        let main_compute = state == 1 || state == 4;
        let view = self.bond_globals().view;
        let geometry = self.bond_geometry(g);
        let radius = if !main_compute || self.g_nodes[g].flags & 0x20 != 0 || self.being_dragged_directly(g, false) {
            geometry.radius(&view)
        } else {
            let t = geometry.transform(&ViewContext {
                state: ApplyState(1),
                ..view
            });
            // The copy has the slots of the geometry, and `apply_transform(inverse, false)` (0x5da760, then 0x5b1990)
            // writes the inverse into the slot of the apply state of the caller (`restore` runs before the copy).
            // Then `circle_radius(true)` of the copy is the raw radius of the original with the offset 1 of the
            // transform of the copy.
            let mut copy = BondGeometry { copy: true, ..geometry };
            copy.apply_transform(&t.inverse(view.epsilon), &view);
            copy.radius(&view)
        };
        let list = self.system_radius_list(self.partition_of(g));
        let r = self.insert_r_node(list, AppPtr::NULL, g, ConstraintKind::RADIUS, Some(radius));
        self.initialise_r_node(r);
        lc.radius = Some(r);
        stacks.v.push(VRecord::V(VNode::R(r)));
        true
    }

    /// `DCM2_g_node_util::effectively_fixed_radius(g, equal)` (0x6058b0): `true` if the radius of the circle `g` is
    /// fixed by a radius of its own or of a related circle. O(b·r) in the bonds and the radius bonds.
    ///
    /// 1. An r node of the first bonds of the list +176 (the count +16) for which slot 129 (`system(false)`,
    ///    0x93de20 for each r node class, [`Self::r_system`]) gives `false` gives `true`.
    /// 2. Each bond of `store_all_active(DISTANCE, EQUAL_RADIUS, stack, null)` (0x5eaf30), from the top of the
    ///    stack (the last push), that goes to a related circle reads the first bonds of the list +176 of that circle (the count +16)
    ///    in the same way. The other node of an EQUAL_RADIUS is related only with `equal`. The other node of a
    ///    DISTANCE is related if the d node is not an internal equal distance, is not renormalised (slot 82), has no
    ///    variable (+128), and the other node is a circle (the types 2 and 12) concentric with `g`
    ///    (`DCM2_g_node::concentric`, 0x48d0f0).
    #[must_use]
    pub(crate) fn effectively_fixed_radius(&self, g: Id<GNode>, equal: bool) -> bool {
        let fixed_radius = |c: Id<GNode>| {
            let node = &self.g_nodes[c];
            let Some(list) = node.radius_bonds else {
                return false;
            };
            let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
                .any(|h| !self.r_system(self.radius_bonds[h].r_node))
        };
        if fixed_radius(g) {
            return true;
        }
        let mut stack = Vec::new();
        self.store_active_of_two_kinds(
            g,
            [ConstraintKind::DISTANCE, ConstraintKind::EQUAL_RADIUS],
            None,
            &mut stack,
        );
        stack.into_iter().rev().any(|h| {
            let d = self.bonds[h].d_node;
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            let related = if self.d_nodes[d].kind == ConstraintKind::EQUAL_RADIUS {
                equal
            } else {
                !self.an_internal_equal_distance(d)
                    && !self.d_directed(d)
                    && self.v_variable_g(VNode::D(d)).is_none()
                    && matches!(self.geometry(other).kind.0, CIRCLE | TYPE_12)
                    && self.concentric(other, g)
            };
            related && fixed_radius(other)
        })
    }

    /// The dependants of `collect` (0x67b480, decompiled lines 490 thru 551): `add_dependants`, and a second
    /// `add_dependants` if the first one set the byte +21769. Before the second call, the members and the fixed
    /// supports of the stacks lose the flag B. Without the byte +21769 after the calls, [`Self::lc_add_fixed_supports`]
    /// follows. The result is `false` if an `add_dependants` or `add_fixed_supports` gives `false`. O(n·b) in the
    /// nodes and the bonds of the walks.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633, the aborts 473 and 577): the first call gives 18
    /// members, 9 d nodes, 10 renormalised d nodes, and 2 fixed supports, with the bytes +21768 and +21769 set. The
    /// second call gives 22 members and 18 d nodes. The port gives the same stacks in the same sequence.
    ///
    /// # Panics
    ///
    /// Where `add_dependants` and `add_fixed_supports` panic.
    fn lc_collect_dependants(
        &self,
        p: Id<Partition>,
        lc: &mut LastChance,
        stacks: &mut LcStacks,
        flags: &mut LcFlags,
    ) -> bool {
        let before = lc.flag_21769;
        if !self.lc_add_dependants(p, lc, stacks, flags) {
            return false;
        }
        if lc.flag_21769 && !before {
            for g in stacks.g.iter().chain(&stacks.fixed) {
                flags.b_g.remove(g);
            }
            if !self.lc_add_dependants(p, lc, stacks, flags) {
                return false;
            }
        }
        lc.flag_21769 || self.lc_add_fixed_supports(p, lc, stacks, flags)
    }

    /// `DCM2_last_chance_subdiag::add_supports(arg)` (0x66f690). O(m·b) in the members and their bonds.
    ///
    /// The count of the members is kept at +21764. For each new member from the top, slot 219
    /// (`lc_stack_immediate_supports`) adds its supports, and a `false` gives `false`. In the first collect, a root
    /// that is not a resolved set (slot 120, `a_resolved_set`) with no dragged node calls `wont_solve`, and a `true`
    /// gives `false`. The loop continues while the new supports add members.
    ///
    /// With the argument byte +24 (`reset`, the low byte of `execute` rsp+0xD8), the byte `added` becomes 1, the
    /// fixed supports (the stack +4744, its pointers at +5768) are popped from the top and lose the flag +17416, and
    /// each member counts as new.
    ///
    /// # Panics
    ///
    /// Where `wont_solve` and `lc_stack_immediate_supports` panic.
    fn lc_add_supports(&self, p: Id<Partition>, lc: &mut LastChance, reset: bool) -> bool {
        let count = i32::try_from(lc.members.len()).expect("the member count fits an i32");
        let before = lc.stacked;
        lc.stacked = count;
        let (mut last, mut new) = (count, count - before);
        if reset {
            new = count;
            lc.added = true;
            while let Some(g) = lc.fixed.pop() {
                lc.flagged_g.retain(|&f| f != g);
            }
        }
        if new <= 0 || lc.members.is_empty() {
            return true;
        }
        let (mut done, mut index) = (0, 0_usize);
        loop {
            let g = lc.member_from_top(index);
            lc.support_all_fixed = false;
            if !self.lc_stack_immediate_supports(p, g, lc) {
                return false;
            }
            let now = i32::try_from(lc.members.len()).expect("the member count fits an i32");
            let next = now - last + done;
            new += now - last;
            if lc.collects == 1 && !self.lc_a_resolved_set(lc.root) && lc.dragged.is_empty() && self.lc_wont_solve(lc) {
                return false;
            }
            done = next + 1;
            if done >= 0 && new > done {
                last = now;
                index = usize::try_from(done).expect("the index is not negative");
                if index < lc.members.len() {
                    continue;
                }
            }
            return true;
        }
    }

    /// `DCM2_g_node::a_resolved_set()` (slot 120): the base (0x277290) gives null, and `DCM2_resolved_set` (0x9136b0)
    /// gives the set. O(1).
    fn lc_a_resolved_set(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].set.is_some()
    }

    /// `DCM2_last_chance_subdiag::wont_solve(members, fixed)` (0x66f2f0): `true` if a numeric solve of the stacks
    /// cannot do better than the construction. O(b) in the bonds of the top member.
    ///
    /// A root for which slot 49 (`a_midstar_node`, the base 0x5e4600 gives null) is not null gives `false`. The roots
    /// of the port have the base slot 49 (read from the vtables of the file, also the stars, the variables, the
    /// symmetric pairs, and the chains). A top member of the type 4, 5, 6, or 27 gives `false`. The
    /// item 0 of a stack is its top, and the item 1 is the item under the top.
    ///
    /// - One member: `true` for a point or a type bit of 0xA703800. Else `true` if the two extensions of the geometry
    ///   (slots 108 and 109) are null.
    /// - More members: `false` if the seed of the subdiagram (+40) is not the root (+3680).
    /// - Two members and no fixed support: `false` if a member has the type 13. `true` if a member is not a circle
    ///   or an ellipse (the types 2 and 3), or has an active radius bond (the count +16 of the list +176 is more than
    ///   0). Else the bonds of the top member to the other member that are not both passive (+52) and whose d node is
    ///   a DISTANCE (+236 is 0) are counted, and the result is `true` if the count is not 2.
    /// - Three nodes (three members, or two members and one fixed support): the pair is the top member and the item
    ///   1 of the members, or the top fixed support. Each of the two must have a type of 2 or less, and a circle must
    ///   be unmovable (slot 94), `lc_fixed`, or have a radius bond (the count +16 is not 0). Then the first bond of the
    ///   top member to the other node that is not both passive, whose d node has no variable, and whose type is 0, 2,
    ///   5, 6, or 7 gives the result: with a circle, `true` if the type is not 0, else `true`. Each other case gives
    ///   `false`.
    /// - Each other count gives `false`.
    ///
    /// The port makes no extension of a curve (`DCM_update_extensions` stops for an extension, and the slice has no
    /// other callback of the extension data), thus slots 108 and 109 give null for each type.
    ///
    /// # Panics
    ///
    /// For no member: the original reads the type of the null top item (`ds:0xd0`, 0x66f378), task N.6 (part b).
    #[must_use]
    pub(crate) fn lc_wont_solve(&self, lc: &LastChance) -> bool {
        // Slot 49 of a split marker (the two-point and the one-point marker vtables 0xe18f58 and 0xe18358) is
        // `DCM2_split_marker_g_node::marker` (0x9b0700, gives 1). In the CAD session 4993, a two-point marker root
        // with one member solves in the original (measured with `gdb`), thus `wont_solve` gives 0.
        if self.lc_split_marker(lc.root) {
            return false;
        }
        let Some(&top) = lc.members.last() else {
            not_ported(
                "wont_solve with no member (the read of the null top item)",
                0x66_f378,
                "N.6 (part b)",
            )
        };
        let kind_of = |g: Id<GNode>| self.geometry(g).kind.0;
        let kind = kind_of(top);
        if (4..=6).contains(&kind) || kind == 27 {
            return false;
        }
        let (members, fixed) = (lc.members.len(), lc.fixed.len());
        if members == 1 {
            // A point or a type bit of 0xA703800 gives `true`. Each other geometry also gives `true`, because its
            // two extensions (slots 108 and 109) are null in the port.
            return true;
        }
        if lc.sub.seed != lc.root {
            return false;
        }
        let radius_bonds = |g: Id<GNode>| self.g_nodes[g].radius_bond_counts.0[0];
        let both_passive = |h: Id<Bond>, pair: Id<Bond>| self.bonds[h].passive && self.bonds[pair].passive;
        let bonds_to = |other: Id<GNode>| {
            nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[top].bonds)
                .into_iter()
                .filter(move |&h| {
                    let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
                    self.bonds[pair].g_node == other && !both_passive(h, pair)
                })
        };
        if members == 2 && fixed == 0 {
            let other = lc.member_from_top(1);
            let (ka, kb) = (kind, kind_of(other));
            if ka == 13 || kb == 13 {
                return false;
            }
            if !(2..=3).contains(&ka) || !(2..=3).contains(&kb) {
                return true;
            }
            if radius_bonds(top) > 0 || radius_bonds(other) > 0 {
                return true;
            }
            let distances = bonds_to(other)
                .filter(|&h| self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::DISTANCE)
                .count();
            return distances != 2;
        }
        if members + fixed != 3 {
            return false;
        }
        let other = if members == 2 {
            *lc.fixed
                .last()
                .expect("two members and three nodes give one fixed support")
        } else {
            lc.member_from_top(1)
        };
        let (ka, kb) = (kind, kind_of(other));
        let movable_circle =
            |g: Id<GNode>, k: i32| k == 2 && !self.unmovable(g) && !self.lc_fixed(g) && radius_bonds(g) == 0;
        if ka > 2 || kb > 2 || movable_circle(top, ka) || movable_circle(other, kb) {
            return false;
        }
        for h in bonds_to(other) {
            let d = self.bonds[h].d_node;
            if self.dimension_has_variable(d) {
                continue;
            }
            let t = self.d_nodes[d].kind.0;
            if matches!(t, 0 | 2 | 5..=7) {
                return if ka == 2 || kb == 2 { t != 0 } else { true };
            }
        }
        false
    }

    /// `DCM2_g_node::ok_for_last_chance_subdiag()` (slot 222, 0x671670): `true` if the type is not 23. O(1).
    ///
    /// The slots of the last chance of the node classes of the port: the angular, position, and radius split children have the base slots 26, 36, 48, 58, 94, 219 thru 222, 267,
    /// 309, and 310 (read with `gdb` in the vtables by the coordinator of the port). Only slot 59
    /// (`position_only_partner`) and slot 115 (`centre_only`) of the radius child are its own, and the port reads them
    /// with [`Self::position_only_partner`] and [`Self::centre_only`].
    ///
    /// A numeric node (`DCM2_numerical_g_node`, vtable 0xdb3f90) has the base slots 26, 94, 219, 220, 309, and 310
    /// (read from the vtable of the file). Only its slots 125 (`get_subdiagram`), 221 (`enter_lc_subdiag`, [`Self::enter_lc_subdiag`]), and 222
    /// (`ok_for_last_chance_subdiag`, [`Self::lc_ok`]) are its own.
    ///
    /// A variable g node (`DCM2_variable_g_node`, vtable 0xde12b8, a public variable or the variable of a chain) has
    /// the base slots 26, 36, 48, 58, 94, 115, 120 thru 122, 168, 219 thru 221, 252, and 267 (read from the vtable of
    /// the file). Only its slot 222 (0x287bb0, gives 1) and slots 309 and 310 (`variable_g`, 0x287b90 and 0x287ba0,
    /// the node itself) are its own: [`Self::lc_ok`] and [`Self::lc_fixed`] read them.
    ///
    /// A star (`node.star`: `DCM2_midpt_star`, `DCM2_symmetry_star`, `DCM2_pattern_star`, `DCM2_patt2d_star`, and
    /// `DCM2_equal_relative_transform_star`, also the rigid stars, which have the star data) has the same base slots
    /// as a variable g node, also slot 222. Only its slot 220 is its own ([`Self::lc_star_stack_as_support`]). The
    /// pattern nodes and the part children (`DCM2_part_g_node`) have the base slots 26, 36, 48, 58, 94, 115, 120 thru
    /// 122, 168, 219 thru 222, 252, 267, 309, and 310.
    ///
    /// The resolved sets, the equal sizes, the ladder resolved sets, the symmetric pairs, and the chains have the base
    /// slots 26, 94, 219, 220, and 310 (read from the vtables of the file). Thus each class of the port has the base
    /// slots 219 and 220 and the base part of `lc_fixed`. Only slot 221 (`enter_lc_subdiag`,
    /// [`Self::enter_lc_subdiag`]) and slot 222 differ.
    ///
    /// Slot 222: a resolved set (0x9136d0) and an equal size (`DCM2_equal_size::ok_for_last_chance_subdiag`,
    /// 0x489cd0) give 1. A ladder resolved set, a symmetric pair, and a chain have the base slot 222, thus a ladder
    /// resolved set gives 0 for its type 23. A numeric node gives 1 (`DCM2_numerical_g_node::ok_for_last_chance_subdiag`,
    /// 0x3611d0), and a variable g node gives 1 (`DCM2_variable_g_node::ok_for_last_chance_subdiag`, 0x287bb0). The
    /// other classes with their own slot 222 (the min dist inequalities, the instance markers, the spline resolved
    /// sets, the equal distance chains, and the curve length solve objects) are not made in the port.
    fn lc_ok(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        if node.set.is_some() || node.equal_size.is_some() || node.subdiagram.is_some() || self.is_variable_g(g) {
            return true;
        }
        self.geometry(g).kind.0 != RESOLVED_SET
    }

    /// `DCM2_lc_util::lc_fixed(g)` (0x675290): unmovable (slot 94), or [`Self::lc_fixed_part`]. O(m) in the members
    /// of the sets of `g`.
    #[must_use]
    pub(crate) fn lc_fixed(&self, g: Id<GNode>) -> bool {
        self.unmovable(g) || self.lc_fixed_part(g)
    }

    /// The part of `DCM2_lc_util::lc_fixed` (0x66e280) of `g`. O(m) in the members of the sets of `g`.
    ///
    /// 1. Slot 26 (`glist`): the member list of a set g node, from the head. A spline member (the type 5) that is
    ///    frozen (+140 is 1) gives `true`. The base slot 26 (0x5f0fd0) of each other node gives null.
    /// 2. The set of a member (`my_set`): slot 94 (unmovable) of the set, or the part of the set, gives `true`.
    /// 3. Slot 310 (`variable_g`): for a variable g node (`DCM2_variable_g_node::variable_g`, 0x287ba0) the node
    ///    itself, and the result is bit 14 of +488 ([`dependants::NO_LC_BOND`]). The base (0x60e5f0) gives null, and
    ///    the result `false`.
    ///
    /// A resolved set and an equal size have the base slots 26 and 310 (measured with `gdb` in the vtables), and no
    /// set, thus the part gives `false` for them.
    ///
    /// # Panics
    ///
    /// For a relative transform node: the port keeps no member list of it (task B.5).
    fn lc_fixed_part(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].set.is_some() || self.g_nodes[g].equal_size.is_some() {
            return false;
        }
        if self.is_app_set(g) {
            let frozen_spline = |m: Id<GNode>| {
                self.geometry(m).kind == crate::model::kinds::GeometryKind::SPLINE
                    && self.g_nodes[m].fixed == crate::system::nodes::FixedState::FROZEN
            };
            if self.set_members(g).into_iter().any(frozen_spline) {
                return true;
            }
        } else {
            assert!(
                self.geometry(g).type_bit & 0x0400_0380 == 0,
                "slot 26 of a relative transform node in lc_fixed (0x66e280) comes with task B.5"
            );
        }
        if let Some(set) = self.my_set(g)
            && (self.unmovable(set) || self.lc_fixed_part(set))
        {
            return true;
        }
        self.is_variable_g(g) && self.g_nodes[g].flags & dependants::NO_LC_BOND != 0
    }

    /// `DCM2_lc_util::lc_being_dragged(g)` (0x6739d0): `true` if `g` is dragged directly, and no bond of `g` gives
    /// the direction to `g`. O(b) in the bonds of `g`.
    ///
    /// 1. Slot 48 (`parent`, [`Self::split_parent`]) that gives a node gives `false`. A split child gets the drag
    ///    status of its parent (`DCM2_split_child_data`, 0x9ae470), thus this test comes first.
    /// 2. `being_dragged_directly(false)` (0x42ecb0: the drag status is not 0) that gives `false` gives `false`.
    /// 3. Bit 23 of +488 (the byte +490 is negative, 0x673a11) or a drag partner (0x673a25) gives `false`.
    /// 4. Each bond of the list +168 from the head, also the passive bonds: a d node that is renormalised (slot 82)
    ///    and `defining` (slot 164), or a minimum d node (slot 122), goes to the next bond. Slot 164 is the base
    ///    (0x3fe240, `xor eax, eax`) for each d node class except the renormalised d node, whose slot 164 is
    ///    `DCM2_renormalise_d_node::defining` (0x3fe4e0, the byte +320, read with `gdb` in the vtable 0xdbbea0). The
    ///    constraint of the minimum-distance configuration (+32 of the object at +72 of the drag data +328) also goes
    ///    to the next bond. A bond for which `d_towards_this` gives 1 gives `false`.
    /// 5. Else the result is `true`.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 5445: a dragged point whose only bond has a defining
    /// renormalised d node gives 1, and `d_towards_this` does not occur.
    ///
    /// With the skip, the generated CAD models of the seeds 10915, 5445, and 10749 go to the drag mode 2 of
    /// `execute`, as the original does (measured with `gdb`). There the minimise of the drag mode 2 reads the second
    /// derivatives of a parametric row (10915 and 2192, 0x706f30) or a star row (5445 and 10749, 0x705a60 and
    /// 0x705490).
    fn lc_being_dragged(&self, g: Id<GNode>) -> bool {
        if self.split_parent(g).is_some() || self.drag_status(g) == 0 {
            return false;
        }
        if self.g_nodes[g].flags & 0x80_0000 != 0 || self.drag_partner(g).is_some() {
            return false;
        }
        let configured = self.g_nodes[g]
            .drag
            .and_then(|data| data.md_config)
            .and_then(|md| md.constraint);
        let skipped = |d: Id<DNode>| {
            let defining = self.split_nodes.renormalised.get(&d).is_some_and(|r| r.active);
            defining || self.is_a_minimum(d) || configured == Some(d)
        };
        !nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds)
            .into_iter()
            .any(|h| !skipped(self.bonds[h].d_node) && self.d_towards_this(h) == 1)
    }

    /// `DCM2_lc_util::illegal_lc_support(g)` (0x6742e0): `true` for a free node with the status 11 that is not a rim
    /// node of a PGM loop (`a_pgm_loop_rim_node`, 0x5f56f0), and for a free node with the status 1, 2, 3, 10, or 6
    /// thru 9. O(1).
    ///
    /// `a_pgm_loop_rim_node` gives `false` at once when the dword +120 of the global data (node +56) is 0. That
    /// dword is the count of the PGM loop hubs (notes section 32, step 7 of `resolve_more`). Refer to
    /// [`Self::a_pgm_loop_rim_node`].
    fn lc_illegal_support(&self, g: Id<GNode>) -> bool {
        let fixed = self.unmovable(g) || self.lc_fixed(g);
        let status = self.s_status(g);
        if status == RESOLVED && !fixed {
            return !self.a_pgm_loop_rim_node(g);
        }
        if fixed {
            return false;
        }
        (1..=3).contains(&status) || status == 10 || (6..=9).contains(&status)
    }

    /// `DCM2_g_node::enter_lc_subdiag(flag, stack, seed)` (slot 221, 0x673bb0) for the root: `true` if the node has
    /// the flag. Else a node for which `ok_for_last_chance_subdiag` is `true`, and that is not fixed and not dragged,
    /// goes onto the members with the flag, if its status is not 1, 2, 3, 10, or 6 thru 9. O(1).
    ///
    /// With `seed`, a node that goes onto the members becomes the seed of the subdiagram (the third argument, +40).
    ///
    /// A resolved set has its own slot 221 ([`Self::lc_enter_resolved_set`]), and so has an application set
    /// ([`Self::lc_enter_app_set`]). A two-point marker has its own slot 221
    /// too (`DCM2_two_point_marker::enter_lc_subdiag`, 0x6711c0): slot 221 of its split child. A one-point marker has
    /// the base slot 221, and the type 23 of its geometry makes `ok_for_last_chance_subdiag` give `false`.
    ///
    /// # Panics
    ///
    /// For a two-point marker with no split child: task N.6 (part b). An equal size (the vtable 0xe18f58 of the
    /// file, [`Self::lc_enter_equal_size`]), the symmetric pair (0xe1f0d0), the ladder resolved set (0xe208a8), and
    /// the chain have their own slot 221 too, which the port has. The slot 221 of a scalable g node (0x670a00) comes
    /// with task N.3.
    pub(crate) fn enter_lc_subdiag(&mut self, g: Id<GNode>, lc: &mut LastChance, seed: bool) -> bool {
        self.stop_at_scalable_slot(g, 221, "enter_lc_subdiag", 0x67_0a00);
        if self.g_nodes[g].affine.is_some() {
            return self.affine_enter_lc_subdiag(g, lc);
        }
        if let Some(sub) = self.g_nodes[g].subdiagram.as_deref() {
            // `DCM2_numerical_g_node::enter_lc_subdiag` (0x671200): slot 221 of the node of each g record of the
            // subdiagram (+528), from the record 0, with the same seed argument. The first `false` gives `false`.
            let nodes: Vec<Id<GNode>> = sub.g.iter().map(|r| r.node).collect();
            return nodes.into_iter().all(|n| self.enter_lc_subdiag(n, lc, seed));
        }
        if self.g_nodes[g].set.is_some() {
            return self.lc_enter_resolved_set(g, lc);
        }
        if self.is_app_set(g) {
            return self.lc_enter_app_set(g, lc);
        }
        if let Some(m) = self.split_nodes.markers.get(&g) {
            // `DCM2_two_point_marker::enter_lc_subdiag` (0x6711c0) is slot 221 of slot 373 (`get_child_node`,
            // 0x9b0ab0: the child a +552 with the byte +568, else the child b +560 with the byte +569, else null) with
            // the same arguments.
            let child = if m.split_a {
                m.a
            } else if m.split_b {
                m.b
            } else {
                not_ported(
                    "DCM2_two_point_marker::enter_lc_subdiag of a marker with no split child (a call on null)",
                    0x67_11c0,
                    "N.6 (part b)",
                )
            };
            return self.enter_lc_subdiag(child, lc, seed);
        }
        let node = &self.g_nodes[g];
        if let Some(pair) = node.symmetric_pair.as_deref() {
            // `DCM2_symmetric_pair::enter_lc_subdiag` (0x670b30): the supports +528 (the count +536).
            let supports = pair.supports.clone();
            return self.lc_enter_supports(&supports, lc);
        }
        if let Some(set) = node.ladder_set.as_deref() {
            // `DCM2_ladder_resolved_set::enter_lc_subdiag` (0x670bd0): the supports +544 (the count +536).
            let supports = set.supports.clone();
            return self.lc_enter_supports(&supports, lc);
        }
        if node.equally_local_pair.is_some() {
            // `DCM2_equally_local_pair::enter_lc_subdiag` (0x670d00): g1 is the seed, then slot 221 of g1, g2, and the
            // node at the other end of each support, with no seed. The first `false` gives `false`.
            let nodes = self.elp_lc_nodes(g);
            lc.sub.seed = nodes[0];
            return nodes.into_iter().all(|n| self.enter_lc_subdiag(n, lc, false));
        }
        if node.chain.is_some() {
            return self.lc_enter_chain(g, lc, seed);
        }
        if node.equal_size.is_some() {
            return self.lc_enter_equal_size(g, lc, seed);
        }
        if lc.g_flagged(g) {
            return true;
        }
        if !self.lc_ok(g) || self.unmovable(g) || self.lc_fixed(g) || self.lc_being_dragged(g) {
            return false;
        }
        let status = self.s_status(g);
        if (1..=3).contains(&status) || status == 10 || (6..=9).contains(&status) {
            return false;
        }
        lc.members.push(g);
        lc.flagged_g.push(g);
        if seed {
            lc.sub.seed = g;
        }
        true
    }

    /// `DCM2_resolved_set::enter_lc_subdiag(flag, stack, seed)` (0x670c70) of the set `set`. O(s) in the supports.
    ///
    /// The node of the first support (+528, the g node of the h node) becomes the seed. Then slot 221 of the node of
    /// each support, from the first, with no seed. The first `false` gives `false`. The members of the set that have
    /// no support do not enter.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633): the root is a resolved set (vtable 0xe0d6b8), and slot
    /// 221 of the base (0x673bb0) occurs two times, one time for each support.
    ///
    /// # Panics
    ///
    /// For a set with no support: the original reads the first item of the empty array. Also where slot 221 of a
    /// node of a support panics.
    fn lc_enter_resolved_set(&mut self, set: Id<GNode>, lc: &mut LastChance) -> bool {
        let supports = self.set_data(set).supports.clone();
        let Some(&first) = supports.first() else {
            not_ported(
                "DCM2_resolved_set::enter_lc_subdiag of a set with no support",
                0x67_0c70,
                "N.6 (part b)",
            )
        };
        lc.sub.seed = self.bonds[first].g_node;
        supports
            .iter()
            .all(|&h| self.enter_lc_subdiag(self.bonds[h].g_node, lc, false))
    }

    /// `DCM2_set_g_node::enter_lc_subdiag(flag, stack, seed)` (0x670e80) of the application set `set`: slot 221 of the
    /// rigid, scalable, uni-scalable, and bi-scalable set g nodes (vtables 0xe16490, 0xdf7820, 0xdf83f0, and
    /// 0xda2228). O(m) in the members, plus slot 221 of each member.
    ///
    /// A set with no member (the list +536 is empty) gives `false`. Else the first member becomes the seed, then
    /// slot 221 of each member from the head of the list, with no seed. The first `false` gives `false`. The original
    /// writes the seed through the pointer argument with no test of null, thus the port writes it for each caller,
    /// as [`Self::lc_enter_supports`] does.
    ///
    /// Measured with `gdb` in feat 2807 (the bi-scalable set after `scale_disallowed`): the subdiagram of the first
    /// compute has one g record, two v records, and one fixed record.
    ///
    /// # Panics
    ///
    /// Where slot 221 of a member panics.
    fn lc_enter_app_set(&mut self, set: Id<GNode>, lc: &mut LastChance) -> bool {
        let members = self.set_members(set);
        let Some(&first) = members.first() else {
            return false;
        };
        lc.sub.seed = first;
        members.into_iter().all(|m| self.enter_lc_subdiag(m, lc, false))
    }

    /// The loop of `DCM2_symmetric_pair::enter_lc_subdiag` (0x670b30) and `DCM2_ladder_resolved_set::enter_lc_subdiag`
    /// (0x670bd0) over the bonds `supports`. O(s) in the supports.
    ///
    /// A count of 0 or less gives `true`. Else, for each support from the first: the g node of the bond (+8, then +24)
    /// of the first support becomes the seed (the third argument, also when the caller gave no seed pointer, as in
    /// the original). Then slot 221 of that node with no seed, and the first `false` gives `false`.
    fn lc_enter_supports(&mut self, supports: &[Id<Bond>], lc: &mut LastChance) -> bool {
        for (i, &h) in supports.iter().enumerate() {
            let g = self.bonds[h].g_node;
            if i == 0 {
                lc.sub.seed = g;
            }
            if !self.enter_lc_subdiag(g, lc, false) {
                return false;
            }
        }
        true
    }

    /// `DCM2_equal_size::enter_lc_subdiag(flag, stack, seed)` (slot 221, 0x670ef0) of the equal size `size`. O(h) in
    /// the hes nodes, plus the slot 221 of two ends.
    ///
    /// The function has no test of the flag of `size`. With the ends g1 (the first bond, +120) and g2 (its pair, +64)
    /// of the d node of a hes node:
    ///
    /// 1. An empty hes list (+528) gives `false`.
    /// 2. With a defining hes node (`DCM2_equal_size::defining`, [`Self::equal_size_defining`]): slot 221 of g1 with
    ///    the seed argument, then, if it gives `true`, slot 221 of g2 with no seed. Else `false`.
    /// 3. Else the walk from the tail of the hes list to its head (the previous node +24 of each hes node). A hes
    ///    node with a free end goes to the next one. An end is free if its status is not 12 or 13, it is not
    ///    unmovable (slot 94), and it is not `lc_fixed`.
    /// 4. With option 1038100 (`FX2D_BEHAVIOUR`): if no end is unmovable or `lc_fixed`, the result is slot 221 of g1
    ///    and then of g2, with the seed argument, and the first `false` gives `false`. Else the next hes node.
    /// 5. Without the option: if the two ends are unmovable or `lc_fixed`, the next hes node. Else slot 221 of g1, and
    ///    if it gives `false`, slot 221 of g2, the two with the seed argument. The result is the last result.
    /// 6. After the walk, the result is `false`.
    fn lc_enter_equal_size(&mut self, size: Id<GNode>, lc: &mut LastChance, seed: bool) -> bool {
        /// The key of option 1038100 (`FX2D_BEHAVIOUR`)
        const X2D_BEHAVIOUR: i32 = 1_038_100;
        /// The node statuses 12 and 13, with which an end of a hes node is not free
        const NOT_FREE: [i32; 2] = [12, 13];
        let hes = self.equal_size(size).hes.clone();
        if hes.is_empty() {
            return false;
        }
        let ends = |s: &Self, d: Id<DNode>| s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node);
        if let Some(d) = self.equal_size_defining(size) {
            let [g1, g2] = ends(self, d);
            return self.enter_lc_subdiag(g1, lc, seed) && self.enter_lc_subdiag(g2, lc, false);
        }
        let fixed = |s: &Self, g: Id<GNode>| s.unmovable(g) || s.lc_fixed(g);
        let free = |s: &Self, g: Id<GNode>| !NOT_FREE.contains(&s.s_status(g)) && !fixed(s, g);
        let x2d = self.globals.options.flag(X2D_BEHAVIOUR);
        for &d in hes.iter().rev() {
            let [g1, g2] = ends(self, d);
            if free(self, g1) || free(self, g2) {
                continue;
            }
            if x2d {
                if fixed(self, g1) || fixed(self, g2) {
                    continue;
                }
                return self.enter_lc_subdiag(g1, lc, seed) && self.enter_lc_subdiag(g2, lc, seed);
            }
            if fixed(self, g1) && fixed(self, g2) {
                continue;
            }
            return self.enter_lc_subdiag(g1, lc, seed) || self.enter_lc_subdiag(g2, lc, seed);
        }
        false
    }

    /// `DCM2_chain_g_node::enter_lc_subdiag(flag, stack, seed)` (0x2d7250) of the chain `chain`. O(1) plus the slot
    /// 221 of one end.
    ///
    /// 1. A chain with the flag gives `true`.
    /// 2. The end: the first member (+536) if the root number of the first end (+552) is 0 or more, else the last
    ///    member if the root number of the last end (+556) is 0 or more. Else the end of the larger depth (+272), and
    ///    for the same depth that is not −1 the last member if the heap key (+264) of the first member is not more
    ///    than the heap key of the last (`comisd` and `cmovbe`, thus a NaN gives the last member). The depth −1 on the
    ///    two ends gives `false`.
    /// 3. Slot 221 of the end with the same arguments. Its result is not read.
    /// 4. If the internal d node (+560) is passive (slot 106, the base `DCM2_d_node::passive` for its class: the two
    ///    bonds are passive), the bond of the d node on the end (the first bond, else its pair) becomes active
    ///    (`DCM2_h_node::activate`, [`Self::activate_bond`]). The result is `true`.
    ///
    /// # Panics
    ///
    /// For a chain with no internal d node: the original reads the null d node.
    fn lc_enter_chain(&mut self, chain: Id<GNode>, lc: &mut LastChance, seed: bool) -> bool {
        if lc.g_flagged(chain) {
            return true;
        }
        let data = self.g_nodes[chain]
            .chain
            .as_deref()
            .expect("a chain g node has its chain data");
        let (first, last) = (data.members[0], data.members[data.members.len() - 1]);
        let [root_first, root_last] = data.end_roots;
        let d = data
            .d_node
            .expect("DCM2_chain_g_node::enter_lc_subdiag (0x2d7250) reads the internal d node (+560)");
        let end = if root_first >= 0 {
            first
        } else if root_last >= 0 {
            last
        } else {
            let (depth_first, depth_last) = (self.g_nodes[first].depth, self.g_nodes[last].depth);
            if depth_first > depth_last {
                first
            } else if depth_first < depth_last {
                last
            } else if depth_first == -1 {
                return false;
            } else if crate::branch::jbe(self.g_nodes[first].heap_key, self.g_nodes[last].heap_key) {
                last
            } else {
                first
            }
        };
        let _ = self.enter_lc_subdiag(end, lc, seed);
        let [h, pair] = self.d_nodes[d].bonds;
        if self.bonds[h].passive && self.bonds[pair].passive {
            if self.bonds[h].g_node == end {
                self.activate_bond(h);
            } else if self.bonds[pair].g_node == end {
                self.activate_bond(pair);
            }
        }
        true
    }

    /// `DCM2_h_node::d_towards_this()` (0x671680): 1 if the d node points to the g node of the bond `h`, −1 if it
    /// points to the other end, and 0 if it has no direction. O(1).
    ///
    /// Bonds with different passive states point to the active one. Two passive bonds give 0. Two active bonds point
    /// to a node that is not fixed from a fixed node, or to a star (type 15).
    #[must_use]
    pub(crate) fn d_towards_this(&self, h: Id<Bond>) -> i32 {
        let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
        let (this, other) = (self.bonds[h].g_node, self.bonds[pair].g_node);
        let passive = self.bonds[h].passive;
        if passive != self.bonds[pair].passive {
            return if passive { -1 } else { 1 };
        }
        if passive {
            return 0;
        }
        let fixed_this = self.unmovable(this) || self.lc_fixed(this);
        let fixed_other = self.unmovable(other) || self.lc_fixed(other);
        if (fixed_other && !fixed_this) || self.geometry(this).kind.0 == STAR {
            return 1;
        }
        if !fixed_this || fixed_other {
            return -i32::from(self.geometry(other).kind.0 == STAR);
        }
        -1
    }

    /// `DCM2_g_node::lc_stack_immediate_supports(arg)` (slot 219, 0x674a10) of a plain node: the d node and the
    /// other end of each active bond that points to the node, or that has no direction inside a set. O(b) in the
    /// bonds.
    ///
    /// For each active bond (the count +16 of the list +168) from the head:
    ///
    /// 1. A bond that points away (`d_towards_this` gives −1) is skipped if its d node does not define its equal size
    ///    (`defining_equal_size`). A bond with no direction is skipped if its d node is not inside a set (slot 263,
    ///    `within_set`) or its first bond is passive.
    /// 2. Slot 120 of the d node (`lc_stack_as_support`). A `false` gives `false`.
    /// 3. If the node has the circle configuration of the drag mode 2 (the object at +72 of the drag data +328, with
    ///    the configuration 4) and the d node is its constraint (+32): the byte +40 of the argument becomes 0 for
    ///    slot 220 of the other end (the second new point), and then 1 for slot 120 of the minimum d node (+24) and
    ///    slot 220 of the new fixed point (+0). A `false` gives `false`, and the next bond follows. Thus the second
    ///    new point is a member, and the new fixed point a fixed support, also in `add_fixed_supports`.
    /// 4. Else slot 220 of the other end, and a `false` gives `false`. Then a variable g node of the d node (`variable_g`) with bit 14 of +488 gets the part 0x673dc0 of slot 220 if it
    ///    has no flag, `ok_for_last_chance_subdiag` gives `true`, and it is not an illegal support. Its result is not
    ///    read.
    ///
    /// Then the active radius bonds add their r nodes ([`Self::lc_stack_radius_supports`]), and a `false` gives
    /// `false`. Then the active cf nodes
    /// (`n_active_cf`) of the cf list (+344) from the head give `DCM2_cf_node::lc_stack_v_as_support`
    /// ([`Self::lc_stack_v_as_support`]), and a `false` gives `false`.
    ///
    /// A renormalised d node has the same slot 263 (`DCM2_d_node::within_set`, 0x400a40) and slot 120 (0x674d90) as
    /// a plain d node (read with `gdb` in the vtables 0xdb7590 and 0xdbbea0). Thus the same tests apply to it. Each g
    /// node class of the port has this slot 219 (refer to [`Self::lc_ok`]).
    ///
    /// # Panics
    ///
    /// Where the d and g `lc_stack_as_support` panic.
    fn lc_stack_immediate_supports<A: SupportArg>(&self, p: Id<Partition>, g: Id<GNode>, lc: &mut A) -> bool {
        if let Some(data) = self.g_nodes[g].pgm_hub.as_deref() {
            // `DCM2_pgm_loop_hub_g_node::lc_stack_immediate_supports` (0x82bf20): slot 120 of each d node of the stack
            // +664, then slot 220 of each node of the computing stack (+648) and of the supporting stack (+656), each
            // stack from the top, then the radius bonds. A `false` gives `false`.
            if data.centroid {
                crate::pgm::not_ported(
                    "DCM2_pgm_centroid_hub_g_node::lc_stack_immediate_supports (slot 219)",
                    0x82_c070,
                );
            }
            let (ds, gs) = (
                data.computing_d.clone(),
                data.computing
                    .iter()
                    .rev()
                    .chain(data.supporting.iter().rev())
                    .copied()
                    .collect::<Vec<_>>(),
            );
            for d in ds.into_iter().rev() {
                if !self.lc_d_stack_as_support(p, d, lc) {
                    return false;
                }
            }
            for x in gs {
                if !self.lc_g_stack_as_support(p, x, lc) {
                    return false;
                }
            }
            return self.lc_stack_radius_supports(p, g, lc);
        }
        let node = &self.g_nodes[g];
        let active = usize::try_from(node.bond_counts.0[0]).expect("the active bond count is not negative");
        let bonds = nodes_of(&self.bonds, &self.bond_lists, node.bonds);
        for &h in bonds.iter().take(active) {
            let d = self.bonds[h].d_node;
            let defining = self.lc_defining_equal_size(d);
            let towards = self.d_towards_this(h);
            let first_passive = self.bonds[self.d_nodes[d].bonds[0]].passive;
            if (towards == -1 && !defining) || (towards == 0 && (!self.lc_within_set(d) || first_passive)) {
                continue;
            }
            if !self.lc_d_stack_as_support(p, d, lc) {
                return false;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let circle = self.g_nodes[g]
                .drag
                .and_then(|data| data.md_config)
                .filter(|md| md.kind == MD_CIRCLE && md.constraint == Some(d));
            if let Some(md) = circle {
                lc.set_all_fixed(false);
                if !self.lc_g_stack_as_support(p, self.bonds[pair].g_node, lc) {
                    return false;
                }
                lc.set_all_fixed(true);
                let minimum = md.minimum.expect("the configuration 4 has its minimum d node (+24)");
                let point = md.first.expect("the configuration 4 has its new fixed point (+0)");
                if !self.lc_d_stack_as_support(p, minimum, lc) || !self.lc_g_stack_as_support(p, point, lc) {
                    return false;
                }
                continue;
            }
            if !self.lc_g_stack_as_support(p, self.bonds[pair].g_node, lc) {
                return false;
            }
            if let Some(v) = self.v_variable_g(VNode::D(d))
                && self.g_nodes[v].flags & dependants::NO_LC_BOND != 0
                && !lc.g_flagged(v)
                && self.lc_ok(v)
                && !self.lc_illegal_support(v)
            {
                self.lc_g_stack_as_support_part(p, v, lc);
            }
        }
        if !self.lc_stack_radius_supports(p, g, lc) {
            return false;
        }
        let cfs: Vec<LcCf> = self.lc_cf_list(g).into_iter().filter(|cf| !cf.passive).collect();
        cfs.into_iter().all(|cf| self.lc_stack_v_as_support(p, cf, lc))
    }

    /// Slot 263 (`within_set`) of a d node: `DCM2_star_d_node::within_set` (0x9cba10) for a star d node, which needs
    /// the same set (`my_set`) of the gact node, the goth node, and the third node of its star, and the base
    /// (`System::within_set`) for each other class. `DCM2_curve_length_d_node` (0x2f3ae0) has its own slot. O(1).
    ///
    /// # Panics
    ///
    /// For a curve length d node (task N.6, part b), and where `System::within_set` panics.
    pub(crate) fn lc_within_set(&self, d: Id<DNode>) -> bool {
        if let Some(star) = self.star_of_d(d) {
            let set = self.my_set(self.gact_node(star));
            return set.is_some()
                && set == self.my_set(self.goth_node(star))
                && set == self.my_set(self.star_third_node(star));
        }
        if self.d_nodes[d].kind == ConstraintKind::CURVE_LENGTH {
            not_ported("DCM2_curve_length_d_node::within_set", 0x2f_3ae0, "N.6 (part b)");
        }
        self.within_set(d)
    }

    /// `DCM2_cf_node::lc_stack_v_as_support(arg)` (0x671380) of the active cf node `cf`. O(1).
    ///
    /// Slot 120 (`lc_stack_as_support`) of the owner of the cf node (+56), and a `false` gives `false`. For a d node
    /// (slot 65, `actual_d_node`), a d node that a directed d node replaces (`replaced_by`) also gives slot 220 of the
    /// two ends of the replacement and slot 120 of the replacement. Then slot 220 of the nodes of the first bond and
    /// the second bond of the d node gives the result. An e node gives the result of its slot 120
    /// ([`Self::lc_e_stack_as_support`]): slot 65 and slot 67 of an e node give null. An r node (slot 65 gives null,
    /// slot 67 gives the node itself) gives slot 120 ([`Self::lc_r_stack_as_support`]), and then the result of slot
    /// 220 of the node of its radius bond (+120).
    ///
    /// # Panics
    ///
    /// For a d node with a replacement: task N.6 (part b).
    fn lc_stack_v_as_support<A: SupportArg>(&self, p: Id<Partition>, cf: LcCf, lc: &mut A) -> bool {
        let d = match cf.owner {
            Cf::Dimension(d) => d,
            Cf::Equation(e) => return self.lc_e_stack_as_support(p, e, lc),
            Cf::Radius(r) => {
                return self.lc_r_stack_as_support(p, r, lc)
                    && self.lc_g_stack_as_support(p, self.radius_bond_owner(r), lc);
            }
        };
        if !self.lc_d_stack_as_support(p, d, lc) {
            return false;
        }
        if matches!(self.d_nodes[d].directed_class, Some(DirectedClass::Original { .. })) {
            not_ported(
                "lc_stack_v_as_support of a d node with a replacement (replaced_by)",
                0x67_14f0,
                "N.6 (part b)",
            );
        }
        let [b0, b1] = self.d_nodes[d].bonds;
        self.lc_g_stack_as_support(p, self.bonds[b0].g_node, lc)
            && self.lc_g_stack_as_support(p, self.bonds[b1].g_node, lc)
    }

    /// `DCM2_e_node::lc_stack_as_support(arg)` (slot 120, 0x6714a0). O(t) in the terms of `e`.
    ///
    /// 1. The g node of each passive term (+52 is 1, from the top of the stack +240) gets slot 220
    ///    (`lc_stack_as_support`), and a `false` gives `false`.
    /// 2. An e node with no flag goes onto the stack of the v nodes (+16) with the flag (`set_flag` and the notify of
    ///    the flag), and the byte `added` (the pointer +48) becomes 1. The result is `true`.
    ///
    /// Slot 18 (`set_flag`) of an e node is the base `DCM2_node::set_flag`, and slot 120 is this function (read from
    /// the e node vtable 0xdbea40 of the file).
    ///
    /// Measured with `gdb` in the CAD session 6077 (step 30, the two `execute` calls): the e node 7 goes onto the
    /// stack, and the records of the `compute` (0x678490) entry are the g records 3 6 5 2 (creation numbers) and the v
    /// records r2 e7 d5 d6 d8, with no fixed record. The port gives the same records.
    fn lc_e_stack_as_support<A: SupportArg>(&self, p: Id<Partition>, e: Id<ENode>, lc: &mut A) -> bool {
        let passive: Vec<Id<GNode>> = self.e_nodes[e]
            .terms
            .iter()
            .filter(|t| t.passive)
            .map(|t| t.variable)
            .collect();
        if !passive.into_iter().all(|g| self.lc_g_stack_as_support(p, g, lc)) {
            return false;
        }
        if !lc.e_flagged(e) {
            lc.push_dimension(VRecord::E(e));
            lc.set_added();
            lc.flag_e(e);
        }
        true
    }

    /// The radius bonds of `lc_stack_immediate_supports` (slot 219, 0x674ad0 thru 0x674c4f): for the first bonds
    /// of the list +176 (the count +16, thus the active bonds), from the head, slot 120 of the r node
    /// ([`Self::lc_r_stack_as_support`]). A `false` gives `false`. O(r) in the radius bonds.
    ///
    /// Slot 120 of the four r node classes of the port (`DCM2_r_node`, `DCM2_lock_r_node`, `DCM2_directed_r_node`,
    /// and `DCM2_renormalise_r_node`) is the base `DCM2_v_node::lc_stack_as_support` (0x66d820), and slot 119 is the
    /// base `ok_for_last_chance_subdiag` (0x66d390, gives 1), read from the vtables of the file. Thus the original
    /// takes the inline path, which does the same steps as the call.
    fn lc_stack_radius_supports<A: SupportArg>(&self, p: Id<Partition>, g: Id<GNode>, lc: &mut A) -> bool {
        let node = &self.g_nodes[g];
        let Some(list) = node.radius_bonds else {
            return true;
        };
        let count = usize::try_from(node.radius_bond_counts.0[0]).unwrap_or(0);
        nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
            .into_iter()
            .take(count)
            .all(|h| self.lc_r_stack_as_support(p, self.radius_bonds[h].r_node, lc))
    }

    /// `DCM2_v_node::lc_stack_as_support(arg)` (slot 120, 0x66d820) of the r node `r`. O(1).
    ///
    /// 1. Slot 119 (`ok_for_last_chance_subdiag`, 0x66d390) gives 1.
    /// 2. The variable of the r node (+128) whose cf node is passive (+52 is 1) gets slot 220 of its g node. A `false`
    ///    gives `false`.
    /// 3. An r node with no flag goes to the part 0x66d580. Slot 82 (`renormalised`) gives 0 for the r node classes
    ///    other than `DCM2_renormalise_r_node` (0x93dec0 gives 1), but slot 7 (`an_r_node`, 0xb85550) asks slot 68
    ///    (`actual_r_node`, 0x93de10, the node itself), thus each r node goes onto the stack +16, not onto +24. The
    ///    byte `added` becomes `true`, and the r node gets the flag. Slot 122 (`is_a_minimum`, 0x287540) gives 0 for
    ///    each r node class.
    ///
    /// The result is 1 after step 2.
    fn lc_r_stack_as_support<A: SupportArg>(&self, p: Id<Partition>, r: Id<RNode>, lc: &mut A) -> bool {
        if let Some(v) = self.r_nodes[r].variable
            && self.dimension_cf_passive(v)
            && !self.lc_g_stack_as_support(p, v, lc)
        {
            return false;
        }
        if !lc.r_flagged(r) {
            lc.push_dimension(VRecord::V(VNode::R(r)));
            lc.set_added();
            lc.flag_r(r);
        }
        true
    }

    /// `DCM2_d_node::lc_stack_as_support(arg)` (slot 120, 0x674d90) of a plain d node, with
    /// `DCM2_v_node::lc_stack_as_support` (0x66d820 and its part 0x66d580). O(1).
    ///
    /// `ok_for_last_chance_subdiag` (slot 119, 0x66d390) gives `true`. A d node with no flag goes onto a stack with
    /// the flag, and the byte `added` becomes `true`. The stack is +5800 ([`LastChance::dimensions`]) if slot 82
    /// (`renormalised`, [`Self::d_directed`]) is `false` or slot 7 (`an_r_node`, 0xb85550) is `true`. Else slot 65
    /// (`actual_d_node`, 0x287640: the d node itself) goes onto the stack +6856 ([`LastChance::renormalised`]). Then
    /// the part 0x66d580 reads slot 122 (`is_a_minimum`). For a minimum d node, the dword at the pointer of the
    /// argument +88 becomes 1 if it is 0. `collect` (0x67b480, decompiled lines 520 thru 551) gives the collect
    /// argument +56 to `add_dependants` as `DCM2_lc_drag_min_dist_mode*`, and to `add_fixed_supports` as the argument
    /// +88. Interpretation, not measured: `execute` (0x67c830, decompiled line 127) puts the address of the drag mode
    /// (+26056, [`LastChance::drag_mode`]) there.
    ///
    /// A d node with a variable (the cf node +128) whose cf node is passive (+52 is 1) first gives slot 220 of the
    /// variable g node (the g node of the cf node), and a `false` gives `false`.
    ///
    /// Measured with `gdb` in `x2_comsol_polygon` (step 633): the three d nodes of the supports are renormalised d
    /// nodes (vtable 0xdbbea0), with slot 82 0x3fe3a0, slot 7 0xb85550, and slot 65 0x287640.
    ///
    /// Each d node class has this slot 120 (read from the vtables of the file: also the star d nodes, the midpoint,
    /// symmetric, patterned, minimum, copy, and directed d nodes). Slot 119 gives 1 for each class (0x66d390, and
    /// 0x6f05b0 for the star d nodes). `equal_para_pnode` (0x40b7c0) reads the handler +288: the port makes a
    /// handler only for an internal distance, and that handler gives null (0x471360).
    ///
    /// Then a d node with an equal size (slot 77) that does not define it, whose size has a defining hes node
    /// (`DCM2_equal_size::defining`): the size gets slot 220 (the base, thus a size with no flag needs
    /// `ok_for_last_chance_subdiag` and no illegal support, and else gives `false`), and then slot 120 of the defining
    /// d node (`DCM2_hes_node::dimension_node`) and slot 220 of the nodes of its two bonds give the result.
    fn lc_d_stack_as_support<A: SupportArg>(&self, p: Id<Partition>, d: Id<DNode>, lc: &mut A) -> bool {
        if let Some(v) = self.v_variable_g(VNode::D(d))
            && self.dimension_cf_passive(v)
            && !self.lc_g_stack_as_support(p, v, lc)
        {
            return false;
        }
        if !lc.d_flagged(d) {
            if self.d_directed(d) {
                lc.push_renormalised(d);
            } else {
                lc.push_dimension(VRecord::V(VNode::D(d)));
            }
            lc.set_added();
            lc.flag_d(d);
            if self.is_a_minimum(d) {
                let (_, mode) = lc.drag();
                if *mode == 0 {
                    *mode = 1;
                }
            }
        }
        let Some(size) = self.equal_size_of_d(d) else {
            return true;
        };
        if self.lc_defining_equal_size(d) {
            return true;
        }
        let Some(defining) = self.equal_size_defining(size) else {
            return true;
        };
        if !lc.g_flagged(size) {
            if !self.lc_ok(size) || self.lc_illegal_support(size) {
                return false;
            }
            self.lc_g_stack_as_support_part(p, size, lc);
        }
        let [b0, b1] = self.d_nodes[defining].bonds;
        self.lc_d_stack_as_support(p, defining, lc)
            && self.lc_g_stack_as_support(p, self.bonds[b0].g_node, lc)
            && self.lc_g_stack_as_support(p, self.bonds[b1].g_node, lc)
    }

    /// `DCM2_g_node::lc_stack_as_support(arg)` (slot 220, 0x6744e0 and its part 0x673dc0) of a plain node. O(1).
    ///
    /// A node with the flag gives `true`. A node for which `ok_for_last_chance_subdiag` is `false`, or that is an
    /// illegal support, gives `false`. Else the part 0x673dc0 ([`Self::lc_g_stack_as_support_part`]).
    ///
    /// A star has its own slot 220 ([`Self::lc_star_stack_as_support`]), which reads the flag of the star only after
    /// its ends and its star d nodes. Each other class of the port has this slot (refer to [`Self::lc_ok`]).
    ///
    /// # Panics
    ///
    /// Where the part panics.
    fn lc_g_stack_as_support<A: SupportArg>(&self, p: Id<Partition>, g: Id<GNode>, lc: &mut A) -> bool {
        if self.g_nodes[g].star.is_some() {
            return self.lc_star_stack_as_support(p, g, lc);
        }
        if lc.g_flagged(g) {
            return true;
        }
        if !self.lc_ok(g) || self.lc_illegal_support(g) {
            return false;
        }
        self.lc_g_stack_as_support_part(p, g, lc);
        true
    }

    /// `DCM2_star_node::lc_stack_as_support(arg)` (slot 220, 0x674fc0) of the star `star`: the slot 220 of the star
    /// class of each star (`DCM2_midpt_star`, `DCM2_symmetry_star`, `DCM2_pattern_star`, `DCM2_patt2d_star`, and
    /// `DCM2_equal_relative_transform_star`, read from the vtables of the file). O(1).
    ///
    /// 1. Slot 220 of the gact node, the goth node, and the third node (the node of the first bond of the d node
    ///    +544), in this sequence. A `false` gives `false`.
    /// 2. Slot 120 of the three star d nodes (+528, +536, +544), in this sequence. A `false` gives `false`.
    /// 3. A star with the flag gives `true`. Else the part 0x673dc0 ([`Self::lc_g_stack_as_support_part`]) if
    ///    `ok_for_last_chance_subdiag` gives `true` and the star is not an illegal support, and else `false`.
    ///
    /// Thus a star with the flag also gives its star d nodes to the stack. Measured with `gdb` in the CAD model of
    /// seed 5894 (the first `add_supports` of the last chance after the passive symmetry star): slot 219 of the axis
    /// calls this slot of the star, which has the flag, and slot 120 of the d nodes +528, +536, and +544 (40, 40, and
    /// 41) follows. The order of the stack +5800 then gives the order of `activate_passive` (0x66f030).
    fn lc_star_stack_as_support<A: SupportArg>(&self, p: Id<Partition>, star: Id<GNode>, lc: &mut A) -> bool {
        let ends = [self.gact_node(star), self.goth_node(star), self.star_third_node(star)];
        if !ends.into_iter().all(|g| self.lc_g_stack_as_support(p, g, lc)) {
            return false;
        }
        let d_nodes = self.g_nodes[star]
            .star
            .as_ref()
            .expect("a star g node has its star data")
            .d_nodes;
        for d in d_nodes {
            let d = d.expect("a star g node has three star d nodes");
            if !self.lc_d_stack_as_support(p, d, lc) {
                return false;
            }
        }
        if lc.g_flagged(star) {
            return true;
        }
        if !self.lc_ok(star) || self.lc_illegal_support(star) {
            return false;
        }
        self.lc_g_stack_as_support_part(p, star, lc);
        true
    }

    /// `DCM2_g_node::lc_stack_as_support(arg)` (the part 0x673dc0). The result is `true`. O(b) in the bonds of `g`
    /// (`lc_being_dragged`).
    ///
    /// 1. A star (type 15) or an equal size (slot 267) goes onto the members (+8). Else a fixed support
    ///    (`fixed_lc_support`) goes onto the fixed stack (+32), and an artificially fixed one sets the byte at the
    ///    pointer +64. Else, with the argument byte +40 (`add_fixed_supports`), the node goes onto the fixed stack,
    ///    and without it onto the members.
    /// 2. LABEL_6, the drag marks: a point, a circle, or the type 12 (the type & ~2 is 0, or 12), in the last command
    ///    3 or 5 (+2800 of the partition), with the bits 0x600000 of +488 or `lc_being_dragged`, gets the flag
    ///    `fl_dragged` (the pointer +80) if it has no such flag and the byte +40 is 0.
    /// 3. The byte at the pointer +48 becomes 1, and the node gets the flag (+0).
    fn lc_g_stack_as_support_part<A: SupportArg>(&self, p: Id<Partition>, g: Id<GNode>, lc: &mut A) {
        let kind = self.geometry(g).kind.0;
        if kind == STAR || self.g_nodes[g].equal_size.is_some() {
            lc.push_member(g);
        } else {
            let (root, first) = lc.root_and_first();
            let (fixed, af) = self.fixed_lc_support(g, root, first);
            if fixed || lc.all_fixed() {
                lc.push_fixed(g, af);
            } else {
                lc.push_member(g);
            }
        }
        if self.lc_drag_mark(p, g) && !lc.all_fixed() {
            let (dragged, _) = lc.drag();
            if !dragged.contains(&g) {
                dragged.push(g);
            }
        }
        lc.set_added();
        lc.flag_g(g);
    }

    /// The test of the drag marks of `lc_stack_as_support` (0x673dc0, LABEL_6) and `g_hit` (0x674540): a point, a
    /// circle, or the type 12, in the last command 3 or 5 (the partition +2800), with the bits 0x600000 of +488 or
    /// `lc_being_dragged`. O(b) in the bonds of `g`.
    ///
    /// Measured with `gdb` in the generated CAD model of seed 1715 (a drag): the records at the entry of the first
    /// `compute` (0x678490) (g 6 4, v 66 44 11, fixed 5, by the creation numbers) and the residual of
    /// `solve_numerically` (0x3f804568a6a0d38f) are the same in the port. The next pass of the original goes to the
    /// drag mode 2 with a new v record (the creation number 192), where the port stops by name.
    pub(super) fn lc_drag_mark(&self, p: Id<Partition>, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        (kind & !2 == 0 || kind == TYPE_12)
            && matches!(self.partitions[p].last_command, 3 | 5)
            && (self.g_nodes[g].flags & 0x60_0000 != 0 || self.lc_being_dragged(g))
    }

    /// `DCM2_last_chance_subdiag::add_fixed_supports(arg)` (0x66f8e0): slot 219 ([`Self::lc_stack_immediate_supports`])
    /// of each node of the g stack of `collect`, from the top, with the argument byte +40 set, thus each new support
    /// goes onto the fixed stack. The stack and the flag of the argument are the four stacks and the flag A of
    /// `collect`. A node that slot 219 pushes onto the g stack moves the index by one more item, thus the loop reads
    /// only the items that were on the stack at its start. The result is `false` if a slot 219 gives `false`.
    /// O(n·b) in the nodes and their bonds.
    ///
    /// Measured with `gdb` in the CAD session 3 (step 25): the first call has the stacks (4, 4, 0, 0) of the g, v, d,
    /// and fixed nodes, adds nothing, and gives 1, as the port.
    ///
    /// # Panics
    ///
    /// Where [`Self::lc_stack_immediate_supports`] panics.
    fn lc_add_fixed_supports(
        &self,
        p: Id<Partition>,
        lc: &mut LastChance,
        stacks: &mut LcStacks,
        flags: &mut LcFlags,
    ) -> bool {
        let mut arg = FixedSupportArg {
            all_fixed: true,
            stacks,
            flags,
            root: lc.root,
            first: lc.first,
            dragged: &mut lc.dragged,
            drag_mode: &mut lc.drag_mode,
        };
        let mut count = arg.stacks.g.len();
        let mut index = 0;
        while index < count {
            let g = arg.stacks.g[arg.stacks.g.len() - 1 - index];
            arg.all_fixed = true;
            if !self.lc_stack_immediate_supports(p, g, &mut arg) {
                return false;
            }
            let now = arg.stacks.g.len();
            index += now - count + 1;
            count = now;
        }
        true
    }

    /// `DCM2_lc_util::fixed_lc_support(g, root, first, af)` (0x673b30). The result is the pair (fixed, af). O(1).
    ///
    /// With `first`, `af` is `is_this_AF` for a node that is not the root, and an artificially fixed node is fixed.
    /// Each other node is fixed if it is unmovable (slot 94), `lc_fixed`, or `lc_being_dragged`.
    /// `DCM2_artificially_fixed::is_this_AF` (0xb41a50, `System::is_this_af`) looks for the node in the stack of the
    /// object at +3216 of the partition of the node. Without `first`, or for the root, the port gives `af` = `false`.
    ///
    /// # Panics
    ///
    /// With `first`, for an artificially fixed node that is not the root: the result (`true`, `true`) and its reader
    /// come with task N.6 (no scenario measured them).
    fn fixed_lc_support(&self, g: Id<GNode>, root: Id<GNode>, first: bool) -> (bool, bool) {
        assert!(
            !(first && g != root && self.is_this_af(self.partition_of(g), g)),
            "an artificially fixed support in fixed_lc_support (0x673b30) comes with task N.6"
        );
        (self.unmovable(g) || self.lc_fixed(g) || self.lc_being_dragged(g), false)
    }
}

mod build;
mod compute;
mod dependants;
mod drag;
mod increm;
mod modify;
mod process;
mod tail;

pub use self::modify::LcModify;

#[cfg(test)]
mod tests;
