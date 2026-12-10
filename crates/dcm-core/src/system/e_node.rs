//! The equation node: `DCM2_e_node` (0x128 bytes, constructor 0x459360, vtable 0xdbea40) and its equation object
//! (notes section 47.2).
//!
//! The base class of the e node is `DCM2_v_node`, the same base as the d node. The e node holds its terms in a stack
//! (+240): an add puts the new term at the start, thus the newest term is first. The port keeps the stack in a
//! `Vec` with the newest term at the index 0. Each field gives its offset in the original.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::list::{Linked, Links, NodeList, move_to_list};
use crate::options::keys;
use crate::system::nodes::{DNode, GNode};
use crate::system::variable_solve::Cf;
use crate::system::{Partition, System};

/// The `DCM_e_type` of an equation (the equation object +16).
#[repr(transparent)]
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub struct EType(pub i32);

impl EType {
    /// 0: `DCM_LINEAR_EQUATION`, the default of `equation_type`
    pub const LINEAR: Self = Self(0);
    /// 1: `DCM_NON_LINEAR_EQUATION`
    pub const NON_LINEAR: Self = Self(1);
    /// 2: `DCM_INEQUALITY`
    pub const INEQUALITY: Self = Self(2);
    /// 3: `DCM_RIGID_LINEAR_EQUATION`
    pub const RIGID_LINEAR: Self = Self(3);
    /// 4: `DCM_RIGID_LINEAR_INEQUALITY`
    pub const RIGID_LINEAR_INEQUALITY: Self = Self(4);
}

/// The class of an e node. `add_e` (0x62cc90) and `add_e(double, void *)` (0x62ce20) select it from the type of the
/// callback `equation_type` and from option 10420 (`BLOCK_OLD_INEQUALITIES`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum EClass {
    /// `DCM2_e_node` (0x128 bytes, vtable 0xdbea40). Its `inequality()` (slot 160, 0x4581f0) gives 0, also for an
    /// equation object of an inequality type.
    Equation,
    /// `DCM2_inequality_e_node` (0x138 bytes, vtable 0xde5620): the type `DCM_INEQUALITY` with option 10420 off. Its
    /// `inequality()` (0x65af20) gives 1.
    Inequality,
    /// `DCM2_linear_inequality_e_node` (0x138 bytes, vtable 0xde5b48): the type `DCM_RIGID_LINEAR_INEQUALITY` with
    /// option 10420 on. Its `inequality()` (0x65bdb0) gives 1.
    LinearInequality,
}

impl EClass {
    /// `DCM2_e_node::inequality()` (slot 160 of the vtable, +1280): 1 for the two inequality classes. O(1).
    #[must_use]
    pub const fn inequality(self) -> bool {
        matches!(self, Self::Inequality | Self::LinearInequality)
    }
}

/// The bounds of a `DCM2_inequality` (0x40 bytes, the equation object of the type `DCM_INEQUALITY`): the results of the
/// callbacks `inequality_minimum` and `inequality_maximum`. A callback that gives false writes no value, thus the
/// value of a bound with no flag is the last value that a callback wrote (0.0 at the start).
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Bounds {
    /// The minimum flag (+40): the result of `inequality_minimum`
    pub has_minimum: bool,
    /// The maximum flag (+41): the result of `inequality_maximum`
    pub has_maximum: bool,
    /// The minimum (+48)
    pub minimum: f64,
    /// The maximum (+56)
    pub maximum: f64,
}

impl Bounds {
    /// `DCM2_inequality` slot 18 (+144, `has_maximum`) and slot 16 (+128, `maximum`): the maximum, if it has one.
    #[must_use]
    pub const fn maximum(&self) -> Option<f64> {
        if self.has_maximum { Some(self.maximum) } else { None }
    }

    /// `DCM2_inequality` slot 17 (+136, `has_minimum`) and slot 15 (+120, `minimum`): the minimum, if it has one.
    #[must_use]
    pub const fn minimum(&self) -> Option<f64> {
        if self.has_minimum { Some(self.minimum) } else { None }
    }
}

/// The equation object of an e node (+264): `DCM2_linear_equation` (0x30 bytes), `DCM2_non_linear_equation` (0x30
/// bytes), `DCM2_inequality` (0x40 bytes, the type 2), or `DCM2_linear_inequality` (0x30 bytes, the type 4). Each field
/// gives its offset in the equation object.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Equation {
    /// The type (+16)
    pub kind: EType,
    /// The flag word (+20). Bit 0: the constant is fixed. Bit 1: the constant comes from `equation_constant_value`.
    /// Bit 2: `equation_residual` gives `DCM_EQUATION_FAIL` with no callback.
    pub flags: u32,
    /// The internal offset (+24), which the residual adds to the constant
    pub offset: f64,
    /// The application pointer of the equation (+32)
    pub app: AppPtr,
    /// The constant k (+40): the result of `equation_constant_value`, or the `double` of `add_e`
    pub constant: f64,
    /// The bounds of a `DCM2_inequality` (the type 2). The other equation objects have no bounds
    pub bounds: Bounds,
}

impl Equation {
    /// Slot 6 (`linear_equation`) of the equation object, which `DCM2_e_node::linear_equation` (0x458160) calls. O(1).
    ///
    /// Only `DCM2_linear_equation` (0x45d870) gives 1: the types 0 and 3 (`make_explicitly_rigid`, 0x45c8b0, changes
    /// the type 0 to 3 in the same object). `DCM2_non_linear_equation`, `DCM2_inequality`, and
    /// `DCM2_linear_inequality` have the base function `DCM2_equation::linear_equation` (0x45d760), which gives 0
    /// (read in the vtables 0xd8fa70 and 0xd8fb40).
    #[must_use]
    pub const fn linear_equation(&self) -> bool {
        matches!(self.kind, EType::LINEAR | EType::RIGID_LINEAR)
    }
}

/// One term of an e node: a `DCM2_cf_node` (0x50 bytes) from a variable to the e node, with its
/// `DCM2_equation_coefficient` at +72. Each field gives its offset in the coefficient object.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Term {
    /// The g node of the cf list (+344) that holds the cf node: a variable, or a geometry of a non-linear equation (a
    /// g node term)
    pub variable: Id<GNode>,
    /// The application pointer of the coefficient (+8), the third argument of `equation_coefficient_value`
    pub app: AppPtr,
    /// The coefficient value (+16): the last result of `equation_coefficient_value`, or the fixed `double`
    pub value: f64,
    /// The internal offset of the coefficient (+24)
    pub offset: f64,
    /// `true` for the fixed coefficient of `add_v_to_e(double, e, v)`, which reads no callback
    pub fixed: bool,
    /// The passive state of the cf node (`DCM2_ap_node::passify`): the resolve of a variable makes the cf nodes of
    /// the other variables of its e node passive
    pub passive: bool,
    /// The component (+80) of a g node term (`DCM2_gcf_node`, 0x58 bytes): a geometry term has one cf node for each
    /// freedom. `None` for the term of a variable (`DCM2_cf_node`).
    pub component: Option<usize>,
    /// The clock value of the last move of the cf node in the cf list (+344) of a public variable
    /// ([`super::variables::PublicVariable::cf_clock`]). 0 for the term of a geometry.
    pub cf_stamp: u64,
}

/// An equation node: `DCM2_e_node` (0x128 bytes, constructor 0x459360, vtable 0xdbea40).
#[derive(Debug)]
pub struct ENode {
    /// The list fields (+8, +16, +24): the list is the e node list of the partition (+184)
    pub links: Links<ENode>,
    /// The class of the node (its vtable)
    pub class: EClass,
    /// The equation object (+264)
    pub equation: Equation,
    /// The stack of the v node terms and of the g node terms (+240), the newest term first
    pub terms: Vec<Term>,
    /// The creation number (`DCM2_v_node` +148): the counter at manager globals +40 after its increment
    pub creation_number: i32,
    /// The internal statuses of the s node (+72, +76, +80). The constructor writes 16 (`UNKNOWN`).
    pub s_status: [i32; 3],
    /// The two stored internal statuses (+84, +88), as for `DNode::stored_status`
    pub stored_status: [i32; 2],
    /// The public status (`DCM2_v_node` +216), a `d_node_status`. The constructor writes 0.
    pub status: i32,
    /// The two previous public statuses (+220, +224)
    pub previous_status: [i32; 2],
    /// The change mark (`DCM2_v_node` +144), with the values of `GNode::changed`. The constructor writes 2.
    pub changed: i32,
    /// The integer of the node (+48): the partition number that `partition()` writes, as for `GNode::number`
    pub number: i32,
    /// The walk flag of `partition()` (a bit of +32), as for `GNode::walk`
    pub walk: bool,
    /// The bit 0 of the flag word +228: the e node depends on an inequality. `mark_dependents` of the two inequality e
    /// nodes (0x65afb0, 0x65b030) and `propagate_depends_on_inequality` (0xb7f250) set it
    pub depends_on_inequality: bool,
    /// The bit 0 of the dword +272: `DCM2_e_node_list::set_fully_incremental` (0x72f2c0) sets it on each e node of the
    /// e node list, and the constructor and `DCM2_e_node::initialise` (0x45bcf0) write 0 into the dword.
    /// `DCM_last_evaluation_type_e` (0x697150) reads it.
    pub fully_incremental: bool,
    /// The threshold of an inequality e node (+296): the linear resolution (manager globals +88) or the angular
    /// resolution (+96) for an angle, or the value that `mark_dependents` writes. A cell, because the readers of the
    /// threshold (`threshold`, 0x65ba10, and `satisfied`, 0x65b630) write it the first time
    pub threshold: core::cell::Cell<f64>,
    /// The flag +304 of an inequality e node: the threshold has a value. Only the constructor clears it, thus a value
    /// that `mark_dependents` writes after the first read stays
    pub threshold_set: core::cell::Cell<bool>,
}

impl ENode {
    /// The application pointer of the e node: the pointer of its equation object (+32).
    #[must_use]
    pub const fn app(&self) -> AppPtr {
        self.equation.app
    }
}

impl Linked for ENode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// The flag word (+20) of the equation object of `add_e(app, false)`: `4·a3 + 2` with `a3 = false` (the constructor
/// `DCM2_linear_equation(type, app, a3, mg)`, 0x45d110). Bit 1: the constant comes from `equation_constant_value`.
const FLAGS_FROM_CALLBACK: u32 = 2;
/// The flag word of `add_e(app, true)` (slot 21 of the PGM interface): `4·a3 + 2` with `a3 = true`. Bit 2: the frustum
/// wrapper sends no status, no satisfied status, and no residual of the equation to the application.
pub(crate) const FLAGS_PGM: u32 = 6;
/// The bit 2 of the flag word: an equation of the PGM (refer to [`FLAGS_PGM`])
pub(crate) const FLAG_PGM: u32 = 4;
/// The flag word of `DCM2_linear_equation(value)` (0x45d0d0): the bit 0, the constant is fixed.
const FLAGS_FIXED: u32 = 1;
/// The flag word of `DCM2_linear_equation(type, value, app)` (0x45d150): the bits 0 and 1.
const FLAGS_FIXED_FROM_APPLICATION: u32 = 3;
/// The longevity `CHANGED_UNTIL_RE_EVALUATE` (0) of `DCM2_idimension_system::changed`.
const CHANGED_UNTIL_RE_EVALUATE: i32 = 0;
/// The change mark "no change" (2).
const NO_CHANGE: i32 = 2;
/// The g node types that `DCM2_g_node::add_reference` (0x60e680) accepts: the bits of 0x800287F (the types 0 thru 6,
/// 11, 13, and 27).
const TERM_TYPES: u64 = 0x0800_287F;
/// The internal status `NOT_RESOLVABLE` (2).
const NOT_RESOLVABLE: i32 = 2;

/// The owner (+56) of a cf node in the cf list (+344) of a g node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum CfOwner {
    /// An e node that has the g node as a term
    E(Id<ENode>),
    /// The d node of a dimension variable or of the variable of a chain
    D(Id<DNode>),
    /// The r node of the variable of an r node (`DCM_add_vr`)
    R(Id<super::nodes::RNode>),
}

impl<F: Application> System<F> {
    /// The cf list (+344) of `g`: each cf node from the head, with its owner (+56) and its passive state (+52).
    /// O(t) in the cf nodes of a variable, and O(e·t) in the e nodes and their terms for a geometry.
    ///
    /// - A public variable: the list of [`Self::public_cf_list`]. `add_reference` puts the new cf node at the head,
    ///   `activate` moves a cf node to the head, and `passify` moves it to the tail.
    /// - The variable of a chain: its d node. The port keeps no passive state of that cf node, and the chain resolve
    ///   makes no cf node passive. Thus the cf node is active.
    /// - A geometry: one cf node (`DCM2_gcf_node`) for each freedom of each g node term of a non-linear equation. The
    ///   port keeps no list in the geometry. It takes the e nodes from the newest creation number, and assumes that
    ///   the terms of the e nodes come in the sequence of the e nodes.
    pub(crate) fn cf_list(&self, g: Id<GNode>) -> Vec<(CfOwner, bool)> {
        let node = &self.g_nodes[g];
        if node.public_variable.is_some() {
            return self
                .public_cf_list(g)
                .into_iter()
                .map(|(cf, passive)| match cf {
                    Cf::Equation(e) => (CfOwner::E(e), passive),
                    Cf::Dimension(d) => (CfOwner::D(d), passive),
                    Cf::Radius(r) => (CfOwner::R(r), passive),
                })
                .collect();
        }
        if let Some(chain) = node.variable.as_ref() {
            return vec![(CfOwner::D(chain.d_node), false)];
        }
        let mut equations: Vec<(i32, Id<ENode>)> = self
            .e_nodes
            .iter()
            .filter(|(_, e)| e.terms.iter().any(|t| t.variable == g))
            .map(|(e, node)| (node.creation_number, e))
            .collect();
        equations.sort_by_key(|&(number, _)| std::cmp::Reverse(number));
        equations
            .into_iter()
            .flat_map(|(_, e)| {
                self.e_nodes[e]
                    .terms
                    .iter()
                    .filter(|t| t.variable == g)
                    .map(move |t| (CfOwner::E(e), t.passive))
            })
            .collect()
    }

    /// `DCM2_s_node::set_worse_status(s)` (slot 30, 0x9d65f0) of an e node: if the internal status of the state is
    /// more than `s` (signed), `DCM2_s_node::set_status` (slot 29, 0x9d6660) writes `s`, and the result is `true`.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For the status 2 (`NOT_RESOLVABLE`): `set_status` then calls `evaluation_exit_opportunity` of the manager
    /// (task B.2).
    pub fn set_worse_e_status(&mut self, e: Id<ENode>, s: i32) -> bool {
        let k = crate::system::edit::status_slot(self.globals.apply_state.0);
        let node = &mut self.e_nodes[e];
        if node.s_status[k] <= s {
            return false;
        }
        assert!(
            s != NOT_RESOLVABLE,
            "DCM2_s_node::set_status (0x9d6660) of an e node with NOT_RESOLVABLE comes with task B.2"
        );
        node.s_status[k] = s;
        true
    }

    /// `DCM2_idim_sys_manager::add_e(ae, false)` (0x68f8c0) and the partition `add_e(ae, false)` (0x62cc90): a new
    /// equation. O(t) in the terms (none).
    ///
    /// The e node goes into the partition of `next_idim_sys` (0x6ac520): a new partition while the partitions are
    /// active (manager byte +32). `add_v_to_e` then merges it.
    ///
    /// 1. `DCM2_frustum_wrapper::equation_type`: the callback `equation_type`.
    /// 2. The constructor `DCM2_e_node(list, ae, false, mg, gd, type)` (0x459360) at the head of the e node list
    ///    (+184) of the partition, with the equation object of the type.
    /// 3. Slot 50 (`update_cache(true)`, [`Self::update_e_cache`]): for a linear equation, `equation_constant_value`.
    /// 4. The manager deletes the two checkers. Slot 31 (`new_v_node`) is the base function.
    ///
    /// The types 2 and 4 depend on option 10420 (`BLOCK_OLD_INEQUALITIES`): the type 2 (`DCM_INEQUALITY`) gives a
    /// `DCM2_inequality_e_node` (0x65b8e0) with the option off, and the type 4 (`DCM_RIGID_LINEAR_INEQUALITY`) gives a
    /// `DCM2_linear_inequality_e_node` (0x65bbd0) with the option on. In the other two cases the partition gives null:
    /// the manager has called `next_idim_sys` before, and it deletes the two checkers after. The equation object of the
    /// type 2 is a `DCM2_inequality` (0x45d340), whose `update_cache(true)` (0x45cb70) asks `inequality_minimum`, then
    /// `inequality_maximum`. The type 4 has a `DCM2_linear_inequality` (0x45d380) with the flag word 2, whose
    /// `update_cache(true)` (0x45cbd0) asks `equation_constant_value`.
    ///
    /// # Panics
    ///
    /// For a rigid linear equation (the type 3), which comes with a subsequent part of task B.2.
    pub fn add_equation(&mut self, ae: AppPtr) -> Option<Id<ENode>> {
        let p = self.next_idim_sys();
        let kind = EType(self.app.equation_type(ae).0);
        let block_old = self.globals.options.flag(keys::BLOCK_OLD_INEQUALITIES);
        let refused =
            (kind == EType::INEQUALITY && block_old) || (kind == EType::RIGID_LINEAR_INEQUALITY && !block_old);
        if refused {
            self.re_evaluate_checker = None;
            self.dynamic_checker = None;
            return None;
        }
        assert!(
            kind != EType::RIGID_LINEAR,
            "the rigid linear equation of add_e (0x62cc90) comes with task B.2 (rigid equations)"
        );
        let e = self.insert_e_node(
            p,
            Equation {
                kind,
                flags: FLAGS_FROM_CALLBACK,
                offset: 0.0,
                app: ae,
                constant: 0.0,
                bounds: Bounds::default(),
            },
        );
        self.e_nodes[e].class = match kind {
            EType::INEQUALITY => EClass::Inequality,
            EType::RIGID_LINEAR_INEQUALITY => EClass::LinearInequality,
            _ => EClass::Equation,
        };
        self.update_e_cache(e, true);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        Some(e)
    }

    /// `DCM2_idim_sys_manager::add_e(ae, true)` (0x68f8c0) and the partition `add_e(ae, true)` (0x62cc90): the
    /// equation of slot 21 of the PGM interface (`add_e`, 0x814840). O(1).
    ///
    /// With the PGM flag, the manager does not ask `allowed_to_add_v` and does not call `new_v_node`, and
    /// `DCM2_frustum_wrapper::equation_type` (0x55fef0) gives 0 (`DCM_LINEAR_EQUATION`) with no callback. The
    /// constructor `DCM2_e_node(list, ae, true, mg, gd, 0)` makes a `DCM2_linear_equation` with the flag word 6
    /// (`FLAGS_PGM`). Thus slot 50 (`update_cache(true)`, 0x45cdb0) asks `equation_constant_value` of the application
    /// frustum, and the frustum wrapper sends no `e_status`, no `e_satisfied_status`, and no `equation_residual` for
    /// the node (the bit 2 of the flag word). The manager deletes the two checkers.
    pub fn add_pgm_equation(&mut self, ae: AppPtr) -> Id<ENode> {
        let p = self.next_idim_sys();
        let e = self.insert_e_node(
            p,
            Equation {
                kind: EType::LINEAR,
                flags: FLAGS_PGM,
                offset: 0.0,
                app: ae,
                constant: 0.0,
                bounds: Bounds::default(),
            },
        );
        self.update_e_cache(e, true);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        e
    }

    /// The constructor of `DCM2_e_node` (0x459360, 0x459530, and 0x459760) with the equation object `equation`: the
    /// `DCM2_v_node` constructor gives the creation number (the counter of the manager globals +40 after its
    /// increment) and the statuses, and the node goes to the head of the e node list (+184) of `p`. O(1).
    fn insert_e_node(&mut self, p: Id<Partition>, equation: Equation) -> Id<ENode> {
        let list = self.equation_list(p);
        self.insert_e_node_into(list, equation)
    }

    /// The constructor of `DCM2_e_node` (0x459360, 0x459530, 0x459690, and 0x459760) with the equation object
    /// `equation` at the head of the e node list `list`. The class is [`EClass::Equation`]. O(1).
    pub(crate) fn insert_e_node_into(&mut self, list: Id<NodeList<ENode>>, equation: Equation) -> Id<ENode> {
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let e = self.e_nodes.insert(ENode {
            links: Links::default(),
            class: EClass::Equation,
            equation,
            terms: Vec::new(),
            creation_number: self.globals.node_counter,
            s_status: [16; 3],
            stored_status: [16; 2],
            status: 0,
            previous_status: [0, 0],
            changed: NO_CHANGE,
            number: 0,
            walk: false,
            depends_on_inequality: false,
            fully_incremental: false,
            threshold: core::cell::Cell::new(0.0),
            threshold_set: core::cell::Cell::new(false),
        });
        move_to_list(&mut self.e_nodes, &mut self.e_lists, e, Some(list), None);
        self.take_handle(super::delete::e_handle(e));
        e
    }

    /// `DCM_add_e_value(ds, value)` (0x39a840): the C++ method (0x3a06e0), the manager `add_e(double)` (0x68f9b0), and
    /// the partition `add_e(double)` (0x62d590). A linear equation with the constant `value` and no application
    /// pointer. O(1).
    ///
    /// Slot 7 of the manager (`allowed_to_add_v`) is the base function. The partition of `next_idim_sys` (0x6ac520) gets
    /// the e node of the constructor `DCM2_e_node(list, LINEAR, value)` (0x459530): its `DCM2_linear_equation(value)`
    /// (0x45d0d0) has the flag word 1 (the constant is fixed), the offset 0, and a null application pointer. Then
    /// `update_cache(true)` (0x45a910) reads no callback, because the constant is fixed. The manager deletes the two
    /// checkers, and slot 31 (`new_v_node`) is the base function.
    pub fn add_e_value(&mut self, value: f64) -> Id<ENode> {
        let p = self.next_idim_sys();
        let e = self.insert_e_node(
            p,
            Equation {
                kind: EType::LINEAR,
                flags: FLAGS_FIXED,
                offset: 0.0,
                app: AppPtr::NULL,
                constant: value,
                bounds: Bounds::default(),
            },
        );
        self.update_e_cache(e, true);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        e
    }

    /// `DCM_add_e_pointer_value(ds, ae, value)` (0x39a850): the C++ method (0x3a0890), the manager `add_e(void *,
    /// double)` (0x68fac0), and the partition `add_e(double, void *)` (0x62ce20). An equation with the application
    /// pointer `ae` and the fixed constant `value`. O(t) in the terms (none).
    ///
    /// 1. The manager: slot 7 is the base function, then `next_idim_sys` (0x6ac520).
    /// 2. With option 10420 (`BLOCK_OLD_INEQUALITIES`) on, the type comes from the callback `equation_type`. Else the
    ///    type is `DCM_LINEAR_EQUATION`.
    /// 3. The constructor `DCM2_e_node(list, value, ae, mg, gd, type)` (0x459760): a linear equation
    ///    `DCM2_linear_equation(type, value, ae)` (0x45d150) has the flag word 3 (the constant is fixed and comes from
    ///    the application).
    /// 4. Slot 50 (`update_cache(true)`) reads no callback, because the constant is fixed. The manager deletes the two
    ///    checkers.
    ///
    /// The type 4 (`DCM_RIGID_LINEAR_INEQUALITY`) gives a `DCM2_linear_inequality_e_node` (0x65bc10) with a
    /// `DCM2_linear_inequality(ae, value)` (0x45d3c0): the flag word 3 and the fixed constant.
    ///
    /// # Panics
    ///
    /// For the types of the callback other than `DCM_LINEAR_EQUATION` and `DCM_RIGID_LINEAR_INEQUALITY`: a
    /// `DCM2_e_node` with an inequality object (the type 2) and a rigid linear equation (the type 3) come with task
    /// B.2, and a non-linear equation (the type 1) gets no equation object in the constructor, thus slot 50 of the
    /// original reads a null object.
    pub fn add_e_pointer_value(&mut self, ae: AppPtr, value: f64) -> Id<ENode> {
        let p = self.next_idim_sys();
        let kind = if self.globals.options.flag(keys::BLOCK_OLD_INEQUALITIES) {
            EType(self.app.equation_type(ae).0)
        } else {
            EType::LINEAR
        };
        assert!(
            matches!(kind, EType::LINEAR | EType::RIGID_LINEAR_INEQUALITY),
            "the e node of the type {} of add_e(double, void *) (0x62ce20) comes with task B.2 (the type 1 has no \
             equation object)",
            kind.0
        );
        let e = self.insert_e_node(
            p,
            Equation {
                kind,
                flags: FLAGS_FIXED_FROM_APPLICATION,
                offset: 0.0,
                app: ae,
                constant: value,
                bounds: Bounds::default(),
            },
        );
        if kind == EType::RIGID_LINEAR_INEQUALITY {
            self.e_nodes[e].class = EClass::LinearInequality;
        }
        self.update_e_cache(e, true);
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        e
    }

    /// `DCM_add_v_to_e_value(ds, value, e, v)` (0x39a870): the C++ method (0x3a0c40), the manager `add_v_to_e(double,
    /// e, v)` (0x68fd50), and the partition function (0x62d060). Add the variable `v` to the equation `e` with the
    /// fixed coefficient `value`, or remove it. The result is 1 for a new term, else 0. O(t) in the terms of `v` and
    /// `e`.
    ///
    /// 1. The manager: slot 7 is the base function. The C function gives 0 for a null node. `merge` puts the
    ///    partition of `e` and the partition of `v` together into P.
    /// 2. The partition: `check_recursion` is false in the port, then `reset(0, 0, 1, 0)`.
    /// 3. Slot 155 of `e` (`linear_expression`, 0x458170): slot 7 of the equation object. A linear equation and a
    ///    rigid linear inequality (the type 4, 0x45d950) give `true`. A non-linear equation and an inequality (the type
    ///    2) give 0.
    /// 4. If the cf list (+344) of `v` has a cf node of `e`: `remove_reference` (slot 57) and the erase of the cf node.
    ///    The result is 0.
    /// 5. Else `DCM2_variable_g_node::add_reference(e, value)` (0xb7c030): `can_i_add` (slot 97) of `e` (a variable,
    ///    and for a linear inequality an e node with no term, 0x65af30), then a cf
    ///    node with the fixed coefficient (`DCM2_cf_node(value, e, list)`, 0x2d53a0) at the head of the cf list of `v`
    ///    and at the start of the stack of `e`. Then `changed(e, CHANGED_UNTIL_RE_EVALUATE)` and slot 50 of `e`
    ///    (`update_cache(true)`), which reads no coefficient of a fixed term. The result is 1.
    /// 6. The manager: a result 0 puts P on the repartition stack if the partitions are active (byte +32). Then the
    ///    two checkers go, and slot 33 (`add_v2e`) is the base function.
    ///
    /// # Panics
    ///
    /// For a dormant variable (`assert_not_dormant`).
    pub fn add_v_to_e_value(&mut self, value: f64, e: Id<ENode>, v: Id<GNode>) -> i32 {
        self.assert_not_dormant(v, "the term of an e node (DCM2_cf_node)");
        let a = self.partition_of_e(e);
        let b = self.partition_of(v);
        let p = self.merge(a, b);
        let result = self.partition_add_v_value(p, value, e, v);
        if result == 0 && self.partitioned {
            self.set_requires_partitioning(p);
        }
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        result
    }

    /// Steps 2 thru 5 of [`Self::add_v_to_e_value`] on the partition `p`. O(t) in the terms.
    fn partition_add_v_value(&mut self, p: Id<Partition>, value: f64, e: Id<ENode>, v: Id<GNode>) -> i32 {
        self.reset(p, true);
        let kind = self.e_nodes[e].equation.kind;
        // Slot 155 (`DCM2_e_node::linear_expression`, 0x458170) of each e node class asks slot 7 of the equation
        // object: `DCM2_linear_inequality::linear_expression` (0x45d950) gives 1, and the base function (0x45d770) gives
        // `linear_equation` (slot 6), which only a linear equation (the types 0 and 3) gives.
        if !matches!(
            kind,
            EType::LINEAR | EType::RIGID_LINEAR | EType::RIGID_LINEAR_INEQUALITY
        ) {
            return 0;
        }
        let old = match self.g_nodes[v].public_variable.as_ref() {
            Some(data) => data.equations.contains(&e),
            None => self.e_nodes[e].terms.iter().any(|term| term.variable == v),
        };
        if old {
            self.remove_term(e, v);
            return 0;
        }
        // `can_i_add` (slot 97) of a linear equation (0x458ac0) accepts a variable only. The slot of a linear inequality
        // (`DCM2_linear_inequality_e_node::can_i_add`, 0x65af30) also needs an empty stack (+1040).
        if !self.is_public_variable(v)
            || (self.e_nodes[e].class == EClass::LinearInequality && !self.e_nodes[e].terms.is_empty())
        {
            return 0;
        }
        let cf_stamp = self.next_cf_stamp(v);
        self.e_nodes[e].terms.insert(
            0,
            Term {
                variable: v,
                app: AppPtr::NULL,
                value,
                offset: 0.0,
                fixed: true,
                passive: false,
                component: None,
                cf_stamp,
            },
        );
        self.public_variable_mut(v).equations.insert(0, e);
        self.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        self.update_e_cache(e, true);
        1
    }

    /// `DCM2_e_node::update_cache(full)` (slot 50, 0x45a910). O(t) in the terms.
    ///
    /// 1. The cache status 2 of the partition of `e` (slot 28, `idim_sys`). Measured with `gdb` in the API model of
    ///    the seed 1297: `DCM_add_e_value` gives the new partition of the e node the status 2, thus the next
    ///    `DCM_underdefined_dof` sends the debug message of `update_cache_for_non_fully_updated`.
    /// 2. The update of the equation object (slot 2): `DCM2_linear_equation::update_cache` (0x45cdb0) asks
    ///    `equation_constant_value` if the flag bit 0 is clear, the flag bit 1 is set, and the type is 0 (or 3 with
    ///    `full`). A non-linear equation makes no callback (measured, notes section 47.5).
    /// 3. Slot 29 of each cf node of the stack, the newest first: `DCM2_equation_coefficient::update_cache`
    ///    (0x45d670) asks `equation_coefficient_value(e, v, c)` for the type 0 (or 3 and 4 with `full`), if the
    ///    coefficient has an application pointer.
    /// 4. `set_rigid_flag(i_am_rigid())`: the port has no rigid equation (the type 3 stops in `add_e`).
    pub fn update_e_cache(&mut self, e: Id<ENode>, full: bool) {
        let p = (self.e_nodes[e].links.list()).and_then(|list| self.e_owner.get(&list).copied());
        self.update_partition_cache_status(p, 2);
        let equation = self.e_nodes[e].equation;
        if equation.kind == EType::INEQUALITY {
            // `DCM2_inequality::update_cache(full)` (0x45cb70): the callbacks get the addresses of the cached bounds
            // (+48, +56), and the flags (+40, +41) get `result != 0`. A callback that does not write keeps the cache.
            if full {
                let mut minimum = equation.bounds.minimum;
                let found = self.app.inequality_minimum(equation.app, &mut minimum);
                let bounds = &mut self.e_nodes[e].equation.bounds;
                bounds.has_minimum = found != 0;
                bounds.minimum = minimum;
                let mut maximum = bounds.maximum;
                let found = self.app.inequality_maximum(equation.app, &mut maximum);
                let bounds = &mut self.e_nodes[e].equation.bounds;
                bounds.has_maximum = found != 0;
                bounds.maximum = maximum;
            }
        } else {
            // `DCM2_linear_equation::update_cache` (0x45cdb0) and `DCM2_linear_inequality::update_cache` (0x45cbd0).
            let read = equation.flags & 1 == 0
                && equation.flags & 2 != 0
                && (equation.kind == EType::LINEAR
                    || (matches!(equation.kind, EType::RIGID_LINEAR | EType::RIGID_LINEAR_INEQUALITY) && full));
            if read {
                self.e_nodes[e].equation.constant = self.app.equation_constant_value(equation.app);
            }
        }
        for index in 0..self.e_nodes[e].terms.len() {
            self.update_term_cache(e, index, full);
        }
    }

    /// `DCM2_equation_coefficient::update_cache(var, full)` (0x45d670) of the term `index` of the stack of `e`. O(1).
    fn update_term_cache(&mut self, e: Id<ENode>, index: usize, full: bool) {
        let equation = self.e_nodes[e].equation;
        let term = self.e_nodes[e].terms[index];
        let kind = equation.kind;
        let read =
            kind == EType::LINEAR || (matches!(kind, EType::RIGID_LINEAR | EType::RIGID_LINEAR_INEQUALITY) && full);
        if read && !term.app.is_null() && !term.fixed {
            let v = self.geometry(term.variable).app;
            let value = self.app.equation_coefficient_value(equation.app, v, term.app);
            self.e_nodes[e].terms[index].value = value;
        }
    }

    /// `DCM2_idim_sys_manager::add_v_to_e(ac, e, g)` (0x68fbd0) and the partition `add_g_to_e(ac, e, g)` (0x62cf30):
    /// the shared work of `DCM_add_v_to_e` and `DCM_add_g_to_e`. The result is 1 for a new term, and 0 for a removed
    /// term or a refused geometry. O(t) in the terms of `g` and `e`.
    ///
    /// 1. The manager merges the partitions of `e` (A) and `g` (B): `merge(A, B)` (0x6a6ed0) keeps A unless B is
    ///    main. The steps that follow run on the result T.
    /// 2. `check_recursion` (0x68a7f0): a test of the manager stack (+1096) of the nodes of the current callbacks. The
    ///    port has no call into the system during a callback, thus the stack is empty and the result is false.
    /// 3. `reset(0, 0, 1, 0)` of the partition.
    /// 4. If the cf list (+344) of `g` has a cf node of `e`: `remove_reference` (slot 456, 0x458e00) and the erase of
    ///    the cf node (slot 168). The result is 0.
    /// 5. Else `DCM2_g_node::add_reference(e, ac, true)` (0x60e680): a type in the mask 0x800287F, and
    ///    `can_i_add(g)` (slot 776, 0x458ac0) of `e`. A linear equation accepts only a variable, and a non-linear
    ///    equation accepts each type of the mask. The new cf node goes to the head of the cf list of `g` and to the
    ///    start of the stack of `e`, and the coefficient of a linear equation reads `equation_coefficient_value`. A
    ///    non-linear equation makes no callback (measured in `e2_equation_g_node`).
    /// 6. `changed(e, CHANGED_UNTIL_RE_EVALUATE)` and slot 50 of `e` (`update_cache(true)`).
    /// 7. The manager: a result 0 pushes T and the partition of each part child of `g` on the repartition stack
    ///    (`set_requires_partitioning`, 0x6a6d70).
    ///
    /// The g node term of a geometry is a `DCM2_gcf_node` for each freedom in the original (`add_reference`, the
    /// decompiled lines 284 thru 354). The port keeps one [`Term`] with its component for each cf node.
    pub fn add_term(&mut self, ac: AppPtr, e: Id<ENode>, g: Id<GNode>) -> i32 {
        self.assert_not_dormant(g, "the term of an e node (DCM2_cf_node)");
        let a = self.partition_of_e(e);
        let b = self.partition_of(g);
        let p = self.merge(a, b);
        let result = self.partition_add_g_to_e(p, ac, e, g);
        if result == 0 {
            self.set_requires_partitioning(p);
            for child in self.g_nodes[g].part_children.clone() {
                let q = self.partition_of(child);
                self.set_requires_partitioning(q);
            }
        }
        result
    }

    /// `DCM2_idimension_system::add_g_to_e(ac, e, g)` (0x62cf30) on the partition `p`: steps 3 thru 6 of
    /// [`Self::add_term`]. O(t) in the terms of `g` and `e`.
    fn partition_add_g_to_e(&mut self, p: Id<Partition>, ac: AppPtr, e: Id<ENode>, g: Id<GNode>) -> i32 {
        self.reset(p, true);
        // The cf list (+344) of a geometry that is not a variable holds the g node terms of the non-linear equations.
        // The port finds them in the stack of `e`.
        let old = match self.g_nodes[g].public_variable.as_ref() {
            Some(data) => data.equations.contains(&e),
            None => self.e_nodes[e].terms.iter().any(|term| term.variable == g),
        };
        if old {
            self.remove_term(e, g);
            return 0;
        }
        let kind = self.geometry(g).kind.0;
        let accepted_type = u32::try_from(kind).is_ok_and(|k| k <= 27 && (TERM_TYPES >> k) & 1 != 0);
        let variable = self.is_public_variable(g);
        let linear = self.e_nodes[e].equation.kind != EType::NON_LINEAR;
        // `can_i_add` of the two inequality e nodes (0x65ae60, 0x65af30): a variable, and no term in the stack (+240).
        let full = self.e_nodes[e].class.inequality() && !self.e_nodes[e].terms.is_empty();
        if !accepted_type || (linear && !variable) || full {
            return 0;
        }
        // A geometry gets one `DCM2_gcf_node` for each freedom (+136), from the last component to the component 0.
        // Each new cf node goes to the start of the stack, thus the component 0 is the head.
        let components: Vec<Option<usize>> = if variable {
            vec![None]
        } else {
            (0..usize::try_from(self.g_nodes[g].freedoms).unwrap_or(0))
                .rev()
                .map(Some)
                .collect()
        };
        for component in components {
            // The constructor of a cf node puts it at the head of the cf list of the g node.
            let cf_stamp = self.next_cf_stamp(g);
            self.e_nodes[e].terms.insert(
                0,
                Term {
                    variable: g,
                    app: ac,
                    value: 0.0,
                    offset: 0.0,
                    fixed: false,
                    passive: false,
                    component,
                    cf_stamp,
                },
            );
        }
        if variable {
            self.public_variable_mut(g).equations.insert(0, e);
        }
        self.update_term_cache(e, 0, true);
        self.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        self.update_e_cache(e, true);
        1
    }

    /// `DCM2_e_node::remove_reference(cf)` (slot 456, 0x458e00) and the erase of the cf node (slot 168) for each cf
    /// node of `e` in the cf list of `v`. The other terms keep their sequence. O(t) in the terms.
    fn remove_term(&mut self, e: Id<ENode>, v: Id<GNode>) {
        self.e_nodes[e].terms.retain(|term| term.variable != v);
        if let Some(data) = self.g_nodes[v].public_variable.as_mut() {
            data.equations.retain(|&other| other != e);
        }
    }

    /// `DCM2_idimension_system::changed(e, longevity)` (0x65a7e0). O(1).
    ///
    /// With the last command 8 (the replace path), nothing changes. Else, if the change mark of `e` is 2 or not
    /// `longevity`: slot 110 ([`Self::propagate_changed_e`]) writes the mark and the status `D_UNKNOWN`. Then
    /// [`Self::note_partition_change`].
    pub(crate) fn changed_e(&mut self, p: Id<Partition>, e: Id<ENode>, longevity: i32) {
        if self.partitions[p].last_command == 8 {
            return;
        }
        let old = self.e_nodes[e].changed;
        if old != NO_CHANGE && longevity == old {
            return;
        }
        self.propagate_changed_e(e, longevity);
        self.note_partition_change(p, longevity, old);
    }

    /// `DCM2_e_node::propagate_changed(longevity, version)` (slot 110, 0x458620). O(1).
    ///
    /// 1. The mark (+144) gets `longevity`.
    /// 2. `DCM2_equation::output_status(+216, D_UNKNOWN, version)` (0x45d0a0): if the flag bit 1 of the equation is
    ///    set and the status +216 is not `D_UNKNOWN` (0), the callback `e_status(status, D_UNKNOWN)`.
    /// 3. The status (+216) and the two previous statuses (+220, +224) get `D_UNKNOWN`.
    pub(crate) fn propagate_changed_e(&mut self, e: Id<ENode>, longevity: i32) {
        let node = &mut self.e_nodes[e];
        node.changed = longevity;
        let (old, flags, ae) = (node.status, node.equation.flags, node.app());
        (node.status, node.previous_status) = (0, [0, 0]);
        if flags & 2 != 0 && old != 0 {
            self.e_status_callback(old, 0, ae, flags);
        }
    }

    /// `DCM2_idim_sys_manager::status(DCM2_e_node *)` (0x692840, then 0x6314b0): the status +216 of the e node with
    /// the two conversions of the status version, as for a d node. O(1).
    #[must_use]
    pub fn equation_status(&self, e: Id<ENode>) -> i32 {
        self.version_d_status(self.e_nodes[e].status)
    }

    /// `DCM2_e_node_list::toggle_status()` (0x72f370) for `which` 0, and `toggle_to_inter_status()` (0x72f3b0) for
    /// `which` 1, on the e node list (+184) of the partition: `DCM2_v_node::toggle_status` (0xb860b0) or
    /// `toggle_to_inter_status` (0xb86100) on each e node, from the head. O(e).
    ///
    /// The internal status of the present state (`DCM2_s_node::status`) and the stored status (+84 for 0, +88 for 1)
    /// change places through slot 29 (`DCM2_s_node::set_status`, 0x9d6660). Then, for 0, +216 changes places with
    /// +224 (0xb860d1 thru 0xb860e6). For 1, the rotation of the qword +216 by 32 bits changes +216 with +220.
    ///
    /// `DCM2_idimension_system::toggle_status` (0x638160) also calls the function on the system equation list (+200),
    /// which the port does not have: no code of the port puts an e node there.
    pub fn e_list_toggle_status(&mut self, p: Id<Partition>, which: usize) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        let k = super::edit::status_slot(self.globals.apply_state.0);
        for e in crate::model::list::nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            std::mem::swap(&mut node.s_status[k], &mut node.stored_status[which]);
            std::mem::swap(&mut node.status, &mut node.previous_status[1 - which]);
        }
    }

    /// `DCM2_e_node_list::inter_eq_current()` (0x72f3f0) on the e node list (+184) of the partition:
    /// `DCM2_v_node::inter_eq_current` (0xb86220) on each e node, from the head. O(e).
    ///
    /// +88 gets the current internal status (`DCM2_s_node::current_status`, 0x9d6fe0, the slot +72), and +220 gets
    /// +216. Slot 40 of the vtable of an e node (0xdbea40) is `DCM2_v_node::dimension_data` (0xb85480), which gives
    /// +112. An e node has no dimension data, thus `DCM2_dimension_data::inter_eq_current` does not run.
    ///
    /// Measured with `gdb` in step 1481 of `x2_comsol_fillet` (the command 6 and `e_status` 1, thus no toggle): the
    /// two e nodes have the statuses 11 in each field before the call, and +112 is null. The two variables then get
    /// `DCM2_g_node::re_initialise(true)` (slot 198 of the vtable 0xde12c8 is the base 0x5e5700) with +336 null and
    /// +140 = 2.
    pub fn e_list_inter_eq_current(&mut self, p: Id<Partition>) {
        let Some(list) = self.partitions[p].equations else {
            return;
        };
        for e in crate::model::list::nodes_of(&self.e_nodes, &self.e_lists, list) {
            let node = &mut self.e_nodes[e];
            node.stored_status[1] = node.s_status[0];
            node.previous_status[0] = node.status;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    /// The system of `e2_linear_two_variables` before the solve: two free variables 2 and 3, and the equations 4
    /// (v2 − 2·v3) and 7 (v3 − 3).
    fn system() -> System<TestApp> {
        let mut app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 5.0)]);
        app.equations.insert(4, (0, 0.0));
        app.equations.insert(7, (0, -3.0));
        app.coefficients.extend([(5, 1.0), (6, -2.0), (8, 1.0)]);
        System::new(app, 1.0e-8, 1000.0)
    }

    #[test]
    fn add_e_reads_the_type_and_the_constant() {
        let mut s = system();
        let e = s.add_equation(AppPtr::from_addr(7)).expect("a linear equation");
        assert_eq!(
            s.app.take_log(),
            vec!["equation_type(7) = 0", "equation_constant_value(7) = -3"]
        );
        assert_eq!(s.e_nodes[e].equation.constant, -3.0);
        assert_eq!(s.equation_status(e), 0);
    }

    /// Option 10420 on (the default) refuses the type 2, and option 10420 off refuses the type 4. A refused equation
    /// reads only `equation_type`.
    #[test]
    fn option_10420_refuses_one_of_the_two_inequality_types() {
        let mut s = system();
        s.app.equations.insert(8, (EType::INEQUALITY.0, 1.0));
        s.app.equations.insert(9, (EType::RIGID_LINEAR_INEQUALITY.0, 1.0));
        assert!(s.add_equation(AppPtr::from_addr(8)).is_none());
        assert_eq!(s.app.take_log(), vec!["equation_type(8) = 2"]);
        let _ = s.globals.options.set_key(keys::BLOCK_OLD_INEQUALITIES, 0, || false);
        assert!(s.add_equation(AppPtr::from_addr(9)).is_none());
        assert_eq!(s.app.take_log(), vec!["equation_type(9) = 4"]);
        assert!(s.e_nodes.iter().next().is_none());
    }

    /// With option 10420 off, the type 2 gives a `DCM2_inequality_e_node` that reads the two bounds at the add and at
    /// the add of its one variable, as the original does in `cb_inequalities`. A bound that the callback does not give
    /// has no flag and keeps its last value. A second variable is refused (`can_i_add`, 0x65ae60).
    #[test]
    fn an_inequality_reads_its_bounds_and_takes_one_variable() {
        let mut s = system();
        s.app.equations.insert(8, (EType::INEQUALITY.0, -1.0));
        s.app.bounds.insert(8, (Some(2.0), None));
        let _ = s.globals.options.set_key(keys::BLOCK_OLD_INEQUALITIES, 0, || false);
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let _ = s.app.take_log();
        let e = s.add_equation(AppPtr::from_addr(8)).expect("an inequality");
        assert_eq!(
            s.app.take_log(),
            vec![
                "equation_type(8) = 2",
                "inequality_minimum(8) = Some(2.0)",
                "inequality_maximum(8) = None"
            ]
        );
        assert_eq!(s.e_nodes[e].class, EClass::Inequality);
        let bounds = s.e_nodes[e].equation.bounds;
        assert_eq!((bounds.minimum(), bounds.maximum()), (Some(2.0), None));
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        assert_eq!(
            s.app.take_log(),
            vec!["inequality_minimum(8) = Some(2.0)", "inequality_maximum(8) = None"]
        );
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v3), 0);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.e_nodes[e].terms.len(), 1);
        assert!(s.any_inequalities());
    }

    /// With option 10420 on, the type 4 gives a `DCM2_linear_inequality_e_node` whose `DCM2_linear_inequality` asks the
    /// constant (flag word 2). Its term reads the coefficient. The value form of `add_e` gives the flag word 3.
    #[test]
    fn a_linear_inequality_reads_its_constant_and_its_coefficient() {
        let mut s = system();
        s.app.equations.insert(9, (EType::RIGID_LINEAR_INEQUALITY.0, -1.5));
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let _ = s.app.take_log();
        let e = s.add_equation(AppPtr::from_addr(9)).expect("a linear inequality");
        assert_eq!(
            s.app.take_log(),
            vec!["equation_type(9) = 4", "equation_constant_value(9) = -1.5"]
        );
        assert_eq!(
            (s.e_nodes[e].class, s.e_nodes[e].equation.flags),
            (EClass::LinearInequality, 2)
        );
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        assert_eq!(s.e_nodes[e].terms[0].value, 1.0);
        let f = s.add_e_pointer_value(AppPtr::from_addr(9), 0.5);
        assert_eq!(
            (
                s.e_nodes[f].class,
                s.e_nodes[f].equation.flags,
                s.e_nodes[f].equation.constant
            ),
            (EClass::LinearInequality, 3, 0.5)
        );
    }

    /// `n_active_coefficients_collapsing_inequalities` (0xb7c610): two inequalities on one variable count 1, and a
    /// linear equation counts 1 more.
    #[test]
    fn the_inequalities_of_a_variable_count_one() {
        let mut s = system();
        s.app.equations.insert(8, (EType::RIGID_LINEAR_INEQUALITY.0, 1.0));
        s.app.equations.insert(9, (EType::RIGID_LINEAR_INEQUALITY.0, 2.0));
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let a = s.add_equation(AppPtr::from_addr(8)).expect("a linear inequality");
        let b = s.add_equation(AppPtr::from_addr(9)).expect("a linear inequality");
        assert_eq!(s.add_term(AppPtr::from_addr(5), a, v2), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(5), b, v2), 1);
        assert_eq!(s.n_active_collapsing_inequalities(v2), 1);
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        assert_eq!(s.n_active_collapsing_inequalities(v2), 2);
        assert_eq!(s.active_cfs(v2).len(), 3);
    }

    #[test]
    fn each_add_reads_the_new_term_then_the_constant_then_each_term_the_newest_first() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, v2), 1);
        let _ = s.app.take_log();
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v3), 1);
        assert_eq!(
            s.app.take_log(),
            vec![
                "equation_coefficient_value(4, 3, 6) = -2",
                "equation_constant_value(4) = 0",
                "equation_coefficient_value(4, 3, 6) = -2",
                "equation_coefficient_value(4, 2, 5) = 1",
            ]
        );
        let values: Vec<f64> = s.e_nodes[e].terms.iter().map(|term| term.value).collect();
        assert_eq!(values, vec![-2.0, 1.0]);
        // A second add of the same variable removes the term with no callback, and the other term stays.
        assert_eq!(s.add_term(AppPtr::from_addr(6), e, v3), 0);
        assert!(s.app.take_log().is_empty());
        assert_eq!(s.e_nodes[e].terms.len(), 1);
        assert!(s.public_variable(v3).equations.is_empty());
        assert_eq!(s.public_variable(v2).equations, vec![e]);
    }

    #[test]
    fn the_value_forms_of_add_e_have_a_fixed_constant_and_read_no_constant() {
        let mut s = system();
        let e = s.add_e_value(2.5);
        assert!(s.app.take_log().is_empty(), "no callback");
        let equation = s.e_nodes[e].equation;
        assert_eq!(
            (equation.kind, equation.flags, equation.app, equation.constant),
            (EType::LINEAR, 1, AppPtr::NULL, 2.5)
        );
        let f = s.add_e_pointer_value(AppPtr::from_addr(7), -1.0);
        let equation = s.e_nodes[f].equation;
        assert_eq!(
            (equation.flags, equation.app, equation.constant),
            (3, AppPtr::from_addr(7), -1.0)
        );
        let log = s.app.take_log();
        assert!(log.iter().all(|entry| entry.starts_with("equation_type")), "{log:?}");
        assert!(s.e_nodes[e].creation_number < s.e_nodes[f].creation_number);
    }

    /// `process_degenerate_e_nodes` (0x62d480) makes the fixed coefficients 0.0 and −0.0 passive. A fixed coefficient
    /// that is not zero and a coefficient of the application stay active. Thus the variable with the zero term has one
    /// active cf node.
    #[test]
    fn the_pre_process_makes_a_zero_fixed_coefficient_passive() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let v3 = s.add_free_variable(AppPtr::from_addr(3));
        let e = s.add_e_value(1.0);
        let f = s.add_e_value(2.0);
        assert_eq!(s.add_v_to_e_value(-0.0, e, v2), 1);
        assert_eq!(s.add_v_to_e_value(2.0, e, v3), 1);
        assert_eq!(s.add_v_to_e_value(0.0, f, v3), 1);
        assert_eq!(s.add_term(AppPtr::from_addr(5), f, v2), 1);
        let p = s.partition_of_e(e);
        assert_eq!(p, s.partition_of_e(f));
        s.pre_process_constraints(p);
        let passive = |s: &System<TestApp>, e: Id<ENode>| -> Vec<bool> {
            s.e_nodes[e].terms.iter().map(|term| term.passive).collect()
        };
        // The newest term first: e has v3 (2.0) and v2 (−0.0), and f has v2 (the application) and v3 (0.0).
        assert_eq!(passive(&s, e), [false, true]);
        assert_eq!(passive(&s, f), [false, true]);
        assert_eq!(s.active_cfs(v2).len(), 1);
        assert_eq!(s.active_cfs(v3).len(), 1);
    }

    /// The refresh of an e node gives the cache status 2 to the partition of the e node (slot 28), not to the active
    /// partition.
    #[test]
    fn the_refresh_of_an_e_node_marks_its_own_partition() {
        let mut s = system();
        let e = s.add_e_value(1.0);
        let p = s.partition_of_e(e);
        assert_ne!(p, s.g2_owner, "add_e makes a new partition");
        assert_eq!(s.partitions[p].g2.map(|g2| g2.cache_status), Some(2));
    }

    #[test]
    fn a_fixed_coefficient_reads_no_callback_and_a_second_add_removes_the_term() {
        let mut s = system();
        let v2 = s.add_free_variable(AppPtr::from_addr(2));
        let e = s.add_e_value(1.0);
        let _ = s.app.take_log();
        assert_eq!(s.add_v_to_e_value(-2.0, e, v2), 1);
        assert!(s.app.take_log().is_empty(), "no callback");
        let term = s.e_nodes[e].terms[0];
        assert_eq!((term.value, term.fixed, term.app), (-2.0, true, AppPtr::NULL));
        assert_eq!(s.public_variable(v2).equations, vec![e]);
        assert_eq!(s.add_v_to_e_value(-2.0, e, v2), 0);
        assert!(s.e_nodes[e].terms.is_empty() && s.public_variable(v2).equations.is_empty());
    }

    #[test]
    fn a_linear_equation_refuses_a_point() {
        let mut s = system();
        s.app
            .shapes
            .insert(1, crate::system::test_app::Shape::Point([0.0, 0.0]));
        let g = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        let _ = s.app.take_log();
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, g), 0);
        assert!(s.app.take_log().is_empty() && s.e_nodes[e].terms.is_empty());
    }

    #[test]
    fn a_non_linear_equation_accepts_a_circle_with_no_callback_and_a_second_add_removes_it() {
        let mut s = system();
        s.app
            .shapes
            .insert(1, crate::system::test_app::Shape::Circle([0.0, 0.0], 1.0));
        s.app.equations.insert(9, (1, 3.0));
        let c = s.add_g(AppPtr::from_addr(1)).expect("a circle");
        let e = s.add_equation(AppPtr::from_addr(9)).expect("a non-linear equation");
        let _ = s.app.take_log();
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, c), 1);
        assert!(s.app.take_log().is_empty());
        // One cf node for each of the three freedoms, with the component 0 at the head of the stack.
        let components: Vec<Option<usize>> = s.e_nodes[e].terms.iter().map(|t| t.component).collect();
        assert_eq!(components, [Some(0), Some(1), Some(2)]);
        assert!(s.e_nodes[e].terms.iter().all(|t| t.variable == c));
        assert_eq!(s.e_nodes[e].changed, CHANGED_UNTIL_RE_EVALUATE);
        assert_eq!(s.add_term(AppPtr::from_addr(5), e, c), 0);
        assert!(s.e_nodes[e].terms.is_empty());
    }

    #[test]
    fn changed_writes_the_mark_and_the_changed_status() {
        let mut s = system();
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        let p = s.main;
        s.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        assert_eq!(s.e_nodes[e].changed, CHANGED_UNTIL_RE_EVALUATE);
        assert_eq!(s.partitions[p].changed_status, 2);
        // The same longevity again changes nothing.
        s.partitions[p].changed_status = 0;
        s.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        assert_eq!(s.partitions[p].changed_status, 0);
    }

    /// `inter_eq_current` copies +72 into +88 and +216 into +220. `toggle_status` exchanges the status of the state
    /// with +84 and +216 with +224, and `toggle_to_inter_status` exchanges it with +88 and +216 with +220.
    #[test]
    fn the_e_list_copies_and_exchanges_the_statuses() {
        let mut s = system();
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        let p = s.partition_of_e(e);
        let node = &mut s.e_nodes[e];
        (node.s_status, node.stored_status, node.status, node.previous_status) = ([11, 12, 13], [3, 4], 5, [6, 7]);
        s.e_list_inter_eq_current(p);
        let node = &s.e_nodes[e];
        assert_eq!((node.stored_status, node.previous_status), ([3, 11], [5, 7]));
        // The state 0 has the status slot 0.
        s.e_list_toggle_status(p, 0);
        let node = &s.e_nodes[e];
        assert_eq!((node.s_status[0], node.stored_status[0]), (3, 11));
        assert_eq!((node.status, node.previous_status), (7, [5, 5]));
        s.e_list_toggle_status(p, 1);
        let node = &s.e_nodes[e];
        assert_eq!((node.s_status[0], node.stored_status), (11, [11, 3]));
        assert_eq!((node.status, node.previous_status), (5, [7, 5]));
    }

    #[test]
    fn the_reset_writes_the_mark_2_and_a_new_change_sends_the_unknown_status() {
        let mut s = system();
        let e = s.add_equation(AppPtr::from_addr(4)).expect("a linear equation");
        let p = s.partition_of_e(e);
        s.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        // The e list is in the fold of the changed status and in the reset of the marks.
        assert_eq!(s.e_list_worst_changed(p, 0), 2);
        s.reset_e_changed(p, true);
        assert_eq!((s.e_nodes[e].changed, s.e_list_worst_changed(p, 0)), (NO_CHANGE, 0));
        // A solved e node gets the status D_UNKNOWN and the callback at the next change.
        s.e_nodes[e].status = 11;
        s.e_nodes[e].previous_status = [11, 11];
        let _ = s.app.take_log();
        s.changed_e(p, e, CHANGED_UNTIL_RE_EVALUATE);
        assert_eq!(s.app.take_log(), vec!["e_status(11, 0, 4)"]);
        assert_eq!((s.e_nodes[e].status, s.e_nodes[e].previous_status), (0, [0, 0]));
    }
}
