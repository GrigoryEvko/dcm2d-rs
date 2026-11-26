//! The equation node: `DCM2_e_node` (0x128 bytes, constructor 0x459360, vtable 0xdbea40) and its equation object
//! (notes section 47.2).
//!
//! The base class of the e node is `DCM2_v_node`, the same base as the d node. The e node holds its terms in a stack
//! (+240): an add puts the new term at the start, thus the newest term is first. The port keeps the stack in a
//! `Vec` with the newest term at the index 0. Each field gives its offset in the original.

use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::list::{Linked, Links};
use crate::system::nodes::GNode;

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

/// The equation object of an e node (+264): `DCM2_linear_equation` (0x30 bytes) or `DCM2_non_linear_equation` (0x30
/// bytes). Each field gives its offset in the equation object.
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
}

/// One term of an e node: a `DCM2_cf_node` (0x50 bytes) from a variable to the e node, with its
/// `DCM2_equation_coefficient` at +72. Each field gives its offset in the coefficient object.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Term {
    /// The variable g node (the g node of the cf list +344 that holds the cf node)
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
}

/// An equation node: `DCM2_e_node` (0x128 bytes, constructor 0x459360, vtable 0xdbea40).
#[derive(Debug)]
pub struct ENode {
    /// The list fields (+8, +16, +24): the list is the e node list of the partition (+184)
    pub links: Links<ENode>,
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
