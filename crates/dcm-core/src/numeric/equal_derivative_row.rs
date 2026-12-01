//! `DCM2_equal_derivative_row` (vtable 0xdf0680, constructor 0x6e0d50): the row of an internal d node of an equal
//! derivative (the types 49 and 51 thru 54), and its subclasses.
//!
//! The row is a `DCM2_dimension_row` with the d node at +72, one help parameter (+80, a `DCM2_subdiagram_parameter`
//! of the first bond of the d node), and the equal size g node at +88 (slot 616 of the d node). The relocations of the
//! vtable 0xdf0940 (`DCM2_equal_direction_row`) give these slots of the row base:
//!
//! | Slot | Function |
//! |---|---|
//! | 208, 224, `numeric_parameter` | 0x6cf970, 0x6cfa90: the help parameter |
//! | 216, `n_numeric_parameters` | 0x6cfc10: 1 |
//! | 272, `allocate_variables` | 0x6d02b0: `allocate_variable` of a help parameter with the byte +72 |
//! | 352, `update_variables` | 0x6cf330: slot 9 of the help parameter (0xace960) |
//! | 376, `correct_jiggle_sign` | 0x6d0e30: 0xad0340 of the help parameter |
//! | 392, `variables_at_compute_success` | 0x6d3bb0 |
//! | 400, `reset_variables` | 0x6cf850: slot 11 of the help parameter (0xace8d0) |
//! | 448, `omit_from_solve_constraints` | 0x6cfc70 |
//! | 584, 600, 616, the occurrence rows | 0x6d3240, 0x6d6f20, 0x6d56d0 |
//! | 648, `set_allow_move_off_dcon` | 0x6d3020 |
//!
//! The slots 288 and 296 (the second derivatives) are 0x704cb0 (the flag `true`, no entry) and 0x703940 (no entry).

use super::parametric_row::SubdiagramParameter;
use crate::model::arena::Id;
use crate::system::nodes::{DNode, GNode};

/// A `DCM2_equal_derivative_row`: the fields after the `DCM2_dimension_row`.
#[derive(Clone, PartialEq, Debug)]
pub struct EqualDerivativeRow {
    /// The internal d node (+72)
    pub d: Id<DNode>,
    /// The help parameter (+80) of the first bond (+120) of the d node
    pub parameter: SubdiagramParameter,
    /// The equal size g node (+88): slot 616 of the d node
    pub size: Option<Id<GNode>>,
}
