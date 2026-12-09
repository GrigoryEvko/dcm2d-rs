//! The step `call` on the port: the bindings of the rows of [`crate::calls::CALLS`] that have a port in the core.
//!
//! The entries are the entries of the C runner (`Runner::call_function`): the call entry with the inputs of
//! [`crate::calls::prepare`], the callbacks of the work, and the return entry with the outputs in the sequence of the
//! parameters and the return value. A stub of `dcm-capi` stops before the call, as the runner of a library of this
//! project does. A row with no binding here also stops before the call.

use std::ffi::c_void;

use dcm_core::journal;
use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::autoconstrain::AutoconRequest;
use dcm_core::system::autodim::MaskRequest;
use dcm_core::system::delete::e_handle;
use dcm_core::system::dof::DofWrite;
use dcm_core::system::drag::Drag;
use dcm_core::system::manager::Move;
use dcm_core::system::nodes::{DNode, GNode, RNode};
use dcm_core::system::old_transform::OldTransformForm;
use dcm_core::system::queries::Walked;
use dcm_types::enums::{BsStatus, ConicStatus, EvaluationType, SolvingMode, UndoMode};
use dcm_types::ffi;

use dcm_core::system::e_node::ENode;
use dcm_types::AppPtr;

use super::{PortApp, PortNode, PortPlay, PortPointer, StepOutcome, app_ptr};
use crate::calls::{self, Arg};
use crate::log::Value;

/// The work of a binding: the outputs in the sequence of the parameters, and the return value.
type Output = (Vec<Value>, Option<Value>);

/// The C functions of [`crate::calls::CALLS`] with a binding in [`PortPlay::call_function`].
pub const BOUND: [&str; 61] = [
    "DCM_add_autodimension_mask",
    "DCM_autoconstrain",
    "DCM_autodimension",
    "DCM_autodimension2",
    "DCM_deduce_constraints0",
    "DCM_deduce_constraints1",
    "DCM_deduce_constraints2",
    "DCM_deduce_constraints3",
    "DCM_deduce_constraints4",
    "DCM_help_parameters",
    "DCM_query_offset_distance",
    "DCM_conic_evaluator",
    "DCM_transform_conic",
    "DCM_changed_g",
    "DCM_changed_d",
    "DCM_changed_r",
    "DCM_changed_e",
    "DCM_spline_parameter_limits",
    "DCM_change_chirality",
    "DCM_equal_distance_help_point",
    "DCM_equal_distance_help_parameter",
    "DCM_check_directed",
    "DCM_check_dimension",
    "DCM_transform_spline",
    "DCM_spline_discontinuities",
    "DCM_update_extensions",
    "DCM_query_copy_transform",
    "DCM_move_to_set",
    "DCM_add_e_value",
    "DCM_add_e_pointer_value",
    "DCM_add_v_to_e_value",
    "DCM_add_dv",
    "DCM_check_type",
    "DCM_change_chirality_ex",
    "DCM_help_point",
    "DCM_underdefined_dof",
    "DCM_pattern_value",
    "DCM_pattern_2d_value",
    "DCM_enquire_transform",
    "DCM_enquire_transform2",
    "DCM_enquire_transform_from_initial",
    "DCM_enquire_transform_from_initial2",
    "DCM_evaluate_mode",
    "DCM_evaluate_sr",
    "DCM_evaluate_partitions",
    "DCM_re_evaluate_mode",
    "DCM_re_evaluate_sr",
    "DCM_re_evaluate_partitions",
    "DCM_old_re_evaluate",
    "DCM_old_re_evaluate_mode",
    "DCM_old_re_evaluate_sr",
    "DCM_next_re_evaluate_type_mode",
    "DCM_undo_evaluation_partitions",
    "DCM_dynamic_evaluate_partitionsg",
    "DCM_move_and_evaluate",
    "DCM_old_transform_and_evaluate",
    "DCM_old_transform_and_evaluate_mode",
    "DCM_old_transform_and_evaluate2",
    "DCM_old_transform_and_eval2_mode",
    "DCM_old_transform_and_evaluate3",
    "DCM_set_non_algebraic",
];

/// The number of values of the output buffer of `DCM_conic_evaluator` in [`crate::calls::CALLS`].
const CONIC_VALUES: usize = 8;

/// The log value of a `DCM_conic_status`.
fn conic_status(status: ConicStatus) -> Value {
    Value::Int(ffi::DCM_conic_status::from(status).0.into())
}

/// The log value of an evaluation type.
fn evaluation(result: EvaluationType) -> Option<Value> {
    Some(Value::Int(ffi::DCM_evaluation_type::from(result).0.into()))
}

/// The log value of a `DCM_bs_status`.
fn bs_status(status: BsStatus) -> Value {
    Value::Int(ffi::DCM_bs_status::from(status).0.into())
}

/// The output of a list of `count` doubles that the function did not write: the sentinel of the C runner.
fn unwritten(count: usize) -> Value {
    Value::doubles(&vec![calls::DOUBLE_SENTINEL; count])
}

/// A dimension argument of the letter `d`: a d node, or an r node, which the C runner passes as a d node.
#[derive(Clone, Copy)]
enum Dimension {
    /// A dimension node from `add_d`
    D(Id<DNode>),
    /// A radius node from `add_r`. Most bindings of the port have no path for it
    R(Id<RNode>),
}

/// The typed arguments of one call, in the sequence of the arguments of the step.
struct Args<'a> {
    /// The C name of the function, for the errors
    function: &'a str,
    /// The arguments of the step
    args: &'a [Arg],
    /// The g node of each scenario id
    nodes: Vec<Option<Vec<Id<GNode>>>>,
    /// The d node or the r node of each node argument of a dimension
    dimensions: Vec<Option<Dimension>>,
    /// The node of each node argument of any kind but a p node, as a walk gives it
    walked: Vec<Option<Walked>>,
}

impl Args<'_> {
    /// Return the g node of the node argument `index`, or `None` for the null node.
    fn optional_node(&self, index: usize) -> Result<Option<Id<GNode>>, String> {
        match self.args.get(index) {
            Some(Arg::Null) => Ok(None),
            _ => self.node(index).map(Some),
        }
    }

    /// Return the d node of the node argument `index`, or `None` for the null node. An r node stops the run with a
    /// cause that names the function: the bindings of the port have no path for it.
    fn optional_d_node(&self, index: usize) -> Result<Option<Id<DNode>>, String> {
        match self.args.get(index) {
            Some(Arg::Null) => Ok(None),
            _ => match self.dimension(index)? {
                Dimension::D(d) => Ok(Some(d)),
                Dimension::R(_) => Err(format!("{} of an r node has no port", self.function)),
            },
        }
    }

    /// Return the node of the node argument `index`, of any kind but a p node.
    fn walked(&self, index: usize) -> Result<Walked, String> {
        self.walked
            .get(index)
            .copied()
            .flatten()
            .ok_or_else(|| format!("the argument {index} of {} is not a node of the port", self.function))
    }

    /// Return the dimension of the node argument `index`.
    fn dimension(&self, index: usize) -> Result<Dimension, String> {
        self.dimensions
            .get(index)
            .copied()
            .flatten()
            .ok_or_else(|| format!("the argument {index} of {} is not a d node or an r node", self.function))
    }

    /// Return the g nodes of the list argument `index`.
    fn nodes(&self, index: usize) -> Result<&[Id<GNode>], String> {
        self.nodes
            .get(index)
            .and_then(Option::as_deref)
            .ok_or_else(|| format!("the argument {index} of {} is not a list of g nodes", self.function))
    }

    /// Return the g node of the node argument `index`.
    fn node(&self, index: usize) -> Result<Id<GNode>, String> {
        match (self.args.get(index), self.nodes(index)) {
            (Some(Arg::Node(_)), Ok(&[g])) => Ok(g),
            _ => Err(format!("the argument {index} of {} is not a g node", self.function)),
        }
    }

    /// Return the e node of the node argument `index`.
    fn equation(&self, index: usize) -> Result<Id<ENode>, String> {
        match self.walked.get(index).copied().flatten() {
            Some(Walked::E(e)) => Ok(e),
            _ => Err(format!("the argument {index} of {} is not an e node", self.function)),
        }
    }

    /// Return the variable of the node argument `index`.
    fn variable(&self, index: usize) -> Result<Id<GNode>, String> {
        match self.walked.get(index).copied().flatten() {
            Some(Walked::V(v)) => Ok(v),
            _ => Err(format!("the argument {index} of {} is not a variable", self.function)),
        }
    }

    /// Return the application pointer of the argument `index`.
    fn app(&self, index: usize) -> Result<AppPtr, String> {
        match self.args.get(index) {
            Some(Arg::App(id)) => Ok(app_ptr(*id)),
            _ => Err(format!(
                "the argument {index} of {} is not an application pointer",
                self.function
            )),
        }
    }

    /// Return the `double` of the argument `index`: a double or an integer, as `calls::prepare` takes it.
    fn double(&self, index: usize) -> Result<f64, String> {
        match self.args.get(index) {
            Some(Arg::F64(value)) => Ok(*value),
            Some(Arg::Int(value)) => Ok(f64::from(*value)),
            _ => Err(format!("the argument {index} of {} is not a double", self.function)),
        }
    }

    /// Return the C `int` of the argument `index`.
    fn int(&self, index: usize) -> Result<i32, String> {
        match self.args.get(index) {
            Some(Arg::Int(value)) => Ok(*value),
            _ => Err(format!("the argument {index} of {} is not an int", self.function)),
        }
    }

    /// Return the value of the enum argument `index` of the C enum `name`.
    fn enumeration(&self, index: usize, name: &str) -> Result<i32, String> {
        match self.args.get(index) {
            Some(Arg::Enum(value)) => value.resolve_int(name).map_err(|error| error.to_string()),
            _ => Err(format!(
                "the argument {index} of {} is not a value of {name}",
                self.function
            )),
        }
    }

    /// Return the solving mode of the enum argument `index`.
    fn mode(&self, index: usize) -> Result<SolvingMode, String> {
        let value = self.enumeration(index, "DCM_solving_mode")?;
        SolvingMode::try_from(ffi::DCM_solving_mode(value)).map_err(|_| format!("the port has no solving mode {value}"))
    }

    /// Return the doubles of the argument `index`.
    fn doubles(&self, index: usize) -> Result<&[f64], String> {
        match self.args.get(index) {
            Some(Arg::Doubles(values)) => Ok(values),
            _ => Err(format!(
                "the argument {index} of {} is not a list of doubles",
                self.function
            )),
        }
    }

    /// Return the transform of the argument `index`.
    fn matrix(&self, index: usize) -> Result<[[f64; 3]; 3], String> {
        match self.args.get(index) {
            Some(Arg::Matrix(matrix)) => Ok(*matrix),
            _ => Err(format!("the argument {index} of {} is not a transform", self.function)),
        }
    }

    /// Return the transforms of the argument `index`.
    fn matrices(&self, index: usize) -> Result<&[[[f64; 3]; 3]], String> {
        match self.args.get(index) {
            Some(Arg::Matrices(values)) => Ok(values),
            _ => Err(format!(
                "the argument {index} of {} is not a list of transforms",
                self.function
            )),
        }
    }

    /// Return the enum values of the list argument `index` of the C enum `name`.
    fn enumerations(&self, index: usize, name: &str) -> Result<Vec<i32>, String> {
        match self.args.get(index) {
            Some(Arg::Enums(values)) => values
                .iter()
                .map(|value| value.resolve_int(name).map_err(|error| error.to_string()))
                .collect(),
            _ => Err(format!(
                "the argument {index} of {} is not a list of {name}",
                self.function
            )),
        }
    }
}

/// The two journal lines of a call step whose lines have a port: the tokens of the first line, and the tokens of the
/// second line from the output of the work. The writers hold the pointers of the nodes, which the hook reads before
/// the work.
struct Lines<'a> {
    /// The tokens of the first line (the arguments)
    first: Box<dyn Fn(&mut JournalLine<'_>) + 'a>,
    /// The tokens of the second line (the arguments with the outputs, and the result)
    second: Box<SecondLine<'a>>,
}

/// One journal line of the call step.
type JournalLine<'l> = d3u::journal::Line<'l>;

/// The writer of the second journal line of a call step.
type SecondLine<'a> = dyn Fn(&mut JournalLine<'_>, &Output) + 'a;

/// The entry name of the journal lines of the C function `name`: the name of the C function, but
/// `DCM_change_chirality_ex` calls the method of `DCM_change_chirality`, whose entry is `DCM_change_chirality`
/// (measured in the journals of the API profile).
///
/// The old drags and the old incremental evaluations share a method for each form: `DCM_old_transform_and_evaluate`
/// and `_mode` write `DCM_old_transform_and_evaluate_mode` (0x3a6460), `DCM_old_transform_and_eval2_mode` writes
/// `DCM_old_transform_and_evaluate2` (0x3a6910), `DCM_old_re_evaluate`, `_mode`, and `_sr` write
/// `DCM_old_re_evaluate` (0x3a9a40), `DCM_next_re_evaluate_type_mode` writes `DCM_next_re_evaluate_type`
/// (0x3b6350), and the forms `2` of `DCM_enquire_transform` and `DCM_enquire_transform_from_initial` write the entry of
/// the form with three values (0x3a4b00, 0x3a4d80).
fn journal_entry(name: &'static str) -> &'static str {
    match name {
        "DCM_change_chirality_ex" => "DCM_change_chirality",
        "DCM_old_transform_and_evaluate" => "DCM_old_transform_and_evaluate_mode",
        "DCM_old_transform_and_eval2_mode" => "DCM_old_transform_and_evaluate2",
        "DCM_old_re_evaluate_mode" | "DCM_old_re_evaluate_sr" => "DCM_old_re_evaluate",
        "DCM_next_re_evaluate_type_mode" => "DCM_next_re_evaluate_type",
        "DCM_enquire_transform2" => "DCM_enquire_transform",
        "DCM_enquire_transform_from_initial2" => "DCM_enquire_transform_from_initial",
        _ => name,
    }
}

/// The value behind [`output_address`].
static OUTPUT_BUFFER: i32 = 0;

/// The address of an output buffer in a first journal line (for example the `DCM_dragging_result` of a drag). The C
/// runner gives a buffer, and the normal form of the journal writes each output pointer as `%OUT`, thus only a value
/// that is not null counts.
fn output_address() -> usize {
    (&raw const OUTPUT_BUFFER).addr()
}

thread_local! {
    /// A value of the work of a call step that the second journal line needs but the log does not show: the journal
    /// pointer of the new node of `DCM_add_dv`. The work keeps it with [`keep_journal_result`], and the second line
    /// takes it with [`take_journal_result`].
    static JOURNAL_RESULT: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
}

/// Keep a value of the work for the second journal line of the call step.
fn keep_journal_result(pointer: usize) {
    JOURNAL_RESULT.with(|cell| cell.set(Some(pointer)));
}

/// Take the value that the work of the call step kept, or `None`.
fn take_journal_result() -> Option<usize> {
    JOURNAL_RESULT.with(std::cell::Cell::take)
}

/// The values of the output `index` of a work, as `Value::Doubles` gives them, or no value.
fn output_doubles(output: &Output, index: usize) -> Vec<f64> {
    match output.0.get(index) {
        Some(Value::Doubles(values)) => values.iter().map(|value| f64::from_bits(value.0)).collect(),
        _ => Vec::new(),
    }
}

/// Write a counted array as the writers of `dimension_system` write an array argument with its count: `[`, the
/// entries of `write`, and `]` if the array is not null (`present`). A null array writes `ERROR-> NULL` (`pointer_error`,
/// 0xb6e4c0) if its count is not 0, else `NULL`.
fn counted_array(l: &mut JournalLine<'_>, present: bool, count: usize, write: impl FnOnce(&mut JournalLine<'_>)) {
    if present {
        l.token("[");
        write(l);
        l.token("]");
    } else if count != 0 {
        l.token("ERROR->").token("NULL");
    } else {
        l.pointer(0);
    }
}

/// Write the transforms of a drag list (`transform2`, 0xb6df50, for each entry) as a counted array of `count` entries.
fn matrices_token(l: &mut JournalLine<'_>, matrices: &[[[f64; 3]; 3]], count: usize) {
    counted_array(l, !matrices.is_empty(), count, |l| {
        for matrix in matrices {
            l.transform(matrix);
        }
    });
}

/// Write an array of doubles as `D3U_jarray_double` (0xb6ee20) writes it: `[`, the values, and `]`, or `NULL` for a
/// null array. The callers give the count 0 for a null array, thus the form `ERROR-> NULL` does not occur.
fn doubles_token(l: &mut JournalLine<'_>, values: &[f64]) {
    if values.is_empty() {
        l.pointer(0);
        return;
    }
    l.token("[");
    for &value in values {
        l.double(value);
    }
    l.token("]");
}

/// Write the dragging transformations of a drag list as a counted array of `count` entries.
fn transformations_token(l: &mut JournalLine<'_>, kinds: &[i32], count: usize) {
    counted_array(l, !kinds.is_empty(), count, |l| {
        for &kind in kinds {
            enum_token(l, dcm_types::texts::DCM_dragging_transformation, kind);
        }
    });
}

/// The journal pointers of a list of g nodes. O(n).
fn g_pointers(s: &System<PortApp>, nodes: &[Id<GNode>]) -> Vec<usize> {
    nodes.iter().map(|&g| node_pointer(s, Walked::G(g))).collect()
}

/// A count as a C `int`.
///
/// # Errors
///
/// For a count that a C `int` cannot hold.
fn c_count(count: usize) -> Result<i32, String> {
    i32::try_from(count).map_err(|_| "the list is too long for a C int".to_owned())
}

/// The journal lines of the five old drags (`dimension_system::old_transform_and_evaluate`, 0x3a6460, 0x3a6910, and
/// 0x3a6e80): `n`, the g nodes, the one transform (`transform2`) or the counted array of the transforms, the values,
/// the counted array of the dragging transformations (the third form only), the dragging option, the pointer of the
/// dragging result, and the solving mode. The second line writes `&` and the text of the dragging result in place of
/// the pointer, then `) :` and the result as a Boolean (`DCU_boolean`). The forms with no mode write
/// `DCM_MINIMUM_MOVE_SOLVE`, the mode that their C function gives.
///
/// # Errors
///
/// For an argument that the binding of the function does not accept.
fn old_transform_lines<'a>(name: &'static str, typed: &Args<'a>, s: &System<PortApp>) -> Result<Lines<'a>, String> {
    use dcm_types::texts;
    let pointers = g_pointers(s, typed.nodes(0)?);
    let count = pointers.len();
    let n = c_count(count)?;
    let one = matches!(
        name,
        "DCM_old_transform_and_evaluate" | "DCM_old_transform_and_evaluate_mode"
    );
    let matrices = if one {
        vec![typed.matrix(1)?]
    } else {
        typed.matrices(1)?.to_vec()
    };
    let values = typed.doubles(2)?.to_vec();
    let minimum_move = ffi::DCM_solving_mode::from(SolvingMode::MinimumMoveSolve).0;
    let (kinds, option, mode) = match name {
        "DCM_old_transform_and_evaluate" | "DCM_old_transform_and_evaluate2" => {
            (None, typed.enumeration(3, "DCM_dragging_option")?, minimum_move)
        }
        "DCM_old_transform_and_evaluate3" => (
            Some(typed.enumerations(3, "DCM_dragging_transformation")?),
            typed.enumeration(4, "DCM_dragging_option")?,
            typed.enumeration(5, "DCM_solving_mode")?,
        ),
        _ => (
            None,
            typed.enumeration(3, "DCM_dragging_option")?,
            typed.enumeration(4, "DCM_solving_mode")?,
        ),
    };
    let head = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
        l.int(n);
        list_token(l, &pointers);
        if one {
            l.transform(&matrices[0]);
        } else {
            matrices_token(l, &matrices, count);
        }
        doubles_token(l, &values);
        if let Some(kinds) = &kinds {
            transformations_token(l, kinds, count);
        }
        enum_token(l, texts::DCM_dragging_option, option);
    });
    let again = std::rc::Rc::clone(&head);
    Ok(Lines {
        first: Box::new(move |l| {
            head(l);
            l.pointer(output_address());
            enum_token(l, texts::DCM_solving_mode, mode);
        }),
        second: Box::new(move |l, output| {
            again(l);
            dragging_result_token(l, output);
            enum_token(l, texts::DCM_solving_mode, mode);
            l.returning().boolean(result_int(output));
        }),
    })
}

/// Write the output `DCM_dragging_result` of the second line of a drag: `&` and the text of the value (`operator<<`
/// of `&`, `nospace`, and the enum). The work gives the value as the first output.
fn dragging_result_token(l: &mut JournalLine<'_>, output: &Output) {
    let outcome = match output.0.first() {
        Some(Value::Int(value)) => i32::try_from(*value).unwrap_or(0),
        _ => 0,
    };
    l.contents_enum(dcm_types::texts::DCM_dragging_result(outcome), outcome);
}

/// The journal pointer of a node of the port: `Control::journal_node_pointer` of its handle.
fn node_pointer(s: &System<PortApp>, node: Walked) -> usize {
    use dcm_core::system::delete::{d_handle, e_handle, g_handle, p_handle, r_handle, v_handle};
    let handle = match node {
        Walked::G(g) => g_handle(g),
        Walked::V(v) => v_handle(v),
        Walked::D(d) => d_handle(d),
        Walked::R(r) => r_handle(r),
        Walked::E(e) => e_handle(e),
        Walked::P(p) => p_handle(p),
    };
    super::journal_pointer(s, handle).addr()
}

/// The journal pointer of an optional g node: 0 (`NULL`) for no node.
fn g_pointer(s: &System<PortApp>, g: Option<Id<GNode>>) -> usize {
    g.map_or(0, |g| node_pointer(s, Walked::G(g)))
}

/// Write an enum value with the text of its C enum.
fn enum_token(l: &mut d3u::journal::Line<'_>, text: fn(i32) -> Option<&'static str>, value: i32) {
    l.enumeration(text(value), value);
}

/// Write a list of g nodes as `operator<<` of `g_node **` writes it: `NULL` for an empty list, else `[`, the pointer
/// of each node, and `]`.
fn list_token(l: &mut d3u::journal::Line<'_>, pointers: &[usize]) {
    if pointers.is_empty() {
        l.pointer(0);
        return;
    }
    l.token("[");
    for &pointer in pointers {
        l.pointer(pointer);
    }
    l.token("]");
}

/// The result value of an output as an `i32`, or 0.
fn result_int(output: &Output) -> i32 {
    match output.1 {
        Some(Value::Int(value)) => i32::try_from(value).unwrap_or(0),
        _ => 0,
    }
}

/// The hook between the two journal lines of a call step: the lines of the methods of `dimension_system` with a port
/// in the runner, measured in the journals of the original (the API profile). `None` for a function whose lines have
/// no port: the call then takes its line number with `journal::api_guard`, which stops if the journal is open.
///
/// - `DCM_changed_g`, `_d`, `_r`, and `_e`: `( %node LONGEVITY )` in the two lines.
/// - `DCM_pattern_value`: `( %g )`, then `( %g ) : value`.
/// - `DCM_check_type`: `( TYPE %g1 %g2 %g3 %g4 )`, then `: DCM_check_result`, with `NULL` for no node.
/// - `DCM_check_dimension`: `( %ad %g1 %g2 %g3 %g4 )`, then `: DCM_check_result`.
/// - `DCM_add_autodimension_mask`: `( G_TYPE G_TYPE D_TYPE OPTION n list1 list2 vector line )` in the two lines.
/// - `DCM_autodimension`: `( )`, then `: DCM_autodim_status`. `DCM_autodimension2` adds the version and the block
///   option.
/// - `DCM_autoconstrain`: `( L A mask list1 n1 ... list6 n6 )`, then `: DCM_autocon_result`.
/// - `DCM_deduce_constraints0` thru `DCM_deduce_constraints4`: `( L A DCM_d_type %g1 ... )` with the g nodes of the
///   call, then `: n` with the result as an int.
/// - `DCM_change_chirality` and `DCM_change_chirality_ex`: `( %d %g1 %g2 )` (`NULL` for the second g node of
///   `DCM_change_chirality`), then `: DCM_chirality_status`.
/// - `DCM_add_dv`: `( %ad %g %v )`, then `: %d` with the new d node.
///
/// # Errors
///
/// For an argument that the binding of the function does not accept.
fn journal_lines<'a>(name: &'static str, typed: &Args<'a>, s: &System<PortApp>) -> Result<Option<Lines<'a>>, String> {
    use dcm_types::texts;
    Ok(Some(match name {
        "DCM_changed_g" | "DCM_changed_d" | "DCM_changed_r" | "DCM_changed_e" => {
            let node = node_pointer(s, typed.walked(0)?);
            let longevity = typed.enumeration(1, "DCM_changed_longevity")?;
            let write = move |l: &mut d3u::journal::Line<'_>| {
                l.pointer(node);
                enum_token(l, texts::DCM_changed_longevity, longevity);
            };
            Lines {
                first: Box::new(write),
                second: Box::new(move |l, _| write(l)),
            }
        }
        "DCM_pattern_value" => {
            let g = node_pointer(s, Walked::G(typed.node(0)?));
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g);
                }),
                second: Box::new(move |l, output| {
                    l.pointer(g).returning();
                    if let Some(Value::F64(value)) = output.1 {
                        l.double(f64::from_bits(value.0));
                    }
                }),
            }
        }
        "DCM_spline_discontinuities" => {
            // `dimension_system::spline_discontinuities` (0x39e780): `( %g n %count %values )`, then `( %g n &count [
            // v ... ] ) : DCM_bs_status`. The C runner gives the two buffers, thus the second line reads them.
            let g = g_pointer(s, typed.optional_node(0)?);
            let n = typed.int(1)?;
            let locals = [0_u8; 2];
            let outs = [(&raw const locals[0]).addr(), (&raw const locals[1]).addr()];
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g).int(n).pointer(outs[0]).pointer(outs[1]);
                }),
                second: Box::new(move |l, output| {
                    let count = match output.0.first() {
                        Some(Value::Int(value))
                            if *value >= 0 && *value != i64::from(crate::scenario::OUT_SENTINEL) =>
                        {
                            *value
                        }
                        _ => panic!(
                            "the journal lines of DCM_spline_discontinuities (0x39e780) with a count that the call does \
                             not write have no port (task B.7, part a)"
                        ),
                    };
                    let values: Vec<f64> = match output.0.get(1) {
                        Some(Value::Doubles(v)) => v
                            .iter()
                            .take(usize::try_from(count).unwrap_or(0))
                            .map(|x| f64::from_bits(x.0))
                            .collect(),
                        _ => Vec::new(),
                    };
                    l.pointer(g).int(n).contents(&count.to_string()).token("[");
                    for value in values {
                        l.double(value);
                    }
                    l.token("]").returning();
                    enum_token(l, texts::DCM_bs_status, result_int(output));
                }),
            }
        }
        "DCM_equal_distance_help_point" | "DCM_equal_distance_help_parameter" => {
            // `dimension_system::equal_distance_help_point` (0x3a5710): `( %g1 %g2 %d %out )`, then `( %g1 %g2 %d &( x y
            // ) )`. `dimension_system::equal_distance_help_parameter` (0x3a5900): the same first line, then `( %g1 %g2
            // %d &t ) : 1`, or `( %g1 %g2 %d %out ) : 0` if the call gives no value.
            let g1 = node_pointer(s, Walked::G(typed.node(0)?));
            let g2 = node_pointer(s, Walked::G(typed.node(1)?));
            let d = match typed.dimension(2)? {
                Dimension::D(d) => node_pointer(s, Walked::D(d)),
                Dimension::R(r) => node_pointer(s, Walked::R(r)),
            };
            let point = name == "DCM_equal_distance_help_point";
            let local = [0.0_f64; 2];
            let out = (&raw const local).addr();
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g1).pointer(g2).pointer(d).pointer(out);
                }),
                second: Box::new(move |l, output| {
                    l.pointer(g1).pointer(g2).pointer(d);
                    // An output that the call does not write keeps the value of the buffer of the C runner, and the
                    // original writes that value.
                    let values: Vec<f64> = match output.0.first() {
                        Some(Value::Doubles(v)) => v.iter().map(|x| f64::from_bits(x.0)).collect(),
                        _ => Vec::new(),
                    };
                    if point {
                        l.vector(&values);
                        return;
                    }
                    let result = result_int(output);
                    match (result, values.first()) {
                        (1, Some(&value)) => l.contents_double(value),
                        (0, _) => l.pointer(out),
                        _ => panic!(
                            "the journal lines of DCM_equal_distance_help_parameter (0x3a5900) with the result {result} \
                             have no port (task B.7, part a)"
                        ),
                    };
                    l.returning().int(result);
                }),
            }
        }
        "DCM_spline_parameter_limits" => {
            // `dimension_system::spline_parameter_limits` (0x39e350): `( %g %low %high )`, then `( %g &low &high ) :
            // DCM_bs_status`.
            let g = node_pointer(s, Walked::G(typed.node(0)?));
            let locals = [0.0_f64; 2];
            let outs = [(&raw const locals[0]).addr(), (&raw const locals[1]).addr()];
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g).pointer(outs[0]).pointer(outs[1]);
                }),
                second: Box::new(move |l, output| {
                    let value = |k: usize| match output.0.get(k) {
                        Some(Value::Doubles(v)) if v.len() == 1 => f64::from_bits(v[0].0),
                        _ => panic!(
                            "the journal lines of DCM_spline_parameter_limits (0x39e350) with limits that the call \
                             does not write have no port (task B.7, part a)"
                        ),
                    };
                    let (low, high) = (value(0), value(1));
                    l.pointer(g).contents_double(low).contents_double(high).returning();
                    enum_token(l, texts::DCM_bs_status, result_int(output));
                }),
            }
        }
        "DCM_help_parameters" => {
            // `dimension_system::help_parameters` (0x3a5500): `( %d %out )`, then `( %d [ p1 p2 ] ) : BOOL`. The call
            // changes nothing, thus the values come from the system before the call. For an end with no help object
            // the original writes an unset stack value (an undefined behaviour), and the port writes the value of a
            // defined implementation (`DEFINED_HELP_PARAMETER`): the comparison classes such a model by its row of
            // `ORIGINAL_UB`.
            let (d, help) = match typed.dimension(0)? {
                Dimension::D(d) => (
                    node_pointer(s, Walked::D(d)),
                    dcm_core::system::curves::HelpDimension::D(d),
                ),
                Dimension::R(r) => (
                    node_pointer(s, Walked::R(r)),
                    dcm_core::system::curves::HelpDimension::R(r),
                ),
            };
            let (result, values) = s.help_parameters(help);
            let [first, second] = values.map(|v| v.unwrap_or(dcm_core::system::curves::DEFINED_HELP_PARAMETER));
            let local = [0.0_f64; 2];
            let out = (&raw const local).addr();
            Lines {
                first: Box::new(move |l| {
                    l.pointer(d).pointer(out);
                }),
                second: Box::new(move |l, _| {
                    l.pointer(d)
                        .token("[")
                        .double(first)
                        .double(second)
                        .token("]")
                        .returning()
                        .boolean(result);
                }),
            }
        }
        "DCM_query_copy_transform" => {
            // `dimension_system::query_copy_transform` (0x3a35f0): `( %g %matrix )`, then `( %g [ [ ... ] ] ) : int`
            // with the matrix after the call (`transform2`, 0xb6df50).
            let g = node_pointer(s, Walked::G(typed.node(0)?));
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g).pointer(output_address());
                }),
                second: Box::new(move |l, output| {
                    let m = output_doubles(output, 0);
                    let [a, b, c, d, e, f, gg, h, i] = m[..] else {
                        panic!(
                            "the journal lines of DCM_query_copy_transform (0x3a35f0) with a matrix that the call does \
                             not write have no port (task B.7, part a)"
                        );
                    };
                    l.pointer(g)
                        .transform(&[[a, b, c], [d, e, f], [gg, h, i]])
                        .returning()
                        .int(result_int(output));
                }),
            }
        }
        "DCM_underdefined_dof" => {
            // `dimension_system::underdefined_dof` (0x3a46b0): `( %g %out ... )` with the eight outputs, then `( %g
            // rotations translations internal1 internal2 TYPE1 [ x y ] TYPE2 [ x y ] ) : DCM_dof_result_status`.
            let g = g_pointer(s, typed.optional_node(0)?);
            let locals = [0_u8; 8];
            let outs: Vec<usize> = (0..8).map(|k| (&raw const locals[k]).addr()).collect();
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g);
                    for &out in &outs {
                        l.pointer(out);
                    }
                }),
                second: Box::new(move |l, output| {
                    let int = |k: usize| match output.0.get(k) {
                        Some(Value::Int(value)) => i32::try_from(*value).unwrap_or(0),
                        _ => 0,
                    };
                    let pair = |k: usize| match output.0.get(k) {
                        Some(Value::Doubles(v)) if v.len() == 2 => {
                            Some([f64::from_bits(v[0].0), f64::from_bits(v[1].0)])
                        }
                        _ => None,
                    };
                    let (Some(first), Some(second)) = (pair(5), pair(7)) else {
                        panic!(
                            "the journal lines of DCM_underdefined_dof (0x3a46b0) with outputs that the call does not \
                             write have no port (task B.7, part a)"
                        );
                    };
                    l.pointer(g);
                    for k in 0..4 {
                        l.int(int(k));
                    }
                    enum_token(l, texts::DCM_dof_info_type, int(4));
                    doubles_token(l, &first);
                    enum_token(l, texts::DCM_dof_info_type, int(6));
                    doubles_token(l, &second);
                    l.returning();
                    enum_token(l, texts::DCM_dof_result_status, result_int(output));
                }),
            }
        }
        "DCM_check_type" | "DCM_check_dimension" => {
            let check = name == "DCM_check_type";
            let head = if check {
                usize::try_from(typed.enumeration(0, "DCM_d_type")?).unwrap_or(0)
            } else {
                typed.app(0)?.addr()
            };
            let g1 = node_pointer(s, Walked::G(typed.node(1)?));
            let rest = [
                g_pointer(s, typed.optional_node(2)?),
                g_pointer(s, typed.optional_node(3)?),
                g_pointer(s, typed.optional_node(4)?),
            ];
            let write = move |l: &mut d3u::journal::Line<'_>| {
                if check {
                    enum_token(l, texts::DCM_d_type, i32::try_from(head).unwrap_or(0));
                } else {
                    l.pointer(head);
                }
                l.pointer(g1);
                for pointer in rest {
                    l.pointer(pointer);
                }
            };
            Lines {
                first: Box::new(write),
                second: Box::new(move |l, output| {
                    write(l);
                    l.returning();
                    enum_token(l, texts::DCM_check_result, result_int(output));
                }),
            }
        }
        "DCM_add_autodimension_mask" => {
            let enums = [
                (
                    texts::DCM_autodim_g_type as fn(i32) -> Option<&'static str>,
                    typed.enumeration(0, "DCM_autodim_g_type")?,
                ),
                (texts::DCM_autodim_g_type, typed.enumeration(1, "DCM_autodim_g_type")?),
                (texts::DCM_autodim_d_type, typed.enumeration(2, "DCM_autodim_d_type")?),
                (
                    texts::DCM_autodim_mask_option,
                    typed.enumeration(3, "DCM_autodim_mask_option")?,
                ),
            ];
            let pointers = |index: usize| -> Result<Vec<usize>, String> {
                Ok(typed
                    .nodes(index)?
                    .iter()
                    .map(|&g| node_pointer(s, Walked::G(g)))
                    .collect())
            };
            let (list1, list2) = (pointers(4)?, pointers(5)?);
            let n = i32::try_from(list1.len()).map_err(|_| "the list is too long for a C int".to_owned())?;
            let vector = typed.doubles(6)?.to_vec();
            let line = g_pointer(s, typed.optional_node(7)?);
            let write = move |l: &mut d3u::journal::Line<'_>| {
                for (text, value) in enums {
                    enum_token(l, text, value);
                }
                l.int(n);
                list_token(l, &list1);
                list_token(l, &list2);
                if vector.is_empty() {
                    l.pointer(0);
                } else {
                    l.vector(&vector);
                }
                l.pointer(line);
            };
            let write = std::rc::Rc::new(write);
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, _| again(l)),
            }
        }
        "DCM_autodimension" | "DCM_autodimension2" => {
            let options = if name == "DCM_autodimension2" {
                typed.enumerations(0, "DCM_autodim_version")?
            } else {
                Vec::new()
            };
            let write = move |l: &mut d3u::journal::Line<'_>| {
                if let [version, block, ..] = options[..] {
                    enum_token(l, texts::DCM_autodim_version, version);
                    enum_token(l, texts::DCM_autodim_block_singular, block);
                }
            };
            let write = std::rc::Rc::new(write);
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_autodim_status, result_int(output));
                }),
            }
        }
        "DCM_change_chirality" | "DCM_change_chirality_ex" => {
            let d = typed.optional_d_node(0)?.map_or(0, |d| node_pointer(s, Walked::D(d)));
            let g1 = g_pointer(s, typed.optional_node(1)?);
            let g2 = if name == "DCM_change_chirality" {
                0
            } else {
                g_pointer(s, typed.optional_node(2)?)
            };
            let write = move |l: &mut d3u::journal::Line<'_>| {
                l.pointer(d).pointer(g1).pointer(g2);
            };
            Lines {
                first: Box::new(write),
                second: Box::new(move |l, output| {
                    write(l);
                    l.returning();
                    enum_token(l, texts::DCM_chirality_status, result_int(output));
                }),
            }
        }
        "DCM_add_dv" => {
            let ad = typed.app(0)?.addr();
            let g = node_pointer(s, Walked::G(typed.node(1)?));
            let v = node_pointer(s, Walked::V(typed.variable(2)?));
            // `dimension_system::add_d(void *, g_node *, v_node *)` (0x39f5f0): `( %ad %g %v )`, then `: %d` with the
            // journal pointer of the new d node (or `NULL`), which the work keeps in [`JOURNAL_RESULT`].
            let write = move |l: &mut JournalLine<'_>| {
                l.pointer(ad).pointer(g).pointer(v);
            };
            Lines {
                first: Box::new(write),
                second: Box::new(move |l, _| {
                    write(l);
                    l.returning().pointer(take_journal_result().unwrap_or(0));
                }),
            }
        }
        "DCM_autoconstrain" => {
            let (linear, angular, mask) = (typed.double(0)?, typed.double(1)?, typed.int(2)?);
            let mut lists: Vec<Vec<usize>> = Vec::with_capacity(6);
            for i in 0..6 {
                lists.push(
                    typed
                        .nodes(3 + i)?
                        .iter()
                        .map(|&g| node_pointer(s, Walked::G(g)))
                        .collect(),
                );
            }
            let write = move |l: &mut d3u::journal::Line<'_>| {
                l.double(linear).double(angular).int(mask);
                for list in &lists {
                    list_token(l, list);
                    l.int(i32::try_from(list.len()).unwrap_or(i32::MAX));
                }
            };
            let write = std::rc::Rc::new(write);
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_autocon_result, result_int(output));
                }),
            }
        }
        "DCM_deduce_constraints0"
        | "DCM_deduce_constraints1"
        | "DCM_deduce_constraints2"
        | "DCM_deduce_constraints3"
        | "DCM_deduce_constraints4" => {
            let (linear, angular) = (typed.double(0)?, typed.double(1)?);
            let kind = typed.enumeration(2, "DCM_d_type")?;
            let count = typed.args.len().saturating_sub(3);
            let nodes = (0..count)
                .map(|i| Ok(node_pointer(s, Walked::G(typed.node(3 + i)?))))
                .collect::<Result<Vec<usize>, String>>()?;
            let write = move |l: &mut d3u::journal::Line<'_>| {
                l.double(linear).double(angular);
                enum_token(l, texts::DCM_d_type, kind);
                for &pointer in &nodes {
                    l.pointer(pointer);
                }
            };
            let write = std::rc::Rc::new(write);
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning().int(result_int(output));
                }),
            }
        }
        "DCM_old_transform_and_evaluate"
        | "DCM_old_transform_and_evaluate_mode"
        | "DCM_old_transform_and_evaluate2"
        | "DCM_old_transform_and_eval2_mode"
        | "DCM_old_transform_and_evaluate3" => old_transform_lines(name, typed, s)?,
        "DCM_move_and_evaluate" => {
            let pointers = g_pointers(s, typed.nodes(0)?);
            let count = pointers.len();
            let n = c_count(count)?;
            let matrices = typed.matrices(1)?.to_vec();
            let (values1, values2) = (typed.doubles(2)?.to_vec(), typed.doubles(3)?.to_vec());
            let mode = typed.enumeration(4, "DCM_solving_mode")?;
            // `dimension_system::move_and_evaluate` (0x3a8320).
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n);
                list_token(l, &pointers);
                matrices_token(l, &matrices, count);
                doubles_token(l, &values1);
                doubles_token(l, &values2);
                enum_token(l, texts::DCM_solving_mode, mode);
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_m_and_e_outcome, result_int(output));
                }),
            }
        }
        "DCM_dynamic_evaluate_partitionsg" => {
            let partitions = g_pointers(s, typed.nodes(0)?);
            let pointers = g_pointers(s, typed.nodes(1)?);
            let count = pointers.len();
            let (n1, n2) = (c_count(partitions.len())?, c_count(count)?);
            let matrices = typed.matrices(2)?.to_vec();
            let values = typed.doubles(3)?.to_vec();
            let kinds = typed.enumerations(4, "DCM_dragging_transformation")?;
            let option = typed.enumeration(5, "DCM_dragging_option")?;
            let mode = typed.enumeration(6, "DCM_solving_mode")?;
            // `dimension_system::dynamic_evaluate_partitions` (0x3a7bf0).
            let head = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n1);
                list_token(l, &partitions);
                l.int(n2);
                list_token(l, &pointers);
                matrices_token(l, &matrices, count);
                doubles_token(l, &values);
                transformations_token(l, &kinds, count);
            });
            let tail = move |l: &mut JournalLine<'_>| {
                enum_token(l, texts::DCM_dragging_option, option);
                enum_token(l, texts::DCM_solving_mode, mode);
            };
            let again = std::rc::Rc::clone(&head);
            Lines {
                first: Box::new(move |l| {
                    head(l);
                    l.pointer(output_address());
                    tail(l);
                }),
                second: Box::new(move |l, output| {
                    again(l);
                    dragging_result_token(l, output);
                    tail(l);
                    l.returning();
                    enum_token(l, texts::DCM_evaluation_type, result_int(output));
                }),
            }
        }
        "DCM_evaluate_partitions" | "DCM_re_evaluate_partitions" => {
            let partitions = g_pointers(s, typed.nodes(0)?);
            let pointers = g_pointers(s, typed.nodes(1)?);
            let (n1, n2) = (c_count(partitions.len())?, c_count(pointers.len())?);
            let flag = if name == "DCM_re_evaluate_partitions" {
                Some(typed.int(2)?)
            } else {
                None
            };
            let mode = typed.enumeration(if flag.is_some() { 3 } else { 2 }, "DCM_solving_mode")?;
            // `dimension_system::evaluate_partitions` (0x3a9690) and `re_evaluate_partitions` (0x3aa130).
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n1);
                list_token(l, &partitions);
                l.int(n2);
                list_token(l, &pointers);
                if let Some(flag) = flag {
                    l.boolean(flag);
                }
                enum_token(l, texts::DCM_solving_mode, mode);
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_evaluation_type, result_int(output));
                }),
            }
        }
        "DCM_undo_evaluation_partitions" => {
            let partitions = g_pointers(s, typed.nodes(0)?);
            let n = c_count(partitions.len())?;
            let mode = typed.enumeration(1, "DCM_undo_mode")?;
            // `dimension_system::undo_evaluation_partitions` (0x3aad90): the same tokens in the two lines.
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n);
                list_token(l, &partitions);
                enum_token(l, texts::DCM_undo_mode, mode);
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, _| again(l)),
            }
        }
        "DCM_old_re_evaluate" | "DCM_old_re_evaluate_mode" | "DCM_old_re_evaluate_sr" => {
            let standard = ffi::DCM_solving_mode::from(SolvingMode::StandardSolve).0;
            // `DCM_old_re_evaluate(ds, n)` (0x39abd0) calls the method with no list and `DCM_STANDARD_SOLVE`.
            let (pointers, flag, mode) = match name {
                "DCM_old_re_evaluate" => (Vec::new(), typed.int(0)?, standard),
                "DCM_old_re_evaluate_mode" => (
                    g_pointers(s, typed.nodes(0)?),
                    typed.int(1)?,
                    typed.enumeration(2, "DCM_solving_mode")?,
                ),
                _ => (g_pointers(s, typed.nodes(0)?), typed.int(1)?, standard),
            };
            let n = c_count(pointers.len())?;
            // `dimension_system::old_re_evaluate` (0x3a9a40).
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n);
                list_token(l, &pointers);
                l.boolean(flag);
                enum_token(l, texts::DCM_solving_mode, mode);
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning().boolean(result_int(output));
                }),
            }
        }
        "DCM_enquire_transform"
        | "DCM_enquire_transform2"
        | "DCM_enquire_transform_from_initial"
        | "DCM_enquire_transform_from_initial2" => {
            let g = node_pointer(s, Walked::G(typed.node(0)?));
            let four = name.ends_with('2');
            let initial = name.contains("initial");
            // `dimension_system::transform` (0x3a4b00): the g node and the five output pointers (the fifth is null
            // for the C function with three values), then the transform (`transform2`), `contents` of each value
            // (`&%.17g`, 0xb6e860), and the flags as an `unsigned int`. `transform_from_initial` (0x3a4d80) writes
            // only the transform and the first two values.
            let values = if initial { 2 } else { 4 };
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g);
                    for index in 0..=values {
                        let present = initial || index < values || four;
                        l.pointer(if present { output_address() } else { 0 });
                    }
                }),
                second: Box::new(move |l, output| {
                    l.pointer(g);
                    let m = output_doubles(output, 0);
                    if let [a, b, c, d, e, f, g, h, i] = m[..] {
                        l.transform(&[[a, b, c], [d, e, f], [g, h, i]]);
                    }
                    for index in 1..=values {
                        match output_doubles(output, index).first() {
                            Some(&value) => l.contents_double(value),
                            None => l.pointer(0),
                        };
                    }
                    let flags = match output.1 {
                        Some(Value::Int(value)) => u32::try_from(value).unwrap_or(0),
                        _ => 0,
                    };
                    l.returning().uint(flags);
                }),
            }
        }
        "DCM_help_point" => {
            let g = node_pointer(s, Walked::G(typed.node(0)?));
            let d = match typed.dimension(1)? {
                Dimension::D(d) => node_pointer(s, Walked::D(d)),
                Dimension::R(r) => node_pointer(s, Walked::R(r)),
            };
            // `dimension_system::help_point(g, d, point)` (0x3a5160): `( %g %d %out )`, then `( %g %d &( x y ) )` with
            // the values of the buffer after the call (`vector2`).
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g).pointer(d).pointer(output_address());
                }),
                second: Box::new(move |l, output| {
                    l.pointer(g).pointer(d).vector(&output_doubles(output, 0));
                }),
            }
        }
        "DCM_transform_spline" => {
            let g = g_pointer(s, typed.optional_node(0)?);
            let matrix = typed.matrix(1)?;
            // `dimension_system::transform_spline(g, matrix)` (0x39e190): `( %g [ [ ... ] ] )` (`transform2`), then
            // `: DCM_bs_status`.
            Lines {
                first: Box::new(move |l| {
                    l.pointer(g).transform(&matrix);
                }),
                second: Box::new(move |l, output| {
                    l.pointer(g).transform(&matrix).returning();
                    enum_token(l, texts::DCM_bs_status, result_int(output));
                }),
            }
        }
        "DCM_check_directed" => {
            let (g1, g2) = (
                node_pointer(s, Walked::G(typed.node(0)?)),
                node_pointer(s, Walked::G(typed.node(1)?)),
            );
            let vector = typed.doubles(2)?.to_vec();
            // `dimension_system::check(g1, g2, vector)` (0x3a1db0): `( %g1 %g2 &( x y ) )` (`vector2`, `NULL` for no
            // vector), then `: DCM_check_result`.
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.pointer(g1).pointer(g2);
                if vector.is_empty() {
                    l.pointer(0);
                } else {
                    l.vector(&vector);
                }
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_check_result, result_int(output));
                }),
            }
        }
        "DCM_set_non_algebraic" => {
            let n = typed.int(0)?;
            // `dimension_system::set_non_algebraic` (0x3b0a80): `( BOOL )` in the two lines.
            Lines {
                first: Box::new(move |l| {
                    l.boolean(n);
                }),
                second: Box::new(move |l, _| {
                    l.boolean(n);
                }),
            }
        }
        "DCM_next_re_evaluate_type_mode" => {
            let pointers = g_pointers(s, typed.nodes(0)?);
            let n = c_count(pointers.len())?;
            let mode = typed.enumeration(1, "DCM_solving_mode")?;
            // `dimension_system::next_re_evaluate_type` (0x3b6350).
            let write = std::rc::Rc::new(move |l: &mut JournalLine<'_>| {
                l.int(n);
                list_token(l, &pointers);
                enum_token(l, texts::DCM_solving_mode, mode);
            });
            let again = std::rc::Rc::clone(&write);
            Lines {
                first: Box::new(move |l| write(l)),
                second: Box::new(move |l, output| {
                    again(l);
                    l.returning();
                    enum_token(l, texts::DCM_evaluation_type, result_int(output));
                }),
            }
        }
        _ => return Ok(None),
    }))
}

/// Return the cause of a stop before a call of `function`: a stub of `dcm-capi`, or a function with no binding in
/// [`BOUND`]. `None` for a function with a binding. O(n) in the names.
pub(super) fn stop_before(function: &str) -> Option<String> {
    if calls::is_capi_stub(function) {
        Some(calls::stub_cause(function))
    } else if BOUND.contains(&function) && calls::find(function).is_some() {
        None
    } else {
        Some(format!(
            "the port runner has no binding of {function}. Add one to PortPlay::call_function"
        ))
    }
}

impl PortPlay {
    /// The step `call` of the C runner on the port. A stub of `dcm-capi` has no port, thus the run stops before the
    /// call, with the name of the function in the cause and no entry of the call. The C runner of a library of this
    /// project stops at the same place (refer to `Runner::stop_at_stubs`). A function of [`crate::calls::CALLS`] with
    /// no binding in [`BOUND`] also stops before the call ([`stop_before`]). O(n) in the arguments, plus the work.
    pub(super) fn call_function(&mut self, function: &str, args: &[Arg]) -> StepOutcome {
        const OP: &str = "call";
        if let Some(cause) = stop_before(function) {
            return Err(cause);
        }
        let Some(spec) = calls::find(function) else {
            return Err(format!("{function} is not in dcm_oracle::calls::CALLS"));
        };
        // The pointer of a node in `prepare` is its scenario id plus 1, and the value of a pointer is the number of the
        // core node of that id, as the C runner numbers the pointer of the library.
        let prepared = {
            let nodes = &self.nodes;
            // The letter and the null test of a node, as `node_letter` and the null test of the C runner.
            let mut node = |id: u32, letter: char| {
                let (found, live) = match nodes.get(&id) {
                    Some(PortNode::G(g)) => ('g', g.is_some()),
                    Some(PortNode::D(d)) => ('d', d.is_some()),
                    Some(PortNode::L(_)) => {
                        return Err(format!(
                            "the node {id} is a high-level PGM d node, which a C function of the port does not take \
                             (task {})",
                            dcm_core::pgm::TASK
                        ));
                    }
                    Some(PortNode::R(r)) => ('r', r.is_some()),
                    Some(PortNode::E(e)) => ('e', e.is_some()),
                    Some(PortNode::V(_)) => ('v', true),
                    Some(PortNode::P(p)) => ('p', p.is_some()),
                    Some(PortNode::T(_)) => return Err(super::t_parameter_node_stop("a C function")),
                    None => return Err(format!("the node {id} is not in the system")),
                };
                if !live {
                    Err(format!("the library gave a null node for {id}"))
                } else if found == letter || (letter == 'd' && found == 'r') {
                    Ok(std::ptr::without_provenance_mut::<c_void>(
                        usize::try_from(id).unwrap_or(usize::MAX - 1) + 1,
                    ))
                } else {
                    Err(format!("the node {id} is a node of the kind {found}, not {letter}"))
                }
            };
            let app = &self.system.app;
            let mut value = |pointer: *const c_void| {
                let id = u32::try_from(pointer.addr().saturating_sub(1)).ok();
                match id.and_then(|id| nodes.get(&id)) {
                    Some(PortNode::G(Some(g))) => app.number(PortPointer::G(*g)),
                    Some(PortNode::D(Some(d))) => app.number(PortPointer::D(*d)),
                    Some(PortNode::R(Some(r))) => app.number(PortPointer::R(*r)),
                    Some(PortNode::E(Some(e))) => app.number(PortPointer::E(*e)),
                    Some(PortNode::V(v)) => app.number(PortPointer::V(*v)),
                    _ => Value::Null,
                }
            };
            calls::prepare(spec, args, &mut node, &mut value)
        };
        let prepared = match prepared {
            Ok(prepared) => prepared,
            Err(cause) => {
                self.not_done(OP, cause);
                return Ok(());
            }
        };
        let typed = Args {
            function,
            args,
            nodes: args
                .iter()
                .map(|arg| match arg {
                    Arg::Nodes(ids) => ids.iter().map(|id| self.port_g(*id)).collect(),
                    Arg::Node(id) => self.port_g(*id).map(|g| vec![g]),
                    _ => None,
                })
                .collect(),
            dimensions: args
                .iter()
                .map(|arg| match arg {
                    Arg::Node(id) => match self.nodes.get(id) {
                        Some(PortNode::D(Some(d))) => Some(Dimension::D(*d)),
                        Some(PortNode::R(Some(r))) => Some(Dimension::R(*r)),
                        _ => None,
                    },
                    _ => None,
                })
                .collect(),
            walked: args
                .iter()
                .map(|arg| match arg {
                    Arg::Node(id) => match self.nodes.get(id) {
                        Some(PortNode::G(Some(g))) => Some(Walked::G(*g)),
                        Some(PortNode::V(v)) => Some(Walked::V(*v)),
                        Some(PortNode::D(Some(d))) => Some(Walked::D(*d)),
                        Some(PortNode::R(Some(r))) => Some(Walked::R(*r)),
                        Some(PortNode::E(Some(e))) => Some(Walked::E(*e)),
                        _ => None,
                    },
                    _ => None,
                })
                .collect(),
        };
        let lines = journal_lines(spec.name, &typed, &self.system)?;
        if lines.is_some() {
            self.system.app.push(crate::log::Entry::Call {
                name: function.to_owned(),
                args: prepared.inputs.clone(),
            });
        } else {
            self.call(function, prepared.inputs.clone());
        }
        let work = Self::binding(&typed)?;
        let (out, result) = match lines {
            // The hook between the two journal lines: the first line, the work, and the second line with the outputs.
            Some(lines) => self.guarded(move |s| {
                journal::api_call(s, journal_entry(spec.name), &*lines.first, work, |l, done| {
                    if let Ok(output) = done {
                        (lines.second)(l, output);
                    }
                })
            })??,
            None => self.guarded(work)??,
        };
        self.finish_with(function, out, result);
        Ok(())
    }

    /// Return the g node of a scenario id, or `None`.
    fn port_g(&self, id: u32) -> Option<Id<GNode>> {
        match self.nodes.get(&id) {
            Some(PortNode::G(Some(g))) => Some(*g),
            _ => None,
        }
    }

    /// Return the work of the binding of `typed.function`, with the arguments of the step in it.
    #[expect(
        clippy::type_complexity,
        reason = "the work is one boxed closure on the system, which gives the entries or the cause of a stop"
    )]
    fn binding<'a>(
        typed: &'a Args<'a>,
    ) -> Result<Box<dyn FnOnce(&mut System<PortApp>) -> Result<Output, String> + 'a>, String> {
        let name = typed.function;
        Ok(match name {
            "DCM_evaluate_mode" | "DCM_evaluate_sr" => {
                let nodes = typed.nodes(0)?;
                let mode = if name == "DCM_evaluate_mode" {
                    typed.mode(1)?
                } else {
                    SolvingMode::StandardSolve
                };
                let n = i32::try_from(nodes.len()).map_err(|_| "the list is too long for a C int".to_owned())?;
                Box::new(move |s| {
                    let pointers = g_pointers(s, nodes);
                    let gns = (!pointers.is_empty()).then_some(&pointers[..]);
                    let code = journal::evaluate(s, n, gns, mode as i32, |s| {
                        ffi::DCM_evaluation_type::from(s.evaluate_nodes(nodes, mode)).0
                    });
                    Ok((Vec::new(), Some(Value::Int(code.into()))))
                })
            }
            "DCM_evaluate_partitions" => {
                let (partitions, nodes, mode) = (typed.nodes(0)?, typed.nodes(1)?, typed.mode(2)?);
                Box::new(move |s| Ok((Vec::new(), evaluation(s.evaluate_partitions(partitions, nodes, mode)))))
            }
            "DCM_re_evaluate_mode" | "DCM_re_evaluate_sr" => {
                let (nodes, flag) = (typed.nodes(0)?, typed.int(1)?);
                let mode = if name == "DCM_re_evaluate_mode" {
                    typed.mode(2)?
                } else {
                    SolvingMode::StandardSolve
                };
                let n = i32::try_from(nodes.len()).map_err(|_| "the list is too long for a C int".to_owned())?;
                Box::new(move |s| {
                    let pointers = g_pointers(s, nodes);
                    let gns = (!pointers.is_empty()).then_some(&pointers[..]);
                    let code = journal::re_evaluate(s, n, gns, flag, mode as i32, |s| {
                        ffi::DCM_evaluation_type::from(s.re_evaluate_nodes(nodes, flag != 0, mode)).0
                    });
                    Ok((Vec::new(), Some(Value::Int(code.into()))))
                })
            }
            "DCM_re_evaluate_partitions" => {
                let (partitions, nodes) = (typed.nodes(0)?, typed.nodes(1)?);
                let (flag, mode) = (typed.int(2)?, typed.mode(3)?);
                Box::new(move |s| {
                    let result = s.re_evaluate_partitions(partitions, nodes, flag != 0, mode);
                    Ok((Vec::new(), evaluation(result)))
                })
            }
            "DCM_old_re_evaluate" | "DCM_old_re_evaluate_mode" | "DCM_old_re_evaluate_sr" => {
                let (nodes, flag, mode): (&[Id<GNode>], i32, SolvingMode) = match name {
                    "DCM_old_re_evaluate" => (&[], typed.int(0)?, SolvingMode::StandardSolve),
                    "DCM_old_re_evaluate_mode" => (typed.nodes(0)?, typed.int(1)?, typed.mode(2)?),
                    _ => (typed.nodes(0)?, typed.int(1)?, SolvingMode::StandardSolve),
                };
                Box::new(move |s| {
                    let all = s.old_re_evaluate(nodes, flag != 0, mode);
                    Ok((Vec::new(), Some(Value::Int(i32::from(all).into()))))
                })
            }
            "DCM_next_re_evaluate_type_mode" => {
                let mode = typed.mode(1)?;
                Box::new(move |s| Ok((Vec::new(), evaluation(s.next_re_evaluate_result(mode)))))
            }
            "DCM_undo_evaluation_partitions" => {
                let partitions = typed.nodes(0)?;
                let value = typed.enumeration(1, "DCM_undo_mode")?;
                let mode = UndoMode::try_from(ffi::DCM_undo_mode(value))
                    .map_err(|_| format!("the port has no undo for the DCM_undo_mode value {value}"))?;
                Box::new(move |s| {
                    s.undo_evaluation_partitions(partitions, mode);
                    Ok((Vec::new(), None))
                })
            }
            "DCM_dynamic_evaluate_partitionsg" => {
                let (partitions, nodes) = (typed.nodes(0)?, typed.nodes(1)?);
                let (matrices, values) = (typed.matrices(2)?, typed.doubles(3)?);
                let transformations = typed.enumerations(4, "DCM_dragging_transformation")?;
                let option = typed.enumeration(5, "DCM_dragging_option")?;
                let mode = typed.mode(6)?;
                let drags: Vec<Drag> = (0..nodes.len())
                    .map(|i| Drag {
                        node: nodes[i],
                        matrix: matrices[i],
                        value: values[i],
                        transformation: transformations[i],
                    })
                    .collect();
                Box::new(move |s| {
                    let (result, outcome) = s.dynamic_evaluate_partitions(partitions, &drags, option, mode);
                    let outcome = ffi::DCM_dragging_result::from(outcome).0;
                    Ok((vec![Value::Int(outcome.into())], evaluation(result)))
                })
            }
            "DCM_move_and_evaluate" => {
                let (nodes, matrices) = (typed.nodes(0)?, typed.matrices(1)?);
                let (values1, values2, mode) = (typed.doubles(2)?, typed.doubles(3)?, typed.mode(4)?);
                // The scenario gives each array in full, thus no entry is null.
                let moves: Vec<Move> = (0..nodes.len())
                    .map(|i| Move {
                        node: nodes[i],
                        matrix: matrices.get(i).copied(),
                        value1: values1.get(i).copied(),
                        value2: values2.get(i).copied(),
                    })
                    .collect();
                Box::new(move |s| {
                    let outcome = ffi::DCM_m_and_e_outcome::from(s.move_and_evaluate(&moves, mode)).0;
                    Ok((Vec::new(), Some(Value::Int(outcome.into()))))
                })
            }
            "DCM_old_transform_and_evaluate"
            | "DCM_old_transform_and_evaluate_mode"
            | "DCM_old_transform_and_evaluate2"
            | "DCM_old_transform_and_eval2_mode"
            | "DCM_old_transform_and_evaluate3" => {
                let nodes = typed.nodes(0)?;
                let one = matches!(
                    name,
                    "DCM_old_transform_and_evaluate" | "DCM_old_transform_and_evaluate_mode"
                );
                let form = match name {
                    _ if one => OldTransformForm::One,
                    "DCM_old_transform_and_evaluate3" => OldTransformForm::EachWithTypes,
                    _ => OldTransformForm::Each,
                };
                let matrices = if one {
                    vec![typed.matrix(1)?; nodes.len()]
                } else {
                    typed.matrices(1)?.to_vec()
                };
                let values = typed.doubles(2)?;
                let (transformations, option, mode) = match name {
                    "DCM_old_transform_and_evaluate" | "DCM_old_transform_and_evaluate2" => (
                        Vec::new(),
                        typed.enumeration(3, "DCM_dragging_option")?,
                        SolvingMode::MinimumMoveSolve,
                    ),
                    "DCM_old_transform_and_evaluate3" => (
                        typed.enumerations(3, "DCM_dragging_transformation")?,
                        typed.enumeration(4, "DCM_dragging_option")?,
                        typed.mode(5)?,
                    ),
                    _ => (Vec::new(), typed.enumeration(3, "DCM_dragging_option")?, typed.mode(4)?),
                };
                // The scenario gives each array in full, thus no entry is null.
                let drags: Vec<Drag> = (0..nodes.len())
                    .map(|i| Drag {
                        node: nodes[i],
                        matrix: matrices[i],
                        value: values[i],
                        transformation: transformations.get(i).copied().unwrap_or(0),
                    })
                    .collect();
                Box::new(move |s| {
                    let (all, outcome) = s.old_transform_and_evaluate(&drags, form, true, option, mode);
                    let outcome = ffi::DCM_dragging_result::from(outcome).0;
                    Ok((
                        vec![Value::Int(outcome.into())],
                        Some(Value::Int(i32::from(all).into())),
                    ))
                })
            }
            "DCM_enquire_transform"
            | "DCM_enquire_transform2"
            | "DCM_enquire_transform_from_initial"
            | "DCM_enquire_transform_from_initial2" => {
                let g = typed.node(0)?;
                let four = name.ends_with('2');
                let initial = name.contains("initial");
                Box::new(move |s| {
                    // The C runner gives a buffer for each output, thus each pointer is not null.
                    let asked = [true, true, true, four];
                    let enquiry = if initial {
                        s.enquire_transform_from_initial(g, asked)
                    } else {
                        s.enquire_transform(g, asked)
                    };
                    let count = if four { 4 } else { 3 };
                    let mut out = vec![Value::doubles(enquiry.matrix.as_flattened())];
                    out.extend(enquiry.values[..count].iter().map(|value| Value::doubles(&[*value])));
                    Ok((out, Some(Value::Int(enquiry.flags.into()))))
                })
            }
            "DCM_query_offset_distance" => {
                let g = typed.node(0)?;
                Box::new(move |s| {
                    let (distance, side) = s.query_offset_distance(g);
                    Ok((vec![Value::Int(side.0.into())], Some(Value::F64(distance.into()))))
                })
            }
            "DCM_pattern_value" => {
                let g = typed.node(0)?;
                Box::new(move |s| Ok((Vec::new(), Some(Value::F64(s.enquire_pattern_value(g).into())))))
            }
            "DCM_pattern_2d_value" => {
                let g = typed.node(0)?;
                Box::new(move |s| {
                    let [v1, v2] = s.enquire_pattern_2d_value(g);
                    Ok((vec![Value::doubles(&[v1]), Value::doubles(&[v2])], None))
                })
            }
            "DCM_change_chirality" | "DCM_change_chirality_ex" => {
                let d = typed.optional_d_node(0)?;
                let g1 = typed.optional_node(1)?;
                let g2 = if name == "DCM_change_chirality" {
                    None
                } else {
                    typed.optional_node(2)?
                };
                Box::new(move |s| {
                    let status = ffi::DCM_chirality_status::from(s.change_chirality(d, g1, g2)).0;
                    Ok((Vec::new(), Some(Value::Int(status.into()))))
                })
            }
            "DCM_autoconstrain" => {
                let (linear, angular, mask) = (typed.double(0)?, typed.double(1)?, typed.int(2)?);
                let mut lists: [Vec<Id<GNode>>; 6] = Default::default();
                for (i, list) in lists.iter_mut().enumerate() {
                    *list = typed.nodes(3 + i)?.to_vec();
                }
                let request = AutoconRequest::from_lists(linear, angular, mask, lists);
                Box::new(move |s| {
                    let result = ffi::DCM_autocon_result::from(s.autoconstrain(&request)).0;
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_deduce_constraints0"
            | "DCM_deduce_constraints1"
            | "DCM_deduce_constraints2"
            | "DCM_deduce_constraints3"
            | "DCM_deduce_constraints4" => {
                let (linear, angular) = (typed.double(0)?, typed.double(1)?);
                let kind = typed.enumeration(2, "DCM_d_type")?;
                let count = typed.args.len().saturating_sub(3);
                let g: Vec<Id<GNode>> = (0..count).map(|i| typed.node(3 + i)).collect::<Result<_, _>>()?;
                Box::new(move |s| {
                    let result = match *g.as_slice() {
                        [] => s.deduce_constraints(linear, angular, kind),
                        [g1] => s.deduce_constraints_on_1(linear, angular, kind, g1),
                        [g1, g2] => s.deduce_constraints_on_2(linear, angular, kind, g1, g2),
                        [g1, g2, g3] => s.deduce_constraints_on_3(linear, angular, kind, [g1, g2, g3]),
                        [g1, g2, g3, g4] => s.deduce_constraints_on_4(linear, angular, kind, [g1, g2, g3, g4]),
                        _ => return Err(format!("{name} has more than four g nodes")),
                    };
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_check_type" => {
                let kind = typed.enumeration(0, "DCM_d_type")?;
                let g1 = typed.node(1)?;
                let rest = [
                    typed.optional_node(2)?,
                    typed.optional_node(3)?,
                    typed.optional_node(4)?,
                ];
                Box::new(move |s| {
                    let result = s.check_type(kind, [Some(g1), rest[0], rest[1], rest[2]]);
                    let result = ffi::DCM_check_result::from(result).0;
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_check_directed" => {
                let (g1, g2) = (typed.node(0)?, typed.node(1)?);
                let vector = match typed.doubles(2)? {
                    [] => None,
                    &[x, y] => Some([x, y]),
                    other => return Err(format!("the vector of DCM_check_directed has {} values", other.len())),
                };
                Box::new(move |s| {
                    let result = ffi::DCM_check_result::from(s.check_directed(g1, g2, vector)).0;
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_check_dimension" => {
                let ad = typed.app(0)?;
                let g1 = typed.node(1)?;
                let rest = [
                    typed.optional_node(2)?,
                    typed.optional_node(3)?,
                    typed.optional_node(4)?,
                ];
                Box::new(move |s| {
                    let result = s.check_application_dimension(ad, [Some(g1), rest[0], rest[1], rest[2]]);
                    let result = ffi::DCM_check_result::from(result).0;
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_underdefined_dof" => {
                let g = typed.optional_node(0)?;
                Box::new(move |s| {
                    // The C runner gives a buffer for each output, thus the second type and values have a pointer.
                    let (status, outputs) = s.underdefined_dof_outputs(g, true);
                    let int = |v: i32| Value::Int(v.into());
                    let pair = |v: d3u::geom::Vec2| Value::doubles(&[v.x, v.y]);
                    let none = int(crate::scenario::OUT_SENTINEL);
                    let out = match outputs {
                        DofWrite::Nothing => vec![
                            none.clone(),
                            none.clone(),
                            none.clone(),
                            none.clone(),
                            none.clone(),
                            unwritten(2),
                            none,
                            unwritten(2),
                        ],
                        DofWrite::Cleared => {
                            let zero = pair(d3u::geom::Vec2::ZERO);
                            vec![int(0), int(0), int(0), int(0), int(0), zero, int(0), unwritten(2)]
                        }
                        DofWrite::Info(info) => vec![
                            int(info.rotations),
                            int(info.translations),
                            int(info.internal[0].into()),
                            int(info.internal[1].into()),
                            int(info.types[0]),
                            pair(info.values[0]),
                            int(info.types[1]),
                            pair(info.values[1]),
                        ],
                    };
                    let status = ffi::DCM_dof_result_status::from(status).0;
                    Ok((out, Some(Value::Int(status.into()))))
                })
            }
            "DCM_help_point" => {
                let g = typed.node(0)?;
                let Dimension::D(d) = typed.dimension(1)? else {
                    return Err("DCM_help_point of an r node: slot 196 of DCM2_r_node has no port".to_owned());
                };
                Box::new(move |s| {
                    let point = s
                        .help_point(g, d)
                        .map_or_else(|| unwritten(2), |v| Value::doubles(&[v.x, v.y]));
                    Ok((vec![point], None))
                })
            }
            "DCM_equal_distance_help_point" | "DCM_equal_distance_help_parameter" => {
                let (g1, g2) = (typed.node(0)?, typed.node(1)?);
                let Dimension::D(d) = typed.dimension(2)? else {
                    return Err(format!("{name} of an r node: slot 228 of DCM2_r_node has no port"));
                };
                if name == "DCM_equal_distance_help_point" {
                    Box::new(move |s| {
                        let point = s
                            .equal_distance_help_point(g1, g2, d)
                            .map_or_else(|| unwritten(2), |(x, y)| Value::doubles(&[x, y]));
                        Ok((vec![point], None))
                    })
                } else {
                    Box::new(move |s| {
                        let (result, value) = s.equal_distance_help_parameter(g1, g2, d);
                        let value = value.map_or_else(|| unwritten(1), |v| Value::doubles(&[v]));
                        Ok((vec![value], Some(Value::Int(result.into()))))
                    })
                }
            }
            "DCM_add_autodimension_mask" => {
                let enumeration = |index: usize, name: &str| typed.enumeration(index, name);
                let (nodes1, nodes2) = (typed.nodes(4)?.to_vec(), typed.nodes(5)?.to_vec());
                let vector = match typed.doubles(6)? {
                    [] => None,
                    &[x, y] => Some([x, y]),
                    other => return Err(format!("the vector of {name} has {} values", other.len())),
                };
                let request = MaskRequest {
                    g_type1: enumeration(0, "DCM_autodim_g_type")?,
                    g_type2: enumeration(1, "DCM_autodim_g_type")?,
                    d_type: enumeration(2, "DCM_autodim_d_type")?,
                    option: enumeration(3, "DCM_autodim_mask_option")?,
                    n: i32::try_from(nodes1.len()).map_err(|_| "the list is too long for a C int".to_owned())?,
                    nodes1,
                    nodes2,
                    vector,
                    line: typed.optional_node(7)?,
                };
                Box::new(move |s| {
                    s.add_autodimension_mask(&request);
                    Ok((Vec::new(), None))
                })
            }
            "DCM_autodimension" => Box::new(|s| Ok((Vec::new(), Some(Value::Int(s.autodimension(false).into()))))),
            "DCM_autodimension2" => {
                let options = typed.enumerations(0, "DCM_autodim_version")?;
                let block = options.get(1).copied().unwrap_or(0) == 1;
                Box::new(move |s| Ok((Vec::new(), Some(Value::Int(s.autodimension(block).into())))))
            }
            "DCM_set_non_algebraic" => {
                let n = typed.int(0)?;
                Box::new(move |s| {
                    let _ = s.set_option2(dcm_core::options::keys::SOLVE_NON_ALGEBRAIC, i32::from(n != 0));
                    Ok((Vec::new(), None))
                })
            }
            "DCM_conic_evaluator" => {
                let (g, t, n) = (typed.optional_node(0)?, typed.double(1)?, typed.int(2)?);
                Box::new(move |s| {
                    // The manager (0x68e7b0) gives `BAD_DATA` for a null g node.
                    let (status, pairs) = g.map_or((ConicStatus::BadData, Vec::new()), |g| s.conic_evaluator(g, t, n));
                    let flat = pairs.as_flattened();
                    if flat.len() > CONIC_VALUES {
                        return Err(format!(
                            "DCM_conic_evaluator writes {} values, more than the buffer of the C runner",
                            flat.len()
                        ));
                    }
                    let mut buffer = vec![calls::DOUBLE_SENTINEL; CONIC_VALUES];
                    buffer[..flat.len()].copy_from_slice(flat);
                    Ok((vec![Value::doubles(&buffer)], Some(conic_status(status))))
                })
            }
            "DCM_transform_conic" => {
                let (g, matrix) = (typed.optional_node(0)?, typed.matrix(1)?);
                Box::new(move |s| {
                    // The manager (0x68e730) gives `BAD_DATA` for a null g node.
                    let status = g.map_or(ConicStatus::BadData, |g| s.transform_conic(g, Some(&matrix)));
                    Ok((Vec::new(), Some(conic_status(status))))
                })
            }
            "DCM_transform_spline" => {
                let (g, matrix) = (typed.optional_node(0)?, typed.matrix(1)?);
                Box::new(move |s| {
                    // The manager (0x68de40) gives `BAD_DATA` for a null g node.
                    let status = g.map_or(BsStatus::BadData, |g| s.transform_spline(g, Some(&matrix)));
                    Ok((Vec::new(), Some(bs_status(status))))
                })
            }
            "DCM_spline_discontinuities" => {
                let (g, n) = (typed.optional_node(0)?, typed.int(1)?);
                Box::new(move |s| {
                    // The manager (0x68df30) gives `BAD_DATA` for a null g node.
                    let (status, found) = g.map_or((BsStatus::BadData, None), |g| s.spline_discontinuities(g, n));
                    let out = match found {
                        Some(values) => {
                            if values.len() > calls::DISCONTINUITY_BUFFER {
                                return Err(format!(
                                    "DCM_spline_discontinuities gives {} values, more than the buffer of the C runner",
                                    values.len()
                                ));
                            }
                            let mut buffer = vec![calls::DOUBLE_SENTINEL; calls::DISCONTINUITY_BUFFER];
                            buffer[..values.len()].copy_from_slice(&values);
                            let count = i64::try_from(values.len()).unwrap_or(i64::MAX);
                            vec![Value::Int(count), Value::doubles(&buffer)]
                        }
                        None => vec![
                            Value::Int(crate::scenario::OUT_SENTINEL.into()),
                            unwritten(calls::DISCONTINUITY_BUFFER),
                        ],
                    };
                    Ok((out, Some(bs_status(status))))
                })
            }
            "DCM_update_extensions" => {
                let g = typed.optional_node(0)?;
                Box::new(move |s| {
                    // The manager (0x690480) gives 1 for a null g node.
                    let result = g.map_or(1, |g| s.update_extensions(g));
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_move_to_set" => {
                let (g, set) = (typed.optional_node(0)?, typed.optional_node(1)?);
                Box::new(move |s| {
                    // The manager (0x690260) gives 0 for a null g node.
                    let result = g.map_or(0, |g| s.move_to_set(g, set));
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_add_e_value" => {
                let value = typed.double(0)?;
                Box::new(move |s| {
                    let mut added = None;
                    journal::add_e_value(s, value, |s| {
                        let e = s.add_e_value(value);
                        added = Some(e);
                        super::journal_pointer(s, e_handle(e))
                    });
                    let e = added.ok_or("DCM_add_e_value gave no e node")?;
                    Ok((Vec::new(), Some(s.app.number(PortPointer::E(e)))))
                })
            }
            "DCM_add_e_pointer_value" => {
                let (ae, value) = (typed.app(0)?, typed.double(1)?);
                Box::new(move |s| {
                    let mut added = None;
                    journal::add_e_pointer_value(s, ae.addr(), value, |s| {
                        let e = s.add_e_pointer_value(ae, value);
                        added = Some(e);
                        super::journal_pointer(s, e_handle(e))
                    });
                    let e = added.ok_or("DCM_add_e_pointer_value gave no e node")?;
                    Ok((Vec::new(), Some(s.app.number(PortPointer::E(e)))))
                })
            }
            "DCM_add_v_to_e_value" => {
                let (value, e, v) = (typed.double(0)?, typed.equation(1)?, typed.variable(2)?);
                Box::new(move |s| {
                    let nodes = [
                        super::object_pointer(s, PortPointer::E(e)),
                        super::object_pointer(s, PortPointer::V(v)),
                    ];
                    let coefficient = journal::TermCoefficient::Value(value);
                    let result = journal::add_term(s, "DCM_add_v_to_e_value", coefficient, nodes, |s| {
                        s.add_v_to_e_value(value, e, v)
                    });
                    Ok((Vec::new(), Some(Value::Int(result.into()))))
                })
            }
            "DCM_add_dv" => {
                let (ad, g, v) = (typed.app(0)?, typed.node(1)?, typed.variable(2)?);
                Box::new(move |s| {
                    let d = s.add_dv(ad, g, v);
                    keep_journal_result(d.map_or(0, |d| node_pointer(s, Walked::D(d))));
                    let result = d.map_or(Value::Null, |d| s.app.number(PortPointer::D(d)));
                    Ok((Vec::new(), Some(result)))
                })
            }
            "DCM_query_copy_transform" => {
                let g = typed.node(0)?;
                Box::new(move |s| {
                    let (result, matrix) = s.query_copy_transform(g);
                    let out = matrix.map_or_else(|| unwritten(9), |m| Value::doubles(m.as_flattened()));
                    Ok((vec![out], Some(Value::Int(result.into()))))
                })
            }
            "DCM_changed_g" | "DCM_changed_d" | "DCM_changed_r" | "DCM_changed_e" => {
                let node = typed.walked(0)?;
                let longevity = typed.enumeration(1, "DCM_changed_longevity")?;
                Box::new(move |s| {
                    s.changed_node(node, longevity);
                    Ok((Vec::new(), None))
                })
            }
            "DCM_help_parameters" => {
                let d = match typed.dimension(0)? {
                    Dimension::D(d) => dcm_core::system::curves::HelpDimension::D(d),
                    Dimension::R(r) => dcm_core::system::curves::HelpDimension::R(r),
                };
                // The original writes the two values, also an unset stack value for an end with no help object, thus
                // the log gives 1 for each of them (`Param::OutWritten`).
                Box::new(move |s| {
                    let (result, _) = s.help_parameters(d);
                    Ok((vec![Value::doubles(&[1.0, 1.0])], Some(Value::Int(result.into()))))
                })
            }
            "DCM_spline_parameter_limits" => {
                let g = typed.node(0)?;
                Box::new(move |s| {
                    let (status, limits) = s.spline_parameter_limits(g);
                    let out = limits.map_or_else(
                        || vec![unwritten(1), unwritten(1)],
                        |(low, high)| vec![Value::doubles(&[low]), Value::doubles(&[high])],
                    );
                    Ok((out, Some(bs_status(status))))
                })
            }
            _ => return Err(format!("the port runner has no binding of {name}")),
        })
    }
}
