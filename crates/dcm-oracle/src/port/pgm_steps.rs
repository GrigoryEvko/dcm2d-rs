//! The steps `pgm_setup` and `pgm` on the port, with the entries of the C runner (`runner/pgm_steps.rs`), and the
//! profile manager of the port ([`PortManager`]), which gives the answers and the `pgm.N` entries of the mock of the
//! original ([`crate::pgm::mock`]).
//!
//! A step `pgm` of a slot with no port stops before its call, with the text of `dcm_core::pgm::slot_stop_text`: the
//! slot, its name, and its address.

use std::cell::RefCell;
use std::rc::Rc;

use dcm_core::model::arena::Id;
use dcm_core::pgm::edit::VArg;
use dcm_core::pgm::evaluate::InternalEvaluate;
use dcm_core::pgm::interface::DArg;
use dcm_core::pgm::loops::{EdgeInput, HighLevelD, LoopKind};
use dcm_core::pgm::{Interface, ProfileManager};
use dcm_core::system::nodes::GNode;
use dcm_frustum::app::AppPtr;

use super::{PortNode, PortPlay, PortPointer, PortState, StepOutcome, app_ptr};
use crate::calls::Arg;
use crate::log::{Entry, Value};
use crate::pgm::{self, Param, Ret, Slot};

/// The name of the step `pgm` in the error entries.
const OP: &str = "pgm";

/// The `DCM2_evaluate_type` of the evaluate script (refer to [`crate::pgm::mock::evaluate_type`]).
const EVALUATE: i64 = crate::pgm::mock::evaluate_type::EVALUATE;

/// The `DCM2_evaluate_type` of the re-evaluate script (refer to [`crate::pgm::mock::evaluate_type`]).
const RE_EVALUATE: i64 = crate::pgm::mock::evaluate_type::RE_EVALUATE;

/// The `DCM2_evaluate_type` of the drag script of the mock.
const DRAG: i64 = crate::pgm::mock::evaluate_type::DRAG;

/// The `DCM2_evaluate_type` of the move script of the mock.
const MOVE: i64 = crate::pgm::mock::evaluate_type::MOVE;

/// The address of the stand-in object of the journaller (`D3U_journaller`) for slot 5 (`enquire_journaller`). The
/// log gives the pointer of the original a number at its first output (`ptr#N`), and each later output of the same
/// object gives the same number. The address is odd, thus no object of the port has it.
const JOURNALLER: usize = 0x7A11_0001;

/// The profile manager of the port: the answers of the mock of the original, with the same entries.
#[derive(Debug)]
pub(super) struct PortManager {
    /// The state of the application of the run: the log and the pointer numbers
    state: Rc<RefCell<PortState>>,
    /// The answer of slot 5: the PGM is active
    active: bool,
}

impl PortManager {
    /// Add the callback entry `pgm.N` with its arguments and its result.
    fn record(&self, slot: usize, args: Vec<Value>, result: Option<Value>) {
        self.state.borrow_mut().entries.push(Entry::Callback {
            name: format!("pgm.{slot}"),
            args,
            out: Vec::new(),
            result,
        });
    }
}

impl PortManager {
    /// Add the call entry of the slot `index` of the interface with integer inputs, as the mock records it.
    fn itf_call(&self, index: usize, args: &[i64]) {
        self.state.borrow_mut().entries.push(Entry::Call {
            name: pgm::call_name(&pgm::SLOTS[index]),
            args: args.iter().map(|value| Value::Int(*value)).collect(),
        });
    }

    /// Add the return entry of the slot `index` with the outputs and the status of the call. A slot with no result
    /// ([`Ret::Void`]) records none.
    fn itf_return(&self, index: usize, out: Vec<Value>, status: u8) {
        let slot = &pgm::SLOTS[index];
        let result = (slot.ret != Ret::Void).then(|| Value::Int(status.into()));
        self.state.borrow_mut().entries.push(Entry::Return {
            name: pgm::call_name(slot),
            out,
            result,
        });
    }

    /// Add the call entry of the slot `index` of the interface with the log values `args`.
    fn itf_entry_call(&self, index: usize, args: Vec<Value>) {
        self.state.borrow_mut().entries.push(Entry::Call {
            name: pgm::call_name(&pgm::SLOTS[index]),
            args,
        });
    }

    /// Add the return entry of the slot `index` with no output and the integer result `value`.
    fn record_return_int(&self, index: usize, value: i32) {
        self.state.borrow_mut().entries.push(Entry::Return {
            name: pgm::call_name(&pgm::SLOTS[index]),
            out: Vec::new(),
            result: Some(Value::Int(value.into())),
        });
    }

    /// One slot of the script with integer inputs and no output: the call entry, the work, and the return entry.
    fn itf_simple(&self, index: usize, args: &[i64], work: impl FnOnce() -> u8) {
        self.itf_call(index, args);
        let status = work();
        self.itf_return(index, Vec::new(), status);
    }
}

impl PortManager {
    /// The log values of the count and the g nodes of a solve of the profile manager: the count, then null for no
    /// node, else the number of each node. O(n).
    fn node_values(&self, nodes: &[Id<GNode>]) -> Vec<Value> {
        let mut args = vec![Value::Int(i64::try_from(nodes.len()).unwrap_or(i64::MAX))];
        if nodes.is_empty() {
            args.push(Value::Null);
        } else {
            let mut state = self.state.borrow_mut();
            args.extend(nodes.iter().map(|g| state.number(PortPointer::G(*g))));
        }
        args
    }

    /// The evaluate script of the mock (`evaluate_script` of [`crate::pgm::mock`]) with the `DCM2_evaluate_type`
    /// `kind`. The result is the evaluation type of slot 70.
    fn evaluate_script(&self, itf: &mut dyn Interface, kind: i64, nodes: &[Id<GNode>], mode: i32) -> i32 {
        self.itf_call(41, &[kind]);
        let (status, start) = itf.inform_dcm_of_pgm_compute_start(kind as i32);
        self.itf_return(41, vec![Value::Int(start.into())], status);
        self.itf_simple(106, &[1], || {
            itf.set_pgm_main_solving_loop_flag(true);
            0
        });
        self.itf_simple(46, &[kind], || itf.update_geometry_cache(kind as i32));
        self.itf_simple(47, &[kind], || itf.update_loop_parametric_cache(kind as i32));
        self.itf_simple(48, &[kind], || itf.all_splines_update(kind as i32));
        self.itf_simple(49, &[], || itf.all_conics_update());
        self.itf_simple(50, &[kind], || itf.update_dimension_cache(kind as i32));
        self.itf_simple(52, &[kind], || itf.update_equation_cache(kind as i32));
        self.itf_simple(51, &[1, 0], || itf.cache_geometry_positions(true, false));
        self.itf_simple(61, &[kind, 0, 0], || {
            itf.set_starting_positions_with_mode(kind as i32, 0, false)
        });
        self.itf_simple(62, &[kind, 0], || itf.set_starting_positions(kind as i32, false));
        for index in [69, 67, 68, 89, 112, 114, 109] {
            self.itf_simple(index, &[], || itf.plain_slot(index));
        }
        // Slot 70 with the `DCM2_PGM_solving_mode` of the mock (`pgm_mode`: 0 stays 0, each other mode is 1), and the
        // arguments 1, 0, 0, 0, 0 after it.
        let pgm_mode = i32::from(mode != 0);
        let mut inputs = self.node_values(nodes);
        inputs.extend([pgm_mode, 1, 0, 0, 0, 0].map(|v| Value::Int(v.into())));
        self.state.borrow_mut().entries.push(Entry::Call {
            name: pgm::call_name(&pgm::SLOTS[70]),
            args: inputs,
        });
        let args = InternalEvaluate {
            help_points: true,
            ..InternalEvaluate::default()
        };
        let (status, evaluation) = itf.internal_evaluate(nodes, pgm_mode, args);
        self.itf_return(70, vec![Value::Int(evaluation.into())], status);
        self.itf_simple(110, &[], || itf.plain_slot(110));
        self.itf_call(73, &[0]);
        let (status, satisfied) = itf.are_external_constraints_satisfied(0);
        self.itf_return(73, vec![Value::Int(satisfied.into())], status);
        self.itf_simple(74, &[0], || itf.check_constraints_satisfied(0));
        for index in [75, 76, 77] {
            self.itf_simple(index, &[], || itf.plain_slot(index));
        }
        for index in [78, 79] {
            self.itf_simple(index, &[1, 0], || itf.cache_transforms_slot(index, true, false));
        }
        for index in [58, 59, 81, 82, 118] {
            self.itf_simple(index, &[], || itf.plain_slot(index));
        }
        self.itf_simple(120, &[0, 0], || itf.propagate_not_changed_for_everything(false, false));
        for index in [100, 85, 86, 87, 88, 63, 64, 65] {
            self.itf_simple(index, &[], || itf.plain_slot(index));
        }
        self.itf_simple(66, &[1], || itf.int_slot(66, 1));
        self.itf_simple(102, &[1], || itf.int_slot(102, 1));
        self.itf_simple(101, &[], || itf.apply_transforms());
        for index in [83, 84] {
            self.itf_simple(index, &[], || itf.plain_slot(index));
        }
        self.itf_simple(42, &[1], || itf.int_slot(42, 1));
        self.itf_simple(90, &[], || itf.plain_slot(90));
        let last = evaluation.max(0);
        self.itf_simple(104, &[last.into()], || itf.int_slot(104, last));
        self.itf_simple(106, &[0], || {
            itf.set_pgm_main_solving_loop_flag(false);
            0
        });
        self.itf_simple(43, &[kind], || itf.int_slot(43, kind as i32));
        self.itf_simple(96, &[1], || itf.int_slot(96, 1));
        evaluation
    }
}

impl ProfileManager for PortManager {
    /// Slot 7: the evaluate script with the type 1 ([`EVALUATE`]).
    fn evaluate(&self, itf: &mut dyn Interface, nodes: &[Id<GNode>], mode: i32) -> i32 {
        let mut args = self.node_values(nodes);
        args.push(Value::Int(mode.into()));
        self.record(7, args, None);
        self.evaluate_script(itf, EVALUATE, nodes, mode)
    }

    /// Slot 9: the evaluate script with the type 3 ([`RE_EVALUATE`]).
    fn re_evaluate(&self, itf: &mut dyn Interface, nodes: &[Id<GNode>], flag: i32, mode: i32) -> i32 {
        let mut args = self.node_values(nodes);
        args.extend([Value::Int(flag.into()), Value::Int(mode.into())]);
        self.record(9, args, None);
        self.evaluate_script(itf, RE_EVALUATE, nodes, mode)
    }

    /// Slot 112: the answer of the mock (`slot112` of [`crate::pgm::mock`]), the C++ `bool` `true`. The mock writes
    /// nothing into the output buffer, thus it keeps the −1 of the writer.
    fn xmit_pgm_list(&self, kind: u32, _counters: [i32; 4]) -> (bool, [i32; 4]) {
        self.record(112, vec![Value::Int(kind.into())], Some(Value::Int(1)));
        (true, [-1; 4])
    }

    /// Slot 20: the mock answers 0 (`query::<20>`).
    fn iteration_query(&self) -> i32 {
        self.record(20, Vec::new(), Some(Value::Int(0)));
        0
    }

    /// The slots 15, 16, 18, and 19: the mock answers 0 (`query::<N>`).
    fn query(&self, slot: usize) -> i32 {
        self.record(slot, Vec::new(), Some(Value::Int(0)));
        0
    }

    /// Slot 23: the mock (`slot23`) records the flag.
    fn positions_placed(&self, previous: bool) {
        self.record(23, vec![Value::Int(previous.into())], None);
    }

    /// Slot 24: a notification of the mock (`notify::<24>`).
    fn current_positions_placed(&self) {
        self.record(24, Vec::new(), None);
    }

    /// Slot 109: a notification of the mock (`notify::<109>`).
    fn journal_options_changed(&self) {
        self.record(109, Vec::new(), None);
    }

    /// Slot 103: the mock (`slot103`) records the null test of the name and the flag.
    fn journal_opened(&self, named: bool, flag: bool) {
        self.record(103, vec![Value::Int(named.into()), Value::Int(flag.into())], None);
    }

    /// Slot 105: a notification of the mock (`notify::<105>`).
    fn journal_started(&self) {
        self.record(105, Vec::new(), None);
    }

    /// Slot 106: a notification of the mock (`notify::<106>`).
    fn journal_closing(&self) {
        self.record(106, Vec::new(), None);
    }

    /// Slot 108: the mock answers `false` (`slot108`).
    fn writes_journal_by_name(&self) -> bool {
        self.record(108, Vec::new(), Some(Value::Int(0)));
        false
    }

    /// Slot 107: the mock answers `false` (`query_byte::<107>`).
    fn writes_journal_by_ptr(&self) -> bool {
        self.record(107, Vec::new(), Some(Value::Int(0)));
        false
    }

    fn is_active(&self) -> bool {
        self.record(5, Vec::new(), Some(Value::Int(self.active.into())));
        self.active
    }

    /// Slot 13: the drag script of the mock (`slot13` and `drag_script` of [`crate::pgm::mock`]): the entry with the
    /// count, the nodes, the matrices, the values, the option, and the mode, then the slots 41 (type 2), 54 (the call
    /// entry with the count, the nodes, the option, and the type), 71 (the `DCM2_PGM_solving_mode`, 1, 0, 0, and the
    /// evaluation type as its one output), 84, 43 (type 2), and 224. The result is the evaluation type of slot 71 and
    /// the dragging result that slot 71 writes into the output of the call.
    fn dynamic_evaluate(
        &self,
        itf: &mut dyn Interface,
        drags: &[dcm_core::system::drag::Drag],
        option: i32,
        mode: i32,
    ) -> (i32, i32) {
        use dcm_core::pgm::drag_cache::{DragForm, DragInput};
        let n = i64::try_from(drags.len()).unwrap_or(i64::MAX);
        let nodes: Vec<Value> = {
            let mut state = self.state.borrow_mut();
            drags.iter().map(|d| state.number(PortPointer::G(d.node))).collect()
        };
        let matrices: Vec<f64> = drags.iter().flat_map(|d| d.matrix.as_flattened().to_vec()).collect();
        let values: Vec<f64> = drags.iter().map(|d| d.value).collect();
        let mut args = vec![Value::Int(n)];
        args.extend(nodes.iter().cloned());
        args.extend([
            Value::doubles(&matrices),
            Value::doubles(&values),
            Value::Int(option.into()),
            Value::Int(mode.into()),
        ]);
        self.record(13, args, None);
        let kind = DRAG;
        self.itf_call(41, &[kind]);
        let (status, start) = itf.inform_dcm_of_pgm_compute_start(kind as i32);
        self.itf_return(41, vec![Value::Int(start.into())], status);
        let mut inputs = vec![Value::Int(n)];
        inputs.extend(nodes);
        inputs.extend([Value::Int(option.into()), Value::Int(kind)]);
        self.itf_entry_call(54, inputs);
        let input: Vec<DragInput> = drags
            .iter()
            .map(|d| DragInput {
                g: d.node,
                matrix: Some(d.matrix),
                value: Some(d.value),
                value_2: None,
                transformation: 0,
            })
            .collect();
        let status = itf.cache_drag_positions(DragForm::Each, &input, option, kind as i32);
        self.itf_return(54, Vec::new(), status);
        let pgm_mode = i32::from(mode != 0);
        self.itf_call(71, &[pgm_mode.into(), 1, 0, 0]);
        let (status, evaluation, result) = itf.internal_transform_and_evaluate(pgm_mode, true, false, 0);
        self.itf_return(71, vec![Value::Int(evaluation.into())], status);
        self.itf_simple(84, &[], || itf.plain_slot(84));
        self.itf_simple(43, &[kind], || itf.int_slot(43, kind as i32));
        self.itf_simple(224, &[], || itf.plain_slot(224));
        (evaluation, result)
    }

    /// Slot 14: the move script of the mock (`slot14` of [`crate::pgm::mock`]): the entry with the count, the nodes,
    /// the matrices, the two arrays of values (null when the call has none), and the mode. Then the slots 91 and 92
    /// (the call entries with the count and the nodes), 41 (type 4), 72 (the `DCM2_PGM_solving_mode`, 0, 1, 0, 0, and
    /// the evaluation type as its one output), 43 (type 4), and 224. The result is the evaluation type of slot 72.
    fn move_and_evaluate(&self, itf: &mut dyn Interface, moves: &[dcm_core::system::manager::Move], mode: i32) -> i32 {
        let n = i64::try_from(moves.len()).unwrap_or(i64::MAX);
        let nodes: Vec<Id<GNode>> = moves.iter().map(|m| m.node).collect();
        let numbers: Vec<Value> = {
            let mut state = self.state.borrow_mut();
            nodes.iter().map(|&g| state.number(PortPointer::G(g))).collect()
        };
        let matrices: Option<Vec<[[f64; 3]; 3]>> = moves.iter().map(|m| m.matrix).collect();
        let values1: Option<Vec<f64>> = moves.iter().map(|m| m.value1).collect();
        let values2: Option<Vec<f64>> = moves.iter().map(|m| m.value2).collect();
        let list = |values: &Option<Vec<f64>>| values.as_deref().map_or(Value::Null, Value::doubles);
        let flat: Option<Vec<f64>> = matrices
            .as_ref()
            .map(|list| list.iter().flat_map(|m| m.as_flattened().to_vec()).collect());
        let mut args = vec![Value::Int(n)];
        args.extend(numbers.iter().cloned());
        args.extend([list(&flat), list(&values1), list(&values2), Value::Int(mode.into())]);
        self.record(14, args, None);
        let mut inputs = vec![Value::Int(n)];
        inputs.extend(numbers);
        self.itf_entry_call(91, inputs.clone());
        let per_node: Vec<Option<[[f64; 3]; 3]>> = moves.iter().map(|m| m.matrix).collect();
        let status = itf.update_moved_internal_parametrics(&nodes, &per_node);
        self.itf_return(91, Vec::new(), status);
        self.itf_entry_call(92, inputs);
        let status = itf.apply_move_transforms(&nodes, matrices.as_deref(), values1.is_some(), values2.is_some());
        self.itf_return(92, Vec::new(), status);
        let kind = MOVE;
        self.itf_call(41, &[kind]);
        let (status, start) = itf.inform_dcm_of_pgm_compute_start(kind as i32);
        self.itf_return(41, vec![Value::Int(start.into())], status);
        let pgm_mode = i32::from(mode != 0);
        self.itf_call(72, &[pgm_mode.into(), 0, 1, 0, 0]);
        let args = dcm_core::pgm::move_evaluate::InternalMove {
            help_points: false,
            chiralities: true,
            a4: false,
            iteration: 0,
        };
        let (status, evaluation) = itf.internal_move_and_evaluate(pgm_mode, args);
        self.itf_return(72, vec![Value::Int(evaluation.into())], status);
        self.itf_simple(43, &[kind], || itf.int_slot(43, kind as i32));
        self.itf_simple(224, &[], || itf.plain_slot(224));
        evaluation
    }

    /// Slot 22: the undo script of the mock (`slot22` of [`crate::pgm::mock`]): `needs_undo` (slot 94) and
    /// `internal_undo` (slot 95) with the mode of the call.
    fn undo_evaluation(&self, itf: &mut dyn Interface, mode: i32) {
        self.record(22, vec![Value::Int(mode.into())], None);
        self.itf_call(94, &[mode.into()]);
        let (status, needs) = itf.needs_undo(mode);
        self.itf_return(94, vec![Value::Int(needs.into())], status);
        self.itf_simple(95, &[mode.into()], || itf.internal_undo(mode));
    }

    /// Slot 110 of the mock (`slot110` of [`crate::pgm::mock`]): the entry with the null test of the stream, then the
    /// transmit tags of the loop d nodes (the slots 205 and 207 with the tag 77) and of the g nodes (slot 206), in the
    /// sequence of the ids of the run.
    fn start_pgm_xmit(&self, itf: &mut dyn Interface) {
        self.record(110, vec![Value::Int(1)], None);
        let (loops, geometry) = self.state.borrow().pgm_nodes.clone();
        for h in loops {
            let node = self.state.borrow_mut().number(PortPointer::L(h));
            self.itf_entry_call(205, vec![node.clone()]);
            let tag = itf.transmit_tag();
            self.record_return_int(205, tag);
            self.itf_entry_call(207, vec![node, Value::Int(77)]);
            let status = itf.replace_transmit_tag(77);
            self.itf_return(207, Vec::new(), status);
        }
        for g in geometry {
            let node = self.state.borrow_mut().number(PortPointer::G(g));
            self.itf_entry_call(206, vec![node]);
            let tag = itf.geometry_data_transmit_tag();
            self.record_return_int(206, tag);
        }
    }

    /// Slot 1 of the mock (`slot1`): the entry with the size of the buffer. The mock writes no text.
    fn pgm_version_text(&self, size: i32) -> Option<String> {
        self.record(1, vec![Value::Int(size.into())], None);
        None
    }

    /// Slot 111: a notification of the mock (`notify::<111>`).
    fn end_pgm_xmit(&self) {
        self.record(111, Vec::new(), None);
    }

    /// Slot 2: a notification of the mock (`notify::<2>`).
    fn manager_deleted(&self) {
        self.record(2, Vec::new(), None);
    }

    fn d_status(&self, old: i32, new: i32, app: AppPtr) {
        let pointer = self.state.borrow_mut().pointer(app);
        self.record(50, vec![Value::Int(old.into()), Value::Int(new.into()), pointer], None);
    }

    /// Slot 52: the answer of the mock (`slot52` of [`crate::pgm::mock`]), the byte 0 with no change of the status.
    fn model_satisfied(&self, unblocked: bool, fast_quit: bool, linear: f64, size: f64) -> (bool, i32) {
        let args = vec![
            Value::Int(unblocked.into()),
            Value::Int(fast_quit.into()),
            Value::F64(linear.into()),
            Value::F64(size.into()),
        ];
        self.record(52, args, Some(Value::Int(0)));
        (false, 3)
    }

    /// Slot 51: the answer of the mock (`slot51` of [`crate::pgm::mock`]), `true` with the status
    /// [`crate::pgm::mock::HIGH_LEVEL_SATISFIED`]. The entry gives the status as its output.
    fn high_level_satisfied(&self, node: Id<HighLevelD>, linear: f64, size: f64) -> (bool, i32) {
        let status = crate::pgm::mock::HIGH_LEVEL_SATISFIED;
        let node = self.state.borrow_mut().number(PortPointer::L(node));
        let args = vec![node, Value::F64(linear.into()), Value::F64(size.into())];
        self.record_out(51, args, vec![Value::Int(status.into())], Some(Value::Int(1)));
        (true, status)
    }

    fn frustum_pointer(&self, app: AppPtr) -> AppPtr {
        let value = self.state.borrow_mut().pointer(app);
        self.record(98, vec![value.clone()], Some(value));
        app
    }

    /// Slot 96: the answer of the mock (`slot96` of [`crate::pgm::mock`]), [`crate::model::Model::pgm_loop_value`].
    /// An error gives the error entry of the mock and the value 0.
    fn trimmed_loop_value(&self, app: AppPtr, index: i32) -> f64 {
        let answer = {
            let state = self.state.borrow();
            crate::model::app_id(app.as_raw())
                .ok_or_else(|| format!("the pointer {:p} is not an application pointer", app.as_raw()))
                .and_then(|id| state.model.pgm_loop_value(id, index))
        };
        match answer {
            Ok(value) => {
                let pointer = self.state.borrow_mut().pointer(app);
                self.record(
                    96,
                    vec![pointer, Value::Int(index.into())],
                    Some(Value::F64(value.into())),
                );
                value
            }
            Err(text) => {
                self.state.borrow_mut().entries.push(Entry::Error {
                    context: "pgm.96".to_owned(),
                    text,
                });
                0.0
            }
        }
    }
}

impl PortManager {
    /// Add the callback entry `pgm.N` with its arguments, its outputs, and its result.
    fn record_out(&self, slot: usize, args: Vec<Value>, out: Vec<Value>, result: Option<Value>) {
        self.state.borrow_mut().entries.push(Entry::Callback {
            name: format!("pgm.{slot}"),
            args,
            out,
            result,
        });
    }

    /// Add the error entry of the slot `slot`, as the mock does for an answer that it cannot give.
    fn record_error(&self, slot: usize, text: String) {
        self.state.borrow_mut().entries.push(Entry::Error {
            context: format!("pgm.{slot}"),
            text,
        });
    }

    /// Return the model id of the frustum pointer `frustum` and the shape of the model with that id, or the error text
    /// of the mock (`app_of` and `Model::shape`).
    fn shape_of(&self, frustum: AppPtr) -> Result<(u32, crate::scenario::Shape), String> {
        let id = crate::model::app_id(frustum.as_raw())
            .ok_or_else(|| format!("the pointer {:p} is not an application pointer", frustum.as_raw()))?;
        let state = self.state.borrow();
        Ok((id, state.model.shape(id)?.clone()))
    }

    /// The body of the slots 54 thru 57 of the mock (`vector_slot`): one vector of the geometry `frustum`, selected
    /// by `select`. An error gives the error entry and the vector (0, 0) of the buffer of the library.
    fn vector_slot(
        &self,
        slot: usize,
        frustum: AppPtr,
        select: fn(&crate::scenario::Shape) -> Option<[f64; 2]>,
    ) -> [f64; 2] {
        let answer = self.shape_of(frustum).and_then(|(id, shape)| {
            select(&shape)
                .map(|vector| (id, vector))
                .ok_or_else(|| format!("app#{id} is a {shape:?}, and pgm.{slot} does not apply"))
        });
        match answer {
            Ok((id, vector)) => {
                self.record_out(slot, vec![Value::App(id)], vec![Value::doubles(&vector)], None);
                vector
            }
            Err(text) => {
                self.record_error(slot, text);
                [0.0, 0.0]
            }
        }
    }
}

impl dcm_core::pgm::PgmFrustum for PortManager {
    /// Slot 53 of the mock (`slot53`): the `DCM_g_type` of the shape of the model.
    fn pgm_g_identify(&self, frustum: AppPtr) -> i32 {
        use crate::scenario::Shape;
        let answer = self.shape_of(frustum).and_then(|(id, shape)| {
            let kind = match shape {
                Shape::Point(_) => 0,
                Shape::Line { .. } => 1,
                Shape::Circle { .. } => 2,
                Shape::Ellipse { .. } => 3,
                Shape::Parametric(_) => 4,
                Shape::Spline(_) => 5,
                other => return Err(format!("app#{id} is a {other:?}, which the PGM does not add")),
            };
            Ok((id, kind))
        });
        match answer {
            Ok((id, kind)) => {
                self.record(53, vec![Value::App(id)], Some(Value::Int(kind.into())));
                kind
            }
            Err(text) => {
                self.record_error(53, text);
                0
            }
        }
    }

    fn pgm_point_point(&self, frustum: AppPtr) -> [f64; 2] {
        self.vector_slot(54, frustum, |shape| match shape {
            crate::scenario::Shape::Point(p) => Some(*p),
            _ => None,
        })
    }

    fn pgm_line_point(&self, frustum: AppPtr) -> [f64; 2] {
        self.vector_slot(55, frustum, |shape| match shape {
            crate::scenario::Shape::Line { point, .. } => Some(*point),
            _ => None,
        })
    }

    fn pgm_line_direction(&self, frustum: AppPtr) -> [f64; 2] {
        self.vector_slot(56, frustum, |shape| match shape {
            crate::scenario::Shape::Line { direction, .. } => Some(*direction),
            _ => None,
        })
    }

    fn pgm_circle_centre(&self, frustum: AppPtr) -> [f64; 2] {
        self.vector_slot(57, frustum, |shape| match shape {
            crate::scenario::Shape::Circle { center, .. } => Some(*center),
            _ => None,
        })
    }

    /// Slot 58 of the mock (`slot58`): the radius of a circle of the model.
    fn pgm_circle_radius(&self, frustum: AppPtr) -> f64 {
        let answer = self.shape_of(frustum).and_then(|(id, shape)| match shape {
            crate::scenario::Shape::Circle { radius, .. } => Ok((id, radius)),
            other => Err(format!("app#{id} is a {other:?}, not a circle")),
        });
        match answer {
            Ok((id, radius)) => {
                self.record(58, vec![Value::App(id)], Some(Value::F64(radius.into())));
                radius
            }
            Err(text) => {
                self.record_error(58, text);
                0.0
            }
        }
    }

    /// Slot 31 of the mock (`slot31`): the entry records only the geometry.
    fn pgm_transform(&self, _matrix: &[[f64; 3]; 3], frustum: AppPtr) {
        let pointer = self.state.borrow_mut().pointer(frustum);
        self.record(31, vec![pointer], None);
    }

    /// Slot 63 of the mock (`slot63`): the answer 0 (no bias).
    fn pgm_g_transform_bias(&self, frustum: AppPtr) -> i32 {
        let pointer = self.state.borrow_mut().pointer(frustum);
        self.record(63, vec![pointer], Some(Value::Int(0)));
        0
    }

    /// Slot 67 of the mock (`slot67`): the type of the dimension of the model.
    fn pgm_dimension_type(&self, frustum: AppPtr) -> i32 {
        let answer = crate::model::app_id(frustum.as_raw())
            .ok_or_else(|| format!("the pointer {:p} is not an application pointer", frustum.as_raw()))
            .and_then(|id| {
                let state = self.state.borrow();
                Ok((id, state.model.dimension(id)?.d_type))
            });
        match answer {
            Ok((id, d_type)) => {
                self.record(67, vec![Value::App(id)], Some(Value::Int(d_type.into())));
                d_type
            }
            Err(text) => {
                self.record_error(67, text);
                0
            }
        }
    }

    /// Slot 69 of the mock (`slot69`): the value of the dimension of the model, and the status 0.
    fn pgm_dimension_value(&self, frustum: AppPtr) -> (i32, f64) {
        let answer = crate::model::app_id(frustum.as_raw())
            .ok_or_else(|| format!("the pointer {:p} is not an application pointer", frustum.as_raw()))
            .and_then(|id| {
                let state = self.state.borrow();
                Ok((id, state.model.dimension(id)?.value))
            });
        match answer {
            Ok((id, value)) => {
                self.record_out(
                    69,
                    vec![Value::App(id)],
                    vec![Value::F64(value.into())],
                    Some(Value::Int(0)),
                );
                (0, value)
            }
            Err(text) => {
                self.record_error(69, text);
                (1, 0.0)
            }
        }
    }

    /// Slot 70 of the mock (`slot70`): the entry, and no write.
    fn pgm_dimension_rigid(&self, frustum: AppPtr) -> Option<i32> {
        let pointer = self.state.borrow_mut().pointer(frustum);
        self.record(70, vec![pointer], None);
        None
    }

    /// Slot 83 of the mock (`alignment::<83, 3>`): `DCM_TAN_ALIGNMENT_FREE`.
    fn pgm_tangent_alignment(&self, frustum: AppPtr) -> i32 {
        let pointer = self.state.borrow_mut().pointer(frustum);
        self.record(83, vec![pointer], Some(Value::Int(3)));
        3
    }

    /// The slots 85 thru 87 of the mock (`alignment::<N, 0>`): `DCM_ALIGNMENT_NOT_SPECIFIED`.
    fn pgm_dimension_alignment(&self, slot: usize, frustum: AppPtr) -> i32 {
        let pointer = self.state.borrow_mut().pointer(frustum);
        self.record(slot, vec![pointer], Some(Value::Int(0)));
        0
    }

    /// The slots 88 and 89 of the mock (`half_space::<N>`): the entry, and no write.
    fn pgm_dimension_half_space(
        &self,
        slot: usize,
        frustum: AppPtr,
        g1: AppPtr,
        g2: AppPtr,
    ) -> (Option<i32>, Option<i32>) {
        let args = {
            let mut state = self.state.borrow_mut();
            vec![state.pointer(frustum), state.pointer(g1), state.pointer(g2)]
        };
        self.record(slot, args, None);
        (None, None)
    }

    /// Slot 25 of the mock (`slot25`): the entry, and the log forgets the number of the node, as the frustum function
    /// `erased_node` does.
    fn pgm_erased_node(&self, kind: i32, node: dcm_types::handles::AnyNode, frustum: AppPtr) {
        let (first, second) = {
            let mut state = self.state.borrow_mut();
            let first = state.erased(node);
            (first, state.pointer(frustum))
        };
        self.record(25, vec![Value::Int(kind.into()), first, second], None);
    }
}

/// Return the log value of a C++ `bool` or a status of a slot with the result [`Ret::Byte`].
fn byte(value: u8) -> Option<Value> {
    Some(Value::Int(value.into()))
}

/// Return the status of a slot that makes it from a `bool`: `2 * (ok ^ 1)`.
fn status(ok: bool) -> Option<Value> {
    byte(if ok { 0 } else { 2 })
}

impl PortPlay {
    /// Add an entry with no journal line: the slots of the interface and the call of `enquire_dcm_pgm_interface` take
    /// none.
    fn pgm_push(&self, entry: Entry) {
        self.system.app.push(entry);
    }

    /// The step `pgm_setup`: get the interface, register the profile manager of the port (slot 2), and without
    /// `partitioning` call `DCM2_disable_partitioning`.
    pub(super) fn pgm_setup(&mut self, active: bool, partitioning: bool) -> StepOutcome {
        if self.system.pgm.manager.is_some() {
            self.not_done(
                "pgm_setup",
                "the PGM interface has a profile manager already".to_owned(),
            );
            return Ok(());
        }
        const ENQUIRE: &str = "DCM2_idim_sys_manager::enquire_dcm_pgm_interface";
        self.pgm_push(Entry::Call {
            name: ENQUIRE.to_owned(),
            args: Vec::new(),
        });
        self.pgm_push(Entry::Return {
            name: ENQUIRE.to_owned(),
            out: Vec::new(),
            result: Some(Value::Int(1)),
        });
        let name = pgm::call_name(&pgm::SLOTS[2]);
        self.pgm_push(Entry::Call {
            name: name.clone(),
            args: vec![Value::Int(active.into()), Value::Int(partitioning.into())],
        });
        let manager = PortManager {
            state: Rc::clone(&self.system.app.state),
            active,
        };
        self.system.pgm.register(Rc::new(manager));
        self.pgm_push(Entry::Return {
            name,
            out: Vec::new(),
            result: status(true),
        });
        if !partitioning {
            return self.backdoor(pgm::DISABLE_PARTITIONING, &[]);
        }
        Ok(())
    }

    /// Give the profile manager the loop d nodes and the g nodes of the run in the sequence of their ids, as the C
    /// runner does before each step (`sync_pgm`). O(n log n) in the nodes, and nothing with no profile manager.
    pub(super) fn sync_pgm_nodes(&mut self) {
        if self.system.pgm.manager.is_none() {
            return;
        }
        let mut ids: Vec<u32> = self.nodes.keys().copied().collect();
        ids.sort_unstable();
        let (mut loops, mut geometry) = (Vec::new(), Vec::new());
        for id in ids {
            match self.nodes.get(&id) {
                Some(PortNode::L(Some(h))) => loops.push(*h),
                Some(PortNode::G(Some(g))) => geometry.push(*g),
                _ => {}
            }
        }
        self.system.app.state.borrow_mut().pgm_nodes = (loops, geometry);
    }

    /// Return the object of a node argument of the letter `letter`, or the cause of the record of the C runner.
    fn pgm_object(&self, id: u32, letter: char) -> Result<PortPointer, String> {
        let object = match self.nodes.get(&id).copied() {
            None => return Err(format!("the node {id} is not in the system")),
            Some(PortNode::G(Some(g))) => ('g', PortPointer::G(g)),
            Some(PortNode::V(v)) => ('g', PortPointer::V(v)),
            Some(PortNode::D(Some(d))) => ('d', PortPointer::D(d)),
            Some(PortNode::L(Some(h))) => ('d', PortPointer::L(h)),
            Some(PortNode::R(Some(r))) => ('r', PortPointer::R(r)),
            Some(PortNode::E(Some(e))) => ('e', PortPointer::E(e)),
            Some(PortNode::P(Some(p))) => ('p', PortPointer::P(p)),
            Some(PortNode::T(_)) => return Err(super::t_parameter_node_stop("a PGM slot")),
            Some(_) => return Err(format!("the library gave a null node for {id}")),
        };
        let (kind, object) = object;
        if letter == 'n' || kind == letter || (letter == 'd' && kind == 'r') {
            Ok(object)
        } else {
            Err(format!("the node {id} is a node of the kind {kind}, not {letter}"))
        }
    }

    /// Return the log values of the inputs of a call of `slot` with the arguments `args`, as
    /// [`crate::pgm::prepare`] gives them. O(n) in the arguments and the list entries.
    fn pgm_inputs(&mut self, slot: &Slot, args: &[Arg]) -> Result<Vec<Value>, String> {
        let mut values = Vec::new();
        let mut next = args.iter().peekable();
        for param in slot.params {
            if !param.takes_argument() {
                match param {
                    Param::Count => {
                        let count = next.peek().and_then(|arg| arg.list_length()).unwrap_or(0);
                        values.push(Value::Int(i64::try_from(count).map_err(|error| error.to_string())?));
                    }
                    Param::Path(extension) => values.push(Value::Text((*extension).to_owned())),
                    Param::Label => values.push(Value::Text(pgm::LABEL.to_owned())),
                    _ => {}
                }
                continue;
            }
            let arg = next
                .next()
                .ok_or_else(|| format!("the slot {} has too few arguments", slot.index))?;
            match (param, arg) {
                (Param::Node(_), Arg::Null) => values.push(Value::Null),
                (Param::Node(letter), Arg::Node(id)) => {
                    let object = self.pgm_object(*id, *letter)?;
                    values.push(self.system.app.number(object));
                }
                (Param::App, Arg::App(id)) => values.push(Value::App(*id)),
                (Param::Bool | Param::Int | Param::Enum(_), Arg::Int(number)) => {
                    values.push(Value::Int((*number).into()))
                }
                (Param::Enum(name), Arg::Enum(item)) => values.push(Value::Int(
                    item.resolve_int(name).map_err(|error| error.to_string())?.into(),
                )),
                (Param::Double, Arg::F64(number)) => values.push(Value::F64((*number).into())),
                (Param::Double, Arg::Int(number)) => values.push(Value::F64(f64::from(*number).into())),
                (Param::Vector | Param::Points | Param::Doubles, Arg::Doubles(list)) => {
                    values.push(Value::doubles(list))
                }
                (Param::Nodes, Arg::Nodes(ids)) => {
                    for id in ids {
                        if *id == 0 {
                            values.push(Value::Null);
                        } else {
                            let object = self.pgm_object(*id, 'g')?;
                            values.push(self.system.app.number(object));
                        }
                    }
                }
                (Param::Apps, Arg::Apps(ids)) => values.extend(ids.iter().map(|id| Value::App(*id))),
                (Param::Bools, Arg::Bools(flags)) => values.extend(flags.iter().map(|flag| Value::Int((*flag).into()))),
                (Param::Matrix, Arg::Matrix(matrix)) => values.push(Value::doubles(matrix.as_flattened())),
                (Param::Matrices, Arg::Matrices(list)) => {
                    values.push(Value::doubles(list.as_flattened().as_flattened()));
                }
                (Param::Enums(name), Arg::Enums(items)) => {
                    for item in items {
                        values.push(Value::Int(
                            item.resolve_int(name).map_err(|error| error.to_string())?.into(),
                        ));
                    }
                }
                _ => {
                    return Err(format!(
                        "the argument {arg:?} does not agree with the parameter {param:?}"
                    ));
                }
            }
        }
        Ok(values)
    }

    /// Return the g nodes of a list argument: `None` for the id 0.
    fn pgm_g_nodes(&self, arg: Option<&Arg>) -> Result<Vec<Option<Id<GNode>>>, String> {
        let Some(Arg::Nodes(ids)) = arg else {
            return Err(format!("the argument {arg:?} is not a list of nodes"));
        };
        ids.iter()
            .map(|id| match *id {
                0 => Ok(None),
                id => match self.pgm_object(id, 'g')? {
                    PortPointer::G(g) | PortPointer::V(g) => Ok(Some(g)),
                    _ => Err(format!("the node {id} is not a g node")),
                },
            })
            .collect()
    }

    /// Return the high-level PGM d node of an argument, or `None` for a d node of a partition.
    fn pgm_high_level(&self, arg: Option<&Arg>) -> Option<Id<HighLevelD>> {
        match arg {
            Some(Arg::Node(id)) => match self.nodes.get(id) {
                Some(PortNode::L(Some(h))) => Some(*h),
                _ => None,
            },
            _ => None,
        }
    }

    /// The step `pgm`: the slot `index` of the interface with the arguments `args`. A slot with no port stops before
    /// its call. O(n) in the arguments.
    pub(super) fn pgm_step(&mut self, index: usize, args: &[Arg]) -> StepOutcome {
        if self.system.pgm.manager.is_none() {
            self.not_done(OP, "the run has no step pgm_setup before this step".to_owned());
            return Ok(());
        }
        let Some(slot) = pgm::find(index).filter(|slot| slot.step) else {
            self.not_done(OP, format!("the step does not take the slot {index}"));
            return Ok(());
        };
        let kind = match index {
            13 => Some(LoopKind::Length),
            14 => Some(LoopKind::Area),
            _ => None,
        };
        match index {
            13..=15 => {
                let Some(Arg::App(id)) = args.first() else {
                    return Err(format!("the slot {index} has no application pointer"));
                };
                let kind = match (kind, args.get(1)) {
                    (Some(kind), _) => kind,
                    (None, Some(Arg::Node(point))) => match self.pgm_object(*point, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => LoopKind::Centroid(g),
                        _ => return Err(format!("the node {point} is not a g node")),
                    },
                    (None, _) => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null point"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let h = self.guarded(|s| s.add_pgm_loop_d(app_ptr(*id), kind))?;
                let out = self.system.app.number(PortPointer::L(h));
                self.pgm_return(slot, vec![out], status(true));
                self.nodes.insert(*id, PortNode::L(Some(h)));
                Ok(())
            }
            18 => self.update_loop_d_gnodes(slot, args),
            19 => {
                // `DCM2_profile_itf_impl::erase(d)` (0x80f220) calls slot 168 of the node with no null test.
                let d = self
                    .pgm_d_arg(index, args)?
                    .ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.pgm_erase_d(d))?;
                self.pgm_return(slot, Vec::new(), byte(0));
                // The C runner forgets the node of the first argument of an erase slot.
                if let Some(Arg::Node(id)) = args.first() {
                    self.nodes.remove(id);
                }
                Ok(())
            }
            20 => {
                // `DCM2_profile_itf_impl::update_application_pointer(d)` (0x80f2b0): slot 168 of the node with no null
                // test. A high-level node gets its frustum pointer from the profile manager, and the status is 0. Each
                // other d node gives the status 2.
                let d = self
                    .pgm_d_arg(index, args)?
                    .ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let code = match d {
                    DArg::Loop(h) => {
                        self.guarded(|s| s.update_app_pointer_from_pgm(h))?;
                        0
                    }
                    DArg::D(_) => 2,
                };
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            138 => {
                // `DCM2_profile_itf_impl::help_parameter(g, d)` (0x811e00): `help_parameter_for_regenerations`
                // (0x692b60, 0x6323d0). With no dependee solver of the regenerations (partition +2864, which the port
                // does not make), `find_parametric_regeneration_substitute` (0x81b600) gives the node itself, thus the
                // value is slot 197 of the d node (`enquire_help_parameter`) on `g`.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let d = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => d,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.enquire_help_parameter(d, g))?;
                self.pgm_return(slot, Vec::new(), Some(Value::F64(value.into())));
                Ok(())
            }
            80 => {
                // `DCM2_profile_itf_impl::set_output_statuses(&changed, &outcome)` (0x810b50): the two outputs, and the
                // status 0.
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let (changed, outcome) = self.guarded(|s| s.pgm_set_output_statuses())?;
                let outcome = dcm_types::ffi::DCM_m_and_e_outcome::from(outcome).0;
                let out = vec![Value::Int(changed.into()), Value::Int(outcome.into())];
                self.pgm_return(slot, out, byte(0));
                Ok(())
            }
            125 => {
                // `DCM2_profile_itf_impl::set_fixed(g, fixed)` (0x80e830) reads +140 of the node with no null test.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let fixed = matches!(args.get(1), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.pgm_set_fixed(g, fixed))?;
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            12 => {
                // `DCM2_profile_itf_impl::set_rigidity(d, rigid)` (0x813a60) calls slot 168 of the node with no null
                // test.
                let d = self
                    .pgm_d_arg(index, args)?
                    .ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                let rigid = matches!(args.get(1), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.system.pgm_set_rigidity(d, rigid);
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            115 | 122 => {
                // `DCM2_profile_itf_impl::set_constraint(d)` (0x8116a0) gives the status 2 for a null node.
                // `set_status(d, status)` (0x80e770) calls slot 44 of the node with no null test.
                let v = self.pgm_v_arg(index, args.first())?;
                let inputs = self.pgm_inputs(slot, args)?;
                let status_input = match inputs.get(1) {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    _ => 0,
                };
                self.pgm_call(slot, inputs);
                let code = match (index, v) {
                    (115, None) => 2,
                    (115, Some(v)) => {
                        let ok = self.guarded(|s| s.pgm_set_constraint(v))?;
                        if ok { 0 } else { 2 }
                    }
                    (_, Some(v)) => {
                        self.system.pgm_set_public_status(v, status_input);
                        0
                    }
                    (_, None) => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            6 => {
                // `DCM2_profile_itf_impl::journal_by_name(name, options, n)` (0x80eeb0): `dimension_system::
                // journal_by_name` with the file of the run. The status is 0 if it gives `true` (or for a null name),
                // else 2 for the option `DCM_JOU_OPT_ON` (`(2 * options) & 2`).
                let inputs = self.pgm_inputs(slot, args)?;
                let int = |i: usize| match inputs.get(i) {
                    Some(Value::Int(value)) => i32::try_from(*value).map_err(|error| error.to_string()),
                    other => Err(format!("the slot 6 has no integer input {i}: {other:?}")),
                };
                let (options, n) = (int(1)?, int(2)?);
                let path = self.journals.next_with("jou").map_err(|error| error.to_string())?;
                let name = std::ffi::CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| format!("the journal path {} has a zero byte", path.display()))?;
                self.pgm_call(slot, inputs);
                let options = u32::from_ne_bytes(options.to_ne_bytes());
                let on = self.guarded(|s| dcm_core::journal::journal_by_name(s, Some(&name), options, n))?;
                let code = if on { 0 } else { u8::from(options & 1 != 0) * 2 };
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            26 => {
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_restore_all_application_bonds())?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            95 | 97 => {
                let inputs = self.pgm_inputs(slot, args)?;
                let mode = match inputs.first() {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot {index} has no mode: {other:?}")),
                };
                let mode = dcm_types::enums::UndoMode::try_from(dcm_types::ffi::DCM_undo_mode(mode))
                    .map_err(|_| format!("the slot {index} has the mode {mode}, which is not a DCM_undo_mode"))?;
                self.pgm_call(slot, inputs);
                if index == 95 {
                    self.guarded(|s| s.pgm_internal_undo(mode))?;
                } else {
                    self.guarded(|s| s.pgm_undo_positions(mode))?;
                }
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            198 => {
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.pgm_reset())?;
                self.pgm_return(slot, Vec::new(), None);
                Ok(())
            }
            91 => {
                // `DCM2_profile_itf_impl::update_moved_internal_parametrics(n, gs, mats)` (0x810f50): the manager
                // function reads the geometry of each node with no null test. An empty list of matrices is a null
                // array.
                let Some(nodes) = self.pgm_g_nodes(args.first())?.into_iter().collect::<Option<Vec<_>>>() else {
                    return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the list");
                };
                let matrices: Vec<Option<[[f64; 3]; 3]>> = match args.get(1) {
                    Some(Arg::Matrices(list)) if !list.is_empty() => {
                        if list.len() < nodes.len() {
                            return Err(format!(
                                "the slot 91 has {} matrices for {} nodes",
                                list.len(),
                                nodes.len()
                            ));
                        }
                        list.iter().map(|m| Some(*m)).collect()
                    }
                    _ => vec![None; nodes.len()],
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.update_moved_internal_parametrics(&nodes, &matrices))?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            92 => {
                // `DCM2_profile_itf_impl::apply_move_transforms(n, gs, mats, values1, values2)` (0x810fc0): the manager
                // function reads each node with no null test. An empty list is a null array.
                let Some(nodes) = self.pgm_g_nodes(args.first())?.into_iter().collect::<Option<Vec<_>>>() else {
                    return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the list");
                };
                let matrices = match args.get(1) {
                    Some(Arg::Matrices(list)) if !list.is_empty() => {
                        if list.len() < nodes.len() {
                            return Err(format!(
                                "the slot 92 has {} matrices for {} nodes",
                                list.len(),
                                nodes.len()
                            ));
                        }
                        Some(list.clone())
                    }
                    _ => None,
                };
                let present = |i: usize| matches!(args.get(i), Some(Arg::Doubles(list)) if !list.is_empty());
                let (values1, values2) = (present(2), present(3));
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok =
                    self.guarded(|s| s.pgm_apply_move_transforms(&nodes, matrices.as_deref(), values1, values2))?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            93 => {
                // `DCM2_profile_itf_impl::check_move_transforms(n, gs, mats, values1, values2, flag, &outcome)`
                // (0x811040): the outcome of the output, and the status 0. A null node of the list does not count.
                let nodes = self.pgm_g_nodes(args.first())?;
                let matrices = match args.get(1) {
                    Some(Arg::Matrices(list)) if !list.is_empty() => {
                        if list.len() < nodes.len() {
                            return Err(format!(
                                "the slot 93 has {} matrices for {} nodes",
                                list.len(),
                                nodes.len()
                            ));
                        }
                        Some(list.clone())
                    }
                    _ => None,
                };
                let present = |i: usize| matches!(args.get(i), Some(Arg::Doubles(list)) if !list.is_empty());
                let (values1, values2) = (present(2), present(3));
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let outcome =
                    self.guarded(|s| s.pgm_check_move_transforms(&nodes, matrices.as_deref(), values1, values2))?;
                let outcome = dcm_types::ffi::DCM_m_and_e_outcome::from(outcome).0;
                self.pgm_return(slot, vec![Value::Int(outcome.into())], byte(0));
                Ok(())
            }
            123 => {
                // `DCM2_profile_itf_impl::set_fixed(p, fixed)` (0x811920) reads +248 of the p node with no null test. If
                // the fixed state is not 0 and `fixed` is set, or if it is 0 and `fixed` is clear,
                // `DCM2_idim_sys_manager::fix(p)` (0x692f80). The status is 0.
                let p = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'p')? {
                        PortPointer::P(p) => p,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a p node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let fixed = matches!(args.get(1), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| {
                    if s.pgm_p_is_fixed(p) != fixed {
                        s.fix_p(p);
                    }
                })?;
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            163 => {
                // `DCM2_profile_itf_impl::get_p_node(d, g, application, make)` (0x8125b0): null for a null node.
                let d = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => Some(d),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => None,
                };
                let g = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
                let (application, make) = (flag(2), flag(3));
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let p = match (d, g) {
                    (Some(d), Some(g)) => self.guarded(|s| s.pgm_get_p_node(d, g, application, make))?,
                    _ => None,
                };
                let value = p.map_or(Value::Null, |p| self.system.app.number(PortPointer::P(p)));
                self.pgm_return(slot, Vec::new(), Some(value));
                Ok(())
            }
            161 => {
                // `DCM2_profile_itf_impl::is_onto(d, g, identicals)` (0x814180): `false` for a null node.
                let d = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => Some(d),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => None,
                };
                let g = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let identicals = matches!(args.get(2), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let onto = match (d, g) {
                    (Some(d), Some(g)) => self.guarded(|s| s.pgm_is_onto(d, g, identicals))?,
                    _ => false,
                };
                self.pgm_return(slot, Vec::new(), byte(onto.into()));
                Ok(())
            }
            167 => {
                // `DCM2_profile_itf_impl::has_interpolation_help_point(g, d, point)` (0x8126b0) reads +208 of the g
                // node and calls slot 40 of the d node with no null test.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let d = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => d,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let point = self.guarded(|s| s.pgm_interpolation_help_point(g, d))?;
                let sentinel = crate::calls::DOUBLE_SENTINEL;
                let written = point.flatten().unwrap_or([sentinel, sentinel]);
                self.pgm_return(slot, vec![Value::doubles(&written)], byte(point.is_some().into()));
                Ok(())
            }
            164 => {
                // `DCM2_profile_itf_impl::get_t_node(d, g, free, make)` (0x813fc0): null for a null node.
                let d = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => Some(d),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => None,
                };
                let g = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let make = matches!(args.get(3), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let t = match (d, g) {
                    (Some(d), Some(g)) => self.guarded(|s| s.pgm_get_t_node(d, g, make))?,
                    _ => None,
                };
                let value = t.map_or(Value::Null, |t| self.system.app.number(PortPointer::G(t)));
                self.pgm_return(slot, Vec::new(), Some(value));
                Ok(())
            }
            166 => {
                // `DCM2_profile_itf_impl::has_interpolation_help_parameters(g, d, values)` (0x814e50) reads +208 of
                // the g node and calls slot 40 of the d node with no null test.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let d = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => d,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let values = self.guarded(|s| s.pgm_interpolation_help_parameters(g, d))?;
                let sentinel = crate::calls::DOUBLE_SENTINEL;
                let out = Value::doubles(&values.unwrap_or([sentinel, sentinel]));
                self.pgm_return(slot, vec![out], byte(values.is_some().into()));
                Ok(())
            }
            165 => {
                // `DCM2_profile_itf_impl::has_interpolation_help_parameter(g, d, &value)` (0x813bf0) reads +208 of the
                // g node and calls slot 40 of the d node with no null test.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let d = match args.get(1) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::D(d) => d,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.pgm_interpolation_help_parameter(g, d))?;
                let out = match value {
                    Some(value) => Value::doubles(&[value]),
                    None => Value::doubles(&[crate::calls::DOUBLE_SENTINEL]),
                };
                self.pgm_return(slot, vec![out], byte(value.is_some().into()));
                Ok(())
            }
            153 => {
                // `DCM2_profile_itf_impl::is_fixed(p)` (0x80e4e0): a p node whose fixed state (+248) is 0.
                let p = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'p')? {
                        PortPointer::P(p) => Some(p),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a p node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let fixed = p.is_some_and(|p| self.system.pgm_p_is_fixed(p));
                self.pgm_return(slot, Vec::new(), byte(fixed.into()));
                Ok(())
            }
            70 => self.pgm_internal_evaluate_step(slot, index, args),
            103 => {
                // `DCM2_profile_itf_impl::last_evaluation_type` (0x811430): the dword +1124 of the manager
                // (`DCM2_idim_sys_manager::last_evaluation_type`, 0x696fc0).
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.system.last_result as i32;
                self.pgm_return(slot, Vec::new(), Some(Value::Int(value.into())));
                Ok(())
            }
            121 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.pgm_update_g_cache(g))?;
                self.pgm_return(slot, Vec::new(), None);
                Ok(())
            }
            51 => {
                let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let status = self.guarded(|s| Interface::cache_geometry_positions(s, flag(0), flag(1)))?;
                self.pgm_return(slot, Vec::new(), byte(status));
                Ok(())
            }
            41..=43
            | 46..=50
            | 52
            | 58
            | 59
            | 63..=69
            | 73..=79
            | 81..=90
            | 96
            | 100..=102
            | 104
            | 106
            | 109
            | 110
            | 112
            | 114
            | 118
            | 120 => self.pgm_script_step(slot, index, args),
            214..=221 => {
                // The solve statuses, the entry function, and the signatures: no node argument. Slot 218 gets the
                // label of the mock (`Param::Label`).
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let result = self.guarded(|s| match index {
                    214 => {
                        s.pgm_unlock_dcm_solve_statuses();
                        None
                    }
                    215 => {
                        s.pgm_unlock_idim_sys_solve_statuses();
                        None
                    }
                    216 => {
                        s.pgm_lock_idim_sys_solve_statuses();
                        None
                    }
                    217 => {
                        s.pgm_lock_dcm_solve_statuses();
                        None
                    }
                    218 => {
                        s.pgm_set_entry_function(pgm::LABEL.as_bytes());
                        None
                    }
                    219 => Some(Value::Text(s.pgm_entry_function().to_owned())),
                    220 => byte(s.pgm_printf_signatures().into()),
                    _ => {
                        s.pgm_output_signatures_and_checksums();
                        None
                    }
                })?;
                self.pgm_return(slot, Vec::new(), result);
                Ok(())
            }
            24 | 25 | 116 | 117 | 134..=137 | 139 => self.pgm_d_query(slot, index, args),
            140..=150 => self.pgm_g_query(slot, index, args),
            17 => {
                let Some(Arg::App(id)) = args.first() else {
                    return Err("the slot 17 has no application pointer".to_owned());
                };
                let app = app_ptr(*id);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.pgm_loop_value_of_pointer(app))?;
                let Some(value) = value else {
                    return Err(
                        dcm_core::pgm::slot_stop_text(index) + " for a null pointer (the output stays unwritten)"
                    );
                };
                self.pgm_return(slot, vec![Value::doubles(&[value])], byte(0));
                Ok(())
            }
            57 => {
                // `DCM2_idim_sys_manager::add_drag_links` (0x818220) gives 0 with no drag positions cache (manager
                // +2456), thus the status 2.
                let nodes = self.pgm_g_nodes(args.first())?;
                let links = self.pgm_g_nodes(args.get(1))?;
                let Some(nodes) = nodes.into_iter().collect::<Option<Vec<_>>>() else {
                    return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the first list");
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_add_drag_links(&nodes, &links))?;
                self.pgm_return(slot, Vec::new(), byte(if ok { 0 } else { 2 }));
                Ok(())
            }
            53..=56 => self.pgm_cache_drag_positions_step(slot, index, args),
            71 => {
                // `DCM2_profile_itf_impl::internal_transform_and_evaluate(mode, &evaluation, &result, a5, a6,
                // iteration)` (0x8107e0): the status 0, the evaluation type, and the dragging result.
                let int = |i: usize| match args.get(i) {
                    Some(Arg::Int(value)) => *value,
                    _ => 0,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let (evaluation, result) =
                    self.guarded(|s| s.pgm_internal_transform_and_evaluate(int(0), int(1) != 0, int(2) != 0, int(3)))?;
                let outputs = vec![Value::Int(evaluation.into()), Value::Int((result as i32).into())];
                self.pgm_return(slot, outputs, byte(0));
                Ok(())
            }
            94 => {
                let inputs = self.pgm_inputs(slot, args)?;
                let mode = match inputs.first() {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot 94 has no mode: {other:?}")),
                };
                let mode = dcm_types::enums::UndoMode::try_from(dcm_types::ffi::DCM_undo_mode(mode))
                    .map_err(|_| format!("the slot 94 has the mode {mode}, which is not a DCM_undo_mode"))?;
                self.pgm_call(slot, inputs);
                let needs = self.system.pgm_needs_undo(mode);
                self.pgm_return(slot, vec![Value::Int(needs.into())], byte(0));
                Ok(())
            }
            107 | 108 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node (a null pointer)"),
                };
                let flag = matches!(args.get(1), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                if index == 107 {
                    let solved = self.system.pgm_solved_cache(g);
                    self.pgm_return(slot, Vec::new(), byte(solved.into()));
                } else {
                    self.system.pgm_set_solved_cache(g, flag);
                    self.pgm_return(slot, Vec::new(), None);
                }
                Ok(())
            }
            156 => self.pgm_list_g_nodes(slot, args),
            3 => {
                // `DCM2_profile_itf_impl::enquire_context_pointer(&p)` (0x80e570): the pointer of the manager globals
                // +80, the application pointer of the dimension system (`app#0`), and the result 0.
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let out = self.system.app.app_value(self.system.ds_app);
                self.pgm_return(slot, vec![out], byte(0));
                Ok(())
            }
            5 => {
                // `DCM2_profile_itf_impl::enquire_journaller(&j)` (0x80e620): the journaller of the manager globals
                // (+0) and the result 0, or the result 1 with no write for a null journaller. The constructor of the
                // manager always makes the journaller (each recorded pgm case gives a pointer), thus the port gives
                // its stand-in object [`JOURNALLER`].
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let out = self.system.app.number(PortPointer::Other(JOURNALLER));
                self.pgm_return(slot, vec![out], byte(0));
                Ok(())
            }
            197 => {
                // `DCM2_profile_itf_impl::recompute_equal_size_values()` (0x813490): the byte of the manager function.
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_recompute_equal_size_values())?;
                self.pgm_return(slot, Vec::new(), byte(ok.into()));
                Ok(())
            }
            151 | 152 => {
                // `DCM2_profile_itf_impl::create_t_nodes()` (0x80eb80): the manager globals byte +16.
                // `DCM2_profile_itf_impl::use_t_nodes()` (0x811fc0) and `DCM2_idim_sys_manager::use_t_nodes()`
                // (0x698ba0): 1 if the two t node counts of the global data of the main partition (+148 and +152)
                // have a sum of more than 0, else the byte +16.
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let answer = if index == 151 {
                    self.system.create_t_nodes()
                } else {
                    self.system.use_t_nodes(self.system.main)
                };
                self.pgm_return(slot, Vec::new(), byte(answer.into()));
                Ok(())
            }
            4 => {
                // `DCM2_profile_itf_impl::enquire_resolutions(&L, &A)` (0x80e5c0): the bytes +88 and +96 of the
                // manager globals, and the result 0 (`xor eax, eax`).
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let r = self.system.globals.resolutions;
                self.pgm_return(
                    slot,
                    vec![Value::doubles(&[r.linear]), Value::doubles(&[r.angular])],
                    byte(0),
                );
                Ok(())
            }
            196 => {
                // `DCM2_profile_itf_impl::copy_transform(&T, g)` (0x8132f0): 0 and no write of T for a null node or for
                // a node whose slot 304 (`rigid_copy_base`, [`dcm_core::System::pgm_is_copy`]) is 0.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                if let Some(g) = g {
                    let copy = self.guarded(|s| s.pgm_is_copy(g))?;
                    debug_assert!(!copy, "pgm_is_copy stops for a copy node");
                }
                self.pgm_return(slot, vec![Value::doubles(&[0.0; pgm::TRANS_VALUES])], byte(0));
                Ok(())
            }
            195 => {
                // `DCM2_idim_sys_manager::transform` (0x692a40) calls slot 224 of the node with no null test.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let values = self.guarded(|s| s.pgm_transform(g))?;
                self.pgm_return(slot, vec![Value::doubles(&values)], None);
                Ok(())
            }
            181 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let (hi, lo, result) = self.guarded(|s| s.pgm_parametric_limits(g))?;
                self.pgm_return(slot, vec![Value::doubles(&[hi]), Value::doubles(&[lo])], byte(result));
                Ok(())
            }
            185 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let period = self.guarded(|s| s.pgm_parametric_period(g))?;
                self.pgm_return(slot, Vec::new(), Some(Value::F64(period.into())));
                Ok(())
            }
            186 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let direction = self.guarded(|s| s.pgm_parametric_direction(g))?;
                self.pgm_return(slot, vec![Value::doubles(&direction)], None);
                Ok(())
            }
            182..=184 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                match index {
                    // `parametric_accuracy(g, &accuracy)` (0x80e9e0): the result 0 leaves the output unwritten.
                    182 => {
                        let accuracy = self.guarded(|s| s.pgm_parametric_accuracy(g))?;
                        let (value, result) = accuracy.map_or((crate::calls::DOUBLE_SENTINEL, 0), |a| (a, 1));
                        self.pgm_return(slot, vec![Value::doubles(&[value])], byte(result));
                    }
                    183 => {
                        let periodic = self.guarded(|s| s.pgm_parametric_is_periodic(g))?;
                        self.pgm_return(slot, Vec::new(), byte(periodic));
                    }
                    _ => {
                        let regenerated = self.guarded(|s| s.pgm_parametric_is_regenerated(g))?;
                        self.pgm_return(slot, Vec::new(), byte(regenerated));
                    }
                }
                Ok(())
            }
            172..=180 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.pgm_geometry_read(index, g))?;
                if matches!(index, 176 | 179 | 180) {
                    self.pgm_return(slot, Vec::new(), Some(Value::F64(value[0].into())));
                } else {
                    self.pgm_return(slot, vec![Value::doubles(&value)], None);
                }
                Ok(())
            }
            158 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                let n = match inputs.get(1) {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot 158 has no count: {other:?}")),
                };
                self.pgm_call(slot, inputs);
                let r_nodes = self.system.pgm_get_r_of_g(g, n);
                let mut out = vec![Value::Null; pgm::LIST_BUFFER];
                for (i, &r) in r_nodes.iter().enumerate() {
                    if i < pgm::LIST_BUFFER {
                        out[i] = self.system.app.number(PortPointer::R(r));
                    }
                }
                let count = i64::try_from(r_nodes.len()).map_err(|error| error.to_string())?;
                self.pgm_return(slot, out, Some(Value::Int(count)));
                Ok(())
            }
            159 => {
                let d = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::L(h) => DArg::Loop(h),
                        PortPointer::D(d) => DArg::D(d),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for an r node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                let n = match inputs.get(1) {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot 159 has no count: {other:?}")),
                };
                self.pgm_call(slot, inputs);
                let walk = self.guarded(|s| match d {
                    DArg::Loop(h) => s.get_g_of_loop_d(h, n),
                    DArg::D(d) => s.get_g_of_d(d, n),
                })?;
                let mut nodes = vec![Value::Null; pgm::LIST_BUFFER];
                let mut apps = vec![Value::Null; pgm::LIST_BUFFER];
                for &(i, node, _) in &walk.written {
                    let object = match node {
                        dcm_core::system::queries::Walked::G(g) => PortPointer::G(g),
                        dcm_core::system::queries::Walked::V(g) => PortPointer::V(g),
                        other => return Err(format!("get_g_of_d gave the node {other:?}")),
                    };
                    if i < pgm::LIST_BUFFER {
                        nodes[i] = self.system.app.number(object);
                    }
                }
                for &(i, _, app) in &walk.written {
                    if i < pgm::LIST_BUFFER {
                        apps[i] = self.system.app.app_value(app);
                    }
                }
                nodes.extend(apps);
                self.pgm_return(slot, nodes, Some(Value::Int(walk.count.into())));
                Ok(())
            }
            119 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
                let (a1, a2) = (flag(1), flag(2));
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_propagate_not_changed(g, a1, a2))?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            157 => {
                // `DCM2_idim_sys_manager::get_d_of_g(g, n, list, apps)`, the walk of `DCM_get_d_of_g`.
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                let n = match inputs.get(1) {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot 157 has no count: {other:?}")),
                };
                self.pgm_call(slot, inputs);
                let walk = self.guarded(|s| s.get_d_of_g(g, n))?;
                let mut nodes = vec![Value::Null; pgm::LIST_BUFFER];
                let mut apps = vec![Value::Null; pgm::LIST_BUFFER];
                for &(i, node, app) in &walk.written {
                    if i < pgm::LIST_BUFFER {
                        nodes[i] = self.system.app.number(super::walked_pointer(node));
                        apps[i] = self.system.app.app_value(app);
                    }
                }
                nodes.extend(apps);
                self.pgm_return(slot, nodes, Some(Value::Int(walk.count.into())));
                Ok(())
            }
            113 => {
                // `set_d_root_number` calls slot 28 of the node with no null test.
                let d = match self.pgm_d_arg(index, args)? {
                    Some(DArg::D(d)) => d,
                    Some(DArg::Loop(_)) => return Err(dcm_core::pgm::slot_stop_text(index) + " for a loop d node"),
                    None => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let all = matches!(args.get(1), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_set_bond_root(d, all))?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            160 => {
                // `DCM2_idim_sys_manager::get_v_of_d(d, &v, null)` (0x697c60) calls slot 28 of the node with no null
                // test, then `DCM2_d_node::get_v` (slot 308, 0x28a2e0, also of a loop d node): the variable of the
                // first cf node (+128), and the count 1, or 0 with no write.
                // A loop d node has a cf node only as a variable dimension (+400, `make_variable_dimension`), which
                // has no port.
                let d = match self.pgm_d_arg(index, args)? {
                    Some(DArg::D(d)) => Some(d),
                    Some(DArg::Loop(h)) if self.system.pgm.nodes[h].variable.is_none() => None,
                    Some(DArg::Loop(_)) => {
                        return Err(dcm_core::pgm::slot_stop_text(index) + " for a variable loop d node");
                    }
                    None => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let walk = match d {
                    Some(d) => self.guarded(|s| s.get_v_of_d(d))?,
                    None => dcm_core::system::queries::Walk::default(),
                };
                let out = match walk.written.first() {
                    Some(&(_, dcm_core::system::queries::Walked::V(g), _)) => self.system.app.number(PortPointer::V(g)),
                    Some(&(_, dcm_core::system::queries::Walked::G(g), _)) => self.system.app.number(PortPointer::G(g)),
                    Some(other) => return Err(format!("get_v_of_d gave the entry {other:?}")),
                    None => Value::Null,
                };
                self.pgm_return(slot, vec![out], Some(Value::Int(walk.count.into())));
                Ok(())
            }
            111 => {
                let d = match self.pgm_d_arg(index, args)? {
                    Some(DArg::D(d)) => Some(d),
                    None => None,
                    Some(DArg::Loop(_)) => {
                        return Err(dcm_core::pgm::slot_stop_text(index) + " for a loop d node");
                    }
                };
                let g = |i: usize| -> Result<Option<Id<GNode>>, String> {
                    match args.get(i) {
                        Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                            PortPointer::G(g) | PortPointer::V(g) => Ok(Some(g)),
                            _ => Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                        },
                        _ => Ok(None),
                    }
                };
                let (g1, g2) = (g(1)?, g(2)?);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let status = self.guarded(|s| s.change_chirality(d, g1, g2))?;
                // `2 * (status == DCM_CHIRALITY_NO_CHANGE)`
                let code = if status == dcm_types::enums::ChiralityStatus::NoChange {
                    2
                } else {
                    0
                };
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            126 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.system.pgm_reset_inversion_flag(g);
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            209 => {
                let reset = matches!(args.first(), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let abort = self.guarded(|s| s.user_abort(reset))?;
                self.pgm_return(slot, vec![Value::Int(abort.into())], byte(0));
                Ok(())
            }
            39 | 40 | 105 => {
                // Byte queries with no argument: option 1038200, the X2D object, and the main solving loop flag.
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = match index {
                    39 => self.system.pgm_vtk_frustum_mode().to_le_bytes()[0],
                    40 => self.system.pgm_evaluation_for_x2d().into(),
                    _ => self.system.pgm_main_solving_loop_flag().into(),
                };
                self.pgm_return(slot, Vec::new(), byte(value));
                Ok(())
            }
            210 => {
                let inputs = self.pgm_inputs(slot, args)?;
                let int = |i: usize| match inputs.get(i) {
                    Some(Value::Int(value)) => i32::try_from(*value).map_err(|error| error.to_string()),
                    other => Err(format!("the slot 210 has no integer input {i}: {other:?}")),
                };
                let (major, minor, patch) = (int(0)?, int(1)?, int(2)?);
                self.pgm_call(slot, inputs);
                let greater = self.system.pgm_current_version_greater_than(major, minor, patch);
                self.pgm_return(slot, Vec::new(), byte(greater.into()));
                Ok(())
            }
            98 | 99 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => g,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                if index == 98 {
                    let set = self.guarded(|s| s.pgm_has_undo_for_dynamic_set(g))?;
                    self.pgm_return(slot, vec![Value::Int(set.into())], byte(0));
                } else {
                    let (on, bonds) = (flag(1), flag(2));
                    self.guarded(|s| s.pgm_set_undo_for_dynamic(g, on, bonds))?;
                    self.pgm_return(slot, Vec::new(), byte(0));
                }
                Ok(())
            }
            155 => {
                let r = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'r')? {
                        PortPointer::R(r) => Some(r),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not an r node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.pgm_get_solved_value(r))?;
                self.pgm_return(slot, Vec::new(), Some(Value::F64(value.into())));
                Ok(())
            }
            162 | 194 => {
                let g = match args.get(usize::from(index == 162)) {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                let kind = match inputs.first() {
                    Some(Value::Int(v)) => i32::try_from(*v).unwrap_or(-1),
                    _ => -1,
                };
                self.pgm_call(slot, inputs);
                if index == 162 {
                    let onto = self.system.pgm_is_onto_type(kind, g);
                    self.pgm_return(slot, Vec::new(), byte(onto.into()));
                } else {
                    let value = match self.system.pgm_root_base_curve(g) {
                        Some(root) if g == Some(root) => {
                            let Some(Arg::Node(id)) = args.first() else {
                                return Err("the slot 194 has no node".to_owned());
                            };
                            let object = self.pgm_object(*id, 'g')?;
                            self.system.app.number(object)
                        }
                        Some(root) => self.system.app.number(PortPointer::G(root)),
                        None => Value::Null,
                    };
                    self.pgm_return(slot, Vec::new(), Some(value));
                }
                Ok(())
            }
            223 => {
                let inputs = self.pgm_inputs(slot, args)?;
                let kind = match inputs.first() {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
                    other => return Err(format!("the slot 223 has no integer input: {other:?}")),
                };
                self.pgm_call(slot, inputs);
                let full = self.system.pgm_full_evaluation_required(kind);
                self.pgm_return(slot, Vec::new(), byte(full.into()));
                Ok(())
            }
            61 | 62 => {
                let inputs = self.pgm_inputs(slot, args)?;
                let int = |i: usize| match inputs.get(i) {
                    Some(Value::Int(value)) => i32::try_from(*value).map_err(|error| error.to_string()),
                    other => Err(format!("the slot {index} has no integer input {i}: {other:?}")),
                };
                let kind = int(0)?;
                let (mode, a3) = if index == 61 {
                    (Some(int(1)?), int(2)? != 0)
                } else {
                    (None, int(1)? != 0)
                };
                self.pgm_call(slot, inputs);
                let status = self.guarded(|s| match mode {
                    Some(mode) => Interface::set_starting_positions_with_mode(s, kind, mode, a3),
                    None => Interface::set_starting_positions(s, kind, a3),
                })?;
                self.pgm_return(slot, Vec::new(), byte(status));
                Ok(())
            }
            16 => {
                let h = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                        PortPointer::L(h) => h,
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a loop"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = self.guarded(|s| s.pgm_get_loop_d_value(h))?;
                self.pgm_return(slot, vec![Value::doubles(&[value])], byte(0));
                Ok(())
            }
            131..=133 | 199..=203 => {
                let d = match args.first() {
                    Some(Arg::Node(id)) if index < 199 => match self.pgm_object(*id, 'd')? {
                        PortPointer::L(h) => Some(DArg::Loop(h)),
                        PortPointer::D(d) => Some(DArg::D(d)),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for an r node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let value = match index {
                    131 => self.system.pgm_d_identify(d),
                    132 => self.system.pgm_d_external_status(d),
                    133 => self.system.pgm_get_worst_internal_d_external_status(d),
                    // `DCM2_profile_itf_impl::tag` (0x80e540) gives 0.
                    _ => 0,
                };
                self.pgm_return(slot, Vec::new(), Some(Value::Int(value.into())));
                Ok(())
            }
            21 => {
                // `DCM2_profile_itf_impl::add_e(app, &e)` (0x814840): a test of the old node for the label of the
                // option 1000580, then `DCM2_idim_sys_manager::add_e(app, true)`. The status is 0.
                let Some(Arg::App(id)) = args.first() else {
                    return Err("the slot 21 has no application pointer".to_owned());
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let e = self.guarded(|s| s.pgm_add_e(app_ptr(*id)))?;
                let out = self.system.app.number(PortPointer::E(e));
                self.pgm_return(slot, vec![out], byte(0));
                self.nodes.insert(*id, PortNode::E(Some(e)));
                Ok(())
            }
            22 | 23 => {
                // `DCM2_profile_itf_impl::add_g_to_e(e, g)` (0x80f330) and `erase(e)` (0x80f390) read the e node with
                // no null test. The status is 0.
                let (id, e) = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'e')? {
                        PortPointer::E(e) => (*id, e),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not an e node"),
                    },
                    _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let g = if index == 22 {
                    match args.get(1) {
                        Some(Arg::Node(g)) => match self.pgm_object(*g, 'g')? {
                            PortPointer::G(g) | PortPointer::V(g) => Some(g),
                            _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                        },
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                    }
                } else {
                    None
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                match g {
                    Some(g) => {
                        self.guarded(|s| s.add_v_to_e(AppPtr::NULL, e, g))?;
                    }
                    None => {
                        self.guarded(|s| s.pgm_erase_e(e))?;
                        self.nodes.remove(&id);
                    }
                }
                self.pgm_return(slot, Vec::new(), byte(0));
                Ok(())
            }
            27 => {
                // `DCM2_profile_itf_impl::add_g(app, &g, a3)` (0x8148f0): the status is 0, also for a null node.
                let Some(Arg::App(id)) = args.first() else {
                    return Err("the slot 27 has no application pointer".to_owned());
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let g = self.guarded(|s| s.pgm_add_g(app_ptr(*id)))?;
                let out = g.map_or(Value::Null, |g| self.system.app.number(PortPointer::G(g)));
                self.pgm_return(slot, vec![out], byte(0));
                self.nodes.insert(*id, PortNode::G(g));
                Ok(())
            }
            8 => {
                // `DCM2_profile_itf_impl::add_d(app, g1, g2, &d)` (0x8149b0): the status is 0, also for a null node.
                let Some(Arg::App(id)) = args.first() else {
                    return Err("the slot 8 has no application pointer".to_owned());
                };
                let g = |i: usize| -> Result<Option<Id<GNode>>, String> {
                    match args.get(i) {
                        Some(Arg::Node(node)) => match self.pgm_object(*node, 'g')? {
                            PortPointer::G(g) | PortPointer::V(g) => Ok(Some(g)),
                            _ => Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                        },
                        _ => Ok(None),
                    }
                };
                let (g1, g2) = (g(1)?, g(2)?);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let d = self.guarded(|s| s.pgm_add_d(app_ptr(*id), g1, g2))?;
                let out = d.map_or(Value::Null, |d| self.system.app.number(PortPointer::D(d)));
                self.pgm_return(slot, vec![out], byte(0));
                self.nodes.insert(*id, PortNode::D(d));
                Ok(())
            }
            28..=32 | 34 | 38 => self.pgm_g_edit(slot, index, args),
            72 => {
                // `DCM2_profile_itf_impl::internal_move_and_evaluate(mode, a2, &evaluation, a5, a6, iteration)`
                // (0x810860): the evaluation type of the output, and the status 0.
                let inputs = self.pgm_inputs(slot, args)?;
                let int = |i: usize| match inputs.get(i) {
                    Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string()),
                    other => Err(format!("the slot 72 has no integer argument {i}: {other:?}")),
                };
                let mode = int(0)?;
                let args = dcm_core::pgm::move_evaluate::InternalMove {
                    help_points: int(1)? != 0,
                    chiralities: int(2)? != 0,
                    a4: int(3)? != 0,
                    iteration: int(4)?,
                };
                self.pgm_call(slot, inputs);
                let evaluation = self.guarded(|s| s.pgm_internal_move_and_evaluate(mode, args))?;
                self.pgm_return(slot, vec![Value::Int(evaluation.into())], byte(0));
                Ok(())
            }
            222 => {
                // `DCM2_profile_itf_impl::output_signatures_and_checksums_drag(n, gs, mats, values, types)` (0x813960):
                // `DCM2_idim_sys_manager::output_signatures_and_checksums_drag` (0x698a90) fills the transformation
                // achieved signature. Its print needs the manager globals byte +255, which the port does not set. The
                // result is the difference of the two reads of the stack guard, 0. The original reads each array with
                // no null test.
                let Some(nodes) = self.pgm_g_nodes(args.first())?.into_iter().collect::<Option<Vec<_>>>() else {
                    return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the list");
                };
                let (Some(Arg::Matrices(matrices)), Some(Arg::Doubles(values)), Some(Arg::Enums(kinds))) =
                    (args.get(1), args.get(2), args.get(3))
                else {
                    return Err(format!("the slot 222 has the arguments {args:?}"));
                };
                if matrices.len() < nodes.len() || values.len() < nodes.len() || kinds.len() < nodes.len() {
                    return Err(format!(
                        "the slot 222 has arrays shorter than its {} nodes",
                        nodes.len()
                    ));
                }
                let mut drags = Vec::with_capacity(nodes.len());
                for (i, &node) in nodes.iter().enumerate() {
                    let transformation = kinds[i]
                        .resolve_int("DCM_dragging_transformation")
                        .map_err(|error| error.to_string())?;
                    drags.push(dcm_core::system::drag::Drag {
                        node,
                        matrix: matrices[i],
                        value: values[i],
                        transformation,
                    });
                }
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.fill_achieved_signature(&drags))?;
                self.pgm_return(slot, Vec::new(), Some(Value::Int(0)));
                Ok(())
            }
            224 => {
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                self.guarded(|s| s.pgm_reset_drag_and_move_arrays())?;
                self.pgm_return(slot, Vec::new(), None);
                Ok(())
            }
            129 => {
                // `DCM2_profile_itf_impl::update_equivalent_bond_help_from_this(d)` (0x811b60): the status 2 for a
                // null node.
                let d = self.pgm_d_arg(index, args)?;
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_update_equivalent_bond_help(d))?;
                self.pgm_return(slot, Vec::new(), status(ok));
                Ok(())
            }
            7 | 44 | 204 | 208 | 211..=213 => self.pgm_file_step(slot, index, args),
            127 | 128 => {
                // `DCM2_profile_itf_impl::set_help_parameter(d, g, t)` (0x811a00) and `(d, end, t)` (0x811ac0) call
                // slot 320 of the d node with no null test.
                let d = match self.pgm_d_arg(index, args)? {
                    Some(DArg::D(d)) => d,
                    Some(DArg::Loop(_)) => return Err(dcm_core::pgm::slot_stop_text(index) + " for a loop d node"),
                    None => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                };
                let Some(Arg::F64(t)) = args.get(2) else {
                    return Err(format!("the slot {index} has no parameter"));
                };
                let t = *t;
                let code = if index == 127 {
                    let g = match args.get(1) {
                        Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                            PortPointer::G(g) | PortPointer::V(g) => g,
                            _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                        },
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node"),
                    };
                    let inputs = self.pgm_inputs(slot, args)?;
                    self.pgm_call(slot, inputs);
                    self.guarded(|s| s.pgm_set_help_parameter_on(d, g, t))?
                } else {
                    let end = match args.get(1) {
                        Some(Arg::Int(value)) => *value,
                        _ => return Err("the slot 128 has no end".to_owned()),
                    };
                    let inputs = self.pgm_inputs(slot, args)?;
                    self.pgm_call(slot, inputs);
                    self.guarded(|s| s.pgm_set_help_parameter_of_end(d, end, t))?
                };
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            130 => {
                let g = match args.first() {
                    Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                        PortPointer::G(g) | PortPointer::V(g) => Some(g),
                        _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                    },
                    _ => None,
                };
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let code = self.guarded(|s| s.pgm_update_edge_help_points(g))?;
                self.pgm_return(slot, Vec::new(), byte(code));
                Ok(())
            }
            _ => Err(dcm_core::pgm::slot_stop_text(index)),
        }
    }

    /// A step of the file slots 7 (`journal_by_ptr`), 44 (`dcm_journal_xmit`), 204 (`debug_xmit`), 208
    /// (`xmit_into_journal`), and 211 thru 213 (the geometry positioning). A path argument takes the next file of the
    /// run, as the C runner does; the manager functions of 211 thru 213 return 1 and write no file. The status of slot
    /// 204 is `written ^ 1`, and each other slot gives 0.
    fn pgm_file_step(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let path = match index {
            204 => Some(self.journals.next_with("xmt").map_err(|error| error.to_string())?),
            211 => Some(self.journals.next_with("pos").map_err(|error| error.to_string())?),
            _ => None,
        };
        let inputs = self.pgm_inputs(slot, args)?;
        let ints: Vec<i32> = inputs
            .iter()
            .filter_map(|value| match value {
                Value::Int(v) => i32::try_from(*v).ok(),
                _ => None,
            })
            .collect();
        let int = |i: usize| ints.get(i).copied().unwrap_or(0);
        self.pgm_call(slot, inputs);
        let code = match index {
            7 => {
                let options = u32::from_ne_bytes(int(0).to_ne_bytes());
                self.guarded(|s| s.pgm_journal_by_ptr(0, options, int(1)))?;
                0
            }
            44 => {
                self.guarded(|s| s.pgm_dcm_journal_xmit(int(0)))?;
                0
            }
            204 => {
                let path = path.expect("slot 204 has a path");
                let name = std::ffi::CString::new(path.to_string_lossy().into_owned())
                    .map_err(|_| format!("the transmit path {} has a zero byte", path.display()))?;
                let (n, query, pgm, flush) = (int(0), int(1) != 0, int(2) != 0, int(3) != 0);
                self.guarded(|s| s.pgm_debug_xmit(&name, n, query, pgm, flush))?
            }
            208 => {
                self.guarded(|s| s.pgm_xmit_into_journal(int(0)))?;
                0
            }
            _ => 0,
        };
        self.pgm_return(slot, Vec::new(), byte(code));
        Ok(())
    }

    /// A step of the g node slots 28 (`erase`), 29 (`frus_erased_node`), 30 (`set_application_pointer_g`), 31
    /// (`register_geometry`), 32 (`set_point`), and 38 (`reset_position`). An erase forgets the node, as the C runner
    /// does. O(n) in the nodes of the partition for an erase.
    fn pgm_g_edit(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let (id, g) = match args.first() {
            Some(Arg::Node(id)) => match self.pgm_object(*id, 'g')? {
                PortPointer::G(g) | PortPointer::V(g) => (*id, Some(g)),
                _ => return Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
            },
            _ => (0, None),
        };
        let app = match args.get(1) {
            Some(Arg::App(app)) => Some(*app),
            _ => None,
        };
        let inputs = self.pgm_inputs(slot, args)?;
        let code = match index {
            28 | 29 => {
                // The erase slots read the node with no null test.
                let g = g.ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                self.pgm_call(slot, inputs);
                if index == 28 {
                    self.guarded(|s| s.pgm_erase_g(g))?;
                    self.nodes.remove(&id);
                } else {
                    let app = app.ok_or_else(|| "the slot 29 has no application pointer".to_owned())?;
                    self.guarded(|s| s.pgm_frus_erased_node(g, app_ptr(app)))?;
                    // The C runner forgets the node of the pointer of the `erased_node` callback.
                    self.nodes.remove(&app);
                }
                0
            }
            30 | 31 => {
                let app = app.map_or(AppPtr::NULL, app_ptr);
                self.pgm_call(slot, inputs);
                if index == 30 {
                    self.guarded(|s| s.pgm_set_application_pointer_g(g, app))?;
                    0
                } else {
                    let ok = self.guarded(|s| s.pgm_register_geometry(g, app))?;
                    if ok { 0 } else { 2 }
                }
            }
            32 => {
                let Some(Arg::Doubles(v)) = args.get(1) else {
                    return Err("the slot 32 has no vector".to_owned());
                };
                let v = [v.first().copied().unwrap_or(0.0), v.get(1).copied().unwrap_or(0.0)];
                let a3 = matches!(args.get(2), Some(Arg::Int(value)) if *value != 0);
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_set_point(g, v, a3))?;
                if ok { 0 } else { 2 }
            }
            34 => {
                let Some(Arg::Doubles(c)) = args.get(1) else {
                    return Err("the slot 34 has no centre".to_owned());
                };
                let c = [c.first().copied().unwrap_or(0.0), c.get(1).copied().unwrap_or(0.0)];
                let Some(Arg::F64(r)) = args.get(2) else {
                    return Err("the slot 34 has no radius".to_owned());
                };
                let r = *r;
                let a4 = matches!(args.get(3), Some(Arg::Int(value)) if *value != 0);
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_set_circle(g, c, r, a4))?;
                if ok { 0 } else { 2 }
            }
            _ => {
                self.pgm_call(slot, inputs);
                let ok = self.guarded(|s| s.pgm_reset_position(g))?;
                if ok { 0 } else { 2 }
            }
        };
        self.pgm_return(slot, Vec::new(), byte(code));
        Ok(())
    }

    /// Slot 18 (`update_loop_d_gnodes`): the node, the three flags, the senses, the start points, the end points, the
    /// curves, and the coedges.
    fn update_loop_d_gnodes(&mut self, slot: &Slot, args: &[Arg]) -> StepOutcome {
        let Some(h) = self.pgm_high_level(args.first()) else {
            // Slot 121 of a d node of a partition is `false`: `DCM2_idimension_system::update_loop_d_gnodes` (0x82a350)
            // returns 0 with no change.
            let inputs = self.pgm_inputs(slot, args)?;
            self.pgm_call(slot, inputs);
            self.pgm_return(slot, Vec::new(), status(false));
            return Ok(());
        };
        let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
        let flags = [flag(1), flag(2), flag(3)];
        let Some(Arg::Bools(senses)) = args.get(4) else {
            return Err("the slot 18 has no senses".to_owned());
        };
        let starts = self.pgm_g_nodes(args.get(5))?;
        let ends = self.pgm_g_nodes(args.get(6))?;
        let curves = self.pgm_g_nodes(args.get(7))?;
        let Some(Arg::Apps(apps)) = args.get(8) else {
            return Err("the slot 18 has no coedges".to_owned());
        };
        let coedges: Vec<AppPtr> = apps.iter().map(|id| app_ptr(*id)).collect();
        let inputs = self.pgm_inputs(slot, args)?;
        self.pgm_call(slot, inputs);
        let input = EdgeInput {
            senses,
            starts: &starts,
            ends: &ends,
            curves: &curves,
            coedges: &coedges,
        };
        let ok = self.guarded(|s| s.update_loop_d_gnodes(h, flags, &input))?;
        self.pgm_return(slot, Vec::new(), status(ok));
        Ok(())
    }

    /// The step of slot 70 (`DCM2_profile_itf_impl::internal_evaluate`, 0x8106e0): the g nodes, the solving mode, the
    /// help point flag, the undo mode, the chirality flag, the flag of no step handlers, and the solve iteration. The
    /// output is the evaluation type, and the status is 0. O(n) in the nodes, plus the solves.
    ///
    /// The original gives the solving mode to `DCM2_idim_sys_manager::internal_evaluate` (0x826f10) with no change.
    /// A null node in the list stops: the manager reads each node of the array.
    fn pgm_internal_evaluate_step(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let Some(nodes) = self.pgm_g_nodes(args.first())?.into_iter().collect::<Option<Vec<_>>>() else {
            return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the list");
        };
        let int = |i: usize| match args.get(i) {
            Some(Arg::Int(value)) => *value,
            _ => 0,
        };
        let evaluate = InternalEvaluate {
            help_points: int(2) != 0,
            undo_mode: int(3) != 0,
            chiralities: int(4) != 0,
            no_step_handlers: int(5) != 0,
            iteration: int(6),
        };
        let inputs = self.pgm_inputs(slot, args)?;
        self.pgm_call(slot, inputs);
        let (status, evaluation) = self.guarded(|s| Interface::internal_evaluate(s, &nodes, int(1), evaluate))?;
        self.pgm_return(slot, vec![Value::Int(evaluation.into())], byte(status));
        Ok(())
    }

    /// A step of the slots 53 thru 56 (`cache_drag_positions`): the g nodes, the matrices (slot 53: one matrix for all
    /// nodes), the values (an empty list is a null array), the second values of slot 55 or the
    /// `DCM_dragging_transformation` of slot 56, the `DCM_dragging_option`, and the `DCM2_evaluate_type`.
    fn pgm_cache_drag_positions_step(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        use dcm_core::pgm::drag_cache::{DragForm, DragInput};
        let Some(nodes) = self.pgm_g_nodes(args.first())?.into_iter().collect::<Option<Vec<_>>>() else {
            return Err(dcm_core::pgm::slot_stop_text(index) + " for a null node in the list");
        };
        let form = match index {
            53 => DragForm::One,
            54 => DragForm::Each,
            55 => DragForm::Radii,
            _ => DragForm::Transformations,
        };
        let matrices: Vec<[[f64; 3]; 3]> = match args.get(1) {
            Some(Arg::Matrix(m)) => vec![*m; nodes.len()],
            Some(Arg::Matrices(list)) => list.clone(),
            _ => Vec::new(),
        };
        let doubles = |i: usize| match args.get(i) {
            Some(Arg::Doubles(list)) if !list.is_empty() => Some(list.clone()),
            _ => None,
        };
        let values = doubles(2);
        let values_2 = if index == 55 { doubles(3) } else { None };
        let transformations: Vec<i32> = match (index, args.get(3)) {
            (56, Some(Arg::Enums(items))) => items
                .iter()
                .map(|item| item.resolve_int("DCM_dragging_transformation"))
                .collect::<Result<_, _>>()
                .map_err(|error| error.to_string())?,
            _ => Vec::new(),
        };
        let rest = if matches!(index, 55 | 56) { 4 } else { 3 };
        let option = match args.get(rest) {
            Some(Arg::Enum(item)) => item
                .resolve_int("DCM_dragging_option")
                .map_err(|error| error.to_string())?,
            Some(Arg::Int(value)) => *value,
            other => return Err(format!("the slot {index} has no dragging option: {other:?}")),
        };
        let kind = match args.get(rest + 1) {
            Some(Arg::Int(value)) => *value,
            other => return Err(format!("the slot {index} has no evaluate type: {other:?}")),
        };
        let drags: Vec<DragInput> = nodes
            .iter()
            .enumerate()
            .map(|(i, &g)| DragInput {
                g,
                matrix: matrices.get(i).copied(),
                value: values.as_ref().and_then(|v| v.get(i).copied()),
                value_2: values_2.as_ref().and_then(|v| v.get(i).copied()),
                transformation: transformations.get(i).copied().unwrap_or(0),
            })
            .collect();
        let inputs = self.pgm_inputs(slot, args)?;
        self.pgm_call(slot, inputs);
        let ok = self.guarded(|s| s.pgm_cache_drag_positions(form, &drags, option, kind))?;
        self.pgm_return(slot, Vec::new(), byte(if ok { 0 } else { 2 }));
        Ok(())
    }

    /// A step of a slot of the evaluate script (refer to [`PortManager::evaluate_script`]): the integer inputs, the
    /// call, and the outputs of the slots 41 and 73.
    fn pgm_script_step(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let inputs = self.pgm_inputs(slot, args)?;
        let ints: Vec<i32> = inputs
            .iter()
            .filter_map(|value| match value {
                Value::Int(v) => i32::try_from(*v).ok(),
                _ => None,
            })
            .collect();
        let int = |i: usize| ints.get(i).copied().unwrap_or(0);
        self.pgm_call(slot, inputs);
        let (status, out) = self.guarded(|s| match index {
            41 => {
                let (status, evaluation) = Interface::inform_dcm_of_pgm_compute_start(s, int(0));
                (status, vec![Value::Int(evaluation.into())])
            }
            42 | 43 | 66 | 96 | 102 | 104 => (Interface::int_slot(s, index, int(0)), Vec::new()),
            46 => (Interface::update_geometry_cache(s, int(0)), Vec::new()),
            47 => (Interface::update_loop_parametric_cache(s, int(0)), Vec::new()),
            48 => (Interface::all_splines_update(s, int(0)), Vec::new()),
            49 => (Interface::all_conics_update(s), Vec::new()),
            50 => (Interface::update_dimension_cache(s, int(0)), Vec::new()),
            52 => (Interface::update_equation_cache(s, int(0)), Vec::new()),
            73 => {
                let (status, satisfied) = Interface::are_external_constraints_satisfied(s, int(0));
                (status, vec![Value::Int(satisfied.into())])
            }
            74 => (Interface::check_constraints_satisfied(s, int(0)), Vec::new()),
            78 | 79 => (
                Interface::cache_transforms_slot(s, index, int(0) != 0, int(1) != 0),
                Vec::new(),
            ),
            101 => (Interface::apply_transforms(s), Vec::new()),
            106 => {
                Interface::set_pgm_main_solving_loop_flag(s, int(0) != 0);
                (0, Vec::new())
            }
            120 => (
                Interface::propagate_not_changed_for_everything(s, int(0) != 0, int(1) != 0),
                Vec::new(),
            ),
            _ => (Interface::plain_slot(s, index), Vec::new()),
        })?;
        let result = (slot.ret != Ret::Void).then(|| Value::Int(status.into()));
        self.pgm_return(slot, out, result);
        Ok(())
    }

    /// Return the d node argument of a query slot: a high-level node, a d node of a partition, or `None` for a null
    /// node. An r node is not a d node of the slot.
    fn pgm_d_arg(&self, index: usize, args: &[Arg]) -> Result<Option<DArg>, String> {
        match args.first() {
            Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                PortPointer::L(h) => Ok(Some(DArg::Loop(h))),
                PortPointer::D(d) => Ok(Some(DArg::D(d))),
                _ => Err(dcm_core::pgm::slot_stop_text(index) + " for an r node"),
            },
            _ => Ok(None),
        }
    }

    /// Return the v node argument of a slot that takes a d node or an r node (the slots of `DCM2_v_node`), or `None`
    /// for a null node.
    fn pgm_v_arg(&self, index: usize, arg: Option<&Arg>) -> Result<Option<VArg>, String> {
        match arg {
            Some(Arg::Node(id)) => match self.pgm_object(*id, 'd')? {
                PortPointer::L(h) => Ok(Some(VArg::D(DArg::Loop(h)))),
                PortPointer::D(d) => Ok(Some(VArg::D(DArg::D(d)))),
                PortPointer::R(r) => Ok(Some(VArg::R(r))),
                _ => Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a d node"),
            },
            _ => Ok(None),
        }
    }

    /// A step of the d node queries 116 (`get_high_level_value_from_app`), 117 (`can_update_rigid_offset_value`), 134
    /// (`variable_dimension`), 135 (`d_internal_status`), 136 (`d_has_good_solved_internal_status`), 137
    /// (`d_satisfied`), and 139 (`pgm_pointer`).
    fn pgm_d_query(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let d = self.pgm_d_arg(index, args)?;
        let inputs = self.pgm_inputs(slot, args)?;
        let kind = match inputs.get(1) {
            Some(Value::Int(v)) => i32::try_from(*v).unwrap_or(0),
            _ => 0,
        };
        self.pgm_call(slot, inputs);
        match index {
            24 | 25 => {
                // The manager gives `false` (the status 2) for a null node. A loop d node is a crash state of the
                // original (research task R.1).
                let status = match d {
                    None => 2,
                    Some(DArg::D(d)) => {
                        self.guarded(|s| {
                            if index == 24 {
                                s.pgm_remove_application_bond(d);
                            } else {
                                s.pgm_restore_application_bond(d);
                            }
                        })?;
                        0
                    }
                    Some(DArg::Loop(_)) => {
                        return Err(dcm_core::pgm::slot_stop_text(index) + " for a loop d node");
                    }
                };
                self.pgm_return(slot, Vec::new(), byte(status));
            }
            117 => {
                let d = d.ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                let value = self.system.pgm_can_update_rigid_offset_value(d, kind);
                self.pgm_return(slot, Vec::new(), byte(value.into()));
            }
            137 => {
                let value = self.guarded(|s| s.pgm_d_satisfied(d))?;
                self.pgm_return(slot, Vec::new(), byte(value.into()));
            }
            139 => {
                let pointer = self.system.pgm_d_pointer(d);
                let value = self.system.app.app_value(pointer);
                self.pgm_return(slot, Vec::new(), Some(value));
            }
            116 => {
                let value = self.guarded(|s| match d {
                    Some(DArg::Loop(h)) => s.pgm_high_level_value(h),
                    _ => s.pgm_high_level_value_of_d(),
                })?;
                self.pgm_return(slot, vec![Value::doubles(&[value])], byte(0));
            }
            134 => {
                let value = self.system.pgm_variable_dimension(d);
                self.pgm_return(slot, Vec::new(), byte(value.into()));
            }
            135 => {
                let value = self.system.pgm_d_internal_status(d);
                self.pgm_return(slot, Vec::new(), Some(Value::Int(value.into())));
            }
            _ => {
                let value = self.system.pgm_d_good_solved(d);
                self.pgm_return(slot, Vec::new(), byte(value.into()));
            }
        }
        Ok(())
    }

    /// A step of the g node queries 140 thru 145 (`g_identify`, `g_external_status`, `g_internal_status`,
    /// `g_has_good_solved_internal_status`, `is_fixed`, and `is_in_set`).
    fn pgm_g_query(&mut self, slot: &Slot, index: usize, args: &[Arg]) -> StepOutcome {
        let g_arg = |play: &Self, arg: Option<&Arg>| -> Result<Option<Id<GNode>>, String> {
            match arg {
                Some(Arg::Node(id)) => match play.pgm_object(*id, 'g')? {
                    PortPointer::G(g) | PortPointer::V(g) => Ok(Some(g)),
                    _ => Err(dcm_core::pgm::slot_stop_text(index) + " for a node that is not a g node"),
                },
                _ => Ok(None),
            }
        };
        let g = g_arg(self, args.first())?;
        let other = g_arg(self, args.get(1))?;
        let inputs = self.pgm_inputs(slot, args)?;
        self.pgm_call(slot, inputs);
        let result = match index {
            140 => Value::Int(self.system.pgm_g_identify(g).into()),
            141 => Value::Int(self.system.pgm_g_external_status(g).into()),
            142 => Value::Int(self.system.pgm_g_internal_status(g).into()),
            143 => Value::Int(self.system.pgm_g_good_solved(g).into()),
            144 => Value::Int(self.system.pgm_is_fixed(g).into()),
            145 => Value::Int(self.system.pgm_is_in_set(g).into()),
            146 => {
                // `DCM2_profile_itf_impl::is_copy` (0x80e4d0) calls slot 304 of the node with no null test.
                let g = g.ok_or_else(|| dcm_core::pgm::slot_stop_text(index) + " for a null node")?;
                let copy = self.guarded(|s| s.pgm_is_copy(g))?;
                Value::Int(copy.into())
            }
            147 => Value::Int(self.system.pgm_has_application_bonds_onto(g).into()),
            // `DCM2_profile_itf_impl::pgm_pointer(g)` (0x813f40): the PGM frustum pointer of the geometry (+48), which
            // only slot 31 (`register_geometry`, no port) writes.
            148 => Value::Null,
            149 => Value::Int(self.system.pgm_extended(g).into()),
            _ => Value::Int(self.system.pgm_share_offset_tree(g, other).into()),
        };
        self.pgm_return(slot, Vec::new(), Some(result));
        Ok(())
    }

    /// Slot 156 `list_g_nodes(n, gs, apps)` (0x8121c0): `DCM2_idim_sys_manager::list_g_nodes(n, gs, apps, 0)`
    /// (0x693d40, [`dcm_core::system::System::list_of_g_nodes`]). The two output lists have [`pgm::LIST_BUFFER`]
    /// entries each: the entry k of a written node, else null. The result is the count of all the nodes.
    fn pgm_list_g_nodes(&mut self, slot: &Slot, args: &[Arg]) -> StepOutcome {
        let inputs = self.pgm_inputs(slot, args)?;
        let n = match inputs.first() {
            Some(Value::Int(v)) => i32::try_from(*v).map_err(|error| error.to_string())?,
            other => return Err(format!("the slot 156 has no count: {other:?}")),
        };
        self.pgm_call(slot, inputs);
        let walk = self.system.list_of_g_nodes(n);
        let mut nodes = vec![Value::Null; pgm::LIST_BUFFER];
        let mut apps = vec![Value::Null; pgm::LIST_BUFFER];
        for &(i, node, _) in &walk.written {
            let object = match node {
                dcm_core::system::queries::Walked::G(g) => PortPointer::G(g),
                dcm_core::system::queries::Walked::V(g) => PortPointer::V(g),
                other => return Err(format!("list_g_nodes gave the node {other:?}")),
            };
            if i < pgm::LIST_BUFFER {
                nodes[i] = self.system.app.number(object);
            }
        }
        // The log numbers the pointers of the first list, then those of the second list.
        for &(i, _, app) in &walk.written {
            if i < pgm::LIST_BUFFER {
                apps[i] = self.system.app.app_value(app);
            }
        }
        nodes.extend(apps);
        self.pgm_return(slot, nodes, Some(Value::Int(walk.count.into())));
        Ok(())
    }

    /// Add the call entry of a slot.
    fn pgm_call(&self, slot: &Slot, args: Vec<Value>) {
        self.pgm_push(Entry::Call {
            name: pgm::call_name(slot),
            args,
        });
    }

    /// Add the return entry of a slot.
    fn pgm_return(&self, slot: &Slot, out: Vec<Value>, result: Option<Value>) {
        debug_assert!(slot.ret != Ret::Void || result.is_none());
        self.pgm_push(Entry::Return {
            name: pgm::call_name(slot),
            out,
            result,
        });
    }
}
