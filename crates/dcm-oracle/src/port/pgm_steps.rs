//! The steps `pgm_setup` and `pgm` on the port, with the entries of the C runner (`runner/pgm_steps.rs`), and the
//! profile manager of the port ([`PortManager`]), which gives the answers and the `pgm.N` entries of the mock of the
//! original ([`crate::pgm::mock`]).
//!
//! A step `pgm` of a slot with no port stops before its call, with the text of `dcm_core::pgm::slot_stop_text`: the
//! slot, its name, and its address.

use std::cell::RefCell;
use std::rc::Rc;

use dcm_core::model::arena::Id;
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

    /// One slot of the script with integer inputs and no output: the call entry, the work, and the return entry.
    fn itf_simple(&self, index: usize, args: &[i64], work: impl FnOnce() -> u8) {
        self.itf_call(index, args);
        let status = work();
        self.itf_return(index, Vec::new(), status);
    }
}

impl ProfileManager for PortManager {
    /// Slot 7: the evaluate script of the mock (`evaluate_script` of [`crate::pgm::mock`]) with the type 1. The result
    /// is the evaluation type of slot 70.
    fn evaluate(&self, itf: &mut dyn Interface, nodes: &[Id<GNode>], mode: i32) -> i32 {
        let mut args = vec![Value::Int(i64::try_from(nodes.len()).unwrap_or(i64::MAX))];
        if nodes.is_empty() {
            args.push(Value::Null);
        } else {
            let mut state = self.state.borrow_mut();
            args.extend(nodes.iter().map(|g| state.number(PortPointer::G(*g))));
        }
        args.push(Value::Int(mode.into()));
        self.record(7, args, None);
        let kind = EVALUATE;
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
        let mut inputs = vec![Value::Int(i64::try_from(nodes.len()).unwrap_or(i64::MAX))];
        if nodes.is_empty() {
            inputs.push(Value::Null);
        } else {
            let mut state = self.state.borrow_mut();
            inputs.extend(nodes.iter().map(|g| state.number(PortPointer::G(*g))));
        }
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

    /// Slot 20: the mock answers 0 (`query::<20>`).
    fn iteration_query(&self) -> i32 {
        self.record(20, Vec::new(), Some(Value::Int(0)));
        0
    }

    fn is_active(&self) -> bool {
        self.record(5, Vec::new(), Some(Value::Int(self.active.into())));
        self.active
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
            51 => {
                let flag = |index: usize| matches!(args.get(index), Some(Arg::Int(value)) if *value != 0);
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let status = self.guarded(|s| Interface::cache_geometry_positions(s, flag(0), flag(1)))?;
                self.pgm_return(slot, Vec::new(), byte(status));
                Ok(())
            }
            67 | 68 | 69 | 89 | 109 | 112 | 114 => {
                let inputs = self.pgm_inputs(slot, args)?;
                self.pgm_call(slot, inputs);
                let status = self.guarded(|s| Interface::plain_slot(s, index))?;
                self.pgm_return(slot, Vec::new(), byte(status));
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
            131..=133 | 199 => {
                let d = match args.first() {
                    Some(Arg::Node(id)) if index != 199 => match self.pgm_object(*id, 'd')? {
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
            _ => Err(dcm_core::pgm::slot_stop_text(index)),
        }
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
