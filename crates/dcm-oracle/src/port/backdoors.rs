//! The steps `backdoor` and `cpp_object` on the port, with the entries of the C runner (`runner/backdoors.rs`). The
//! work of the backdoors is in `dcm_core::system::backdoors`, and the drop-in library exports the same functions
//! (`dcm-cpp`, task C.1fj).
//!
//! A backdoor with no port stops the run before the call, with its name.

use dcm_core::system::backdoors::{self as core_backdoors, EnumKind, ErrorOutput, IntNode, SystemInt, SystemOnly};
use dcm_core::system::list_ints::ListBackdoor;
use dcm_core::system::queries::{PartKind, Walked};

use super::{PortNode, PortPlay, PortPointer, StepOutcome};
use crate::calls::Arg;
use crate::log::{Entry, Value};
use d3u::random::Ran;
use d3u::search::{current_bound, quadratic_minimum};

use crate::runner::backdoors::{BACKDOOR_STEP_ROWS, BACKDOORS, CLASSES, Form, RIGIDITY, find, method_name};

/// The step of the backdoors in the texts of the C runner.
const OP: &str = "backdoor";

/// The system of the port.
type PortSystem = dcm_core::system::System<super::PortApp>;

/// The work of a backdoor with no result.
type Work = Box<dyn FnOnce(&mut PortSystem)>;

/// The work of a backdoor with an `int` result.
type IntWork = Box<dyn FnOnce(&mut PortSystem) -> i32>;

/// Return the cause of a stop before a backdoor with no port.
fn no_port(name: &str) -> StepOutcome {
    Err(format!(
        "the C++ backdoor {name} of the original has no port: dcm-cpp does not export it (task C.1fj)"
    ))
}

/// Return the log value of a C `int`.
fn int(value: i32) -> Value {
    Value::Int(value.into())
}

/// Return the node of an `int` backdoor, or `None` if the node is not of the kind of the backdoor.
fn int_node(object: PortPointer, letter: char) -> Option<IntNode> {
    match (letter, object) {
        ('g', PortPointer::G(g) | PortPointer::V(g)) => Some(IntNode::G(g)),
        ('d', PortPointer::D(d)) => Some(IntNode::D(d)),
        ('r', PortPointer::R(r)) => Some(IntNode::R(r)),
        ('e', PortPointer::E(e)) => Some(IntNode::E(e)),
        _ => None,
    }
}

impl PortPlay {
    /// Add a call entry. Unlike [`PortPlay::call`], the function takes no journal line number: the work of the core
    /// takes it, for the backdoors whose original takes one.
    fn backdoor_call(&self, name: &str, args: Vec<Value>) {
        self.system.app.push(Entry::Call {
            name: name.to_owned(),
            args,
        });
    }

    /// Return the object of a node argument, or record why the runner does not do the step, with the texts of the C
    /// runner (`backdoor_node`).
    fn backdoor_object(&self, arg: Option<&Arg>) -> Option<PortPointer> {
        let Some(Arg::Node(id)) = arg else {
            self.not_done(OP, format!("the argument {arg:?} is not a node"));
            return None;
        };
        let object = match self.nodes.get(id).copied() {
            Some(PortNode::G(Some(g))) => PortPointer::G(g),
            Some(PortNode::D(Some(d))) => PortPointer::D(d),
            Some(PortNode::R(Some(r))) => PortPointer::R(r),
            Some(PortNode::E(Some(e))) => PortPointer::E(e),
            Some(PortNode::V(v)) => PortPointer::V(v),
            Some(PortNode::P(Some(p))) => PortPointer::P(p),
            _ => {
                self.not_done(OP, format!("the node {id} is not in the system"));
                return None;
            }
        };
        Some(object)
    }

    /// The step `backdoor`: one function of the table of the C runner with the arguments of the step.
    pub(super) fn backdoor(&mut self, function: &str, args: &[Arg]) -> StepOutcome {
        let Some(&(_, name, form)) = find(function) else {
            return Err(format!("{function} is not a row of the step backdoor"));
        };
        let t_argument = args
            .iter()
            .any(|arg| matches!(arg, Arg::Node(id) if matches!(self.nodes.get(id), Some(PortNode::T(_)))));
        if t_argument {
            return Err(super::t_parameter_node_stop(name));
        }
        let number = |index: usize| match args.get(index) {
            Some(Arg::Int(value)) => *value,
            _ => 0,
        };
        match form {
            Form::SystemInt => self.system_int(name, number(0)),
            Form::SystemIntResult if name == "DCM2_set_max_partition_size" => {
                self.backdoor_call(name, vec![int(number(0))]);
                let old = self.guarded(|s| s.set_max_partition_size(number(0)))?;
                self.finish_return(name, Some(int(old)));
                Ok(())
            }
            Form::System => {
                let work: Work = match name {
                    "DCM2_reset_journalling" => Box::new(|s| s.reset_journalling()),
                    _ => match (SystemOnly::from_name(name), ListBackdoor::from_name(name)) {
                        (Some(backdoor), _) => Box::new(move |s| s.system_backdoor(backdoor)),
                        (None, Some(backdoor)) => Box::new(move |s| s.list_backdoor(backdoor)),
                        (None, None) => return no_port(name),
                    },
                };
                self.backdoor_call(name, Vec::new());
                self.guarded(work)?;
                self.finish_return(name, None);
                Ok(())
            }
            Form::SystemResult => {
                let work: fn(&mut PortSystem) -> i32 = match name {
                    "DCM2_get_graph_pictures_level" => |s| s.graph_pictures_level(),
                    "DCM2_number_of_partitions" => |s| s.number_of_partitions(),
                    "DCM2_unit_tests" => |_| 1,
                    _ => return no_port(name),
                };
                self.backdoor_call(name, Vec::new());
                let result = self.guarded(work)?;
                self.finish_return(name, Some(int(result)));
                Ok(())
            }
            Form::SystemNull => {
                match name {
                    "DCM2_set_timing" => {
                        self.backdoor_call(name, vec![Value::Null]);
                        self.guarded(dcm_core::system::System::set_timing_null)?;
                    }
                    "DCM2_set_inspect_geometry_positioning" => self.backdoor_call(name, vec![Value::Null]),
                    _ => return no_port(name),
                }
                self.finish_return(name, None);
                Ok(())
            }
            Form::SystemUnsigned if name == "DCM2_seed_randomiser" => {
                self.backdoor_call(name, vec![int(number(0))]);
                let seed = number(0).unsigned_abs();
                self.guarded(|s| s.seed_randomiser(seed))?;
                self.finish_return(name, None);
                Ok(())
            }
            Form::SystemIntThenOff => {
                let stream = match name {
                    "DCM2_send_errors_to_stdout" => ErrorOutput::Stdout,
                    "DCM2_send_errors_to_stderr" => ErrorOutput::Stderr,
                    _ => return no_port(name),
                };
                for value in [number(0), 0] {
                    self.backdoor_call(name, vec![int(value)]);
                    core_backdoors::send_errors_to(stream, value != 0);
                    self.finish_return(name, None);
                }
                Ok(())
            }
            Form::Node(letter) => self.node_backdoor(name, letter, args),
            Form::NodeInt(letter) => self.node_int_backdoor(name, letter, args, number(1)),
            Form::DG | Form::DGInt if matches!(name, "DCM2_h_int" | "DCM2_set_h_int") => {
                self.h_int_backdoor(name, args, number(2))
            }
            Form::SystemUnsignedInt if name == "DCM2_set_shuffle_partitions" => {
                self.backdoor_call(name, vec![int(number(0)), int(number(1))]);
                let seed = number(0).unsigned_abs();
                self.guarded(|s| s.set_shuffle_partitions(seed, number(1)))?;
                self.finish_return(name, None);
                Ok(())
            }
            Form::Parts => self.parts_backdoor(name, args),
            Form::Dormant => {
                let Some(object) = self.backdoor_object(args.first()) else {
                    return Ok(());
                };
                let (node_type, node) = match object {
                    PortPointer::G(g) => (0, Walked::G(g)),
                    PortPointer::V(v) => (0, Walked::V(v)),
                    PortPointer::D(d) => (1, Walked::D(d)),
                    PortPointer::R(r) => (2, Walked::R(r)),
                    PortPointer::E(e) => (3, Walked::E(e)),
                    _ => return Err(format!("the backdoor {name} gets a node of no DCM_node_type")),
                };
                let on = number(1);
                let pointer = self.system.app.number(object);
                self.backdoor_call(name, vec![int(node_type), pointer, int(on)]);
                self.guarded(|s| s.set_dormant_state(node_type, node, on))?;
                self.finish_return(name, None);
                Ok(())
            }
            Form::SystemP if name == "DCM2_freeze_p_node" => {
                let Some(object) = self.backdoor_object(args.first()) else {
                    return Ok(());
                };
                let PortPointer::P(p) = object else {
                    return Err(format!("the backdoor {name} gets a node that is not a p node"));
                };
                let pointer = self.system.app.number(object);
                self.backdoor_call(name, vec![pointer]);
                let result = self.guarded(|s| s.freeze_p_node_backdoor(Some(p)))?;
                self.finish_return(name, Some(int(result)));
                Ok(())
            }
            Form::Manager => {
                // The first call makes the object, and the second call gives the same object: the C runner logs 1
                // and 1.
                for _ in 0..2 {
                    self.backdoor_call(name, Vec::new());
                    self.finish_return(name, Some(int(1)));
                }
                Ok(())
            }
            Form::MyPartition => {
                let Some(object) = self.backdoor_object(args.first()) else {
                    return Ok(());
                };
                let (PortPointer::G(g) | PortPointer::V(g)) = object else {
                    return Err(format!("the backdoor {name} gets a node that is not a g node"));
                };
                let pointer = self.system.app.number(object);
                self.backdoor_call(name, vec![pointer, Value::Null]);
                let apps = self.guarded(|s| s.my_partition(g))?;
                self.finish_return(name, Some(int(i32::try_from(apps.len()).unwrap_or(i32::MAX))));
                Ok(())
            }
            Form::OptionKeys | Form::OptionValidStates => {
                self.option_list_backdoor(name, form, number(0));
                Ok(())
            }
            Form::OptionStrings => {
                let key = number(0);
                self.backdoor_call(name, vec![int(key)]);
                let strings = self.system.globals.options.strings(key);
                let text = |text: &str, cap: usize| Value::Text(text.chars().take(cap).collect());
                let (result, out) = match strings {
                    None => (0, vec![text("", 0), text("", 0), int(-7), int(7)]),
                    Some(s) => {
                        // The buffers have 256 bytes: each name and each value of the table is shorter.
                        let out = vec![
                            text(s.name, 255),
                            text(&s.value, 255),
                            int(s.transmit_type),
                            int(i32::from(s.flag)),
                        ];
                        (i32::from(!s.value.is_empty()), out)
                    }
                };
                self.finish_with(name, out, Some(int(result)));
                Ok(())
            }
            Form::DGG if name == "DCM2_help_tag" => {
                let mut values = Vec::with_capacity(3);
                for index in 0..3 {
                    let Some(object) = self.backdoor_object(args.get(index)) else {
                        return Ok(());
                    };
                    values.push(self.system.app.number(object));
                }
                self.backdoor_call(name, values);
                self.finish_return(name, Some(int(0)));
                Ok(())
            }
            Form::PartitionTag => {
                let Some(object) = self.backdoor_object(args.first()) else {
                    return Ok(());
                };
                let pointer = self.system.app.number(object);
                self.backdoor_call(name, vec![pointer]);
                // `DCM2_partition_tag` (0x2afea0) writes null and 0.
                self.finish_with(name, vec![int(1), int(0)], None);
                Ok(())
            }
            Form::NullResult => {
                self.backdoor_call(name, vec![Value::Null]);
                self.finish_return(name, Some(int(0)));
                Ok(())
            }
            Form::EnumText => {
                let kind = match name {
                    "DCM2_bd_enum_to_string(DCM2_abort_test_type)" => EnumKind::AbortTestType,
                    "DCM2_bd_enum_to_string(DCM_m_and_e_outcome)" => EnumKind::MAndEOutcome,
                    "DCM2_bd_enum_to_string(DCM_node_type)" => EnumKind::NodeType,
                    "DCM2_bd_enum_to_string(d_node_status)" => EnumKind::DNodeStatus,
                    _ => return no_port(name),
                };
                self.backdoor_call(name, vec![int(number(0))]);
                let text = core_backdoors::enum_text(kind, number(0))
                    .map_or(Value::Null, |text| Value::Text(text.to_string_lossy().into_owned()));
                self.finish_return(name, Some(text));
                Ok(())
            }
            Form::NoArgResult if name == "DCM2_available" => {
                self.backdoor_call(name, Vec::new());
                self.finish_return(name, Some(int(1)));
                Ok(())
            }
            Form::SystemBool => {
                let work: fn(&mut PortSystem) -> bool = match name {
                    "DCM2_used_num_occ" => |s| s.used_num_occ(),
                    "DCM2_used_lc_solving" => |s| s.used_lc_solving(),
                    _ => return no_port(name),
                };
                self.backdoor_call(name, Vec::new());
                let result = self.guarded(work)?;
                self.finish_return(name, Some(int(i32::from(result))));
                Ok(())
            }
            Form::Signature => {
                self.backdoor_call(name, Vec::new());
                let (first, count, values) = self.guarded(|s| s.transformation_achieved_signature())?;
                let mut out = vec![int(first), int(count)];
                out.extend(values.into_iter().map(int));
                self.finish_with(name, out, None);
                Ok(())
            }
            Form::TestFo => {
                let mode = number(0);
                let Ok(solving) = dcm_types::enums::SolvingMode::try_from(dcm_types::ffi::DCM_solving_mode(mode))
                else {
                    return Err(format!(
                        "the backdoor {name} gets the solving mode {mode}, which is not a DCM_solving_mode"
                    ));
                };
                self.backdoor_call(name, vec![int(mode)]);
                let array = self.guarded(|s| s.test_fo_generation_backdoor(solving))?;
                // The C runner logs only the count at the start of the array.
                self.finish_with(name, vec![int(array[0])], None);
                Ok(())
            }
            _ => no_port(name),
        }
    }

    /// The backdoors of the form `f(ds, int)` with no result.
    fn system_int(&mut self, name: &str, n: i32) -> StepOutcome {
        let work: Work = match name {
            "DCM2_set_graph_pictures_level" => Box::new(move |s| s.set_graph_pictures_level(n)),
            "DCM2_set_journal_replay" => Box::new(move |s| s.set_journal_replay(n)),
            // The function of the original has no body (0x2b0ac0).
            "DCM2_set_force_dnodes_to_be_satisfied" => Box::new(|_| ()),
            "DCM2_shuffle_lists" => Box::new(move |s| s.shuffle_lists(n)),
            _ => match SystemInt::from_name(name) {
                Some(backdoor) => Box::new(move |s| s.system_int_backdoor(backdoor, n)),
                None => return no_port(name),
            },
        };
        self.backdoor_call(name, vec![int(n)]);
        self.guarded(work)?;
        self.finish_return(name, None);
        Ok(())
    }

    /// The backdoors of the form `f(node) -> int`.
    fn node_backdoor(&mut self, name: &str, letter: char, args: &[Arg]) -> StepOutcome {
        let supported = matches!(
            name,
            "DCM2_g_int"
                | "DCM2_d_int"
                | "DCM2_r_int"
                | "DCM2_e_int"
                | "DCM2_get_depth"
                | "DCM2_force_fail"
                | "DCM2_get_equation_type"
                | "DCM2_tag"
                | "DCM2_hr_int"
                | "DCM2_get_jiggled_compute_outcome"
                | "DCM2_get_equation_implicit_rigidity"
        );
        if !supported {
            return no_port(name);
        }
        let Some(object) = self.backdoor_object(args.first()) else {
            return Ok(());
        };
        let g = match object {
            PortPointer::G(g) | PortPointer::V(g) => Some(g),
            _ => None,
        };
        let wrong = || {
            Err(format!(
                "the backdoor {name} gets a node that is not of the kind {letter}"
            ))
        };
        let work: IntWork = match name {
            "DCM2_tag" => Box::new(|_| 0),
            "DCM2_get_jiggled_compute_outcome" => match g {
                Some(g) => Box::new(move |s| s.jiggled_compute_outcome(g)),
                None => return wrong(),
            },
            "DCM2_get_equation_implicit_rigidity" => match object {
                PortPointer::E(e) => Box::new(move |s| i32::from(s.equation_implicit_rigidity(e))),
                _ => return wrong(),
            },
            "DCM2_hr_int" => match object {
                PortPointer::R(r) => Box::new(move |s| s.hr_int(r)),
                _ => return wrong(),
            },
            "DCM2_get_depth" => match g {
                Some(g) => Box::new(move |s| s.depth_of(g)),
                None => return wrong(),
            },
            "DCM2_force_fail" => match g {
                Some(g) => Box::new(move |s| s.force_fail(g)),
                None => return wrong(),
            },
            "DCM2_get_equation_type" => match object {
                PortPointer::E(e) => Box::new(move |s| s.equation_type(e)),
                _ => return wrong(),
            },
            _ => match int_node(object, letter) {
                Some(node) => Box::new(move |s| s.node_int(node)),
                None => return wrong(),
            },
        };
        let pointer = self.system.app.number(object);
        self.backdoor_call(name, vec![pointer]);
        let result = self.guarded(work)?;
        self.finish_return(name, Some(int(result)));
        Ok(())
    }

    /// The backdoors of the form `f(node, int)` with no result.
    fn node_int_backdoor(&mut self, name: &str, letter: char, args: &[Arg], n: i32) -> StepOutcome {
        if !matches!(
            name,
            "DCM2_set_g_int"
                | "DCM2_set_d_int"
                | "DCM2_set_r_int"
                | "DCM2_set_e_int"
                | "DCM2_set_force_fail"
                | "DCM2_set_hr_int"
        ) {
            return no_port(name);
        }
        let Some(object) = self.backdoor_object(args.first()) else {
            return Ok(());
        };
        let wrong = || {
            Err(format!(
                "the backdoor {name} gets a node that is not of the kind {letter}"
            ))
        };
        let work: Work = if name == "DCM2_set_force_fail" {
            match object {
                PortPointer::G(g) | PortPointer::V(g) => Box::new(move |s| s.set_force_fail(g, n)),
                _ => return wrong(),
            }
        } else if name == "DCM2_set_hr_int" {
            match object {
                PortPointer::R(r) => Box::new(move |s| s.set_hr_int(r, n)),
                _ => return wrong(),
            }
        } else {
            match int_node(object, letter) {
                Some(node) => Box::new(move |s| s.set_node_int(node, n)),
                None => return wrong(),
            }
        };
        let pointer = self.system.app.number(object);
        self.backdoor_call(name, vec![pointer, int(n)]);
        self.guarded(work)?;
        self.finish_return(name, None);
        Ok(())
    }

    /// `DCM2_h_int(d, g) -> int` and `DCM2_set_h_int(d, g, n)`: a d node and one of its geometries.
    fn h_int_backdoor(&mut self, name: &str, args: &[Arg], n: i32) -> StepOutcome {
        let Some(d) = self.backdoor_object(args.first()) else {
            return Ok(());
        };
        let Some(g) = self.backdoor_object(args.get(1)) else {
            return Ok(());
        };
        let (PortPointer::D(d_id), PortPointer::G(g_id) | PortPointer::V(g_id)) = (d, g) else {
            return Err(format!(
                "the backdoor {name} gets nodes that are not a d node and a g node"
            ));
        };
        let pointers = vec![self.system.app.number(d), self.system.app.number(g)];
        if name == "DCM2_h_int" {
            self.backdoor_call(name, pointers);
            let result = self.guarded(|s| s.h_int(d_id, g_id))?;
            self.finish_return(name, Some(int(result)));
        } else {
            let mut args = pointers;
            args.push(int(n));
            self.backdoor_call(name, args);
            self.guarded(|s| s.set_h_int(d_id, g_id, n))?;
            self.finish_return(name, None);
        }
        Ok(())
    }

    /// `DCM2_get_part_X_of_node(node, nodes, apps) -> int` with the two calls of the C runner (`Form::Parts`): first
    /// with null arrays for the count, then with arrays of the count, if it is 1 to 256.
    fn parts_backdoor(&mut self, name: &str, args: &[Arg]) -> StepOutcome {
        let Some(object) = self.backdoor_object(args.first()) else {
            return Ok(());
        };
        let node = match object {
            PortPointer::G(g) => Walked::G(g),
            PortPointer::V(v) => Walked::V(v),
            PortPointer::D(d) => Walked::D(d),
            PortPointer::R(r) => Walked::R(r),
            PortPointer::E(e) => Walked::E(e),
            _ => {
                return Err(format!(
                    "the backdoor {name} gets a node that is not a g, d, r, e, or v node"
                ));
            }
        };
        let kind = match name {
            "DCM2_get_part_g_of_node" => PartKind::G,
            "DCM2_get_part_d_of_node" => PartKind::D,
            "DCM2_get_part_r_of_node" => PartKind::R,
            "DCM2_get_part_e_of_node" => PartKind::E,
            "DCM2_get_part_v_of_node" => PartKind::V,
            _ => return no_port(name),
        };
        let pointer = self.system.app.number(object);
        self.backdoor_call(name, vec![pointer.clone(), Value::Null]);
        let walk = self.guarded(|s| s.part_nodes(node, kind))?;
        self.finish_return(name, Some(int(walk.count)));
        if !(1..=256).contains(&walk.count) {
            return Ok(());
        }
        self.backdoor_call(name, vec![pointer, int(walk.count)]);
        let mut out: Vec<Value> = (walk.written.iter())
            .map(|&(_, node, _)| self.system.app.number(super::walked_pointer(node)))
            .collect();
        out.extend((walk.written.iter()).map(|&(_, _, app)| self.system.app.app_value(app)));
        self.finish_with(name, out, Some(int(walk.count)));
        Ok(())
    }

    /// `DCM2_get_option_keys` or `DCM2_get_option_valid_states` with the two calls of the C runner (`two_call_list`):
    /// first with no buffer for the count, then with a buffer of the count, if it is 1 to 4096.
    fn option_list_backdoor(&self, name: &str, form: Form, number: i32) {
        let values: Option<Vec<i32>> = if form == Form::OptionKeys {
            Some(dcm_core::options::Options::keys(number != 0))
        } else {
            dcm_core::options::Options::valid_states(number).map(<[i32]>::to_vec)
        };
        self.backdoor_call(name, vec![int(number), int(0)]);
        let count = values.as_ref().map_or(0, Vec::len);
        // `get_option_keys` with a null buffer gives `cap == 0`, and `get_option_valid_states` gives 1 for `cap` 0
        // and a null buffer. A key that the table does not have gives 0 and no count.
        let result = i32::from(values.is_some());
        let count_value = Value::Int(i64::try_from(count).unwrap_or(-1));
        self.finish_with(name, vec![count_value.clone()], Some(int(result)));
        let Some(values) = values else {
            return;
        };
        if count == 0 || count > 4096 {
            return;
        }
        self.backdoor_call(name, vec![int(number), int(i32::try_from(count).unwrap_or(0))]);
        let mut out = vec![count_value];
        out.extend(values.into_iter().map(int));
        self.finish_with(name, out, Some(int(1)));
    }

    /// The sequence of the rigidity analyser of the C runner (`rigidity` of `runner/backdoors.rs`) on the g node `node`:
    /// `DCM2_set_analyse_rigidity`, a collection with the node, the enquiry of its transform, the remove, the erase of
    /// the collection, and the constructors and the destructors of a second analyser object, which only keep the
    /// internal.
    fn rigidity(&mut self, node: Option<u32>) -> StepOutcome {
        let names: Vec<&str> = BACKDOORS[BACKDOOR_STEP_ROWS + 5..]
            .iter()
            .map(|(_, name, _)| *name)
            .collect();
        let &[set, add, add_to, enquire, remove, erase, c1, c2, d1, d2] = names.as_slice() else {
            return Err("the table of the rigidity analyser has ten rows".to_owned());
        };
        let Some(object) = self.backdoor_object(node.map(Arg::Node).as_ref()) else {
            return Ok(());
        };
        let (PortPointer::G(g) | PortPointer::V(g)) = object else {
            return Err("the rigidity analyser needs a g node".to_owned());
        };
        let pointer = self.system.app.number(object);
        self.backdoor_call(set, vec![pointer.clone()]);
        // The application object of the port runner: an address that the port only keeps. Its slot 2 does nothing, as
        // the slot of the C runner.
        let made = self.guarded(|s| s.set_analyse_rigidity(1, 0, |_, _, _| ()))?;
        self.finish_return(set, Some(int(i32::from(made.is_some()))));
        if made.is_none() {
            return Ok(());
        }
        self.backdoor_call(add, Vec::new());
        let collection = self.guarded(|s| s.add_rigidity_collection(0))?;
        self.finish_return(add, Some(int(1)));
        self.class_call(add_to, vec![pointer.clone()], None);
        self.guarded(|s| s.add_to_rigidity_collection(g, collection))?;
        self.backdoor_call(enquire, Vec::new());
        let enquired = self.guarded(|s| s.enquire_rigidity_transform(collection))?;
        let (matrix, scale) = enquired.output.map_or(([f64::NAN; 9], f64::NAN), |(m, l1)| {
            (m.concat().try_into().unwrap_or([f64::NAN; 9]), l1)
        });
        self.finish_with(
            enquire,
            vec![Value::doubles(&matrix), Value::F64(scale.into())],
            Some(int(enquired.status)),
        );
        self.guarded(|s| s.remove_from_rigidity_collection(g, collection))?;
        self.class_call(remove, vec![pointer], None);
        self.guarded(|s| s.erase_rigidity_collection(collection))?;
        self.class_call(erase, Vec::new(), None);
        for name in [c1, d1, c2, d2] {
            self.class_call(name, Vec::new(), None);
        }
        Ok(())
    }

    /// Add a call entry and its return entry with no output.
    fn class_call(&self, name: &str, args: Vec<Value>, result: Option<Value>) {
        self.backdoor_call(name, args);
        self.finish_return(name, result);
    }

    /// The sequence of the solve statuses of the C runner (`solve_statuses` of `runner/backdoors.rs`) with the work of
    /// `dcm_core::system::solve_statuses`: four new strings, the output of the master into the first string, the names
    /// of the entries 1 and 2 into the first and the second string, the compare of the two strings with the third
    /// string as the message and the fourth as the delta, and the erase of the four strings. The C runner gives one
    /// `int` for the positions, thus its log shows only the first position.
    fn solve_statuses(&mut self) -> StepOutcome {
        use dcm_core::system::solve_statuses::{diff, entry_name};
        let names: Vec<&str> = BACKDOORS[BACKDOOR_STEP_ROWS..BACKDOOR_STEP_ROWS + 5]
            .iter()
            .map(|(_, name, _)| *name)
            .collect();
        let [new, erase, output, entry, compare] = names[..] else {
            return Err("the five rows of the solve statuses are not in the table of the C runner".to_owned());
        };
        // The log value of a string: at most 4000 characters (`d3u_text` of the C runner).
        let text = |s: &[u8]| Value::Text(String::from_utf8_lossy(&s[..s.len().min(4000)]).into_owned());
        let mut strings: [Vec<u8>; 4] = Default::default();
        for _ in 0..4 {
            self.class_call(new, Vec::new(), Some(int(1)));
        }
        self.backdoor_call(output, Vec::new());
        let master = self.guarded(|s| s.solve_statuses_output())?;
        strings[0] = master.into_bytes();
        self.finish_with(output, vec![text(&strings[0])], Some(int(1)));
        for (index, slot) in [(1, 0), (2, 1)] {
            self.backdoor_call(entry, vec![int(index)]);
            let result = match entry_name(index) {
                Some(name) => {
                    strings[slot] = name.as_bytes().to_vec();
                    1
                }
                None => 0,
            };
            self.finish_with(entry, vec![text(&strings[slot])], Some(int(result)));
        }
        self.backdoor_call(compare, Vec::new());
        let is_empty = |s: &[u8]| s.first().is_none_or(|&b| b == 0);
        let d = diff(&strings[0], &strings[1], is_empty(&strings[2]), is_empty(&strings[3]));
        let count = i32::try_from(d.positions.len()).unwrap_or(i32::MAX);
        let first = d.positions.first().copied().unwrap_or(-7);
        if let Some(message) = d.message {
            strings[2] = message.into_bytes();
        }
        if let Some(delta) = d.delta {
            strings[3] = delta.into_bytes();
        }
        let out = vec![int(count), int(first), text(&strings[2]), text(&strings[3])];
        self.finish_with(compare, out, Some(int(d.result)));
        for _ in 0..4 {
            self.class_call(erase, Vec::new(), None);
        }
        Ok(())
    }

    /// The step `cpp_object`: the sequence of one class of the C runner (`cpp_object` of `runner/backdoors.rs`), with
    /// the values of the classes of `dcm-cpp` (`classes.rs`), of the solve statuses, and of the rigidity analyser.
    pub(super) fn cpp_object(&mut self, class: &str, node: Option<u32>) -> StepOutcome {
        if class == RIGIDITY {
            return self.rigidity(node);
        }
        let Some((_, symbols)) = CLASSES.iter().find(|(name, _)| *name == class) else {
            return Err(format!(
                "the C++ class {class} of the original has no port: dcm-cpp does not export it (task C.1fj)"
            ));
        };
        let name = |index: usize| method_name(symbols[index]);
        let text = || Value::Text("api".to_owned());
        match class {
            "random_generator" => {
                self.class_call(&name(0), vec![int(7)], None);
                self.class_call(&name(1), vec![int(11)], None);
                self.class_call(&name(2), vec![int(5)], None);
                let mut ran = Ran::new(5);
                let value = i64::from_ne_bytes(ran.next_u64().to_ne_bytes());
                self.class_call(&name(3), Vec::new(), Some(Value::Int(value)));
                #[expect(clippy::cast_possible_truncation, reason = "the runner reads the low 32 bits of rax")]
                let low = ran.next_u64() as u32;
                self.class_call(&name(4), Vec::new(), Some(int(i32::from_ne_bytes(low.to_ne_bytes()))));
                self.class_call(&name(5), Vec::new(), Some(Value::F64(ran.next_f64().into())));
            }
            "mutex" | "recursive_mutex" => {
                for index in [0, 2, 3, 4, 1, 5] {
                    self.class_call(&name(index), Vec::new(), None);
                }
            }
            "size_t_ptr" => {
                for index in [0, 2] {
                    self.class_call(&name(index), vec![int(42)], Some(Value::Int(42)));
                    self.class_call(&name(index + 1), Vec::new(), None);
                    self.class_call(&name(index + 1), vec![Value::Null], None);
                }
            }
            "env_variable" => {
                const UNSET: &str = "DCM_ORACLE_API_PROFILE_NO_SUCH_VARIABLE";
                if std::env::var_os(UNSET).is_some() {
                    return Err(format!("the port runner reads no set variable {UNSET}"));
                }
                let label = Value::Text(UNSET.to_owned());
                self.class_call(&name(0), vec![label.clone(), int(3)], Some(int(3)));
                self.class_call(&name(1), vec![label], Some(Value::Text("none".to_owned())));
            }
            "timer" => {
                for index in [1, 5, 0] {
                    self.class_call(&name(index), Vec::new(), None);
                }
                self.class_call(&name(2), vec![text()], Some(int(1)));
                self.class_call(&name(3), vec![Value::F64(0.0.into())], None);
                self.class_call(&name(4), Vec::new(), None);
            }
            "experiment" => {
                // A named experiment has no timer, thus `inactive_object` gives 1.
                for (construct, destruct) in [(0, 3), (1, 4)] {
                    self.class_call(&name(construct), vec![text()], None);
                    self.class_call(&name(2), Vec::new(), Some(int(1)));
                    self.class_call(&name(destruct), Vec::new(), None);
                }
                self.class_call(&name(0), vec![text()], None);
                self.class_call(&name(5), Vec::new(), None);
            }
            "experiment_base" => {
                for index in [0, 2, 6, 1, 3, 7] {
                    self.class_call(&name(index), Vec::new(), None);
                }
                for (construct, destruct) in [(4, 6), (5, 7)] {
                    self.class_call(&name(construct), vec![text()], None);
                    self.class_call(&name(destruct), Vec::new(), None);
                }
                self.class_call(&name(4), vec![text()], None);
                self.class_call(&name(8), Vec::new(), None);
            }
            "positioner" => {
                // `output_all_positions` calls the two slots of the positioner of the runner, which do nothing, and
                // `position_all_gnodes_in_application` (0x814fb0), which does nothing.
                self.class_call(&name(0), Vec::new(), None);
                self.class_call(&name(1), vec![text(), int(0)], None);
            }
            "line_search_minimum" => {
                let x = quadratic_minimum([0.0, 0.5, 2.0], [1.0, 0.25, 1.0]);
                self.backdoor_call(&name(0), Vec::new());
                let out = vec![Value::F64(x.unwrap_or(f64::NAN).into())];
                self.finish_with(&name(0), out, Some(int(i32::from(x.is_some()))));
            }
            "solve_statuses" => self.solve_statuses()?,
            "brent_stepper" => {
                let (low, high) = current_bound([0.25, 0.5, 0.75]);
                self.backdoor_call(&name(0), Vec::new());
                let out = vec![
                    Value::F64(low.unwrap_or(f64::NAN).into()),
                    Value::F64(high.unwrap_or(f64::NAN).into()),
                ];
                self.finish_with(&name(0), out, None);
            }
            _ => {
                return Err(format!(
                    "the C++ class {class} of the original has no port: dcm-cpp does not export it (task C.1fj)"
                ));
            }
        }
        Ok(())
    }
}
