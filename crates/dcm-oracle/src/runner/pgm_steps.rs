//! The steps `pgm_setup` and `pgm` on the original: the PGM interface and the profile manager of the application
//! (refer to [`crate::pgm`]).

use std::collections::BTreeSet;
use std::ffi::{CString, c_void};

use super::{NodePtr, Play, not_done, pointer_value, push};
use crate::calls::Arg;
use crate::frustum::with_session;
use crate::log::{Entry, Value};
use crate::pgm::{self, mock};
use crate::scenario::Shape;

/// The name of the step `pgm` in the error entries.
const OP: &str = "pgm";

/// The slots that erase the node of their first argument: `erase` of a d node, an e node, and a g node.
const ERASE_SLOTS: [usize; 3] = [19, 23, 28];

/// The slot `parametric_discon_data` of the interface (0x8130d0).
const DISCON_DATA: usize = 190;

/// The slot `parametric_n_discons` of the interface (0x813070): the number of the discontinuities of a geometry.
const N_DISCONS: usize = 189;

impl Play<'_> {
    /// The step `pgm_setup`: get the interface, make the profile manager, register it (slot 2), and without
    /// `partitioning` call `DCM2_disable_partitioning`.
    pub(super) fn pgm_setup(&mut self, active: bool, partitioning: bool) {
        const SETUP: &str = "pgm_setup";
        if self.pgm.is_some() {
            not_done(SETUP, "the PGM interface has a profile manager already".to_owned());
            return;
        }
        let Some(enquire) = self.calls.get(pgm::ENQUIRE_INTERFACE) else {
            not_done(
                SETUP,
                format!("the library of the runner does not export {}", pgm::ENQUIRE_INTERFACE),
            );
            return;
        };
        // SAFETY: the first word of the system is its manager (`DCM2_idim_sys_manager *`), and the function has the
        // signature `void *(DCM2_idim_sys_manager *)` (0x8179d0).
        let itf = unsafe {
            let manager = *self.ds.cast::<*mut c_void>();
            let f = std::mem::transmute::<unsafe extern "C" fn(), unsafe extern "C" fn(*mut c_void) -> *mut c_void>(
                enquire,
            );
            self.call("DCM2_idim_sys_manager::enquire_dcm_pgm_interface", Vec::new(), || {
                f(manager)
            })
        };
        self.finish_return(Some(Value::Int(i64::from(!itf.is_null()))), Vec::new());
        if itf.is_null() {
            return;
        }
        let mut manager = mock::Manager::new();
        let object = (&raw mut *manager).cast::<c_void>();
        let name = pgm::call_name(&pgm::SLOTS[2]);
        let words = [pgm::Word::I(object.expose_provenance() as u64)];
        let args = vec![Value::Int(i64::from(active)), Value::Int(i64::from(partitioning))];
        // SAFETY: `itf` is the interface of the active system, and slot 2 takes the profile manager, which lives until
        // the end of the run.
        let returned = self.call(&name, args, || unsafe { pgm::invoke(itf, 2, &words, false) });
        // SAFETY: slot 2 gives an integer.
        let result = returned
            .and_then(|returned| unsafe { pgm::returned_value(pgm::Ret::Byte, returned, &mut |_| Value::Null) });
        self.finish_return(result, Vec::new());
        with_session(|session| {
            session.pgm = Some(mock::State {
                itf,
                active,
                loops: Vec::new(),
                geometry: Vec::new(),
            });
        });
        self.pgm = Some((itf, manager));
        if !partitioning {
            self.backdoor(pgm::DISABLE_PARTITIONING, &[]);
        }
    }

    /// Give the profile manager the loop d nodes and the g nodes of the run, in the sequence of their ids. O(n log n) in
    /// the nodes.
    pub(super) fn sync_pgm(&self) {
        if self.pgm.is_none() {
            return;
        }
        let mut ids: Vec<u32> = self.nodes.keys().copied().collect();
        ids.sort_unstable();
        with_session(|session| {
            let mut loops = Vec::new();
            let mut geometry = Vec::new();
            for id in ids {
                match self.nodes.get(&id) {
                    Some(NodePtr::D(d)) if !d.is_null() && session.model.is_loop(id) => loops.push(d.cast()),
                    Some(NodePtr::G(g)) if !g.is_null() => geometry.push(g.cast()),
                    _ => {}
                }
            }
            if let Some(state) = session.pgm.as_mut() {
                state.loops = loops;
                state.geometry = geometry;
            }
        });
    }

    /// The step `pgm`: the slot `index` of the interface with the arguments `args`. The log gives the inputs, the result,
    /// and the outputs. An output node gets the id of the application pointer of the call, and an erase forgets its
    /// node and each node of an `erased_node` callback of the call. O(n) in the arguments.
    pub(super) fn pgm(&mut self, index: usize, args: &[Arg]) {
        let Some(itf) = self.pgm.as_ref().map(|(itf, _)| *itf) else {
            not_done(OP, "the run has no step pgm_setup before this step".to_owned());
            return;
        };
        let Some(slot) = pgm::find(index).filter(|slot| slot.step) else {
            not_done(OP, format!("the step does not take the slot {index}"));
            return;
        };
        let nodes = &self.nodes;
        let mut node = |id: u32, letter: char| match nodes.get(&id).copied() {
            Some(node) if node.raw().is_null() => Err(format!("the library gave a null node for {id}")),
            Some(node) => {
                let kind = super::node_letter(node);
                let agrees = letter == 'n' || kind == letter || (letter == 'd' && kind == 'r');
                if agrees {
                    Ok(node.raw())
                } else {
                    Err(format!("the node {id} is a node of the kind {kind}, not {letter}"))
                }
            }
            None => Err(format!("the node {id} is not in the system")),
        };
        let journals = &mut self.journals;
        let mut path = |extension: &str| -> Result<CString, String> {
            let path = journals.next_with(extension).map_err(|error| error.to_string())?;
            CString::new(path.to_string_lossy().into_owned())
                .map_err(|_| format!("the path {} has a zero byte", path.display()))
        };
        let prepared = match pgm::prepare(slot, args, &mut node, &mut |pointer| pointer_value(pointer), &mut path) {
            Ok(prepared) => prepared,
            Err(cause) => {
                not_done(OP, cause);
                return;
            }
        };
        let start = with_session(|session| session.entries.len()).unwrap_or_default();
        let double = slot.ret == pgm::Ret::Double;
        // SAFETY: `itf` is the interface of the active system, the row gives the parameters of the slot, and each node
        // of the words is an active node of the system.
        let returned = self.call(&pgm::call_name(slot), prepared.inputs.clone(), || unsafe {
            pgm::invoke(itf, index, prepared.words(), double)
        });
        let Some(returned) = returned else {
            not_done(
                OP,
                format!("the words of the slot {index} do not fit the generic signature"),
            );
            return;
        };
        // SAFETY: a slot with a text result gives a zero-terminated text of the manager.
        let result = unsafe { pgm::returned_value(slot.ret, returned, &mut |pointer| pointer_value(pointer)) };
        let undefined = index == DISCON_DATA && self.discon_index_out_of_range(itf, args);
        match prepared.outputs(&mut |pointer| pointer_value(pointer)) {
            Ok(out) if undefined => self.finish_return(result, vec![Value::Null; out.len()]),
            Ok(out) => self.finish_return(result, out),
            Err(cause) => {
                self.finish_return(result, Vec::new());
                push(Entry::Error {
                    context: OP.to_owned(),
                    text: cause,
                });
            }
        }
        for (letter, id, node) in prepared.nodes() {
            let pointer = match letter {
                'g' => NodePtr::G(node.cast()),
                'e' => NodePtr::E(node.cast()),
                _ => NodePtr::D(node.cast()),
            };
            self.nodes.insert(id, pointer);
        }
        let mut erased: BTreeSet<u32> = with_session(|session| {
            session.entries[start..]
                .iter()
                .filter_map(|entry| match entry {
                    Entry::Callback { name, args, .. } if name == "erased_node" || name == "pgm.25" => {
                        match args.get(2) {
                            Some(Value::App(erased)) => Some(*erased),
                            _ => None,
                        }
                    }
                    _ => None,
                })
                .collect()
        })
        .unwrap_or_default();
        if ERASE_SLOTS.contains(&index)
            && let Some(Arg::Node(id)) = args.first()
        {
            erased.insert(*id);
        }
        // The log forgets the number of each erased node, as the frustum function `erased_node` does: a new node at
        // the same address gets a new number.
        let pointers: Vec<*mut c_void> = erased
            .iter()
            .filter_map(|id| self.nodes.remove(id))
            .map(|node| node.raw())
            .collect();
        with_session(|session| {
            for &pointer in &pointers {
                session.forget(pointer);
            }
            if let Some(reader) = session.values.as_mut() {
                for id in &erased {
                    reader.nodes.remove(id);
                }
            }
        });
    }

    /// `true` if the slot 190 with the arguments `args` asks a spline for a discontinuity outside 1..=n, with n of
    /// the slot 189. O(1) plus the call.
    ///
    /// `DCM2_spline::parametric_discon_data` (0x5dcab0) reads t at the index − 1 of the array of the discontinuities
    /// (+1368) with no bounds test, thus an index 0 reads the heap before the array, and the four outputs (t and the
    /// curve at t) are not defined. The runner asks the original for n with the slot 189, which writes no entry and
    /// calls no callback for a spline.
    fn discon_index_out_of_range(&self, itf: *mut c_void, args: &[Arg]) -> bool {
        let (Some(Arg::Node(id)), Some(Arg::Int(k))) = (args.first(), args.get(1)) else {
            return false;
        };
        let spline = with_session(|session| matches!(session.model.shape(*id), Ok(Shape::Spline(_)))).unwrap_or(false);
        let Some(node) = self.nodes.get(id).copied().filter(|_| spline) else {
            return false;
        };
        // SAFETY: `itf` is the interface of the active system, and `node` is an active g node of it. Slot 189 takes
        // one node and gives an `int`.
        let returned = unsafe {
            pgm::invoke(
                itf,
                N_DISCONS,
                &[pgm::Word::I(node.raw().expose_provenance() as u64)],
                false,
            )
        };
        let n = match returned {
            Some(pgm::Returned::Integer(word)) => word as u32 as i32,
            _ => return false,
        };
        !(1..=n).contains(k)
    }
}
