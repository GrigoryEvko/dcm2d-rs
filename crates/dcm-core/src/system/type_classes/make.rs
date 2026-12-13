//! The make of the type classes in `prune_overconstrained` (notes 124.8), the bond items of slot 210 (notes 124.6),
//! the status, and the erase.
//!
//! # The cases that the port does not have
//!
//! Option 10510 (`FEQUIVALENCE_PROCESSING`) is 1 by default, thus the gate of
//! `update_type_classes_from_constraints` (0x280d90) passes in almost all models. The port makes the classes of the
//! points, the lines, the circles, the patterns, and the relative transform nodes, the scalar classes of the variable g nodes
//! ([`System::make_new_scalar_type_class`]), the internal freedoms of the circles (module
//! `type_classes/internal_freedom.rs`), and the bond items of the plain d nodes and of the rigid stars, with the merges
//! of module `type_classes/merge.rs`. At each other case, the port stops at once with the name of that case
//! ([`System::mark_type_classes_unported`]), except at the cases of [`DEFERRED_MARKS`]. For these cases, `gdb` on the
//! original measured no callback and no change of the graph from the case to the end of the make, except the reads of
//! a part child with no cache. Thus, in a partition with no such part child, the port writes the name of the case into
//! the types tables ([`super::TypesTables::unported`]) and continues the walk. Each reader of the classes then panics
//! with that name (refer to [`super::TypeClasses::assert_complete`]), and a model whose classes the prune does not
//! read gives the same callbacks as the original.

use dcm_frustum::app::Application;

use super::internal_freedom::{constrainable_internal_freedom_type, n_constrainable_internal_freedoms};
use super::{ClassFlavour, FcState, GComp, TcItem, TtStatus, TypeClass};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::model::list::{NodeList, nodes_of};
use crate::system::no_cache::LineRead;
use crate::system::nodes::{Bond, DNode, FixedState, GNode};
use crate::system::star::StarKind;
use crate::system::{Partition, System};

/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// The key of option 10510 (`FEQUIVALENCE_PROCESSING`, 1 by default)
const EQUIVALENCE_PROCESSING: i32 = 10_510;
/// Bit 3 of the g node flag word +492: `effective_fixed_state` (0x5e63a0) and `unmovable` (0x5e6530) read it
const UNMOVABLE_IF_FIXED: u32 = 8;
/// Bit 16 of the d node flag word +296: `DCM2_d_node::drag_construction` (slot 88, 0x281420)
const D_DRAG_CONSTRUCTION: u32 = 0x1_0000;
/// Bit 0 of the d node flag word +296: an identity d node
const D_IDENTITY: u32 = 1;
/// `CSWTCH.1357` (0xbaa300, measured with `gdb` on the file): the count of the sub classes of each geometry type 0
/// thru 27 (`DCM2_g_node::n_sub_classes`, 0xb35f70)
const SUB_CLASS_COUNTS: [usize; 28] = [
    1, 2, 2, 3, 2, 2, 2, 1, 0, 0, 1, 1, 2, 1, 1, 0, 2, 2, 3, 4, 3, 3, 0, 0, 0, 1, 1, 1,
];

/// The starts of the texts of the cases of the make whose mark waits for a reader
/// ([`System::mark_type_classes_unported`]). Each other case stops the port at once.
///
/// Measured with `gdb` on the original (2026-11-28): the probe breaks at the case, then at each callback of the
/// application and at each graph function (the d node constructors, `make_passive` of the d nodes and the r nodes,
/// `set_status` of the d, g, r, and s nodes, `DCM2_d_node::prune`, the three `make_constraint`, and
/// `force_contradicted`), up to the return of the outermost make function (`update_type_classes_from_constraints`
/// 0x280d90, slot 210 0x2802a0, 0x27d0c0, 0x27d350, and `DCM2_internal_freedom_list::prune` 0x65ffb0). The models
/// are the recorded scenarios and the generated models that reach the case:
///
/// - `DCM2_geo_2d::identical` of `DCM2_constrained_geometry::can_be_merged` (0x3033e0): no hit in the eight recorded
///   scenarios and eleven generated models, with the eight COMSOL models with a difference.
/// - `DCM2_geometry::make_equivalent` of `transform_to_coincide` (0x591c80): no hit in `cad_3736_30`. The port has the
///   move of the points, the directions, the lines, the circles, and the ellipses. The mark stays for the other paths
///   of the move ([`super::merge::MAKE_EQUIVALENT_MARK`]).
///
/// The classes of a circular pattern (the type 17, task C.1mi) have a port: [`sub_class`] gives its centre (512) and
/// its pattern class (520).
pub(crate) const DEFERRED_MARKS: [&str; 2] = [
    super::merge::IDENTICAL_GEOMETRIES_MARK,
    super::merge::MAKE_EQUIVALENT_MARK,
];

impl<F: Application> System<F> {
    /// `DCM2_manager_globals::use_type_classes()` (0x62fa30 with the test of the byte in its callers), the gate of the
    /// type classes: the manager globals byte +16 (the t nodes, [`Self::create_t_nodes`]), option 1038100, or option
    /// 10510 above 0. `update_type_classes_from_constraints` (0x280d90) and most prune rules have the three tests
    /// inline. O(1).
    #[must_use]
    pub fn use_type_classes(&self) -> bool {
        let options = &self.globals.options;
        self.create_t_nodes() || options.flag(X2D_BEHAVIOUR) || options.get(EQUIVALENCE_PROCESSING) > 0
    }

    /// The active tt of the global data of `p` (+216). O(1).
    #[must_use]
    pub fn active_tt(&self, p: Id<Partition>) -> u8 {
        u8::try_from(self.partitions[p].global_data.types_table).expect("the tt is 0, 1, or 2")
    }

    /// `DCM2_idimension_system::modify_type_classes()` (0xb32240): the status of the active types tables is 1. O(1).
    #[must_use]
    pub fn modify_type_classes(&self, p: Id<Partition>) -> bool {
        self.type_classes.status(p, self.active_tt(p)) == TtStatus::MODIFY
    }

    /// `DCM2_types_tables::set_status(s)` (0xb35ea0) on the active types tables of `p`. The status of the plan
    /// ([`crate::system::plan::PlanState::types_table_status`]) is the copy of the status of the active tables. O(1).
    pub fn set_types_status(&mut self, p: Id<Partition>, status: TtStatus) {
        let tt = self.active_tt(p);
        self.type_classes.tables.entry((p, tt)).or_default().status = status;
        self.partitions[p].plan.types_table_status = status.0;
    }

    /// A case of the make that the port does not have, in the types tables of `p` and `tt`. O(n) in the g nodes, plus
    /// O(m) for m cases.
    ///
    /// A case of [`DEFERRED_MARKS`] in a partition with no part child that has no cache goes into the tables
    /// ([`Self::write_type_classes_mark`]), and the make continues.
    ///
    /// # Panics
    ///
    /// At each other case: from that case to the end of the make, the original can send a callback or change the
    /// graph, and the port cannot. A part child with no cache (`frustum_reads`) also stops the port, because the
    /// original can read it through the frustum after the case (measured for an ellipse, refer to [`DEFERRED_MARKS`]).
    pub(crate) fn mark_type_classes_unported(&mut self, p: Id<Partition>, tt: u8, reason: impl Into<String>) {
        let reason = reason.into();
        assert!(
            DEFERRED_MARKS.iter().any(|m| reason.starts_with(m)),
            "the make of the type classes stops at {reason}"
        );
        assert!(
            !self.partition_has_part_child_reads(p),
            "the make of the type classes stops at {reason}: a part child with no cache is in the partition, and the \
             original can read it through the frustum after this case"
        );
        self.write_type_classes_mark(p, tt, reason);
    }

    /// Write a case that the port does not have into the types tables of `p` and `tt`, with no check: the first case
    /// goes into [`super::TypesTables::unported`], and each different case goes into [`super::TypesTables::marks`].
    /// [`Self::mark_type_classes_unported`] and the unit tests use it. O(m) for m cases.
    pub(crate) fn write_type_classes_mark(&mut self, p: Id<Partition>, tt: u8, reason: String) {
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        if tables.unported.is_none() {
            tables.unported = Some(reason.clone());
        }
        if !tables.marks.contains(&reason) {
            tables.marks.push(reason.clone());
        }
        if !self.type_classes.census.contains(&reason) {
            self.type_classes.census.push(reason);
        }
    }

    /// `true` if a g node of a list of `p` has the geometry of a part child with no cache
    /// ([`crate::system::nodes::Geometry::frustum_reads`]). O(n) in the g nodes.
    pub(crate) fn partition_has_part_child_reads(&self, p: Id<Partition>) -> bool {
        self.g_nodes.iter().any(|(g, node)| {
            self.geometry(g).frustum_reads && node.links.list_field().and_then(|l| self.owner.get(&l)) == Some(&p)
        })
    }

    /// A case of the direction alignment table of `p` and `tt` that the port does not have. O(1).
    ///
    /// # Panics
    ///
    /// Always. No recorded scenario and no generated model of the profiles `comsol` and `cad` (seeds 0 thru 19999,
    /// size 30) reaches such a case, thus no measure shows that the original does no callback after it.
    /// [`Self::write_alignment_mark`] writes the mark for the unit tests.
    pub(crate) fn mark_alignment_unported(&mut self, p: Id<Partition>, tt: u8, reason: &str) {
        let _ = (p, tt);
        panic!("the make of the direction alignment classes stops at {reason}");
    }

    /// Write a case of the direction alignment table of `p` and `tt` that the port does not have into
    /// [`super::TypesTables::alignment_marks`], with no check. This mark does not stop a reader of the type classes.
    /// O(m) for m cases.
    #[cfg(test)]
    pub(crate) fn write_alignment_mark(&mut self, p: Id<Partition>, tt: u8, reason: &str) {
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        if !tables.alignment_marks.iter().any(|m| m == reason) {
            tables.alignment_marks.push(reason.to_owned());
        }
        if !self.type_classes.census.iter().any(|m| m == reason) {
            self.type_classes.census.push(reason.to_owned());
        }
    }

    /// `DCM2_idimension_system::initialise_type_classes(tt, a1, a2)` (0x280fc0, decompiled line 415 of
    /// `prune_overconstrained`): the global data +216 becomes `tt`, then [`Self::update_type_classes_from_constraints`].
    /// O(n + d) for n nodes and d d nodes.
    pub fn initialise_type_classes(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        a1: Id<NodeList<DNode>>,
        a2: Id<NodeList<DNode>>,
    ) {
        self.partitions[p].global_data.types_table = i32::from(tt);
        self.update_type_classes_from_constraints(p, a1, a2);
    }

    /// `DCM2_idimension_system::update_type_classes_from_constraints(a1, a2)` (0x280d90). O(n + d) for n nodes and d
    /// d nodes.
    ///
    /// With [`Self::use_type_classes`] and a node in `unknown_list`:
    ///
    /// 1. `set_status(1)` on the active types tables.
    /// 2. The classes of `unknown_list` ([`Self::create_new_type_classes_of_list`]), then
    ///    `merge_implicit_equivalents` ([`Self::merge_implicit_equivalents`]).
    /// 3. Slot 210 on the d nodes of `dimension_list`, of the list +2912 (`auto_dimension_list`), of
    ///    `system_dimension_list`, of `a1`, and of `a2` ([`Self::update_type_classes_of_d_list`]).
    ///    `update_alignment_classes_for_x2d(a1)` (0x27e330) between the second and the third list does no work,
    ///    because the partition object +3280 is null in the port.
    /// 4. `DCM2_internal_freedom_list::merge` (0x660050, [`Self::merge_internal_freedom_list`]) and
    ///    `merge_dependent_classes` (0x280d00, [`Self::merge_dependent_classes`]), then `detect_contradicted_directions` (0x27f0f0,
    ///    `detect_contradicted_directions` of the port: the object at the system +3280 is null), then
    ///    `complete_local_tables(a1)` (0x965010) of each set of `unknown_list` (the module `type_classes/local.rs`),
    ///    then `tidy_perpendiculars` (0xb35b00,
    ///    `tidy_perpendiculars_of_table` of the port) on the table of the index 0. An error of `detect` or `tidy`
    ///    marks the tables.
    pub fn update_type_classes_from_constraints(
        &mut self,
        p: Id<Partition>,
        a1: Id<NodeList<DNode>>,
        a2: Id<NodeList<DNode>>,
    ) {
        let unknown = self.partitions[p].unknown;
        if !self.use_type_classes() || self.g_lists[unknown].is_empty() {
            return;
        }
        let tt = self.active_tt(p);
        self.set_types_status(p, TtStatus::MODIFY);
        self.create_new_type_classes_of_list(p, unknown, tt);
        self.merge_implicit_equivalents(p);
        let lists = [
            self.partitions[p].dimensions,
            self.partitions[p].auto_dimensions,
            self.partitions[p].system_dimensions,
            a1,
            a2,
        ];
        for list in lists {
            self.update_type_classes_of_d_list(p, list);
        }
        if let Err(reason) = self.merge_internal_freedom_list(p, tt) {
            self.mark_type_classes_unported(p, tt, reason);
        }
        self.merge_dependent_classes(p, tt);
        if let Err(reason) = self.detect_contradicted_directions(p, tt) {
            self.mark_type_classes_unported(p, tt, reason);
        }
        self.complete_local_tables_of_unknown(p, a1);
        if let Err(reason) = self.tidy_perpendiculars_of_table(p, tt) {
            self.mark_type_classes_unported(p, tt, reason);
        }
    }

    /// `DCM2_g_node_list::create_new_type_classes(tt)` (0x27e640): for each node of the list from the head whose slot
    /// 114 ([`Self::radius_only`]) is `false`, [`Self::create_new_type_classes_of_node`], and then the same function on
    /// the member list of a set (slot 26). O(n) for n nodes and members, plus the classes.
    pub fn create_new_type_classes_of_list(&mut self, p: Id<Partition>, list: Id<NodeList<GNode>>, tt: u8) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.radius_only(g) {
                continue;
            }
            self.create_new_type_classes_of_node(p, g, tt);
            if let Some(data) = self.g_nodes[g].app_set.as_deref() {
                let members = data.members;
                self.create_new_type_classes_of_list(p, members, tt);
            }
        }
    }

    /// `DCM2_g_node::create_new_type_classes(tt)` (0xb395d0) with `DCM2_g_type_class_data::create_new_type_classes`
    /// (0xb392e0). O(k) for k components.
    ///
    /// With the status 1 or 2 of the active tables, each sub class of the geometry type ([`sub_class`]) gets a new
    /// class with the node as its only member ([`Self::make_new_type_class`]). A directed node (lines, ellipses,
    /// splines, conics, and parametrics, `DCM2_g_node::directed` 0x591320) then gets a direction alignment class
    /// (`make_new_direction_alignment_class`, 0x3b8de0). Then, with each status, each constrainable internal freedom i
    /// (`n_constrainable_internal_freedoms`, `CSWTCH.638`: one for a circle and a pattern, two for an ellipse and the
    /// type 25) gets `verify_equal_intf_node(constrainable_internal_freedom_type(i), tt)`
    /// ([`Self::verify_equal_intf_node`]). An error of that function marks the types tables. A sub class that the port
    /// does not have marks the tables, and the function stops there.
    pub fn create_new_type_classes_of_node(&mut self, p: Id<Partition>, g: Id<GNode>, tt: u8) {
        // Slot 41 (`verify_g_type_class_data`) of the equal sizes of the equal derivatives is the empty base function
        // of `DCM2_equal_size` (0x6158a0): their type class data +440 stays null, and 0xb395d0 does not call
        // `DCM2_g_type_class_data::create_new_type_classes`. Only a `DCM2_equal_dist` (0x6158b0) and a size of the
        // application make the data.
        let no_data = self.g_nodes[g]
            .equal_size
            .as_deref()
            .is_some_and(|es| es.kind.derivative_scalar() || es.kind.derivative_vector());
        if !no_data
            && self.type_classes.status(p, tt).classes_exist()
            && !self.create_new_type_classes_of_data(p, g, tt)
        {
            return;
        }
        let kind = self.geometry(g).kind;
        for i in 0..n_constrainable_internal_freedoms(kind) {
            let dim = constrainable_internal_freedom_type(kind, i);
            if let Err(reason) = self.verify_equal_intf_node(p, g, dim, tt) {
                self.mark_type_classes_unported(p, tt, reason);
            }
        }
    }

    /// `DCM2_g_type_class_data::create_new_type_classes(tt)` (0xb392e0) with the status 1 or 2: the classes of the sub
    /// classes, and the direction alignment class of a directed node. The result is `false` after the mark of a sub
    /// class that the port does not have. O(k) for k components.
    fn create_new_type_classes_of_data(&mut self, p: Id<Partition>, g: Id<GNode>, tt: u8) -> bool {
        let kind = self.geometry(g).kind;
        for i in 0..n_sub_classes(kind) {
            match sub_class(kind, i) {
                // `DCM2_vec_2d_value_g_node::verify_g_type_class_data` (0x615aa0) makes a `DCM2_vec_2d_type_class_data`
                // (vtable 0xd96278), whose slot 4 is 0x614c20.
                Some(comp) if comp == GComp::VECTOR && self.value_node(g).is_some() => {
                    self.make_new_vector_type_class(p, g, comp, tt);
                }
                // Slot 4 of the type class data of a variable g node (the vtable 0xd961d8) is 0x614b40. A size of the
                // application gets the same type class data (`DCM2_equal_dist::verify_g_type_class_data`, 0x6158b0).
                // `DCM2_t_node::verify_g_type_class_data` (0x615960) makes the same type class data (the vtable
                // 0xd961d8) with the scalar type 2.
                // `DCM2_scalar_value_g_node::verify_g_type_class_data` (0x615a00) of a value g node makes the same type
                // class data with its scalar type (slot 335).
                Some(comp)
                    if self.is_variable_g(g)
                        || self.is_external_equal_dist(g)
                        || self.is_equal_dist(g)
                        || self.g_nodes[g].t_node.is_some()
                        || self.g_nodes[g].value_node.is_some() =>
                {
                    self.make_new_scalar_type_class(p, g, comp, tt);
                }
                Some(comp) => self.make_new_type_class(p, g, comp, tt),
                None => {
                    self.mark_type_classes_unported(
                        p,
                        tt,
                        format!(
                            "the type classes of the geometry type {} (DCM2_g_type_class_data::create_new_type_classes, \
                             0xb392e0, task B.5, part t)",
                            kind.0
                        ),
                    );
                    return false;
                }
            }
        }
        if self.directed(g) {
            self.make_new_direction_alignment_class(p, g, tt);
        }
        true
    }

    /// `DCM2_geometry_type_class_data::make_new_type_class(c)` (0x614a70, slot 4), with the class constructor
    /// (0xb32570) and the type node constructor (0xb32440). O(1).
    ///
    /// The class goes to the tail of the table of `c` and takes the next number of the table. The type node puts
    /// itself into the record of `g`. Then `effective_fixed_state(g)` selects slot 44 (`set_fixed_excitation`) for 0,
    /// slot 45 (`set_frozen_excitation`) for 1, and the tail of the type node list for 2: the class has one member,
    /// thus the tail does not change the list.
    pub fn make_new_type_class(&mut self, p: Id<Partition>, g: Id<GNode>, comp: GComp, tt: u8) {
        let index = comp.index().expect("each sub class has a types table");
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        tables.last_numbers[index] += 1;
        let number = tables.last_numbers[index];
        let class = self.type_classes.classes.insert(TypeClass {
            flavour: if comp == GComp::DIRECTION {
                ClassFlavour::Dir
            } else {
                ClassFlavour::Pos
            },
            partition: p,
            tt,
            index,
            number,
            members: vec![g],
            items: Vec::new(),
            active_items: 0,
            state: FcState::Free,
            constrained_geometry: None,
            solved: None,
            scalar_value: None,
            vector_value: None,
            perpendicular: None,
        });
        self.type_classes.tables.entry((p, tt)).or_default().classes[index].push(class);
        self.type_classes.type_nodes.insert((g, tt, index), class);
        match self.effective_fixed_state(g) {
            0 => self.set_excitation(class, g, FcState::Fixed),
            1 => self.set_excitation(class, g, FcState::Frozen),
            _ => {}
        }
    }

    /// `DCM2_scalar_type_class_data::make_new_type_class(c)` (0x614b40, slot 4 of the type class data of a variable g
    /// node), with the class constructor (0xb39f70) and the type node constructor (0xb32440). O(1).
    ///
    /// The `DCM2_scalar_type_class` gets the scalar type of the node (slot 335, [`Self::variable_scalar_type`]) and a
    /// `DCM2_constrained_value` (0x303850) with the state 0. The class goes to the tail of the table of `c` and takes
    /// the next number of the table, as in [`Self::make_new_type_class`]. Slot 279 (`DCM2_g_node::t_node`) gives null,
    /// because the port has no t node, thus `inform_value` (0xb3a0a0) does not run. Then the type node puts itself
    /// into the record of `g`, and `effective_fixed_state(g)` 2 puts it at the tail of the type node list: the class
    /// has one member, thus the tail does not change the list.
    ///
    /// Measured with `gdb` in `x2_comsol_fillet` (three prunes, the tt 0): the two public variables of the DISTANCE 61
    /// and 62 (+140 = 2, +492 = 0) get the type class data 0xd961d8, whose slot 4 is 0x614b40.
    /// `DCM2_geometry_type_class_data::make_new_type_class` (0x614a70) does not run for them. In each prune, the class
    /// constructor gets the scalar type 0 and the table 0x40000 with the last numbers 0 and 1, and `inform_value` does
    /// not run.
    ///
    /// A fixed or frozen variable (`effective_fixed_state` 0 or 1) calls `DCM2_scalar_type_class::set_fixed_excitation`
    /// (0xb3d6c0) or `set_frozen_excitation` (0xb3d7b0), refer to [`Self::set_scalar_excitation`].
    pub fn make_new_scalar_type_class(&mut self, p: Id<Partition>, g: Id<GNode>, comp: GComp, tt: u8) {
        let index = comp.index().expect("each sub class has a types table");
        let scalar_type = self.variable_scalar_type(g);
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        tables.last_numbers[index] += 1;
        let number = tables.last_numbers[index];
        let class = self.type_classes.classes.insert(TypeClass {
            flavour: ClassFlavour::Scalar(scalar_type),
            partition: p,
            tt,
            index,
            number,
            members: vec![g],
            items: Vec::new(),
            active_items: 0,
            state: FcState::Free,
            constrained_geometry: None,
            solved: None,
            scalar_value: None,
            vector_value: None,
            perpendicular: None,
        });
        self.type_classes.tables.entry((p, tt)).or_default().classes[index].push(class);
        self.type_classes.type_nodes.insert((g, tt, index), class);
        match self.effective_fixed_state(g) {
            0 => self.set_scalar_excitation(class, g, FcState::Fixed),
            1 => self.set_scalar_excitation(class, g, FcState::Frozen),
            _ => {}
        }
    }

    /// `DCM2_scalar_type_class::set_fixed_excitation(g)` (0xb3d6c0) for `state` 3, and `set_frozen_excitation(g)`
    /// (0xb3d7b0) for `state` 4. O(1).
    ///
    /// The two functions make a `DCM2_constrained_value` (0x303b50) of the value (slot 336, `scalar_value`) and the
    /// scalar type (slot 335) of `g` with the state 3. The frozen function then sets the state 4
    /// (`DCM2_constrained_freedom::set_fcs_from(1)`). `DCM2_constrained_freedom::merge` (0x305220) merges it into the
    /// constrained value of the class (`DCM2_constrained_value::merge`, 0x304250): the class has the state 0 here,
    /// thus the class copies the value. Slot 336 of a variable g node is `DCM2_variable_g_node::scalar_value`
    /// (0x287c90), thus `value()` (0xb7d720) in the present apply state. Slot 336 of a size is
    /// `DCM2_equal_dist::scalar_value` (0x489d40), thus slot 377 of the size ([`Self::equal_scalar_size`]).
    ///
    /// # Panics
    ///
    /// For a class with a state that is not 0 (only a merge gives a class with more members), and for the panics of
    /// [`Self::equal_scalar_size`].
    pub fn set_scalar_excitation(&mut self, class: Id<TypeClass>, g: Id<GNode>, state: FcState) {
        let value = if self.is_variable_g(g) {
            self.variable_g_value_in(g, self.globals.apply_state)
        } else if let Some(t) = self.g_nodes[g].t_node.as_deref() {
            // `DCM2_t_node::scalar_value` (0x769250): slot 382, `DCM2_t_node::value` (0xafde80), the value of the
            // scalar freedom in the apply state.
            crate::model::scalar_freedom::value(t.start, &t.transforms, self.globals.apply_state)
        } else if self.g_nodes[g].value_node.is_some() {
            // Slot 336 of a scalar value (0x31f1f0): slot 380, `DCM2_scalar_value_g_node::value` (0x952cb0).
            self.scalar_value_of(g)
        } else {
            self.equal_scalar_size(g)
        };
        let c = &mut self.type_classes.classes[class];
        assert!(
            c.state == FcState::Free,
            "DCM2_constrained_value::merge (0x304250) of a scalar class with the state {:?} in set_fixed_excitation \
             (0xb3d6c0) is not measured",
            c.state
        );
        c.state = state;
        c.constrained_geometry = Some(g);
        c.scalar_value = Some([value; 3]);
    }

    /// The constructor of `DCM2_type_node(globals, class, g)` (0xb32440) for the node `g` of a split child that joins
    /// the class `class` of its parent. `owner` names the constructor of the child for the stop. O(m) in the members of
    /// the class.
    ///
    /// The type node goes to the head of the member list of the class (`DCM2_node` with the list +72 of the class),
    /// and puts itself into the record of `g` with the tt (+24) and the mask (+44) of the class (slot 331,
    /// `set_type_node`). Then `effective_fixed_state(g)` selects: 2 moves the type node to the tail. Each other state
    /// than 0, 1, and 2 does nothing.
    ///
    /// # Panics
    ///
    /// For the effective fixed states 0 and 1: slot 44 (`set_fixed_excitation`) or slot 45 (`set_frozen_excitation`)
    /// of a class that can have other members comes with task G.7.
    pub(crate) fn new_type_node(&mut self, class: Id<TypeClass>, g: Id<GNode>, owner: &str) {
        let (tt, index) = {
            let c = &self.type_classes.classes[class];
            (c.tt, c.index)
        };
        self.type_classes.classes[class].members.insert(0, g);
        self.type_classes.type_nodes.insert((g, tt, index), class);
        match self.effective_fixed_state(g) {
            state @ (0 | 1) => panic!(
                "the excitation of the type node (0xb32440) of {owner} with the fixed state {state} comes with task \
                 G.7"
            ),
            2 => {
                let members = &mut self.type_classes.classes[class].members;
                let node = members.remove(0);
                members.push(node);
            }
            _ => {}
        }
    }

    /// `DCM2_variable_g_node::scalar_type()` (slot 335, 0x287bd0): the kind +556 of a variable g node. A public
    /// variable keeps it ([`crate::system::variables::PublicVariable::kind`]). The variable of a chain has a DISTANCE
    /// with no angle, thus its constructor (0xb7db30) writes 2·(type == 46), which is 0. A size of the application
    /// (`DCM2_equal_dist::scalar_type`, 0x489d50, slot 335 of the vtable 0xdce8e0) gives 0. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a variable g node or a size.
    #[must_use]
    pub fn variable_scalar_type(&self, g: Id<GNode>) -> i32 {
        // `DCM2_equal_dist::scalar_type` (0x489d50) gives 0, as the size of the application.
        if self.is_external_equal_dist(g) || self.is_equal_dist(g) {
            return 0;
        }
        let node = &self.g_nodes[g];
        if node.t_node.is_some() {
            // `DCM2_t_node::scalar_type` (0xb049c0).
            return 2;
        }
        if let Some(value) = node.value_node.as_deref() {
            // `DCM2_t_value_g_node::scalar_type` (0xb30140) gives 2. `DCM2_scalar_value_g_node::scalar_type`
            // (0x9529a0): the dimension type 73 gives 1, the types 74 and 75 give 0, and each other type 3.
            return match (value.kind, value.dimension_type.0) {
                (crate::system::value_nodes::ValueKind::T, _) => 2,
                (_, 73) => 1,
                (_, 74 | 75) => 0,
                _ => 3,
            };
        }
        if let Some(rho) = node.rho_variable.as_deref() {
            // The constructor of a rho variable (0xb7da80 from 0x92cd90) writes 3.
            return rho.kind;
        }
        match (&node.public_variable, &node.variable) {
            (Some(public), _) => public.kind,
            (None, Some(chain)) => 2 * i32::from(self.d_nodes[chain.d_node].kind.0 == 46),
            (None, None) => panic!("the scalar type (0x287bd0) of a node that is not a variable g node"),
        }
    }

    /// `DCM2_g_node::effective_fixed_state()` (0x5e63a0). O(1), plus slot 94 ([`Self::unmovable`]).
    ///
    /// For a node of a partition list, the slots 7 (`owning_set`) and 10 of the list give null. Then with bit 3 of
    /// +492 the state s is 2, else s is +140 of the node, and a frozen node (s = 1) gives 1.
    ///
    /// For a member of a set ([`Self::my_set`]), s is +140 of the set, and +140 of the member selects:
    ///
    /// - 1 (frozen): bit 31 of +488 gives s = 0. Else a set that is not free gives 1, and a free set gives s = 2.
    /// - 2 (free): a frozen set gives 1. Each other s stays.
    /// - Each other state: s is 0 for a fixed member, else 2.
    ///
    /// Then an unmovable node (slot 94) gives 0, and each other node gives s.
    #[must_use]
    pub fn effective_fixed_state(&self, g: Id<GNode>) -> i32 {
        let node = &self.g_nodes[g];
        let own = node.fixed.0;
        let state = match self.my_set(g) {
            None if node.flags_492 & UNMOVABLE_IF_FIXED != 0 => 2,
            None => {
                if own == 1 {
                    return 1;
                }
                own
            }
            Some(set) => {
                let s = self.g_nodes[set].fixed.0;
                match own {
                    1 if node.flags & 0x8000_0000 != 0 => 0,
                    1 if s != 2 => return 1,
                    1 => 2,
                    2 if s == 1 => return 1,
                    2 => s,
                    _ => 2 * i32::from(own != 0),
                }
            }
        };
        if self.unmovable(g) { 0 } else { state }
    }

    /// `DCM2_type_class::set_fixed_excitation(g)` (0xb3d360) for `state` 3, and `set_frozen_excitation(g)` (0xb3d440)
    /// for `state` 4. O(1).
    ///
    /// The `DCM2_constrained_geometry` constructor (0x302ca0) copies the geometry of `g` with the component of the
    /// class: it reads the geometry. For a part child with no cache, these reads send callbacks
    /// ([`Self::fixed_excitation_reads`]). Then `DCM2_constrained_freedom::merge` (0x305220) merges the states: the
    /// class has the state 0 here, thus the result is `state`, and the class keeps the copy of the geometry of `g`.
    ///
    /// # Panics
    ///
    /// For a class with a state that is not 0: the merge of two fixed geometries compares them
    /// (`DCM2_constrained_geometry::merge`, 0x303020), which the port does not have. This occurs only after a merge of
    /// two classes, which marks the tables first.
    pub fn set_excitation(&mut self, class: Id<TypeClass>, g: Id<GNode>, state: FcState) {
        let kind = self.type_classes.classes[class].kind();
        self.fixed_excitation_reads(g, kind);
        let c = &mut self.type_classes.classes[class];
        assert!(
            c.state == FcState::Free,
            "DCM2_constrained_geometry::merge (0x303020) of a class with the state {:?} comes with task B.5, part t",
            c.state
        );
        c.state = c.state.merge(state);
        c.constrained_geometry = Some(g);
        c.solved = None;
    }

    /// The reads of the `DCM2_constrained_geometry` constructor (0x302ca0) of a class of the kind `comp` for a part
    /// child with no cache. O(1).
    ///
    /// `DCM2_geo_2d::make_from` (0x56b4c0) reads the copy three times: `direction(true, true)` (0x56bcbd) for the
    /// kind 1, and `line_base_point` (0x56baa1) then `line_direction` (0x56bac0) for the kind 1025. The probe of
    /// `no_cache.rs` measures these 9 reads for a fixed line. The other nodes have a cache: no callback.
    ///
    /// # Panics
    ///
    /// For a part child that is not a fixed line: the reads of that shape are not measured (task K.3).
    pub fn fixed_excitation_reads(&self, g: Id<GNode>, comp: GComp) {
        if !self.geometry(g).frustum_reads {
            return;
        }
        let line = self.geometry(g).kind == GeometryKind::LINE && self.g_nodes[g].fixed == FixedState::FIXED;
        assert!(
            line && matches!(comp, GComp::DIRECTION | GComp::LINE),
            "the reads of set_fixed_excitation (0xb3d360) for a part child that is not a fixed line: task K.3"
        );
        for _ in 0..3 {
            let reads: &[LineRead] = if comp == GComp::DIRECTION {
                &[LineRead::Direction]
            } else {
                &[LineRead::Point, LineRead::Direction]
            };
            self.record_line_reads(g, reads);
        }
    }

    /// `DCM2_g_node_list::merge_implicit_equivalents()` (0x27e6b0) on `unknown_list`, as far as the port has it. O(n).
    ///
    /// An offset node (its root, slot 13 of the node data, is a different node) joins the classes of its root (the
    /// decompiled lines 64 thru 87), for each of the offset types 18 thru 21. A split child of an offset node marks the
    /// tables. Two or more fixed relative transform
    /// nodes (the type 26 with +140 = 0, whose classes `can_be_merged`) also mark the tables. A list with no such node
    /// gets no change.
    pub fn merge_implicit_equivalents(&mut self, p: Id<Partition>) {
        let tt = self.active_tt(p);
        let mut fixed_transforms = 0;
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            let kind = self.geometry(g).kind;
            let offset = (18..=21).contains(&kind.0);
            if offset && self.g_nodes[g].original.is_none() {
                self.merge_offset_type_classes(p, g, tt);
            } else if offset {
                self.mark_type_classes_unported(
                    p,
                    tt,
                    "merge_implicit_equivalents (0x27e6b0) of an offset geometry (task B.5, part t)",
                );
            }
            if kind == GeometryKind::RELATIVE_TRANSFORM && self.g_nodes[g].fixed == FixedState::FIXED {
                fixed_transforms += 1;
            }
        }
        if fixed_transforms > 1 {
            self.mark_type_classes_unported(
                p,
                tt,
                "merge_implicit_equivalents (0x27e6b0) of two fixed relative transform nodes (task B.5, part t)",
            );
        }
    }

    /// The offset branch of `merge_implicit_equivalents` (0x27e6b0, decompiled lines 64 thru 87) for the offset node
    /// `g` with the root `b` (slot 13 of the node data). Slot 35 (`include`) of each class of `b` takes the class of
    /// `g` of the same component (`type_class`, slot 334), in this sequence: the position (512) if the component of the
    /// type of `g` (`DCM2_g_component`) has the bit 0x200 (647 of the type 19 has it, and 8321, 4481, and 16513 of the
    /// types 18, 20, and 21 do not), the direction (1), then the direction alignment class
    /// (`DCM2_direction_alignment_class::include(.., 0)`), and last the class of the component of the type of `b`
    /// (`DCM2_g_component(type of b)`, 519 for an ellipse, 16385 for a spline). O(m + b) for m members and b items.
    ///
    /// A missing class, or a case of the include that the port does not have, marks the tables.
    fn merge_offset_type_classes(&mut self, p: Id<Partition>, g: Id<GNode>, tt: u8) {
        let b = self.offset_root(g);
        if b == g {
            return;
        }
        let include = |s: &mut Self, comp: GComp| {
            let this = s.type_classes.type_class_unchecked(b, comp, tt);
            let a1 = s.type_classes.type_class_unchecked(g, comp, tt);
            let result = match (this, a1) {
                (Some(this), Some(a1)) => s.include_type_class(this, a1),
                _ => Err(format!(
                    "merge_implicit_equivalents (0x27e6b0) of an offset node with no class of the component {} \
                     (task B.5, part t)",
                    comp.0
                )),
            };
            if let Err(reason) = result {
                s.mark_type_classes_unported(p, tt, reason);
            }
        };
        if GComp::of_kind(self.geometry(g).kind).0 & GComp::POSITION.0 != 0 {
            include(self, GComp::POSITION);
        }
        include(self, GComp::DIRECTION);
        match (self.alignment_node(p, tt, b), self.alignment_node(p, tt, g)) {
            (Some(this), Some(a1)) => {
                let _ = self.include_alignment_class(p, tt, this.class, a1.class, 0);
            }
            _ => self.mark_type_classes_unported(
                p,
                tt,
                "merge_implicit_equivalents (0x27e6b0) of an offset node with no direction alignment class (task B.5, \
                 part t)",
            ),
        }
        let base_comp = GComp::of_kind(self.geometry(b).kind);
        include(self, base_comp);
    }

    /// `DCM2_d_node_list::update_type_classes(false, true)` (0x27e4f0). O(d) for d d nodes, plus slot 210.
    ///
    /// For each d node from the head: slot 263 (`within_set`) is `false` in a partition with no set (a set marks the
    /// tables in [`Self::create_new_type_classes_of_list`]). A d node for which
    /// [`Self::a_trans_only_line_bond`] (0x412c30) gives `true` goes to the next node: the d node is the
    /// translation-only line bond (`DCM2_g_node::trans_only_line_bond(true)`, 0x42fe00) of its dragged first
    /// geometry, or of the dragged original set of that geometry (`my_original_set`, 0x5e3d20). The bond is a PARALLEL
    /// of the translation-only line of the drag data (+328 → +24), which only `make_trans_only_line` (0x4325c0)
    /// writes. The port has no set ([`Self::my_set`]). Measured with `gdb`: 0x412c30 gives 0 in each of its calls in
    /// `cad_3089_30` (19 calls),
    /// `cad_2088_30` (252), `cad_1981_30` (49), `cad_10488_30` (40), `c8_fillet` (18), `c8_polygon` (52),
    /// `c8_over_defined` (17), and `j3_c8_drag_journal` (12). A passive d node (the two bonds +52 = 1) and a resolved
    /// d node (`DCM2_s_node::resolved`, 0x9d6ff0) go to the next node. The others get slot 210
    /// ([`Self::update_type_classes_of_d`]).
    pub fn update_type_classes_of_d_list(&mut self, p: Id<Partition>, list: Id<NodeList<DNode>>) {
        for d in nodes_of(&self.d_nodes, &self.d_lists, list) {
            let [h1, h2] = self.d_nodes[d].bonds;
            if self.a_trans_only_line_bond(d)
                || (self.bonds[h1].passive && self.bonds[h2].passive)
                || self.d_resolved(d)
            {
                continue;
            }
            self.update_type_classes_of_d(p, d);
        }
    }

    /// Slot 210 (`update_type_classes(false, true)`) of a d node: [`Self::update_type_classes_of_rigid_star_d`] for a
    /// star d node of a rigid star (0x27d350), [`Self::update_type_classes_of_plain_d`] for the other d nodes
    /// (0x2802a0), and [`Self::update_type_classes_of_star_d`] for a star d node of a midpoint, of a t star, or of a
    /// tcl star (0x27d0c0).
    /// O(b) for b bond items of a class.
    pub fn update_type_classes_of_d(&mut self, p: Id<Partition>, d: Id<DNode>) {
        // Slot 210 of `DCM2_application_equal_t_node` (0xaf7b40) and of `DCM2_t_equal_derivative_d_node` (0xaf74e0) is
        // empty.
        let node = &self.d_nodes[d];
        if node.app_equal_t.is_some()
            || node
                .t_d
                .is_some_and(|c| c.kind == crate::system::t_nodes::TDKind::EqualDerivative)
        {
            return;
        }
        let Some(star) = self.star_of_d(d) else {
            self.update_type_classes_of_plain_d(p, d);
            return;
        };
        let kind = self.g_nodes[star].star.as_ref().map(|data| data.kind);
        // Slot 210 of `DCM2_t_star_d_node` (vtable 0xe2c678) and of `DCM2_tcl_star_d_node` (vtable 0xe21618) is also
        // 0x27d0c0 (read with `gdb` on the file).
        if matches!(kind, Some(StarKind::Midpoint | StarKind::T | StarKind::TCurveLength)) {
            self.update_type_classes_of_star_d(p, d, star);
            return;
        }
        if kind == Some(StarKind::Ted) {
            // Slot 210 of `DCM2_ted_star_d_node` (0xaf3ce0).
            self.update_type_classes_of_ted_star_d(p, d, star);
            return;
        }
        self.update_type_classes_of_rigid_star_d(p, d, star);
    }

    /// `DCM2_star_d_node::update_type_classes(a1, a2)` (0x27d0c0) of a star d node of a midpoint star. O(b) for b
    /// bond items of a class.
    ///
    /// Only for the first star d node (star +528), if the type bits (+28) of the g node of its first bond and of
    /// goth have a bit of 0xF047F, and if the component of the g node of the first bond of the third star d node is
    /// not a scalar (0x40000) or a 2D vector (0x80000). Then, with [`Self::modify_type_classes`]:
    /// `verify_h_type_class_data` of the first bonds of the three star d nodes, and the classes of the full
    /// components of gact and goth (`DCM2_g_node::type_class()`, 0xb37290, with `g_comp`). If the two classes exist,
    /// two `DCM2_tc_star_h_node` items (0xb39e40) go to the heads of the bond lists of the two classes, for the first
    /// bonds of the first and of the second star d node. Each constructor keeps its item in its bond
    /// (`DCM2_h_node::set_tc_h_node`), the items point to each other (+80), and they keep the g node of the first bond
    /// of the third star d node (+112).
    pub fn update_type_classes_of_star_d(&mut self, p: Id<Partition>, d: Id<DNode>, star: Id<GNode>) {
        const STAR_TYPE_BITS: u32 = 0xF_047F;
        let star_d = self.g_nodes[star].star.as_ref().map(|data| data.d_nodes);
        let Some([Some(d1), Some(d2), Some(d3)]) = star_d else {
            return;
        };
        if d1 != d {
            return;
        }
        let (h1, h2, h3) = (
            self.d_nodes[d1].bonds[0],
            self.d_nodes[d2].bonds[0],
            self.d_nodes[d3].bonds[0],
        );
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let hub = self.bonds[h3].g_node;
        let hub_comp = GComp::of_kind(self.geometry(hub).kind);
        if self.geometry(self.bonds[h1].g_node).type_bit & STAR_TYPE_BITS == 0
            || self.geometry(goth).type_bit & STAR_TYPE_BITS == 0
            || hub_comp == GComp::SCALAR
            || hub_comp == GComp(0x8_0000)
            || !self.modify_type_classes(p)
        {
            return;
        }
        let tt = self.active_tt(p);
        for h in [h1, h2, h3] {
            self.verify_h_type_class_data(h);
        }
        let (Some(t1), Some(t2)) = (
            self.type_classes
                .type_class_unchecked(gact, GComp::of_kind(self.geometry(gact).kind), tt),
            self.type_classes
                .type_class_unchecked(goth, GComp::of_kind(self.geometry(goth).kind), tt),
        ) else {
            return;
        };
        let a = self.insert_tc_item(t1, h1, Some(hub));
        self.type_classes.bond_items.insert((h1, tt), a);
        let b = self.insert_tc_item(t2, h2, Some(hub));
        self.type_classes.bond_items.insert((h2, tt), b);
        self.type_classes.items[a].partner = Some(b);
        self.type_classes.items[b].partner = Some(a);
    }

    /// `DCM2_rigid_star_d_node::update_type_classes(a1, a2)` (0x27d350). O(s) for s sub classes.
    ///
    /// Only for the first star d node (star +528) and with [`Self::modify_type_classes`]: for each sub class s of
    /// gact with `(s & g_comp(star)) == s` ([`Self::rigid_star_g_comp`]), if gact and goth have a class for s, two
    /// `DCM2_tc_rigid_star_h_node` items (0xb39ed0) go to the heads of the bond lists of the two classes, for the
    /// first bonds of the first and of the second star d node. They point to each other (+80), and they keep the g
    /// node of the first bond of the third star d node.
    pub fn update_type_classes_of_rigid_star_d(&mut self, p: Id<Partition>, d: Id<DNode>, star: Id<GNode>) {
        let star_d = self.g_nodes[star].star.as_ref().map(|data| data.d_nodes);
        let Some([Some(d1), Some(d2), Some(d3)]) = star_d else {
            return;
        };
        if d1 != d || !self.modify_type_classes(p) {
            return;
        }
        let tt = self.active_tt(p);
        for star_d in [d1, d2, d3] {
            self.verify_h_type_class_data(self.d_nodes[star_d].bonds[0]);
        }
        let hub = self.star_third_node(star);
        let c = self.rigid_star_g_comp(star);
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let (h1, h2) = (self.d_nodes[d1].bonds[0], self.d_nodes[d2].bonds[0]);
        let kind = self.geometry(gact).kind;
        for i in 0..n_sub_classes(kind) {
            let Some(s) = sub_class(kind, i) else {
                self.mark_type_classes_unported(
                    p,
                    tt,
                    format!(
                        "DCM2_g_node::sub_class (0xb35fa0) of the geometry type {} in \
                         DCM2_rigid_star_d_node::update_type_classes (0x27d350, task B.5, part t)",
                        kind.0
                    ),
                );
                return;
            };
            if !c.has_sub_component(s) {
                continue;
            }
            let (Some(t1), Some(t2)) = (
                self.type_classes.type_class_unchecked(gact, s, tt),
                self.type_classes.type_class_unchecked(goth, s, tt),
            ) else {
                continue;
            };
            let a = self.insert_tc_item(t1, h1, Some(hub));
            let b = self.insert_tc_item(t2, h2, Some(hub));
            self.type_classes.items[a].partner = Some(b);
            self.type_classes.items[b].partner = Some(a);
        }
    }

    /// `DCM2_d_node::update_type_classes(false, true)` (0x2802a0) of a d node with two geometries, as far as the port
    /// has it. O(b) for b bond items.
    ///
    /// 1. The function returns for a drag construction (bit 16 of +296), for a d node with a third geometry (slot
    ///    174, `third_gnode`), and if [`Self::modify_type_classes`] is `false`.
    /// 2. With the tt 0 or 1, and no set: `verify_h_type_class_data` of the two bonds, and their components
    ///    ([`Self::applies_to`]). The types 12, 44, and 45 include the internal freedom of the second end into the
    ///    internal freedom of the first end ([`Self::include_equal_internal_freedoms`]), and the function returns.
    /// 3. The classes of the two ends for their components. If one is null, the function returns.
    /// 4. `update_direction_alignments` (0x27ceb0) with the alignment of the dimension data (`pp_alignment`). An error
    ///    marks the direction alignment table ([`super::TypesTables::alignment_marks`]). With no equivalence ([`Self::equivalence_constraining`]) and no item on the first bond, a pair of
    ///    `DCM2_tc_h_node` items (0xb39b90) goes to the heads of the bond lists of the two classes. An item of a
    ///    passive bond becomes passive (`DCM2_ap_node::passify`, 0x61da80: the tail of the list).
    /// 5. The merges: an identity of two lines or ellipses, a DISTANCE of two lines, a PERPENDICULAR
    ///    (`add_perpendicular`, slot 29), and an equivalence of two different classes ([`Self::merge_type_classes`]).
    pub fn update_type_classes_of_plain_d(&mut self, p: Id<Partition>, d: Id<DNode>) {
        self.update_type_classes_of_plain_d_with(p, d, false);
    }

    /// [`Self::update_type_classes_of_plain_d`] with the first argument `a1` of 0x2802a0. With `a1`, an equivalence
    /// of the component 512 or 520 calls `merge_point_dependent_classes` (0x27ff60, decompiled lines 310 and 370) of
    /// the class of the first end (slot 334) after the merge. For 512 that is
    /// [`Self::merge_point_dependent_classes`]. The component 520 marks the tables. An equal radius with `a1` calls
    /// `merge_internal_freedom_dependent_classes` (line 153). O(b·(m + b)) for b items and m members.
    pub fn update_type_classes_of_plain_d_with(&mut self, p: Id<Partition>, d: Id<DNode>, a1: bool) {
        if self.d_nodes[d].flags & D_DRAG_CONSTRUCTION != 0 || self.has_third_gnode(d) || !self.modify_type_classes(p) {
            return;
        }
        let tt = self.active_tt(p);
        let [h1, h2] = self.d_nodes[d].bonds;
        let kind = self.d_nodes[d].kind.0;
        self.verify_h_type_class_data(h1);
        self.verify_h_type_class_data(h2);
        let (c1, c2) = (self.applies_to(h1), self.applies_to(h2));
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if tt != 2 && matches!(kind, 12 | 44 | 45) {
            if let Err(reason) = self.include_equal_internal_freedoms(p, [(g1, c1), (g2, c2)], a1) {
                self.mark_type_classes_unported(p, tt, reason);
            }
            return;
        }
        let (Some(t1), Some(t2)) = (
            self.type_classes.type_class_unchecked(g1, c1, tt),
            self.type_classes.type_class_unchecked(g2, c2, tt),
        ) else {
            return;
        };
        let equivalence = self.equivalence_constraining(d, false);
        if tt != 2 {
            let alignment = self.d_nodes[d].data.pp_alignment();
            if let Err(reason) = self.update_direction_alignments(p, tt, d, alignment) {
                self.mark_alignment_unported(p, tt, &reason);
            }
            if equivalence.is_none() && !self.type_classes.bond_items.contains_key(&(h1, tt)) {
                let a = self.insert_tc_item(t1, h1, None);
                let b = self.insert_tc_item(t2, h2, None);
                self.type_classes.items[a].partner = Some(b);
                self.type_classes.items[b].partner = Some(a);
                self.type_classes.bond_items.insert((h1, tt), a);
                self.type_classes.bond_items.insert((h2, tt), b);
                for (item, h) in [(a, h1), (b, h2)] {
                    if self.bonds[h].passive {
                        self.passify_tc_item(item);
                    }
                }
            }
        }
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        if self.d_nodes[d].flags & D_IDENTITY != 0 {
            let centre1 = centre(GComp::of_kind(k1));
            if matches!(k1.0, 2 | 3) && centre(GComp::of_kind(k2)) == centre1 {
                self.merge_type_classes(p, g1, centre1, g2, tt);
            }
            if k1.0 & !2 == 1 {
                self.merge_type_classes(p, g1, GComp::DIRECTION, g2, tt);
            }
        } else if kind == 0 && k1 == GeometryKind::LINE && k2 == GeometryKind::LINE {
            self.merge_type_classes(p, g1, GComp::DIRECTION, g2, tt);
        }
        let classes = &self.type_classes.classes;
        if equivalence.is_none() || classes[t1].kind() != classes[t2].kind() {
            // The original gets the two classes again with slot 334 (0x28048d, 0x2804a0), because a merge above can
            // change them.
            let ends = (
                self.type_classes.type_class_unchecked(g1, c1, tt),
                self.type_classes.type_class_unchecked(g2, c2, tt),
            );
            if let (5, (Some(a), Some(b))) = (kind, ends)
                && let Err(reason) = self.add_perpendicular(a, b)
            {
                self.mark_type_classes_unported(p, tt, reason);
            }
            return;
        }
        if t1 == t2 {
            return;
        }
        self.merge_type_classes(p, g1, c1, g2, tt);
        match c1.0 {
            // The decompiled line 312: slot 334 of the first end for 512 after the merge.
            512 if a1 => {
                if let Some(class) = self.type_classes.type_class_unchecked(g1, c1, tt) {
                    self.merge_point_dependent_classes(p, class, tt);
                }
            }
            1 | 512 | 1024 => {}
            1025 => self.merge_type_classes(p, g1, GComp::DIRECTION, g2, tt),
            // The code at 0x280c20 (514) and at 0x2809b5 (519): a circle merges its centre classes and includes
            // the radius freedom (the dimension type 3). An ellipse merges its direction and centre classes and
            // includes its two radius freedoms (the dimension types 10 and 11).
            514 => {
                self.merge_type_classes(p, g1, GComp::POSITION, g2, tt);
                if let Err(reason) = self.include_internal_freedoms_of_type(p, tt, g1, g2, 3) {
                    self.mark_type_classes_unported(p, tt, reason);
                }
            }
            519 => {
                self.merge_type_classes(p, g1, GComp::DIRECTION, g2, tt);
                self.merge_type_classes(p, g1, GComp::POSITION, g2, tt);
                let included = self
                    .include_internal_freedoms_of_type(p, tt, g1, g2, 10)
                    .and_then(|()| self.include_internal_freedoms_of_type(p, tt, g1, g2, 11));
                if let Err(reason) = included {
                    self.mark_type_classes_unported(p, tt, reason);
                }
            }
            // The components 9 and 520 (the pattern freedoms), and 647, 4353, 4481, 8193, 8321, and 16385 (the t
            // values, `merge_t_values`) have more steps. Each other component returns after the merge.
            other @ (9 | 520 | 647 | 4353 | 4481 | 8193 | 8321 | 16385) => self.mark_type_classes_unported(
                p,
                tt,
                format!(
                    "the dependent classes and the t values of the equivalence of the component {other} in \
                     DCM2_d_node::update_type_classes (0x2802a0, task B.5, part t)"
                ),
            ),
            _ => {}
        }
    }

    /// `DCM2_g_node::create_new_type_classes()` (0xb39630) of the new equal size `size` in
    /// `DCM2_equal_distance_d_node::prepare_for_resolve` (0x4664b0): slot 41 (`verify_g_type_class_data`), then
    /// `DCM2_g_type_class_data::create_new_type_classes(tt)` (0xb392e0) for the tt 0 and 1. With the status 1 or 2 of
    /// the tables, the type class data of a `DCM2_equal_dist` (`DCM2_equal_dist::verify_g_type_class_data`, 0x6158b0)
    /// makes a `DCM2_scalar_type_class` (`DCM2_scalar_type_class_data::make_new_type_class`, 0x614b40) with the
    /// scalar type 0 (`DCM2_equal_dist::scalar_type`, 0x489d50), refer to [`Self::make_new_scalar_type_class`]. In the
    /// pre-process, the tables have the status 0 or 3, thus no class occurs. O(k) for k sub classes.
    ///
    /// Measured with `gdb` in the API model of the seed 1691: `split_off_two_point` (0x6642a0) makes an EQUAL_DISTANCE
    /// d node in a resolve, and its equal size gets one scalar class of the component 0x40000 in each of the two calls.
    pub fn mark_scalar_type_classes(&mut self, p: Id<Partition>, size: Id<GNode>) {
        for tt in 0..2 {
            if self.type_classes.status(p, tt).classes_exist() {
                let _ = self.create_new_type_classes_of_data(p, size, tt);
            }
        }
    }

    /// Slot 210 (`update_type_classes(true, true)`) of a new d node in `DCM2_d_node::initialise` (0x414740, the call
    /// at 0x414859 with `esi` = 1 and `edx` = 1), for the d nodes of `DCM2_between_fixed` (0x258c20, `make_bond`).
    /// A star d node marks the tables (not measured). The other d nodes get
    /// [`Self::update_type_classes_of_plain_d_with`] with the first argument `true`. O(b·(m + b)) for b items and m
    /// members.
    pub fn update_type_classes_of_new_d(&mut self, p: Id<Partition>, d: Id<DNode>) {
        if self.star_of_d(d).is_some() {
            if self.modify_type_classes(p) {
                let tt = self.active_tt(p);
                self.mark_type_classes_unported(
                    p,
                    tt,
                    "update_type_classes (slot 210) of a new star d node (task B.5, part u)",
                );
            }
            return;
        }
        self.update_type_classes_of_plain_d_with(p, d, true);
    }

    /// The mark of the first port of slot 210 of a between-fixed d node. The prune calls
    /// [`Self::update_type_classes_of_new_d`] in its place. O(1).
    pub fn mark_between_fixed_type_classes(&mut self, p: Id<Partition>) {
        if self.modify_type_classes(p) {
            let tt = self.active_tt(p);
            self.mark_type_classes_unported(
                p,
                tt,
                "update_type_classes (slot 210, 0x2802a0) of a between-fixed d node (task B.5, part t)",
            );
        }
    }

    /// The delete of the types tables of a partition with its global data (the destructor of `DCM2_global_data`):
    /// [`Self::clean_up_type_classes`], then the tables leave the store. O(k) for k classes.
    pub fn drop_type_classes(&mut self, p: Id<Partition>) {
        self.clean_up_type_classes(p);
        self.type_classes.tables.retain(|&(q, _), _| q != p);
        self.type_classes.freedom_lists.retain(|&(q, _), _| q != p);
    }

    /// `true` if the g node is directed: `DCM2_g_node::directed()` (0x591320), the bit of the type in 0x3D007A. O(1).
    pub(crate) fn directed(&self, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        u32::try_from(kind).is_ok_and(|k| k <= 21 && (0x3D_007A_u32 >> k) & 1 != 0)
    }

    /// Slot 174 (`third_gnode`) of a d node is not null: a d node with a third geometry ([`DNode::extra`]), an
    /// EQUAL_RELATIVE_TRANSFORM, a PATTERNED, or a PATTERNED_2D d node. O(1).
    fn has_third_gnode(&self, d: Id<DNode>) -> bool {
        self.d_nodes[d].extra[0].is_some()
            || self.equal_relative_transforms.contains_key(&d)
            || self.patterned.contains_key(&d)
            || self.patterned_2d.contains_key(&d)
    }

    /// `DCM2_h_node::verify_h_type_class_data()` (0x61eef0): the first call keeps the component of
    /// `applies_to_dynamic` (0x61ec40) in the data (+8). O(1).
    pub fn verify_h_type_class_data(&mut self, h: Id<Bond>) {
        if !self.type_classes.bond_comps.contains_key(&h) {
            let comp = self.applies_to_dynamic(h);
            self.type_classes.bond_comps.insert(h, comp);
        }
    }

    /// `DCM2_h_node::applies_to()` (0x61eab0): the component of the type class data of the bond (+72 → +8), or
    /// [`Self::applies_to_dynamic`] if the bond has no data. O(1).
    #[must_use]
    pub fn applies_to(&self, h: Id<Bond>) -> GComp {
        self.type_classes
            .bond_comps
            .get(&h)
            .copied()
            .unwrap_or_else(|| self.applies_to_dynamic(h))
    }

    /// `DCM2_h_node::applies_to_dynamic()` (0x61ec40): the component of the g node of the bond that the d node
    /// constrains. O(1).
    ///
    /// The switch on the type of the d node: 1, 4, 5, 67 give 1, 12 and 44 give 2, 45 gives 4, 17 and 72 give
    /// 0x40000, 2 and 43 give `g_comp_centre`, 40 and 64 give `g_comp_rigid`, and 42 gives `g_comp_rigid` for a g node
    /// that is not a pattern. DISTANCE and COINCIDENT of two lines give 1024. The type 18 gives 512 for a circle with
    /// a line, and 1024 for a line with a circle. The other types give the full mask: slot 82 of the d node
    /// (`prune_angle_component`, 0x3fe240) is the base function, which gives 0, for each d node class of the port.
    #[must_use]
    pub fn applies_to_dynamic(&self, h: Id<Bond>) -> GComp {
        let g = self.bonds[h].g_node;
        let d = self.bonds[h].d_node;
        let [h1, h2] = self.d_nodes[d].bonds;
        let partner = self.bonds[if h1 == h { h2 } else { h1 }].g_node;
        let kind = self.geometry(g).kind;
        let other_kind = self.geometry(partner).kind.0;
        let comp = GComp::of_kind(kind);
        match self.d_nodes[d].kind.0 {
            0 | 6 if kind.0 == 1 && other_kind == 1 => GComp::LINE_OFFSET,
            1 | 4 | 5 | 67 => GComp::DIRECTION,
            2 | 43 => centre(comp),
            12 | 44 => GComp(2),
            17 | 72 => GComp(0x4_0000),
            18 if matches!(kind.0, 2 | 12) && other_kind == 1 => GComp::POSITION,
            18 if kind.0 == 1 && matches!(other_kind, 2 | 12) => GComp::LINE_OFFSET,
            40 | 64 => comp.rigid(),
            42 if !(16..=17).contains(&kind.0) => comp.rigid(),
            45 => GComp(4),
            _ => comp,
        }
    }

    /// `DCM2_d_node::equivalence_constraining(a1)` (0x27b420): the component that the d node makes equal in its two
    /// geometries, or `None` (0). O(1).
    ///
    /// CONCENTRIC (2) and COINCIDENT (6) give the component of the first bond if the two bonds have the same
    /// component ([`Self::applies_to`]). The path of an offset node (`DCM2_g_node_data::offset_node`) is not in the
    /// port: the offset geometries mark the tables in [`Self::merge_implicit_equivalents`]. PARALLEL (4) gives 1,
    /// PERPENDICULAR (5) gives 1 if `a1`, 12 and 44 give 2, 45 gives 4, and 17 and 72 give 0x40000.
    #[must_use]
    pub fn equivalence_constraining(&self, d: Id<DNode>, a1: bool) -> Option<GComp> {
        let [h1, h2] = self.d_nodes[d].bonds;
        let comp = match self.d_nodes[d].kind.0 {
            2 | 6 => {
                let c = self.applies_to(h1);
                if self.applies_to(h2) == c { c } else { GComp::NONE }
            }
            4 => GComp::DIRECTION,
            5 => GComp(u32::from(a1)),
            12 | 44 => GComp(2),
            45 => GComp(4),
            17 | 72 => GComp(0x4_0000),
            _ => GComp::NONE,
        };
        (comp != GComp::NONE).then_some(comp)
    }

    /// `DCM2_rigid_star_node::g_comp()` (0x931a70): the component of the star (+552) selects the result. 0 gives 0, 2
    /// gives 1, and 1 gives 1024 for a line gact, 512 for a gact type below 4 or 19, and `g_comp_rigid` of gact for
    /// the other types. The component 3 gives `g_comp_rigid` of gact. O(1).
    #[must_use]
    pub fn rigid_star_g_comp(&self, star: Id<GNode>) -> GComp {
        let gact = self.gact_node(star);
        let kind = self.geometry(gact).kind;
        let rigid = GComp::of_kind(kind).rigid();
        let component = self.g_nodes[star].rigid_star.map_or(3, |data| data.component);
        match component {
            0 => GComp::NONE,
            2 => GComp::DIRECTION,
            1 if kind.0 == 1 => GComp::LINE_OFFSET,
            1 if (0..4).contains(&kind.0) || kind.0 == 19 => GComp::POSITION,
            _ => rigid,
        }
    }

    /// Make a bond item of `class` for the bond `h` at the head of the bond list of the class (the `DCM2_ap_node`
    /// constructor 0x61da20 with the `DCM2_node` constructor 0x730330). O(b) for b items of the class.
    pub(crate) fn insert_tc_item(&mut self, class: Id<TypeClass>, h: Id<Bond>, hub: Option<Id<GNode>>) -> Id<TcItem> {
        let item = self.type_classes.items.insert(TcItem {
            bond: h,
            class,
            partner: None,
            passive: false,
            rigid_star_hub: hub,
        });
        let c = &mut self.type_classes.classes[class];
        c.items.insert(0, item);
        c.active_items += 1;
        item
    }

    /// `DCM2_ap_node::passify()` (0x61da80): an active item goes to the tail of its list, becomes passive (+52 = 1),
    /// and the count of the active items (+16) decreases. O(b) for b items of the class.
    pub(crate) fn passify_tc_item(&mut self, item: Id<TcItem>) {
        if self.type_classes.items[item].passive {
            return;
        }
        self.type_classes.items[item].passive = true;
        let c = &mut self.type_classes.classes[self.type_classes.items[item].class];
        c.items.retain(|&x| x != item);
        c.items.push(item);
        c.active_items -= 1;
    }

    /// `DCM2_type_class::erase()` (0xb3b230): slot 21 of each bond item (`DCM2_tc_h_node::erase`, 0xb3d520: the
    /// bond loses its item, and the partner link of the item becomes null), slot 21 of each type node (the g node
    /// loses its type node), then the class leaves its table. O(m + b) for m members and b items.
    pub fn erase_type_class(&mut self, class: Id<TypeClass>) {
        let Some(c) = self.type_classes.classes.remove(class) else {
            return;
        };
        for item in c.items {
            if let Some(x) = self.type_classes.items.remove(item) {
                let key = (x.bond, c.tt);
                if self.type_classes.bond_items.get(&key) == Some(&item) {
                    self.type_classes.bond_items.remove(&key);
                }
            }
        }
        for g in c.members {
            self.type_classes.type_nodes.remove(&(g, c.tt, c.index));
        }
        if let Some(tables) = self.type_classes.tables.get_mut(&(c.partition, c.tt)) {
            tables.classes[c.index].retain(|&x| x != class);
        }
    }

    /// `DCM2_types_tables::erase_empty_classes()` (0xb35ed0) on the active types tables of `p`, at the decompiled
    /// line 1570 of `prune_overconstrained` with [`Self::modify_type_classes`]: each class with no type node gets
    /// [`Self::erase_type_class`]. Then the empty direction alignment classes of the same tt (line 1571,
    /// `DCM2_direction_alignment_table::erase_empty_classes`, 0x3b8d90). O(k) for k classes.
    pub fn erase_empty_type_classes(&mut self, p: Id<Partition>) {
        if !self.modify_type_classes(p) {
            return;
        }
        let tt = self.active_tt(p);
        let tables = self.type_classes.tables_unchecked(p, tt);
        for class in tables.classes.into_iter().flatten() {
            if self.type_classes.classes[class].members.is_empty() {
                self.erase_type_class(class);
            }
        }
        self.erase_empty_alignment_classes(p, tt);
    }

    /// `DCM2_types_tables::clean_up()` (0xb35cf0) of the three tt of `p`, in `clean_up_nodes` (0x640850): each class
    /// gets [`Self::erase_type_class`], the last numbers become 0, the byte +12 becomes 0, and the status becomes 3.
    /// The mark of the unported cases goes with the classes. Then `DCM2_internal_freedom_table::clean_up` (0x660690,
    /// [`Self::clean_up_internal_freedoms`]), as `clean_up_nodes` calls it after the clean-up of the tables. O(k + f·m)
    /// for k classes, f internal freedoms, and m members.
    pub fn clean_up_type_classes(&mut self, p: Id<Partition>) {
        for tt in 0..3 {
            let Some(tables) = self.type_classes.tables.get(&(p, tt)).cloned() else {
                continue;
            };
            for class in tables.classes.into_iter().flatten() {
                self.erase_type_class(class);
            }
            let tables = self.type_classes.tables.entry((p, tt)).or_default();
            *tables = super::TypesTables::default();
            tables.status = TtStatus::CLEANED;
        }
        self.clean_up_internal_freedoms(p);
        let tt = self.active_tt(p);
        self.partitions[p].plan.types_table_status = self.type_classes.status(p, tt).0;
    }
}

/// `DCM2_g_node::n_sub_classes()` (0xb35f70): the count of the sub classes of the geometry type `kind`
/// ([`SUB_CLASS_COUNTS`]), 0 for a type more than 27. O(1).
#[must_use]
pub(crate) fn n_sub_classes(kind: GeometryKind) -> usize {
    usize::try_from(kind.0)
        .ok()
        .and_then(|k| SUB_CLASS_COUNTS.get(k))
        .copied()
        .unwrap_or(0)
}

/// `DCM2_g_node::g_comp_centre()` (0x27b2d0): 512 for a mask with the position bit, else the mask. O(1).
pub(crate) const fn centre(comp: GComp) -> GComp {
    if comp.0 & 0x200 != 0 { GComp::POSITION } else { comp }
}

/// `DCM2_g_node::sub_class(i)` (0xb35fa0), the same switch as `DCM2_g_type_class_data::create_new_type_classes`
/// (0xb392e0): the sub class `i` of the geometry type `kind`, for the types of the port (a point, a line, a circle,
/// an ellipse, an offset of an ellipse, a parametric curve, a spline, a fixed-radius circle, a variable g node, a
/// linear pattern, a circular pattern, and a relative transform). `None` for the other types (task B.5, part t). O(1).
///
/// The offsets of a parametric curve, a conic, and a spline (the types 18, 20, and 21) read `CSWTCH.1362` (0xbaa2b0),
/// `CSWTCH.1363` (0xbaa2a0), and `CSWTCH.1361` (0xbaa2c0), read with `objdump` on the file: the direction (1), the
/// class of the base type (8193, 4353, or 16385), and the class of the offset type ([`GComp::OFFSET_PARAMETRIC`],
/// [`GComp::OFFSET_CONIC`], or [`GComp::OFFSET_SPLINE`]).
///
/// A parametric curve (the type 4) gives 1 and then 8193, with the same type class data as a spline. A circular
/// pattern (the type 17) gives 512 and then 520. Slot 41 of `DCM2_circular_pattern_node` is 0x6157e0, thus its type
/// class data is also a `DCM2_geometry_type_class_data`. Its type nodes (`DCM2_circular_pattern_type_nodes`) keep the
/// two classes as the point class node and the circular pattern class node.
///
/// The switch gives 0x80000 for a vector value g node (the type 14), whose class is a `DCM2_vec_2d_type_class`
/// (refer to the module `type_classes/vector.rs`).
///
/// The switch also gives 0x40000 for the types 11 and 27. A t node (the type 27) has the type class data of a variable
/// g node with the scalar type 2 (`DCM2_t_node::verify_g_type_class_data`, 0x615960). The linear pattern (the type 16) gives 1 and then `9·(i == 1)`. An ellipse (the type 3) reads
/// `CSWTCH.1359` (0xbaa2e0, read with `gdb` on the file: 1, 512, 519), and a spline (the type 5) gives 1 and then
/// 16385. Their type class data is a `DCM2_geometry_type_class_data` (vtable 0xd96138, constructor 0x6154e0 of
/// `verify_g_type_class_data` 0x6157e0), whose slot 4 is 0x614a70 ([`System::make_new_type_class`]).
#[must_use]
pub fn sub_class(kind: GeometryKind, i: usize) -> Option<GComp> {
    match (kind.0, i) {
        (0, 0) | (2 | 12, 0) | (3, 1) => Some(GComp::POSITION),
        (1 | 3 | 4 | 5 | 6 | 16, 0) => Some(GComp::DIRECTION),
        (1, 1) => Some(GComp::LINE),
        (4, 1) => Some(GComp::PARAMETRIC),
        (2 | 12, 1) => Some(GComp::CIRCLE),
        (3, 2) | (19, 2) => Some(GComp::ELLIPSE),
        // `CSWTCH.1360` (0xbaa2d0, read with `gdb` on the file): 1, 512, 519, 647.
        (19, 0) => Some(GComp::DIRECTION),
        (19, 1) => Some(GComp::POSITION),
        (19, 3) => Some(GComp::OFFSET_ELLIPSE),
        // `CSWTCH.1362` (0xbaa2b0), `CSWTCH.1363` (0xbaa2a0), and `CSWTCH.1361` (0xbaa2c0).
        (18 | 20 | 21, 0) => Some(GComp::DIRECTION),
        (18, 1) => Some(GComp::PARAMETRIC),
        (18, 2) => Some(GComp::OFFSET_PARAMETRIC),
        (20, 1) => Some(GComp::CONIC),
        (20, 2) => Some(GComp::OFFSET_CONIC),
        (21, 1) => Some(GComp::SPLINE),
        (21, 2) => Some(GComp::OFFSET_SPLINE),
        (5, 1) => Some(GComp::SPLINE),
        (6, 1) => Some(GComp::CONIC),
        (11 | 13 | 27, 0) => Some(GComp::SCALAR),
        // A vector value g node (the type 14): the switch gives 0x80000.
        (14, 0) => Some(GComp::VECTOR),
        (16, 1) => Some(GComp::LINEAR_PATTERN),
        // The circular pattern: its centre (512, the point class node of `DCM2_circular_pattern_type_nodes`) and the
        // circular pattern class (520, `circular_pattern_class_node`).
        (17, 0) => Some(GComp::POSITION),
        (17, 1) => Some(GComp::CIRCULAR_PATTERN),
        (26, 0) => Some(GComp::RELATIVE_TRANSFORM),
        (7, 0) => Some(GComp::SCALABLE_SET),
        (10, 0) => Some(GComp::RIGID_SET),
        _ => None,
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::super::{ClassFlavour, FcState, GComp, TtStatus};
    use super::sub_class;
    use crate::model::arena::Id;
    use crate::model::kinds::GeometryKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::pre_resolve_general::prg::tests::{Model, scenario};
    use crate::system::test_app::TestApp;

    /// The model of `p4_relative_transform` at the first prune: after the pre-resolve, with the classes of
    /// `initialise_type_classes(0, d_fixed_eq, d_fixed_ne)` with two empty lists.
    pub(crate) fn with_classes() -> Model {
        let mut model = scenario();
        let s = &mut model.0;
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        model
    }

    #[test]
    fn the_classes_of_the_relative_transform_model_agree_with_the_measure_at_step_23() {
        let (s, g, node, _) = with_classes();
        let main = s.main;
        let tc = &s.type_classes;
        assert_eq!(tc.status(main, 0), TtStatus::MODIFY);
        assert_eq!(s.partitions[main].plan.types_table_status, 1);
        tc.assert_complete(main, 0, "the test");
        // Measured with `gdb` (notes 124.7): one class for each point of `unknown_list`, with the numbers 1 thru 6 in
        // the order of the list. The points 1 thru 5 are fixed, and the point 7 is free.
        let points: Vec<_> = crate::model::list::nodes_of(&s.g_nodes, &s.g_lists, s.partitions[main].unknown)
            .into_iter()
            .filter(|&x| g.contains(&x))
            .collect();
        let rows: Vec<_> = tc
            .classes_of(main, 0, 1)
            .into_iter()
            .map(|c| {
                let c = &tc.classes[c];
                (c.number, c.members.clone(), c.state, c.items.len())
            })
            .collect();
        let expected: Vec<_> = (1..)
            .zip(&points)
            .map(|(number, &x)| {
                let i = g.iter().position(|&y| y == x).expect("a point");
                let state = if i < 5 { FcState::Fixed } else { FcState::Free };
                (number, vec![x], state, [2, 1, 1, 1, 0, 0, 1][i])
            })
            .collect();
        assert_eq!(points.len(), 6);
        assert_eq!(rows, expected);
        let transform = tc.classes_of(main, 0, 14);
        assert_eq!(transform.len(), 1);
        let c = &tc.classes[transform[0]];
        assert_eq!(
            (c.number, c.members.clone(), c.state, c.items.len()),
            (1, vec![node], FcState::Free, 0)
        );
        assert_eq!(c.kind(), GComp::RELATIVE_TRANSFORM);
        for index in (0..20).filter(|i| ![1, 14].contains(i)) {
            assert!(tc.classes_of(main, 0, index).is_empty(), "the table {index}");
        }
        assert_eq!(
            tc.type_class(g[5], GComp::POSITION, 0),
            None,
            "the point 6 is in resolved_list"
        );
        assert_eq!(tc.type_class(node, GComp::RELATIVE_TRANSFORM, 0), Some(transform[0]));
    }

    #[test]
    fn the_bond_items_of_the_point_1_are_the_star_then_the_distance() {
        let (s, g, _, d) = with_classes();
        let tc = &s.type_classes;
        let class = tc
            .type_class(g[0], GComp::POSITION, 0)
            .expect("the class of the point 1");
        let items = &tc.classes[class].items;
        assert_eq!(tc.classes[class].active_items, 2);
        let first = &tc.items[items[0]];
        let second = &tc.items[items[1]];
        assert!(
            first.rigid_star_hub.is_some(),
            "the item of the star (1, 2) comes last, at the head"
        );
        assert_eq!(second.rigid_star_hub, None, "the item of the DISTANCE (1, 7)");
        let partner = &tc.items[first.partner.expect("a pair")];
        assert_eq!(
            partner.class,
            tc.type_class(g[1], GComp::POSITION, 0).expect("the point 2")
        );
        let other = &tc.items[second.partner.expect("a pair")];
        assert_eq!(
            other.class,
            tc.type_class(g[6], GComp::POSITION, 0).expect("the point 7")
        );
        assert_eq!(s.applies_to(second.bond), GComp::POSITION);
        assert_eq!(s.equivalence_constraining(s.bonds[second.bond].d_node, false), None);
        let star = s.equal_relative_transforms[&d[0]].star.expect("the star of (1, 2)");
        assert_eq!(
            s.rigid_star_g_comp(star),
            GComp::POSITION,
            "the component 3 gives g_comp_rigid of a point"
        );
    }

    #[test]
    fn the_component_of_a_rigid_star_follows_its_active_components() {
        let (mut s, _, _, d) = with_classes();
        let star = s.equal_relative_transforms[&d[0]].star.expect("the star of (1, 2)");
        let expected = [
            (0, GComp::NONE),
            (1, GComp::POSITION),
            (2, GComp::DIRECTION),
            (3, GComp::POSITION),
        ];
        for (component, comp) in expected {
            s.g_nodes[star].rigid_star.as_mut().expect("a rigid star").component = component;
            assert_eq!(s.rigid_star_g_comp(star), comp, "the component {component}");
        }
    }

    #[test]
    fn a_passive_bond_gives_a_passive_item_at_the_tail() {
        let mut model = scenario();
        let s = &mut model.0;
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        let g7 = model.1[6];
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g7].bonds)[0];
        assert_eq!(
            s.d_nodes[s.bonds[h].d_node].bonds[1], h,
            "the second bond of the DISTANCE (1, 7)"
        );
        s.bonds[h].passive = true;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        let class = s
            .type_classes
            .type_class(g7, GComp::POSITION, 0)
            .expect("the class of the point 7");
        let c = &s.type_classes.classes[class];
        assert_eq!((c.items.len(), c.active_items), (1, 0));
        assert!(s.type_classes.items[c.items[0]].passive);
    }

    #[test]
    fn the_clean_up_and_the_erase_of_the_empty_classes() {
        let (mut s, g, _, _) = with_classes();
        let main = s.main;
        s.erase_empty_type_classes(main);
        assert_eq!(s.type_classes.classes_of(main, 0, 1).len(), 6, "no class is empty");
        let class = s
            .type_classes
            .type_class(g[6], GComp::POSITION, 0)
            .expect("the point 7");
        // The move of the members of an include: the class loses its type node.
        s.type_classes.classes[class].members.clear();
        s.type_classes.type_nodes.remove(&(g[6], 0, 1));
        s.erase_empty_type_classes(main);
        assert_eq!(s.type_classes.classes_of(main, 0, 1).len(), 5);
        assert!(!s.type_classes.classes.contains(class));
        s.clean_up_type_classes(main);
        assert_eq!(s.type_classes.status(main, 0), TtStatus::CLEANED);
        assert_eq!(s.partitions[main].plan.types_table_status, 3);
        assert!(s.type_classes.type_nodes.is_empty() && s.type_classes.bond_items.is_empty());
        assert_eq!(s.type_classes.classes.iter().count(), 0);
        assert_eq!(s.type_classes.items.iter().count(), 0);
        s.erase_empty_type_classes(main);
        assert_eq!(s.type_classes.tables_of(main, 0).last_numbers, [0; 20]);
    }

    #[test]
    fn the_gate_needs_the_options_and_a_node_in_the_unknown_list() {
        let mut model = scenario();
        let s = &mut model.0;
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        let _ = s.globals.options.set_key(10_510, 0, || false);
        assert!(!s.use_type_classes());
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        assert_eq!(s.type_classes.status(main, 0), TtStatus::NONE);
        assert!(s.type_classes.classes.iter().next().is_none());
    }

    #[test]
    fn a_line_gets_a_direction_alignment_class_of_its_own() {
        let mut model = scenario();
        let s = &mut model.0;
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        let g7 = model.1[6];
        s.geometry_mut(g7).kind = GeometryKind::LINE;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        let tables = s.type_classes.tables_unchecked(main, 0);
        assert_eq!(tables.alignment_marks, [] as [String; 0]);
        assert_eq!(tables.alignment_last_number, 1);
        assert_eq!(tables.alignment_classes.len(), 1);
        assert_eq!(tables.alignment_classes[0].members, [g7]);
        let node = super::super::AlignmentNode { class: 1, offset: 0 };
        assert_eq!(s.alignment_node(main, 0, g7), Some(node));
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        assert_eq!(
            s.type_classes.census(),
            [] as [String; 0],
            "the DISTANCE of the line has no alignment"
        );
        assert!(tables.perpendiculars_tidied);
        assert_eq!(tables.classes[0].len(), 1, "the direction class of the line");
        assert_eq!(tables.classes[2].len(), 1, "the line class");
        let dir = s.type_classes.class_unchecked(tables.classes[0][0]);
        assert_eq!(dir.flavour, super::super::ClassFlavour::Dir);
    }

    /// The model of [`with_classes`] (the system and the d nodes of the relative transforms), with the d node of the
    /// first bond of the point 7 (a DISTANCE to the fixed point 1), and the two ends of that d node
    fn with_the_d_node_of_the_point_7() -> (Model, Id<DNode>, [Id<GNode>; 2]) {
        let model = with_classes();
        let s = &model.0;
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[model.1[6]].bonds)[0];
        let distance = s.bonds[h].d_node;
        let [h1, h2] = s.d_nodes[distance].bonds;
        let ends = [s.bonds[h1].g_node, s.bonds[h2].g_node];
        (model, distance, ends)
    }

    #[test]
    fn a_coincident_of_a_fixed_and_a_free_point_merges_their_classes() {
        let ((mut s, ..), distance, ends) = with_the_d_node_of_the_point_7();
        let main = s.main;
        let class = |s: &crate::system::System<_>, g| s.type_classes.type_class_unchecked(g, GComp::POSITION, 0);
        assert_ne!(class(&s, ends[0]), class(&s, ends[1]));
        s.d_nodes[distance].kind = crate::model::kinds::ConstraintKind(6);
        s.update_type_classes_of_plain_d(main, distance);
        // `between_fixed_consistent` (0xb32ac0) of the two point classes: one class is fixed, and no item of the
        // free class goes to a different fixed class.
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        assert_eq!(class(&s, ends[0]), class(&s, ends[1]));
        let merged = class(&s, ends[0]).expect("a point class");
        assert_eq!(s.type_classes.class(merged).state, FcState::Fixed);
    }

    #[test]
    fn slot_210_of_a_new_d_node_merges_the_dependent_classes_of_its_first_argument() {
        let ((mut s, _, _, d), distance, _) = with_the_d_node_of_the_point_7();
        let main = s.main;
        let items = s.type_classes.items.iter().count();
        s.update_type_classes_of_new_d(main, distance);
        assert_eq!(s.type_classes.items.iter().count(), items, "the DISTANCE has its items");
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        s.d_nodes[distance].kind = crate::model::kinds::ConstraintKind(6);
        s.update_type_classes_of_new_d(main, distance);
        let [h1, h2] = s.d_nodes[distance].bonds;
        let (g1, g2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        let class = |g| s.type_classes.type_class_unchecked(g, GComp::POSITION, 0);
        assert_eq!(class(g1), class(g2), "the COINCIDENT merges the two position classes");
        assert_eq!(s.type_classes.marks(main, 0), [] as [String; 0]);
        let star = s.equal_relative_transforms[&d[0]].star.expect("the star of (1, 2)");
        let star_d = s.g_nodes[star]
            .star
            .as_ref()
            .and_then(|x| x.d_nodes[0])
            .expect("a star d node");
        assert_eq!(s.star_of_d(star_d), Some(star));
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.update_type_classes_of_new_d(main, star_d);
        }));
        let text = *stop
            .expect_err("a case that no model reaches stops at once")
            .downcast::<String>()
            .expect("a text");
        assert!(text.contains("new star d node"), "{text}");
    }

    #[test]
    fn a_case_that_no_measure_shows_stops_at_once() {
        let (mut s, ..) = with_classes();
        let main = s.main;
        let text = |stop: std::thread::Result<()>| -> String {
            *stop.expect_err("a stop").downcast::<String>().expect("a text")
        };
        let other = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.mark_type_classes_unported(main, 0, "a case of the test");
        }));
        assert_eq!(text(other), "the make of the type classes stops at a case of the test");
        let deferred = format!("{} of the test", super::DEFERRED_MARKS[0]);
        s.mark_type_classes_unported(main, 0, deferred.clone());
        assert_eq!(s.type_classes.marks(main, 0), std::slice::from_ref(&deferred));
        let alignment = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.mark_alignment_unported(main, 0, "an alignment case");
        }));
        assert!(text(alignment).contains("an alignment case"));
        let child = s
            .g_nodes
            .iter()
            .map(|(g, _)| g)
            .find(|&g| s.geometry(g).kind == GeometryKind::POINT)
            .expect("a point");
        let geometry = s.g_nodes[child].geometry;
        s.geometries[geometry].frustum_reads = true;
        let part = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.mark_type_classes_unported(main, 0, deferred.clone());
        }));
        assert!(text(part).contains("a part child with no cache"));
    }

    #[test]
    fn each_reader_stops_with_the_name_of_the_first_unported_case() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        let class = s
            .type_classes
            .type_class(g[0], GComp::POSITION, 0)
            .expect("the point 1");
        let item = s.type_classes.class(class).items[0];
        s.write_type_classes_mark(main, 0, "the first case".to_owned());
        s.write_type_classes_mark(main, 0, "the second case".to_owned());
        s.write_type_classes_mark(main, 0, "the first case".to_owned());
        assert_eq!(s.type_classes.marks(main, 0), ["the first case", "the second case"]);
        let tc = &s.type_classes;
        let texts: Vec<String> = [
            std::panic::catch_unwind(|| tc.tables_of(main, 0).classes.len()),
            std::panic::catch_unwind(|| tc.classes_of(main, 0, 1).len()),
            std::panic::catch_unwind(|| tc.class(class).members.len()),
            std::panic::catch_unwind(|| tc.item(item).map_or(0, |_| 1)),
            std::panic::catch_unwind(|| tc.type_class(g[0], GComp::POSITION, 0).map_or(0, |_| 1)),
            std::panic::catch_unwind(|| tc.type_class(g[5], GComp::POSITION, 0).map_or(0, |_| 1)),
        ]
        .into_iter()
        .map(|r| {
            let error = r.expect_err("a reader of incomplete tables panics");
            error.downcast_ref::<String>().cloned().unwrap_or_default()
        })
        .collect();
        for (text, reader) in texts
            .iter()
            .zip(["tables_of", "classes_of", "class", "item", "type_class", "type_class"])
        {
            assert!(
                text.starts_with(&format!("TypeClasses::{reader} reads"))
                    && text.ends_with("stopped at the first case"),
                "{text}"
            );
        }
        assert_eq!(tc.classes_of_unchecked(main, 0, 1).len(), 6);
        assert_eq!(tc.status(main, 0), TtStatus::MODIFY, "the status has no check");
        assert!(
            std::panic::catch_unwind(|| tc.type_class(g[0], GComp::POSITION, 1)).is_ok(),
            "the tt 1 has no mark"
        );
    }

    /// A new equal size gets one scalar class of the scalar type 0 in each table with classes, and none after the
    /// clean-up of the classes.
    #[test]
    fn a_new_equal_size_gets_a_scalar_class_in_each_table_with_classes() {
        let (mut s, ..) = with_classes();
        let main = s.main;
        let scalar_classes = |s: &System<TestApp>, size: Id<GNode>| -> Vec<u8> {
            let mut tts: Vec<u8> = (s.type_classes.type_nodes.iter())
                .filter(|((g, _, _), _)| *g == size)
                .map(|(&(_, tt, _), &class)| {
                    assert!(matches!(s.type_classes.classes[class].flavour, ClassFlavour::Scalar(0)));
                    tt
                })
                .collect();
            tts.sort_unstable();
            tts
        };
        let expected: Vec<u8> = (0..2)
            .filter(|&tt| s.type_classes.status(main, tt).classes_exist())
            .collect();
        assert!(!expected.is_empty(), "the fixture has classes");
        let size = s.new_equal_dist(main, 1);
        s.mark_scalar_type_classes(main, size);
        assert_eq!(scalar_classes(&s, size), expected);
        assert_eq!(s.type_classes.tables_of(main, 0).unported, None);
        s.clean_up_type_classes(main);
        let other = s.new_equal_dist(main, 2);
        s.mark_scalar_type_classes(main, other);
        assert!(scalar_classes(&s, other).is_empty(), "no class after the clean-up");
    }

    #[test]
    fn the_free_and_the_fixed_states_and_the_sub_classes() {
        let (s, g, node, _) = with_classes();
        assert_eq!(s.effective_fixed_state(g[0]), 0);
        assert_eq!(s.effective_fixed_state(g[6]), 2);
        assert_eq!(s.effective_fixed_state(node), 2);
        assert_eq!(sub_class(GeometryKind::POINT, 0), Some(GComp::POSITION));
        assert_eq!(sub_class(GeometryKind::LINE, 1), Some(GComp::LINE));
        assert_eq!(sub_class(GeometryKind(12), 1), Some(GComp::CIRCLE));
        let ellipse: Vec<_> = (0..4).map(|i| sub_class(GeometryKind::ELLIPSE, i)).collect();
        assert_eq!(
            ellipse,
            [
                Some(GComp::DIRECTION),
                Some(GComp::POSITION),
                Some(GComp::ELLIPSE),
                None
            ]
        );
        let spline = GeometryKind(5);
        assert_eq!(sub_class(spline, 0), Some(GComp::DIRECTION));
        assert_eq!(sub_class(spline, 1), Some(GComp::SPLINE));
        for (kind, count) in [(3, 3), (5, 2)] {
            assert_eq!(super::SUB_CLASS_COUNTS[kind], count);
        }
        for comp in [GComp::ELLIPSE, GComp::SPLINE] {
            assert!(comp.index().is_some(), "the mask {comp:?} has a types table");
        }
        assert_eq!(sub_class(GeometryKind::NUMBER, 0), Some(GComp::SCALAR));
        // The switch of 0xb392e0 gives the mask 0x40000 to the types 11, 13, and 27.
        assert_eq!(sub_class(GeometryKind::DISTANCE_SIZE, 0), Some(GComp::SCALAR));
        // The type 14 (a vector value g node) has one sub class, 0x80000, in the table of the index 18.
        assert_eq!(sub_class(GeometryKind(14), 0), Some(GComp::VECTOR));
        assert_eq!(sub_class(GeometryKind(14), 1), None);
        assert_eq!(super::n_sub_classes(GeometryKind(14)), 1);
        assert_eq!(GComp::VECTOR.index(), Some(18));
        // Measured with `gdb` in `x2_comsol_pattern` (the prune of the abort 3866): each linear pattern gets the
        // classes of the masks 1 and 9 from `DCM2_geometry_type_class_data::make_new_type_class` (0x614a70).
        let pattern = GeometryKind(16);
        assert_eq!(sub_class(pattern, 0), Some(GComp::DIRECTION));
        assert_eq!(sub_class(pattern, 1), Some(GComp::LINEAR_PATTERN));
        assert_eq!(GComp::LINEAR_PATTERN.index(), Some(12));
        assert_eq!(GComp::of_kind(pattern), GComp::LINEAR_PATTERN);
        // The switch of 0xb35fa0 for a circular pattern: 512, then 520.
        let circular = GeometryKind(17);
        assert_eq!(sub_class(circular, 0), Some(GComp::POSITION));
        assert_eq!(sub_class(circular, 1), Some(GComp::CIRCULAR_PATTERN));
        assert_eq!(sub_class(circular, 2), None);
        // `CSWTCH.1362` (0xbaa2b0), `CSWTCH.1363` (0xbaa2a0), and `CSWTCH.1361` (0xbaa2c0), read with `objdump`:
        // (1, 0x2001, 0x2081), (1, 0x1101, 0x1181), and (1, 0x4001, 0x4081) for the offsets 18, 20, and 21.
        for (kind, words) in [
            (18, [1, 0x2001, 0x2081]),
            (20, [1, 0x1101, 0x1181]),
            (21, [1, 0x4001, 0x4081]),
        ] {
            let classes: Vec<_> = (0..4).map(|i| sub_class(GeometryKind(kind), i).map(|c| c.0)).collect();
            assert_eq!(classes, [Some(words[0]), Some(words[1]), Some(words[2]), None]);
            assert_eq!(super::n_sub_classes(GeometryKind(kind)), 3);
        }
        assert_eq!(GComp::CIRCULAR_PATTERN.index(), Some(13));
        assert_eq!(GComp::of_kind(circular), GComp::CIRCULAR_PATTERN);
    }

    /// A free variable gets a scalar class of the scalar type 3 in the table of the index 17, with no mark. A fixed
    /// variable gets the state 3 and its value (0xb3d6c0).
    #[test]
    fn a_variable_gets_a_scalar_class() {
        use crate::system::System;
        use crate::system::test_app::TestApp;
        use dcm_types::AppPtr;

        let app = TestApp::default();
        app.variables.borrow_mut().extend([(2, 1.0), (3, 4.0)]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v = s.add_free_variable(AppPtr::from_addr(2));
        let p = s.partition_of(v);
        s.set_types_status(p, TtStatus::MODIFY);
        s.create_new_type_classes_of_node(p, v, 0);
        let tc = &s.type_classes;
        assert_eq!(tc.tables_of(p, 0).unported, None);
        let class = tc.type_class(v, GComp::SCALAR, 0).expect("the scalar class");
        let c = tc.class(class);
        assert_eq!(c.flavour, super::super::ClassFlavour::Scalar(3));
        assert_eq!((c.index, c.number, c.members.clone()), (17, 1, vec![v]));
        assert_eq!((c.state, c.items.len()), (FcState::Free, 0));
        assert_eq!(s.variable_scalar_type(v), 3);
        let w = s.add_free_variable(AppPtr::from_addr(3));
        let q = s.partition_of(w);
        s.set_types_status(q, TtStatus::MODIFY);
        s.g_nodes[w].fixed = crate::system::nodes::FixedState::FIXED;
        s.create_new_type_classes_of_node(q, w, 0);
        // `DCM2_scalar_type_class::set_fixed_excitation` (0xb3d6c0): the state 3 with the value of the variable.
        let tc = &s.type_classes;
        assert_eq!(tc.tables_of(q, 0).unported, None);
        let c = tc.class(tc.type_class(w, GComp::SCALAR, 0).expect("the scalar class"));
        assert_eq!((c.state, c.scalar_value), (FcState::Fixed, Some([4.0; 3])));
        // `DCM2_scalar_type_class::satisfied(true)` (0xb31680) gives `true` with no read.
        let class = tc.type_class(w, GComp::SCALAR, 0).expect("the scalar class");
        assert_eq!(s.satisfied(class), Ok(true));
    }

    /// Two fixed scalar classes of the scalar type 3 merge if their values differ by less than the linear
    /// resolution (`DCM2_constrained_value::can_be_merged`, 0x303e80, and `merge`, 0x304250). Else the include gives
    /// the state 5.
    #[test]
    fn two_fixed_scalar_classes_compare_their_values() {
        use crate::system::System;
        use crate::system::nodes::FixedState;
        use crate::system::test_app::TestApp;
        use dcm_types::AppPtr;

        let app = TestApp::default();
        app.variables
            .borrow_mut()
            .extend([(2, 1.0), (3, 1.0 + 1.0e-12), (4, 2.0)]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let v: Vec<_> = (2..=4).map(|a| s.add_free_variable(AppPtr::from_addr(a))).collect();
        let classes: Vec<_> = v
            .iter()
            .map(|&x| {
                let p = s.partition_of(x);
                s.set_types_status(p, TtStatus::MODIFY);
                s.g_nodes[x].fixed = FixedState::FIXED;
                s.create_new_type_classes_of_node(p, x, 0);
                s.type_classes.type_class(x, GComp::SCALAR, 0).expect("a scalar class")
            })
            .collect();
        assert_eq!(s.copies_identical(classes[0], classes[1]), Ok(true));
        assert_eq!(s.copies_identical(classes[0], classes[2]), Ok(false));
        assert_eq!(s.merge_constrained_geometry(classes[0], classes[2]), Ok(()));
        assert_eq!(s.type_classes.class(classes[0]).state, FcState::Contradicted);
    }

    /// The case of `x2_comsol_fillet`: two variables of two DISTANCE d nodes in one partition get the scalar type 0
    /// and the numbers 1 and 2 of the table 0x40000. The two classes can merge, and the satisfied test of a
    /// scalar class gives `true`.
    #[test]
    fn two_dimension_variables_get_the_numbers_1_and_2() {
        use crate::system::System;
        use crate::system::test_app::{Shape, TestApp};
        use dcm_types::AppPtr;
        use dcm_types::enums::DType;

        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Point([0.0, 0.0])),
            (2, Shape::Point([3.0, 4.0])),
            (3, Shape::Point([6.0, 8.0])),
        ]);
        app.dimensions
            .extend([(4, (DType::Distance, 5.0)), (5, (DType::Distance, 10.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<Id<GNode>> = (1..=3)
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a point"))
            .collect();
        let d4 = s.add_d(AppPtr::from_addr(4), g[0], g[1]).expect("a distance");
        let d5 = s.add_d(AppPtr::from_addr(5), g[0], g[2]).expect("a distance");
        let v = [
            s.add_dimension_variable(AppPtr::from_addr(6), d4),
            s.add_dimension_variable(AppPtr::from_addr(7), d5),
        ];
        let p = s.partition_of(v[0]);
        assert_eq!(s.partition_of(v[1]), p);
        s.set_types_status(p, TtStatus::MODIFY);
        for &x in &v {
            s.create_new_type_classes_of_node(p, x, 0);
        }
        let tc = &s.type_classes;
        let rows: Vec<_> = tc
            .classes_of(p, 0, 17)
            .into_iter()
            .map(|c| {
                (
                    tc.classes[c].flavour,
                    tc.classes[c].number,
                    tc.classes[c].members.clone(),
                )
            })
            .collect();
        let scalar = super::super::ClassFlavour::Scalar(0);
        assert_eq!(rows, [(scalar, 1, vec![v[0]]), (scalar, 2, vec![v[1]])]);
        let [a, b] = v.map(|x| tc.type_class(x, GComp::SCALAR, 0).expect("a scalar class"));
        // `DCM2_scalar_type_class::can_be_merged` (0xb33100): the same scalar type 0, free freedoms, and no fixed class.
        assert_eq!(s.can_be_merged(a, b), Ok(true));
        assert_eq!(s.satisfied(a), Ok(true));
    }
}
