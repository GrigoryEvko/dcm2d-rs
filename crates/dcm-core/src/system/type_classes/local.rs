//! The local type classes of the sets (task C.1pa): the types tables of a set g node (set +616, the tt 2).
//!
//! Each set g node (the types 7 thru 10) has its own `DCM2_types_tables` (+616, made in `init_common`, 0x95ec80):
//! the local types tables. A local class holds members of the set, and their type nodes are the entries of the tt 2 of
//! the type class data of the members (`create_local_type_nodes`, 0xb39010). The clean up of the set
//! (`DCM2_set_g_node::clean_up`, 0x9649c0, in `clean_up_nodes`) erases all local classes
//! (`DCM2_types_tables::clean_up`, 0xb35cf0), as do `remove_from_set` (0x5f8410) for the classes of one member and the
//! erase of the set (0x961d90). Thus the classes live from the make of one prune to the next clean up. Measured with
//! `gdb` in the `api` session of the seed 300: each `complete_local_tables` of the uni-scalable set reads new tables.
//!
//! # The make
//!
//! - `DCM2_g_node::add_to_set` (0x5faf70) with the gate of the type classes calls `add_to_local_classes` (0x5f84a0):
//!   one new class for each sub class of the member, with the member as its only member
//!   ([`System::add_to_local_classes`]).
//! - `update_type_classes_from_constraints` (0x280d90) calls `DCM2_set_g_node::complete_local_tables(a1)` (0x965010)
//!   for each set of the unknown list ([`System::complete_local_tables_of_unknown`]). A member with no local class
//!   for a sub class gets a new one, thus each member of a set of the unknown list has its local classes after the
//!   make. The merge of two local classes, and the `make_constraint` of two equivalent members, occur only for a
//!   member with no class of the active tt for that sub class (`add_to_local_type_classes`, 0x961130). The make of
//!   the classes gives each member of a set of the unknown list its classes (`create_new_type_classes`, 0x27e640, of
//!   the member list), thus these steps do not occur in a model. `gdb` measured the `feat` model of the seed 2748
//!   (size 12): 12 calls of `complete_local_tables`, 48 of `add_to_local_type_classes` and of
//!   `add_to_local_classes`, and no `make_constraint`.
//!
//! # The readers
//!
//! `DCM2_constrained_to_excited::stack_from_sets` (0x4b8460) and `propagate_fully_defining` (0x4b4510) read the
//! local tables. `DCM2_local_type_class_cacher` (0x263e20 and 0x263de0) of `DCM2_between_fixed::add_set_coincidents`
//! reads the local class of the full component of a member: a member with its own class gives `hit` only after the
//! cacher saw it.
//!
//! The port keeps the classes in the arena of the type classes with the tt 2, and the sequence of each local table in
//! [`LocalTables`]. The partition of a local class is the partition of its set.

use dcm_frustum::app::Application;

use super::make::{n_sub_classes, sub_class};
use super::{ClassFlavour, FcState, GComp, TABLE_COUNT, TypeClass};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::system::nodes::{DNode, GNode};
use crate::system::partition::measured_alignment;
use crate::system::{Partition, System};

/// The tt of the local types tables of a set
pub(crate) const LOCAL_TT: u8 = 2;
/// The type bits of the four set types (7, 8, 9, and 10): the test of `update_type_classes_from_constraints`
const SET_TYPE_BITS: u32 = 0x0400_0380;
/// Bit 5 of the g node flag word +488: `add_to_local_type_classes` skips such a member
const G_BIT_5: u32 = 0x20;
/// The frozen fixed state (+140 = 1)
const FROZEN: i32 = 1;

/// The local types tables of one set (set +616, a `DCM2_types_tables` with the tt 2).
#[derive(Clone, Debug, Default)]
pub struct LocalTables {
    /// The classes of each table (the list +8), from the head
    pub classes: [Vec<Id<TypeClass>>; TABLE_COUNT],
    /// The last class number of each table (+40)
    pub last_numbers: [u32; TABLE_COUNT],
}

/// Panic at a path of the local classes that the original cannot run: it reads a null class there.
fn null_class(what: &str, address: u32) -> ! {
    panic!("{what} ({address:#x}) reads a null type class: the original cannot run this path")
}

impl<F: Application> System<F> {
    /// `DCM2_set_g_node::local_types_table(c)` (0x960ff0) of `set`: the classes of the local table of the component
    /// `c`, from the head. A table that does not exist gives no class. O(k) for k classes (the copy).
    #[must_use]
    pub(crate) fn local_types_table(&self, set: Id<GNode>, c: GComp) -> Vec<Id<TypeClass>> {
        let Some(index) = c.index() else {
            return Vec::new();
        };
        self.type_classes
            .local_tables
            .get(&set)
            .map_or_else(Vec::new, |t| t.classes[index].clone())
    }

    /// `DCM2_g_node::local_type_class(c)` (0xb391a0): the class of the type node of the tt 2 of `g` for `c`. O(1).
    #[must_use]
    pub(crate) fn local_type_class(&self, g: Id<GNode>, c: GComp) -> Option<Id<TypeClass>> {
        self.type_classes.type_class_unchecked(g, c, LOCAL_TT)
    }

    /// The class of `g` for `c` in the active tt of its global data: slot 334 (`DCM2_g_node::type_class(c)`). O(1).
    fn active_type_class(&self, g: Id<GNode>, c: GComp) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes.type_class_unchecked(g, c, tt)
    }

    /// `DCM2_g_node::add_to_local_classes(set)` (0x5f84a0) of the new member `g` of `set`: for each sub class of the
    /// geometry type of `g` (`n_sub_classes` and `sub_class`), a new class in the local table of `set`
    /// (`equivalence_table`, 0x960f60) with `g` as its only member ([`Self::new_local_class`]). O(k) for k sub
    /// classes.
    ///
    /// `create_local_type_nodes` (0xb39010) makes the record of the tt 2 if `g` has none. The type node of each new
    /// class replaces the entry of its sub class in that record.
    ///
    /// # Panics
    ///
    /// For a geometry type whose sub classes the port does not have ([`sub_class`]).
    pub(crate) fn add_to_local_classes(&mut self, g: Id<GNode>, set: Id<GNode>) {
        let kind = self.geometry(g).kind;
        for i in 0..n_sub_classes(kind) {
            let s = sub_class(kind, i).unwrap_or_else(|| {
                panic!(
                    "the sub class {i} of the geometry type {} in DCM2_g_node::add_to_local_classes (0x5f84a0) comes \
                     with task B.5, part t",
                    kind.0
                )
            });
            self.new_local_class(set, g, s);
        }
    }

    /// A new local class of `set` for the sub class `s` with the member `g`: the class constructor (a
    /// `DCM2_dir_type_class` for 1, else a `DCM2_pos_type_class`), then the type node constructor (0xb32440). O(1).
    ///
    /// The class takes the next number of its table and goes to its tail. The type node goes into the record of the tt
    /// 2 of `g`. Then `effective_fixed_state(g)` ([`Self::effective_fixed_state`]) selects slot 44
    /// (`set_fixed_excitation`) for 0 and slot 45 (`set_frozen_excitation`) for 1 ([`Self::set_excitation`]). The
    /// state 2 moves the type node to the tail of the member list, which has one node.
    fn new_local_class(&mut self, set: Id<GNode>, g: Id<GNode>, s: GComp) -> Id<TypeClass> {
        let class = self.new_empty_local_class(set, s);
        self.new_local_type_node(class, g);
        class
    }

    /// The class constructor (0xb32570) of a local class of `set` for the sub class `s` with no member: a
    /// `DCM2_dir_type_class` for 1, else a `DCM2_pos_type_class`. The table of `s` (`equivalence_table`, 0x960f60)
    /// gives the class the next number, and the class goes to its tail. O(1).
    fn new_empty_local_class(&mut self, set: Id<GNode>, s: GComp) -> Id<TypeClass> {
        let index = s.index().expect("each sub class has a types table");
        let partition = self.partition_of(set);
        let tables = self.type_classes.local_tables.entry(set).or_default();
        tables.last_numbers[index] += 1;
        let number = tables.last_numbers[index];
        let class = self.type_classes.classes.insert(TypeClass {
            flavour: if s == GComp::DIRECTION {
                ClassFlavour::Dir
            } else {
                ClassFlavour::Pos
            },
            partition,
            tt: LOCAL_TT,
            index,
            number,
            members: Vec::new(),
            items: Vec::new(),
            active_items: 0,
            state: FcState::Free,
            constrained_geometry: None,
            solved: None,
            scalar_value: None,
            vector_value: None,
            perpendicular: None,
        });
        if let Some(tables) = self.type_classes.local_tables.get_mut(&set) {
            tables.classes[index].push(class);
        }
        class
    }

    /// The type node constructor (0xb32440) of `g` in the local class `class`: the node goes to the head of the
    /// member list and into the record of the tt 2 of `g`. Then `effective_fixed_state(g)`
    /// ([`Self::effective_fixed_state`]) selects slot 44 (`set_fixed_excitation`) for 0 and slot 45
    /// (`set_frozen_excitation`) for 1 ([`Self::set_excitation`]), and 2 moves the node to the tail. O(m) in the
    /// members.
    ///
    /// # Panics
    ///
    /// For the excitation of a class that has a state (the merge of two constrained geometries, refer to
    /// [`Self::set_excitation`]).
    fn new_local_type_node(&mut self, class: Id<TypeClass>, g: Id<GNode>) {
        let index = self.type_classes.classes[class].index;
        self.type_classes.classes[class].members.insert(0, g);
        self.type_classes.type_nodes.insert((g, LOCAL_TT, index), class);
        match self.effective_fixed_state(g) {
            0 => self.set_excitation(class, g, FcState::Fixed),
            1 => self.set_excitation(class, g, FcState::Frozen),
            2 => {
                let members = &mut self.type_classes.classes[class].members;
                let node = members.remove(0);
                members.push(node);
            }
            _ => {}
        }
    }

    /// `DCM2_between_fixed::add_to_local_type_classes(a1, a2, L, c)` (0x257860) of two members of `set` (the set of
    /// the member list L, +24) after a between-fixed d node of the two. O(m) in the members.
    ///
    /// With the gate of the type classes and the byte +32 of the object clear (`in_partition`): with the local classes
    /// C1 of `a1` and C2 of `a2` for `c`, two different classes give slot 35 of C1 with C2 (`include`), one class gets
    /// the type node of the other member, and no class gives a new class with the type nodes of `a1` and then `a2`.
    ///
    /// # Panics
    ///
    /// For the panics of the include ([`Self::include_type_class`]) and of the type nodes
    /// ([`Self::new_local_type_node`]).
    pub(crate) fn between_fixed_local_classes(
        &mut self,
        in_partition: bool,
        a1: Id<GNode>,
        a2: Id<GNode>,
        set: Id<GNode>,
        c: GComp,
    ) {
        if !self.use_type_classes() || in_partition {
            return;
        }
        match (self.local_type_class(a1, c), self.local_type_class(a2, c)) {
            (Some(c1), Some(c2)) => {
                if c1 != c2 {
                    self.include_local_class(c1, c2);
                }
            }
            (Some(c1), None) => self.new_local_type_node(c1, a2),
            (None, Some(c2)) => self.new_local_type_node(c2, a1),
            (None, None) => {
                let class = self.new_empty_local_class(set, c);
                self.new_local_type_node(class, a1);
                self.new_local_type_node(class, a2);
            }
        }
    }

    /// `DCM2_between_fixed::add_local_perpendicular(a1, a2, L)` (0x257aa0) of two members of `set` after a
    /// between-fixed PERPENDICULAR of the two. O(m) in the members.
    ///
    /// With the gate of the type classes and the byte +32 clear (`in_partition`): with the local direction classes C1
    /// of `a1` and C2 of `a2`, a missing class becomes a new class with its member (C1 first), then slot 29 of C1 with
    /// C2 (`add_perpendicular`). The local tables have no tidy (the byte +52), thus slot 29 does nothing for two
    /// different classes.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::add_perpendicular`] and of the type nodes ([`Self::new_local_type_node`]).
    pub(crate) fn between_fixed_local_perpendicular(
        &mut self,
        in_partition: bool,
        a1: Id<GNode>,
        a2: Id<GNode>,
        set: Id<GNode>,
    ) {
        if !self.use_type_classes() || in_partition {
            return;
        }
        let d = GComp::DIRECTION;
        let (c1, c2) = match (self.local_type_class(a1, d), self.local_type_class(a2, d)) {
            (Some(c1), Some(c2)) => (c1, c2),
            (Some(c1), None) => {
                let c2 = self.new_empty_local_class(set, d);
                self.new_local_type_node(c2, a2);
                (c1, c2)
            }
            (None, Some(c2)) => {
                let c1 = self.new_empty_local_class(set, d);
                self.new_local_type_node(c1, a1);
                (c1, c2)
            }
            (None, None) => {
                let c1 = self.new_empty_local_class(set, d);
                let c2 = self.new_empty_local_class(set, d);
                self.new_local_type_node(c1, a1);
                self.new_local_type_node(c2, a2);
                (c1, c2)
            }
        };
        if let Err(reason) = self.add_perpendicular(c1, c2) {
            panic!("add_perpendicular of two local classes of a set (0x257aa0): {reason}");
        }
    }

    /// `DCM2_local_type_class_cacher::hit(g)` (0x263e20) on the flagged set `cache`: `true` if the local class of the
    /// full component of `g` (`g_comp`) is in the set. O(1).
    pub(crate) fn local_cacher_hit(&self, cache: &std::collections::HashSet<Id<TypeClass>>, g: Id<GNode>) -> bool {
        self.local_type_class(g, GComp::of_kind(self.geometry(g).kind))
            .is_some_and(|c| cache.contains(&c))
    }

    /// `DCM2_local_type_class_cacher::cache(g)` (0x263de0) on the flagged set `cache`: the local class of the full
    /// component of `g`, if it exists, goes into the set. O(1).
    pub(crate) fn local_cacher_cache(&self, cache: &mut std::collections::HashSet<Id<TypeClass>>, g: Id<GNode>) {
        if let Some(c) = self.local_type_class(g, GComp::of_kind(self.geometry(g).kind)) {
            cache.insert(c);
        }
    }

    /// The sets of `update_type_classes_from_constraints` (0x280d90) after `detect_contradicted_directions`: each node
    /// of the unknown list of `p`, from the head, with a set type bit (0x4000380) gets `complete_local_tables(a1)`
    /// ([`Self::complete_local_tables`]) of its set (slot 228, the node itself). O(n) in the nodes, plus the members.
    pub(crate) fn complete_local_tables_of_unknown(&mut self, p: Id<Partition>, a1: Id<NodeList<DNode>>) {
        let unknown = self.partitions[p].unknown;
        for g in nodes_of(&self.g_nodes, &self.g_lists, unknown) {
            if self.geometry(g).type_bit & SET_TYPE_BITS != 0 {
                self.complete_local_tables(p, g, Some(a1));
            }
        }
    }

    /// `DCM2_set_g_node::complete_local_tables(a1)` (0x965010) of `set`. O(m·k) for m members and k classes.
    ///
    /// With the gate of the type classes ([`Self::use_type_classes`]): `add_to_local_type_classes(g, a1)` of each
    /// member g from the head ([`Self::add_to_local_type_classes`]), then `DCM2_types_tables::erase_empty_classes`
    /// (0xb35ed0) of the local tables ([`Self::erase_empty_local_classes`]), then, with `a1`,
    /// `force_contradictions_from_local_class` of the component of each of the 20 tables
    /// ([`Self::force_contradictions_from_local_class`]).
    ///
    /// A member that the system erased leaves its local classes first: its type node goes with its type class data.
    /// The local classes also take the partition `p` of the set: the global data of a class is the global data of its
    /// members (+56), and a new partition of the system can hold the set since the class was made.
    pub(crate) fn complete_local_tables(&mut self, p: Id<Partition>, set: Id<GNode>, a1: Option<Id<NodeList<DNode>>>) {
        if !self.use_type_classes() {
            return;
        }
        self.drop_erased_local_members(set);
        if let Some(tables) = self.type_classes.local_tables.get(&set) {
            for c in tables.classes.iter().flatten() {
                self.type_classes.classes[*c].partition = p;
            }
        }
        for g in self.set_members(set) {
            self.add_to_local_type_classes(p, set, g, a1);
        }
        self.erase_empty_local_classes(set);
        if a1.is_some() {
            for i in 0..TABLE_COUNT {
                let c = GComp::of_index(i).expect("an index of a table");
                self.force_contradictions_from_local_class(set, c);
            }
        }
    }

    /// The members of the local classes of `set` that the arena of the g nodes does not hold leave their classes.
    /// The original erases the type node of such a member with its type class data. O(k·m) for k classes and m
    /// members.
    fn drop_erased_local_members(&mut self, set: Id<GNode>) {
        let Some(tables) = self.type_classes.local_tables.get(&set) else {
            return;
        };
        let classes: Vec<Id<TypeClass>> = tables.classes.iter().flatten().copied().collect();
        for c in classes {
            let g_nodes = &self.g_nodes;
            self.type_classes.classes[c]
                .members
                .retain(|&g| g_nodes.get(g).is_some());
        }
    }

    /// `DCM2_set_g_node::add_to_local_type_classes(a1, a2)` (0x961130) of the member `a1` of `set`, with the d node
    /// list `a2`. O(k·m) for k classes and m members.
    ///
    /// For each sub class s of `a1`, with C the local class of `a1` for s:
    ///
    /// 1. With no C, a new local class ([`Self::new_local_class`]) in the local table of s.
    /// 2. The sub class ends if `a1` is frozen (+140 = 1), has bit 5 of +488, or has a class of the active tt for s
    ///    (slot 334: its item list +104 is never null). The direction (1) of an anisotropically scalable set (slot
    ///    117) also ends.
    /// 3. With `a2`: the classes after C in the table that holds C, from the next one, until C. The first class D
    ///    whose first member g is not frozen, has no bit 5 of +488, and is equivalent to `a1` in s (slot 340,
    ///    [`Self::geometrically_equivalent`]) includes C (slot 35). Then, if `a1` and g are not offset nodes (slot 12
    ///    of the node data) and the class of g in the active tt is not the class of `a1`, `make_constraint(g, a1,
    ///    equivalence(s), a2, alignment, true)` (0x6003f0) and slot 210 of the new d node. The alignment is
    ///    `measured_alignment` of the directions of `a1` and g for s = 1, else 0. With an offset node, the direction
    ///    goes on to step 5 from D.
    /// 4. Without `a2`: each class D after C whose first member g passes the same tests includes C.
    /// 5. The direction (s = 1) with no equivalent class goes on from C: the first class D (C first) with members and a
    ///    perpendicular class (slot 30) that is not C, whose first member g is not frozen, with `a2`, and whose
    ///    direction is perpendicular to the direction of `a1` (`DCM2_vec_2d::perpendicular`). Then slot 29
    ///    (`add_perpendicular`) of D with C, and the PERPENDICULAR of g and `a1` if the perpendicular class of the
    ///    direction class of `a1` is not the direction class of g.
    ///
    /// Step 2 ends each sub class of a member with its classes, thus steps 3 thru 5 run only for a member with no class
    /// of the active tt for s. Step 5 then reads the direction class of `a1` in the active tt, which is null: the
    /// original cannot run it.
    ///
    /// # Panics
    ///
    /// For a geometry type whose sub classes the port does not have, for the include of two local classes that the
    /// port does not have ([`Self::include_type_class`]), and at step 5 with a perpendicular class.
    pub(crate) fn add_to_local_type_classes(
        &mut self,
        p: Id<Partition>,
        set: Id<GNode>,
        a1: Id<GNode>,
        a2: Option<Id<NodeList<DNode>>>,
    ) {
        let kind = self.geometry(a1).kind;
        for i in 0..n_sub_classes(kind) {
            let s = sub_class(kind, i).unwrap_or_else(|| {
                panic!(
                    "the sub class {i} of the geometry type {} in DCM2_set_g_node::add_to_local_type_classes \
                     (0x961130) comes with task B.5, part t",
                    kind.0
                )
            });
            let c = match self.local_type_class(a1, s) {
                Some(c) => c,
                None => self.new_local_class(set, a1, s),
            };
            let node = &self.g_nodes[a1];
            if node.fixed.0 == FROZEN || node.flags & G_BIT_5 != 0 || self.active_type_class(a1, s).is_some() {
                continue;
            }
            if s == GComp::DIRECTION && self.local_set_anisotropic(set) {
                continue;
            }
            let ring = self.local_ring_of(c);
            if ring.len() <= 1 {
                continue;
            }
            let start = match a2 {
                Some(list) => match self.local_equivalent_class(&ring, c, s, a1) {
                    Some((d, g)) => {
                        self.include_local_class(d, c);
                        let offset = |x: Id<GNode>| self.g_nodes[x].offset_parent.is_some();
                        if !offset(a1) && !offset(g) {
                            self.make_local_equivalence(p, g, a1, s, list);
                            continue;
                        }
                        d
                    }
                    None => c,
                },
                None => {
                    for d in ring_after(&ring, c) {
                        if let Some(g) = self.local_candidate(d)
                            && self.geometrically_equivalent(g, s, a1)
                        {
                            self.include_local_class(d, c);
                        }
                    }
                    c
                }
            };
            if s == GComp::DIRECTION {
                self.add_local_perpendicular(&ring, c, start, a1, a2.is_some());
            }
        }
    }

    /// The first class D after `c` in `ring` (from the next one, until `c`) whose first member g passes
    /// [`Self::local_candidate`] and is equivalent to `a1` in `s` (slot 340 of g with `a1`). O(k) for k classes.
    fn local_equivalent_class(
        &self,
        ring: &[Id<TypeClass>],
        c: Id<TypeClass>,
        s: GComp,
        a1: Id<GNode>,
    ) -> Option<(Id<TypeClass>, Id<GNode>)> {
        ring_after(ring, c).iter().find_map(|&d| {
            let g = self.local_candidate(d)?;
            self.geometrically_equivalent(g, s, a1).then_some((d, g))
        })
    }

    /// The first member (+80 → +56) of the local class `d` if it is not frozen (+140 = 1) and has no bit 5 of +488
    /// (the alignment `+488 & 0x20` is `DCM_ALIGNMENT_NOT_SPECIFIED`), else `None`. O(1).
    fn local_candidate(&self, d: Id<TypeClass>) -> Option<Id<GNode>> {
        let &g = self.type_classes.classes[d].members.first()?;
        let node = &self.g_nodes[g];
        (node.fixed.0 != FROZEN && node.flags & G_BIT_5 == 0).then_some(g)
    }

    /// Slot 35 (`include`) of the local class `d` with the local class `c`. O(m) in the members.
    ///
    /// # Panics
    ///
    /// For a case of the include that the port does not have.
    fn include_local_class(&mut self, d: Id<TypeClass>, c: Id<TypeClass>) {
        if let Err(reason) = self.include_type_class(d, c) {
            panic!("the include of two local classes of a set (0x961130): {reason}");
        }
    }

    /// The `make_constraint` of step 3 of [`Self::add_to_local_type_classes`] for the member `g` of the equivalent
    /// class and `a1`, if the class of g in the active tt for `s` is not the class of `a1` (null). O(1).
    ///
    /// The type is `DCM2_g_component::equivalence(s, type of a1)` (0x562ad0, [`equivalence_type`]). For s = 1, the
    /// alignment is `measured_alignment` (0xb80060) of the direction of `a1` with the direction of g (slot 172, the
    /// direction of g first), else `DCM_ALIGNMENT_NOT_SPECIFIED`. Then `make_constraint(g, a1, type, a2, alignment,
    /// true)` (0x6003f0, [`Self::make_aligned_constraint`]) and slot 210 of the new d node
    /// ([`Self::update_type_classes_of_new_d`]).
    fn make_local_equivalence(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        a1: Id<GNode>,
        s: GComp,
        a2: Id<NodeList<DNode>>,
    ) {
        if self.active_type_class(g, s) == self.active_type_class(a1, s) {
            return;
        }
        let kind = equivalence_type(s, self.geometry(a1).kind.0);
        let alignment = if s == GComp::DIRECTION {
            let view = self.bond_globals().view;
            let other = self.bond_geometry(g).direction(&view);
            let this = self.bond_geometry(a1).direction(&view);
            measured_alignment(this, self.globals.resolutions.angular, other)
        } else {
            0
        };
        let d = self.make_aligned_constraint(g, a1, ConstraintKind(kind), a2, alignment);
        self.update_type_classes_of_new_d(p, d);
    }

    /// Step 5 of [`Self::add_to_local_type_classes`] (`LABEL_24` of 0x961130) from the class `start` of `ring`: the
    /// search of a perpendicular member for the direction class `c` of `a1`. O(k) for k classes.
    ///
    /// The walk reads the direction of `a1` (slot 172) first. A class D with members and a perpendicular class (slot
    /// 30, +120) that is not `c` is a candidate. Its first member g must not be frozen, and with `a2` (`with_list`)
    /// the direction of g must be perpendicular to the direction of `a1` (the angular resolution A greater than the
    /// absolute dot product, `comisd` with `ja`).
    ///
    /// # Panics
    ///
    /// For a found class: the next step reads the perpendicular class of the direction class of `a1` in the active tt,
    /// which is null ([`null_class`]).
    fn add_local_perpendicular(
        &self,
        ring: &[Id<TypeClass>],
        c: Id<TypeClass>,
        start: Id<TypeClass>,
        a1: Id<GNode>,
        with_list: bool,
    ) {
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let v26 = self.bond_geometry(a1).direction(&view);
        let Some(first) = ring.iter().position(|&x| x == start) else {
            return;
        };
        let n = ring.len();
        for k in 0..n {
            let d = ring[(first + k) % n];
            if k > 0 && d == c {
                return;
            }
            let class = &self.type_classes.classes[d];
            let Some(&g) = class.members.first() else {
                continue;
            };
            if class.perpendicular == Some(c) || self.g_nodes[g].fixed.0 == FROZEN || !with_list {
                continue;
            }
            let v28 = self.bond_geometry(g).direction(&view);
            if angular > v26.dot(v28).abs() {
                null_class(
                    "the perpendicular class of the direction class of a member with no class in \
                     DCM2_set_g_node::add_to_local_type_classes",
                    0x96_1130,
                );
            }
        }
    }

    /// The classes of the local table that holds the class `c` (of any set: a member that moved to another set with no
    /// `remove_from_set` keeps its old classes), from the head. Each class is in one table, thus the order of the map
    /// has no effect. A class that is in no local table gives only itself. O(s·k) for s sets and k classes.
    fn local_ring_of(&self, c: Id<TypeClass>) -> Vec<Id<TypeClass>> {
        let index = self.type_classes.classes[c].index;
        self.type_classes
            .local_tables
            .values()
            .map(|t| &t.classes[index])
            .find(|list| list.contains(&c))
            .cloned()
            .unwrap_or_else(|| vec![c])
    }

    /// Slot 117 (`any_kind_of_anisotropically_scalable_set`) of `set`: a uni- or a bi-scalable set. O(1).
    fn local_set_anisotropic(&self, set: Id<GNode>) -> bool {
        self.g_nodes[set]
            .app_set
            .as_deref()
            .is_some_and(|d| d.kind.anisotropic())
    }

    /// `DCM2_types_tables::erase_empty_classes()` (0xb35ed0) of the local tables of `set`: each class with no type
    /// node, in each of the 20 tables from the head, gets slot 21 (`erase`, [`Self::erase_local_class`]). O(k) for k
    /// classes.
    pub(crate) fn erase_empty_local_classes(&mut self, set: Id<GNode>) {
        let Some(tables) = self.type_classes.local_tables.get(&set) else {
            return;
        };
        let classes: Vec<Id<TypeClass>> = tables.classes.iter().flatten().copied().collect();
        for c in classes {
            if self.type_classes.classes[c].members.is_empty() {
                self.erase_local_class(set, c);
            }
        }
    }

    /// Slot 21 (`erase`, 0xb3b230) of the local class `c` of `set`: [`Self::drop_local_class`], and the class leaves
    /// its local table. O(m + k) for m members and k classes.
    fn erase_local_class(&mut self, set: Id<GNode>, c: Id<TypeClass>) {
        let index = self.type_classes.classes[c].index;
        self.drop_local_class(c);
        if let Some(tables) = self.type_classes.local_tables.get_mut(&set) {
            tables.classes[index].retain(|&x| x != c);
        }
    }

    /// `DCM2_type_class::erase()` (0xb3b230) of a local class: a local class has no bond item, and the type node of
    /// each member leaves the record of the tt 2 of the member if the record still holds it (a member that
    /// `add_to_local_classes` gave a new class keeps the new entry). O(m) in the members.
    fn drop_local_class(&mut self, c: Id<TypeClass>) {
        let Some(class) = self.type_classes.classes.remove(c) else {
            return;
        };
        for g in class.members {
            let key = (g, LOCAL_TT, class.index);
            if self.type_classes.type_nodes.get(&key) == Some(&c) {
                self.type_classes.type_nodes.remove(&key);
            }
        }
    }

    /// `DCM2_set_g_node::force_contradictions_from_local_class(c)` (0x961670) of `set`. O(k²) for k classes.
    ///
    /// A scalable set (7) skips each component with a bit of 0x86, and a uni- or a bi-scalable set (8 and 9) skips
    /// the direction (1). For a local table of `c` with two or more classes: the walk from the head finds each class
    /// whose class in the active tt (`DCM2_type_class::type_class(c)`) includes a contradiction (the state 5). For
    /// each such class X, each later class of the table with the same class X gives `force_contradicted` of X
    /// ([`Self::overdefine_class`]). The walk ends when the class after the next class is the head again.
    ///
    /// `force_contradicted` of a class in the state 5 changes no state and no byte, thus the function changes
    /// nothing. The port has the walk for its reads.
    ///
    /// # Panics
    ///
    /// For a local class with no class in the active tt for `c`: the original reads a null class.
    pub(crate) fn force_contradictions_from_local_class(&mut self, set: Id<GNode>, c: GComp) {
        let kind = self.geometry(set).kind.0;
        if kind == 7 {
            if c.0 & 0x86 != 0 {
                return;
            }
        } else if matches!(kind, 8 | 9) && c == GComp::DIRECTION {
            return;
        }
        let ring = self.local_types_table(set, c);
        let n = ring.len();
        if n < 2 {
            return;
        }
        let global = |s: &Self, i: usize| {
            s.sub_class_of(ring[i % n], c)
                .unwrap_or_else(|| null_class("force_contradictions_from_local_class", 0x96_1670))
        };
        // The indices of the walk of the decompiled function: v4 is the class X, v5 the class of the inner walk.
        let mut v4 = 0;
        'outer: loop {
            let v6 = loop {
                let v6 = global(self, v4);
                if self.type_classes.classes[v6].includes_contradiction() {
                    break v6;
                }
                // LABEL_9 with v5 = head.
                v4 = (v4 + 1) % n;
                if (v4 + 1) % n == 0 {
                    return;
                }
            };
            let mut v5 = (v4 + 1) % n;
            loop {
                while global(self, v5) != v6 {
                    v5 = (v5 + 1) % n;
                    if v5 == 0 {
                        // `goto LABEL_9` with v5 = head.
                        v4 = (v4 + 1) % n;
                        if (v4 + 1) % n == 0 {
                            return;
                        }
                        continue 'outer;
                    }
                }
                self.overdefine_class(v6);
                v5 = (v5 + 1) % n;
                if v5 == 0 {
                    break;
                }
            }
            v4 = (v4 + 1) % n;
            if (v4 + 1) % n == 0 {
                return;
            }
        }
    }

    /// `DCM2_g_node::remove_from_set()` (0x5f8410) of `g` for its local type nodes: if `g` is in a set (slots 10 and
    /// 7 of its list), the type node of each sub class of the tt 2 gets slot 21 (it leaves its class), then
    /// `delete_local_type_nodes` (0xb39090) deletes the record of the tt 2. O(k·m) for k entries and m members.
    pub(crate) fn remove_local_type_nodes(&mut self, g: Id<GNode>) {
        if self.my_set(g).is_none() {
            return;
        }
        for index in 0..TABLE_COUNT {
            if let Some(c) = self.type_classes.type_nodes.remove(&(g, LOCAL_TT, index))
                && let Some(class) = self.type_classes.classes.get_mut(c)
            {
                class.members.retain(|&x| x != g);
            }
        }
    }

    /// `DCM2_types_tables::clean_up()` (0xb35cf0) of the local tables of `set` in `DCM2_set_g_node::erase` (0x961d90):
    /// each local class gets slot 21 ([`Self::drop_local_class`]), and the tables go with the set. O(k + m) for k
    /// classes and m members.
    pub(crate) fn erase_local_tables(&mut self, set: Id<GNode>) {
        let Some(tables) = self.type_classes.local_tables.remove(&set) else {
            return;
        };
        for c in tables.classes.into_iter().flatten() {
            self.drop_local_class(c);
        }
    }
}

/// The items of the circular list `ring` after `c`, from the next one, until `c` (not included). Empty if `c` is
/// not in the list. O(k).
fn ring_after<T>(ring: &[Id<T>], c: Id<T>) -> Vec<Id<T>> {
    let Some(i) = ring.iter().position(|&x| x == c) else {
        return Vec::new();
    };
    (1..ring.len()).map(|k| ring[(i + k) % ring.len()]).collect()
}

/// `DCM2_g_component::equivalence(type)` (0x562ad0) of the component `c` for a geometry of the type `kind`: the
/// dimension type of the equivalence of two geometries in `c`. O(1).
///
/// 1 gives 4 (PARALLEL), 2 gives 12, or 44 for an ellipse (3), 4 gives 45, and 512 gives 2. 9, 0x8000, 196608, 16385,
/// 1024, 1025, and 4353 give 6, and 514, 519, 520, 647, 8193, 8321, and 16513 give 6. Each other component gives 3.
#[must_use]
pub(crate) const fn equivalence_type(c: GComp, kind: i32) -> i32 {
    match c.0 {
        1 => 4,
        2 if kind == 3 => 44,
        2 => 12,
        4 => 45,
        512 => 2,
        9 | 514 | 519 | 520 | 647 | 1024 | 1025 | 4353 | 8193 | 8321 | 16385 | 16513 | 0x8000 | 196_608 => 6,
        _ => 3,
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::{LOCAL_TT, equivalence_type, ring_after};
    use crate::model::arena::{Arena, Id};
    use crate::system::System;
    use crate::system::nodes::GNode;
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::type_classes::{FcState, GComp};

    /// The points 1 and 2 and the line 3 in an internal rigid set of the main partition, with the type classes on
    /// (option 10510 is 1). The fixed point 4 is outside the set.
    fn rigid_set() -> (System<TestApp>, Id<GNode>, [Id<GNode>; 4]) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Point([0.0, 0.0]));
        app.shapes.insert(2, Shape::Point([1.0, 0.0]));
        app.shapes.insert(3, Shape::Line([0.0, 1.0], [1.0, 0.0]));
        app.shapes.insert(4, Shape::Point([3.0, 0.0]));
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let unknown = s.partitions[s.main].unknown;
        let set = s.new_internal_set(unknown);
        for &m in &g[..3] {
            s.add_to_set(m, set);
        }
        s.fix(g[3]);
        (s, set, g)
    }

    /// `add_to_set` (0x5faf70) gives each sub class of a new member a local class of its own: the points get a class
    /// of 512, and the line a class of 1 and a class of 1025. The classes go to the tails of their tables.
    #[test]
    fn a_new_member_gets_a_local_class_for_each_sub_class() {
        let (s, set, g) = rigid_set();
        let points = s.local_types_table(set, GComp::POSITION);
        assert_eq!(points.len(), 2);
        assert_eq!(s.local_type_class(g[0], GComp::POSITION), Some(points[0]));
        assert_eq!(s.local_type_class(g[1], GComp::POSITION), Some(points[1]));
        assert_eq!(s.type_classes.classes[points[1]].number, 2);
        assert_eq!(s.local_types_table(set, GComp::DIRECTION).len(), 1);
        assert_eq!(s.local_types_table(set, GComp::LINE).len(), 1);
        assert!(
            s.local_type_class(g[3], GComp::POSITION).is_none(),
            "a node outside the set"
        );
        let c = s.local_type_class(g[2], GComp::LINE).expect("the local line class");
        assert_eq!(s.type_classes.classes[c].tt, LOCAL_TT);
        assert_eq!(s.type_classes.classes[c].state, FcState::Free);
    }

    /// `complete_local_tables` (0x965010) makes no new class for a member with classes, and the erase of the set
    /// takes its classes and the type nodes of the tt 2 of its members.
    #[test]
    fn the_completion_keeps_the_classes_and_the_erase_takes_them() {
        let (mut s, set, g) = rigid_set();
        let main = s.main;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        let before = s.local_types_table(set, GComp::POSITION);
        s.complete_local_tables(main, set, Some(a1));
        assert_eq!(s.local_types_table(set, GComp::POSITION), before);
        // `DCM2_type_class::type_class(512)` of a local class gives the class of its member in the active tt.
        let global = s.sub_class_of(before[0], GComp::POSITION);
        assert_eq!(global, s.type_classes.type_class_unchecked(g[0], GComp::POSITION, 0));
        assert!(global.is_some());
        s.erase_local_tables(set);
        assert!(s.local_types_table(set, GComp::POSITION).is_empty());
        assert!(s.local_type_class(g[0], GComp::POSITION).is_none());
        assert!(s.type_classes.classes.get(before[0]).is_none());
    }

    /// `DCM2_between_fixed::add_to_local_type_classes` (0x257860) of two members with classes: the class of the
    /// first member includes the class of the second, which stays empty until `erase_empty_classes`. The cacher of
    /// `add_set_coincidents` then hits the second member after the first.
    #[test]
    fn the_between_fixed_merge_includes_the_class_of_the_second_member() {
        let (mut s, set, g) = rigid_set();
        let c1 = s.local_type_class(g[0], GComp::POSITION).expect("a class");
        let c2 = s.local_type_class(g[1], GComp::POSITION).expect("a class");
        s.between_fixed_local_classes(true, g[0], g[1], set, GComp::POSITION);
        assert_eq!(
            s.local_type_class(g[1], GComp::POSITION),
            Some(c2),
            "the byte +32 stops the merge"
        );
        s.between_fixed_local_classes(false, g[0], g[1], set, GComp::POSITION);
        assert_eq!(s.local_type_class(g[1], GComp::POSITION), Some(c1));
        assert_eq!(s.type_classes.classes[c1].members, [g[1], g[0]]);
        assert!(s.type_classes.classes[c2].members.is_empty());
        let mut cache = std::collections::HashSet::new();
        assert!(!s.local_cacher_hit(&cache, g[0]));
        s.local_cacher_cache(&mut cache, g[0]);
        assert!(s.local_cacher_hit(&cache, g[1]));
        s.erase_empty_local_classes(set);
        assert_eq!(s.local_types_table(set, GComp::POSITION), [c1]);
    }

    /// The table of `DCM2_g_component::equivalence` (0x562ad0), read from its decompiled branches.
    #[test]
    fn the_equivalence_type_of_each_component() {
        let cases = [
            (1, 1, 4),
            (2, 2, 12),
            (2, 3, 44),
            (3, 0, 3),
            (4, 3, 45),
            (9, 16, 6),
            (512, 0, 2),
            (514, 2, 6),
            (519, 3, 6),
            (520, 17, 6),
            (521, 0, 3),
            (647, 19, 6),
            (1024, 1, 6),
            (1025, 1, 6),
            (1026, 1, 3),
            (4353, 6, 6),
            (4481, 20, 3),
            (8193, 4, 6),
            (8321, 18, 6),
            (16385, 5, 6),
            (16513, 21, 6),
            (0x8000, 26, 6),
            (196_608, 10, 6),
            (196_640, 7, 3),
            (0x4_0000, 13, 3),
        ];
        for (c, kind, expected) in cases {
            assert_eq!(equivalence_type(GComp(c), kind), expected, "the component {c}");
        }
    }

    /// The walk of `v11 = next(v6)` until `v6` of `add_to_local_type_classes` (0x961130): from the next class, with
    /// the wrap at the end of the table.
    #[test]
    fn the_walk_after_a_class_wraps_and_stops_before_it() {
        let mut arena: Arena<u8> = Arena::new();
        let ids: Vec<_> = (0..3).map(|i| arena.insert(i)).collect();
        assert_eq!(ring_after(&ids, ids[1]), [ids[2], ids[0]]);
        assert_eq!(ring_after(&ids, ids[2]), [ids[0], ids[1]]);
        assert!(ring_after(&ids[..1], ids[0]).is_empty());
        assert!(ring_after(&ids[..2], ids[2]).is_empty());
    }
}
