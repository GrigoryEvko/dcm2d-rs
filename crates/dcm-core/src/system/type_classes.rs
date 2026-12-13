//! The type classes (`DCM2_type_class`, notes section 124, task B.5, part t).
//!
//! A type class is a group of g nodes that share one component (`DCM2_g_comp`). For example, all the coincident points
//! share one position class, and all the parallel lines share one direction class. The prune rules read the classes.
//!
//! # The data
//!
//! The original has a class tree (`DCM2_type_class`, `DCM2_dir_type_class`, `DCM2_pos_type_class`,
//! `DCM2_scalar_type_class`, `DCM2_vec_2d_type_class`, notes 124.9). The subclasses add few fields and override few
//! slots, thus the port has one [`TypeClass`] with a [`ClassFlavour`]. The classes and the bond items
//! (`DCM2_tc_h_node`) are in two arenas of [`TypeClasses`], with ids, as the nodes are in the arenas of the system.
//!
//! A `Vec` keeps the order of a circular list of the original from its head. A new class, a new type node, and a new
//! bond item go to the lists as in the original: the `DCM2_node` constructor (0x730330) puts a node at the head of
//! its list, and the class constructor (0xb32570) then moves the class to the tail of its table.

use std::collections::HashMap;

use d3u::geom::Vec2;

use super::Partition;
use super::nodes::{Bond, GNode};
use crate::model::arena::{Arena, Id};
use crate::model::kinds::GeometryKind;

pub(crate) mod alignment;
pub(crate) mod coincident;
pub(crate) mod contradiction;
pub(crate) mod equivalent;
pub(crate) mod internal_freedom;
pub(crate) mod local;
pub(crate) mod make;
pub(crate) mod merge;
pub(crate) mod symmetric_about;
pub(crate) mod vector;

pub use alignment::{AlignmentClass, AlignmentNode};
pub use coincident::MutualCoincident;
pub use internal_freedom::{
    ConstrainedValue, EqualIntfNode, FreedomList, InternalFreedom, constrainable_internal_freedom_type, d_type,
    intf_index, n_constrainable_internal_freedoms,
};
pub use make::sub_class;
pub use vector::ConstrainedVector;

/// The count of the types tables of one `DCM2_types_tables` (+16 thru +168): one for each index of
/// [`GComp::index`].
pub const TABLE_COUNT: usize = 20;

/// The masks of the 20 types tables, by index: `CSWTCH.1194` (0xbaa380, measured with `gdb` on the file), the table
/// of `DCM2_type_class_of_index` (0xb32420) and of `DCM2_types_tables::initialise` (0xb35df0).
const TABLE_MASKS: [u32; TABLE_COUNT] = [
    1, 512, 1025, 514, 519, 8193, 16385, 647, 8321, 4353, 4481, 16513, 9, 520, 32768, 2073, 196_608, 262_144, 524_288,
    196_640,
];

/// A `DCM2_g_comp`: a bit mask of the components of a geometry (notes 124.1).
///
/// The bits, from the table of [`GComp::of_kind`] (a guess of the notes): 0x1 the direction, 0x2 the radius, 0x4 the
/// second radius, 0x80 the offset distance, 0x200 the position (the centre), 0x400 the offset of a line, 0x8000 the
/// relative transform, 0x40000 a scalar, and 0x80000 a 2D vector.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug, Default)]
pub struct GComp(pub u32);

impl GComp {
    /// No component: a star, a chain, and a node that is not a geometry
    pub const NONE: Self = Self(0);
    /// The direction (the table of the index 0, the only table of `DCM2_dir_type_class`)
    pub const DIRECTION: Self = Self(1);
    /// The position of a point, or the centre of a circle
    pub const POSITION: Self = Self(512);
    /// The offset of a line, without the direction: a star of the component 1 with a line gact gives it
    pub const LINE_OFFSET: Self = Self(1024);
    /// A line: the direction and the offset
    pub const LINE: Self = Self(1025);
    /// A circle: the centre and the radius
    pub const CIRCLE: Self = Self(514);
    /// An ellipse (the type 3): the direction, the two radii, and the centre. The table of the index 4.
    pub const ELLIPSE: Self = Self(519);
    /// A parametric curve of the application (the type 4): the direction and the shape bit 0x2000. The table of the
    /// index 5.
    pub const PARAMETRIC: Self = Self(8193);
    /// A spline (the type 5): the direction and the shape bit 0x4000. The table of the index 6.
    pub const SPLINE: Self = Self(16385);
    /// A conic (the type 6): the direction and the conic bits 0x1100. The table of the index 9.
    pub const CONIC: Self = Self(4353);
    /// An offset of an ellipse (the type 19): the ellipse with the offset distance 0x80. The table of the index 7.
    pub const OFFSET_ELLIPSE: Self = Self(647);
    /// An offset of a parametric curve (the type 18): the parametric curve with the offset distance 0x80. The table of
    /// the index 8.
    pub const OFFSET_PARAMETRIC: Self = Self(8321);
    /// An offset of a conic (the type 20): the conic with the offset distance 0x80. The table of the index 10.
    pub const OFFSET_CONIC: Self = Self(4481);
    /// An offset of a spline (the type 21): the spline with the offset distance 0x80. The table of the index 11.
    pub const OFFSET_SPLINE: Self = Self(16513);
    /// A linear pattern (the type 16): the direction and the pattern value (0x8, `d_type` 27). The table of the index
    /// 12.
    pub const LINEAR_PATTERN: Self = Self(9);
    /// A circular pattern (the type 17): the centre and the pattern value (0x8). The table of the index 13.
    pub const CIRCULAR_PATTERN: Self = Self(520);
    /// A relative transform node
    pub const RELATIVE_TRANSFORM: Self = Self(0x8000);
    /// A scalar: the value of a variable g node (the sub class of the type 13, the table of the index 17)
    pub const SCALAR: Self = Self(0x40000);
    /// A 2D vector: the value of a vector value g node (the sub class of the type 14, the table of the index 18)
    pub const VECTOR: Self = Self(0x80000);
    /// A rigid set (`DCM_SET`, the type 10): the sub class of the type, the table of the index 16
    pub const RIGID_SET: Self = Self(196_608);
    /// A scalable set (`DCM_SCALABLE_SET`, the type 7): the sub class of the type, the table of the index 19
    pub const SCALABLE_SET: Self = Self(196_640);

    /// `DCM2_g_component(DCM2_geometry_type)` (0x562080): the full mask of a geometry type. O(1).
    #[must_use]
    pub const fn of_kind(kind: GeometryKind) -> Self {
        Self(match kind.0 {
            0 => 512,
            1 => 1025,
            2 | 12 => 514,
            3 => 519,
            4 => 8193,
            5 => 16385,
            6 => 4353,
            7 => 196_640,
            8 => 196_672,
            9 => 3_342_336,
            10 => 196_608,
            11 | 13 | 27 => 262_144,
            14 => 524_288,
            15 | 22..=24 => 0,
            16 => 9,
            17 => 520,
            18 => 8321,
            19 => 647,
            20 => 4481,
            21 => 16513,
            25 => 2073,
            26 => 0x8000,
            _ => 2,
        })
    }

    /// The mask AND 0xFFFFFEE1 of `DCM2_g_node::g_comp_rigid` (0x27b300) and of `DCM2_h_node::applies_to`
    /// (0x61eab0): the mask without the sizes and the shape bits (0x2, 0x4, 0x8, 0x10, and 0x100). O(1).
    #[must_use]
    pub const fn rigid(self) -> Self {
        Self(self.0 & 0xFFFF_FEE1)
    }

    /// `DCM2_g_component::has_sub_component(c)`: `(c & self) == c`. O(1).
    #[must_use]
    pub const fn has_sub_component(self, c: Self) -> bool {
        c.0 & self.0 == c.0
    }

    /// `DCM2_type_class_index(g_comp)` (0xb32290): the index of the types table of the mask, or `None` (−1) for a
    /// mask with no table. The index 2 accepts 1024 and 1025. O(1).
    #[must_use]
    pub fn index(self) -> Option<usize> {
        if self.0 == 1024 {
            return Some(2);
        }
        TABLE_MASKS.iter().position(|&m| m == self.0)
    }

    /// The entry of the type nodes record (`DCM2_type_nodes`) that `DCM2_geometry_type_class_data::type_node`
    /// (0x614cc0) reads for the mask, as the index of the types table of that entry, or `None` (the result 0). O(1).
    ///
    /// The switch accepts more masks than [`Self::index`]: the bit 0x1 is optional for 0x200, 0x2000, 0x2080, 0x4000,
    /// 0x4080, 0x1000, and 0x1100, and 0x1080 reads the entry of 4481. Thus `type_node(513)` of an ellipse (the rigid
    /// mask of the type 3) gives the type node of its position.
    #[must_use]
    pub const fn entry_index(self) -> Option<usize> {
        Some(match self.0 {
            1 => 0,
            0x200 | 0x201 => 1,
            0x400 | 0x401 => 2,
            514 => 3,
            519 => 4,
            0x2000 | 0x2001 => 5,
            0x4000 | 0x4001 => 6,
            647 => 7,
            0x2080 | 0x2081 => 8,
            0x1000 | 0x1001 | 0x1100 | 0x1101 => 9,
            0x1080 | 0x1181 => 10,
            0x4080 | 0x4081 => 11,
            9 => 12,
            520 => 13,
            0x8000 => 14,
            2073 => 15,
            196_608 => 16,
            0x4_0000 => 17,
            0x8_0000 => 18,
            196_640 => 19,
            _ => return None,
        })
    }

    /// `DCM2_type_class_of_index(i)` (0xb32420): the mask of the types table `i`, or `None` for an index that is not
    /// 0 thru 19. O(1).
    #[must_use]
    pub fn of_index(i: usize) -> Option<Self> {
        TABLE_MASKS.get(i).map(|&m| Self(m))
    }
}

/// A `DCM2_freedom_constrained_state`: the dword +32 of the constrained freedom of a class (class +112, notes 124.5).
/// The names are the guess of the notes.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum FcState {
    /// 0: no constraint fixes the class
    #[default]
    Free,
    /// 1: partially defined (`partially_define`, 0x3021d0)
    PartiallyDefined,
    /// 2: defined
    Defined,
    /// 3: fixed (`set_fixed_excitation`, 0xb3d360, of a fixed g node)
    Fixed,
    /// 4: frozen (`set_frozen_excitation`, 0xb3d440, of a frozen g node)
    Frozen,
    /// 5: contradicted (`overdefine`, 0x3021f0, and the debug text "Contradicted state")
    Contradicted,
}

impl FcState {
    /// `DCM2_merge_fcs(self, other)` (0x330650): the merge of two states. O(1).
    #[must_use]
    pub const fn merge(self, other: Self) -> Self {
        use FcState::{Contradicted, Defined, Fixed, Free, Frozen, PartiallyDefined};
        match (self, other) {
            (Free, b) => b,
            (PartiallyDefined, Defined) => Defined,
            (PartiallyDefined, Fixed | Frozen | Contradicted)
            | (Defined, Defined | Fixed | Frozen | Contradicted)
            | (Fixed, PartiallyDefined | Defined | Frozen | Contradicted)
            | (Frozen, PartiallyDefined | Defined | Fixed | Frozen | Contradicted) => Contradicted,
            (a, _) => a,
        }
    }
}

/// A `DCM2_tt_status`: the dword +8 of a `DCM2_types_tables`, and the dword +48 of each of its tables (notes 124.2).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct TtStatus(pub i32);

impl TtStatus {
    /// 0: the status of `DCM2_types_tables::initialise` (0xb35df0)
    pub const NONE: Self = Self(0);
    /// 1: the classes can change (`update_type_classes_from_constraints`, `modify_type_classes` 0xb32240)
    pub const MODIFY: Self = Self(1);
    /// 2: the classes are read only (step 12 of `prepare_for_resolve`)
    pub const READ_ONLY: Self = Self(2);
    /// 3: the status of `DCM2_types_tables::clean_up` (0xb35cf0). A guess: the tables are not valid.
    pub const CLEANED: Self = Self(3);

    /// `type_classes_exist` (0xb32260): the status is 1 or 2. O(1).
    #[must_use]
    pub const fn classes_exist(self) -> bool {
        matches!(self.0, 1 | 2)
    }
}

/// The subclass of a type class: the vtable of its constructor (notes 124.9).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ClassFlavour {
    /// `DCM2_dir_type_class` (0x80 bytes, vtable 0xe2e408): the class of the table of the index 0
    Dir,
    /// `DCM2_pos_type_class` (0x78 bytes, vtable 0xe2e5c8): the class of all other tables of a geometry
    Pos,
    /// `DCM2_scalar_type_class` (0x80 bytes, vtable 0xe2eb00, constructor 0xb39f70): the class of a variable g node,
    /// with the scalar type of the node (class +120, slot 335 of the node: `DCM2_variable_g_node::scalar_type`,
    /// 0x287bd0, which gives +556)
    Scalar(i32),
    /// `DCM2_vec_2d_type_class` (0x78 bytes, vtable 0xe2ecc0, constructor 0xb3a0f0): the class of a vector value g
    /// node (the table of the index 18), with a `DCM2_constrained_vector` (0x70 bytes, constructor 0x304780) as its
    /// constrained freedom. Its own slots are `can_be_merged` (slot 36, 0xb33190), `satisfied` (slot 43, 0xb31590),
    /// the excitations (slots 44 and 45, 0xb3d8b0 and 0xb3d990), and `fixed_solution_is_identical_to` (0xb3da70).
    /// The other slots are the slots of the scalar class, except `symmetric` (slot 33, the base 0xb32050). Refer to
    /// the module `type_classes/vector.rs`.
    Vector,
}

/// A `DCM2_type_class` (notes 124.3).
#[derive(Clone, Debug)]
pub struct TypeClass {
    /// The subclass
    pub flavour: ClassFlavour,
    /// The partition of the global data (+56) that holds the types tables of the class
    pub partition: Id<Partition>,
    /// The tt of the types table (table +24)
    pub tt: u8,
    /// The index of the types table (the owner list +8): its mask (+44) is the kind of the class
    pub index: usize,
    /// The number of the class in its table (+96): the last number of the table (+40) after the increase
    pub number: u32,
    /// The g nodes of the type nodes (the list +72), from the head
    pub members: Vec<Id<GNode>>,
    /// The bond items (the list +104, `DCM2_tc_h_node`), from the head
    pub items: Vec<Id<TcItem>>,
    /// The count of the active bond items (the dword +16 of the list +104): `DCM2_ap_node::passify` (0x61da80)
    /// decreases it
    pub active_items: i32,
    /// The state of the constrained freedom (+112 → +32)
    pub state: FcState,
    /// The g node whose geometry the constrained freedom holds (the copy of `DCM2_constrained_geometry::merge`,
    /// 0x303020, for the states 2 thru 4)
    pub constrained_geometry: Option<Id<GNode>>,
    /// The first copy (+72) of the constrained geometry when it is not the geometry of the node: the view of the
    /// solved copy of `DCM2_constrained_to_excited::define_from` (0x4ad2c0). `None` for a copy of the geometry of
    /// [`Self::constrained_geometry`].
    pub(crate) solved: Option<equivalent::GeoView>,
    /// The three values (+72, +80, +88) of the `DCM2_constrained_value` of a scalar class in the states 2 thru 4: the
    /// value of the variable at `DCM2_scalar_type_class::set_fixed_excitation` (0xb3d6c0) or `set_frozen_excitation`
    /// (0xb3d7b0) three times, the three required values of `DCM2_constrained_to_excited::propagate_equations`
    /// (0x4a9f20), or the copy of a merge. `None` for the other classes.
    pub scalar_value: Option<[f64; 3]>,
    /// The three vectors (+64, +80, +96) of the `DCM2_constrained_vector` of a vector class in the states 2 thru 4:
    /// the value of the vector value g node at `DCM2_vec_2d_type_class::set_fixed_excitation` (0xb3d8b0) or
    /// `set_frozen_excitation` (0xb3d990) three times, or the copy of a merge. `None` for the other classes, and for
    /// a vector class in the states 0, 1, and 5 that never had a copy (the constructor 0x304780 writes (0, 0) three
    /// times).
    pub vector_value: Option<[Vec2; 3]>,
    /// The perpendicular class of a dir class (+120)
    pub perpendicular: Option<Id<TypeClass>>,
}

impl TypeClass {
    /// The kind of the class: the mask of its types table (owner list +8 → +44). O(1).
    #[must_use]
    pub fn kind(&self) -> GComp {
        GComp::of_index(self.index).expect("a class is in one of the 20 tables")
    }

    /// `DCM2_type_class::includes_contradiction()` (0xb32910): the state is 5. O(1).
    #[must_use]
    pub fn includes_contradiction(&self) -> bool {
        self.state == FcState::Contradicted
    }
}

/// A bond item of a class: `DCM2_tc_h_node` (0x70 bytes, vtable 0xe2e788) or `DCM2_tc_rigid_star_h_node` (0x78
/// bytes, vtable 0xe2e9d8) in the list +104 of the class (notes 124.6).
#[derive(Clone, Debug)]
pub struct TcItem {
    /// The bond (+64)
    pub bond: Id<Bond>,
    /// The class of this end (+8 → +24)
    pub class: Id<TypeClass>,
    /// The item of the other end of the same d node (+80)
    pub partner: Option<Id<TcItem>>,
    /// The dword +52 of the `DCM2_ap_node`: 1 after `passify` (0x61da80)
    pub passive: bool,
    /// The third g node (+112) of a `DCM2_tc_rigid_star_h_node` or of a `DCM2_tc_star_h_node` (a midpoint): the g node
    /// of the first bond of the third star d node (star +544 → +120 → +8 → +24). `None` for a `DCM2_tc_h_node`.
    pub rigid_star_hub: Option<Id<GNode>>,
}

/// One `DCM2_types_tables` (notes 124.2): the 20 tables of one tt of one global data.
#[derive(Clone, Debug)]
pub struct TypesTables {
    /// The status (+8, and +48 of each table)
    pub status: TtStatus,
    /// The byte +12: a merge changed a state to 5
    pub contradicted: bool,
    /// The last class number of each table (+40)
    pub last_numbers: [u32; TABLE_COUNT],
    /// The classes of each table (the list +8), from the head
    pub classes: [Vec<Id<TypeClass>>; TABLE_COUNT],
    /// The first case of the make that the port does not have: the function, its address, and the task. The port
    /// makes the remaining classes, and each reader of the classes panics with this text (refer to
    /// [`TypeClasses::assert_complete`]).
    pub unported: Option<String>,
    /// All the different cases of the make that the port does not have, in the sequence of the walk. The first one
    /// is [`Self::unported`]. O(m) for m cases at each new mark.
    pub marks: Vec<String>,
    /// The cases of the direction alignment table of the same tt (global data +288 + 8·tt) that the port does not
    /// have (refer to the module `type_classes/alignment.rs`). From reading: the functions of that table write only the direction alignment
    /// classes and nodes, and the byte +100 (`set_not_resolvable`), not the 20 tables and not the bond items. Thus
    /// these cases do not stop a reader of the type classes. A reader of the direction alignment classes
    /// (`relative_alignment`, 0x3b9700) stops at them. No model reaches such a case, thus the make stops at once
    /// (`mark_alignment_unported`), and only the unit tests write this list.
    pub alignment_marks: Vec<String>,
    /// The byte +52 of the table of the index 0: `DCM2_types_table::tidy_perpendiculars` (0xb35b00) writes 1 at the
    /// end of the make. Then an include or a PERPENDICULAR tidies the perpendicular links at once.
    pub perpendiculars_tidied: bool,
    /// The classes of the direction alignment table of the same tt (the list +8 of the table), from the head
    pub alignment_classes: Vec<AlignmentClass>,
    /// The last class number of the direction alignment table (+28)
    pub alignment_last_number: u32,
    /// The direction alignment node of each g node with one in this table (slot 4 of the type nodes record of the g
    /// node)
    pub alignment_nodes: HashMap<Id<GNode>, AlignmentNode>,
}

impl Default for TypesTables {
    fn default() -> Self {
        Self {
            status: TtStatus::NONE,
            contradicted: false,
            last_numbers: [0; TABLE_COUNT],
            classes: std::array::from_fn(|_| Vec::new()),
            unported: None,
            marks: Vec::new(),
            alignment_marks: Vec::new(),
            perpendiculars_tidied: false,
            alignment_classes: Vec::new(),
            alignment_last_number: 0,
            alignment_nodes: HashMap::new(),
        }
    }
}

/// The type classes of all partitions: the arenas of the classes and of the bond items, the types tables of each
/// global data and tt, and the type nodes of each g node.
///
/// # The check of the readers
///
/// At a case that the port does not have, the make of the classes stops at once, except at a case of
/// `make::DEFERRED_MARKS` in a partition with no part child that has no cache. For these cases, `gdb` on the original
/// measured no callback and no change of the graph from the case to the end of the make. The make then continues, and
/// writes the name of the case into the tables ([`TypesTables::unported`]). Thus the fields are crate-private, and
/// each public reader of the classes panics with that name ([`Self::assert_complete`]): no public reader can read
/// incomplete tables. The make itself, and the unit tests that read incomplete tables on purpose, use the readers with
/// `unchecked` in their names.
#[derive(Debug, Default)]
pub struct TypeClasses {
    /// The classes
    pub(crate) classes: Arena<TypeClass>,
    /// The bond items
    pub(crate) items: Arena<TcItem>,
    /// The types tables of each partition (global data +272 + 8·tt)
    pub(crate) tables: HashMap<(Id<Partition>, u8), TypesTables>,
    /// The type node of each g node, tt, and table index: the `DCM2_type_nodes` record of the `DCM2_g_type_class_data`
    /// (g +440). Slot 332 (`type_node`, 0x614cc0) is a look up here.
    pub(crate) type_nodes: HashMap<(Id<GNode>, u8, usize), Id<TypeClass>>,
    /// The bond item of each bond and tt: `DCM2_h_node::set_tc_h_node` and `tc_h_node` (0x61e920) of the
    /// `DCM2_h_type_class_data` (h +72)
    pub(crate) bond_items: HashMap<(Id<Bond>, u8), Id<TcItem>>,
    /// The component of the `DCM2_h_type_class_data` of each bond (+72 → +8): `verify_h_type_class_data` (0x61eef0)
    /// keeps the first value of `applies_to_dynamic`. The data lives as long as the bond.
    pub(crate) bond_comps: HashMap<Id<Bond>, GComp>,
    /// Each different case of the make that the port does not have (also the cases of the direction alignment
    /// table), in all partitions and all tt, from the start of the system: the clean-up does not clear this list
    pub(crate) census: Vec<String>,
    /// The internal freedoms (`DCM2_internal_freedom`, refer to the module `type_classes/internal_freedom.rs`)
    pub(crate) freedoms: Arena<InternalFreedom>,
    /// The internal freedom list of each partition and of the tt 0 and 1 (the internal freedom table, partition +248)
    pub(crate) freedom_lists: HashMap<(Id<Partition>, u8), FreedomList>,
    /// The internal freedom of the equal intf node of each g node, tt, and index: the record of the g type class data
    /// (slots 15 and 17, `equal_intf_node` and `set_equal_intf_node`, 0x6147f0 and 0x614830)
    pub(crate) intf_nodes: HashMap<(Id<GNode>, u8, usize), Id<InternalFreedom>>,
    /// The local types tables of each set (set +616, the tt 2): refer to the module `type_classes/local.rs`. The type
    /// nodes of the local classes are the entries of the tt 2 in [`Self::type_nodes`].
    pub(crate) local_tables: HashMap<Id<GNode>, local::LocalTables>,
}

impl TypeClasses {
    /// The types tables of `p` and `tt`, or the default tables (the status 0 and no class) if the partition has none.
    /// O(k) for k classes (the copy).
    ///
    /// # Panics
    ///
    /// If the tables are not complete ([`Self::assert_complete`]).
    #[must_use]
    pub fn tables_of(&self, p: Id<Partition>, tt: u8) -> TypesTables {
        self.assert_complete(p, tt, "TypeClasses::tables_of");
        self.tables_unchecked(p, tt)
    }

    /// [`Self::tables_of`] without the check: for the make of the classes and for the unit tests. O(k) for k classes.
    #[must_use]
    pub(crate) fn tables_unchecked(&self, p: Id<Partition>, tt: u8) -> TypesTables {
        self.tables.get(&(p, tt)).cloned().unwrap_or_default()
    }

    /// The status of the types tables of `p` and `tt`. The status is not a part of the classes, thus this reader has no
    /// check. O(1).
    #[must_use]
    pub fn status(&self, p: Id<Partition>, tt: u8) -> TtStatus {
        self.tables.get(&(p, tt)).map_or(TtStatus::NONE, |t| t.status)
    }

    /// The cases of the make that the port does not have, in the types tables of `p` and `tt`, in the sequence of the
    /// walk. Empty if the tables are complete. O(1).
    #[must_use]
    pub fn marks(&self, p: Id<Partition>, tt: u8) -> &[String] {
        self.tables.get(&(p, tt)).map_or(&[], |t| t.marks.as_slice())
    }

    /// Each different case of the make that the port does not have, in all partitions and all tt, from the start of
    /// the system, with the cases of the direction alignment tables. O(1).
    #[must_use]
    pub fn census(&self) -> &[String] {
        &self.census
    }

    /// The classes of the table `index` of `p` and `tt`, from the head. O(k) for k classes.
    ///
    /// # Panics
    ///
    /// If the tables are not complete ([`Self::assert_complete`]).
    #[must_use]
    pub fn classes_of(&self, p: Id<Partition>, tt: u8, index: usize) -> Vec<Id<TypeClass>> {
        self.assert_complete(p, tt, "TypeClasses::classes_of");
        self.classes_of_unchecked(p, tt, index)
    }

    /// [`Self::classes_of`] without the check. The oracle test of the classes uses it, to compare the parts of the
    /// classes that the port has. Do not use it in a rule of the solver. O(k) for k classes.
    #[doc(hidden)]
    #[must_use]
    pub fn classes_of_unchecked(&self, p: Id<Partition>, tt: u8, index: usize) -> Vec<Id<TypeClass>> {
        self.tables
            .get(&(p, tt))
            .map_or_else(Vec::new, |t| t.classes[index].clone())
    }

    /// The class `c`. O(1).
    ///
    /// # Panics
    ///
    /// If the tables of the class are not complete ([`Self::assert_complete`]), or if `c` is erased.
    #[must_use]
    pub fn class(&self, c: Id<TypeClass>) -> &TypeClass {
        let class = self.class_unchecked(c);
        self.assert_complete(class.partition, class.tt, "TypeClasses::class");
        class
    }

    /// [`Self::class`] without the check, for the oracle test of the classes. O(1).
    ///
    /// # Panics
    ///
    /// If `c` is erased.
    #[doc(hidden)]
    #[must_use]
    pub fn class_unchecked(&self, c: Id<TypeClass>) -> &TypeClass {
        self.classes
            .get(c)
            .unwrap_or_else(|| panic!("the type class {c:?} is erased"))
    }

    /// The bond item `t`, or `None` if it is erased. O(1).
    ///
    /// # Panics
    ///
    /// If the tables of the class of the item are not complete ([`Self::assert_complete`]).
    #[must_use]
    pub fn item(&self, t: Id<TcItem>) -> Option<&TcItem> {
        let item = self.item_unchecked(t)?;
        let class = self.class_unchecked(item.class);
        self.assert_complete(class.partition, class.tt, "TypeClasses::item");
        Some(item)
    }

    /// [`Self::item`] without the check, for the oracle test of the classes. O(1).
    #[doc(hidden)]
    #[must_use]
    pub fn item_unchecked(&self, t: Id<TcItem>) -> Option<&TcItem> {
        self.items.get(t)
    }

    /// Slot 332 then the class: the type class of the type node of `g` for the mask `comp` and `tt`, or `None`.
    /// `DCM2_geometry_type_class_data::type_node` (0x614cc0) selects the record entry by the mask
    /// ([`GComp::entry_index`]). O(1) for a class, O(t) for t types tables with no class.
    ///
    /// # Panics
    ///
    /// If the tables of the class are not complete. With no class, the reader cannot know the partition of `g`, and a
    /// class that the make did not make is also an incorrect result: thus all the tables of `tt` must be complete.
    #[must_use]
    pub fn type_class(&self, g: Id<GNode>, comp: GComp, tt: u8) -> Option<Id<TypeClass>> {
        let found = self.type_class_unchecked(g, comp, tt);
        match found {
            Some(c) => {
                let class = self.class_unchecked(c);
                self.assert_complete(class.partition, tt, "TypeClasses::type_class");
            }
            None => self.assert_tt_complete(tt, "TypeClasses::type_class"),
        }
        found
    }

    /// The direction alignment classes of `p` and `tt` from the head, with the alignment node of each member, for the
    /// oracle test of the classes. The direction alignment table has its own marks
    /// ([`TypesTables::alignment_marks`]), thus this reader does not check the types tables. O(m) for m nodes.
    #[doc(hidden)]
    #[must_use]
    pub fn alignment_classes_unchecked(&self, p: Id<Partition>, tt: u8) -> Vec<(AlignmentClass, Vec<AlignmentNode>)> {
        let Some(tables) = self.tables.get(&(p, tt)) else {
            return Vec::new();
        };
        tables
            .alignment_classes
            .iter()
            .map(|c| {
                let nodes = c.members.iter().map(|g| tables.alignment_nodes[g]).collect();
                (c.clone(), nodes)
            })
            .collect()
    }

    /// The internal freedoms of the list of `p` and `tt`, from the head. O(f) for f internal freedoms.
    ///
    /// # Panics
    ///
    /// If the tables of `p` and `tt` are not complete ([`Self::assert_complete`]).
    #[must_use]
    pub fn internal_freedoms_of(&self, p: Id<Partition>, tt: u8) -> Vec<&InternalFreedom> {
        self.assert_complete(p, tt, "TypeClasses::internal_freedoms_of");
        self.internal_freedoms_unchecked(p, tt)
    }

    /// [`Self::internal_freedoms_of`] without the check, for the oracle test of the classes. O(f) for f internal
    /// freedoms.
    #[doc(hidden)]
    #[must_use]
    pub fn internal_freedoms_unchecked(&self, p: Id<Partition>, tt: u8) -> Vec<&InternalFreedom> {
        self.freedom_lists.get(&(p, tt)).map_or_else(Vec::new, |list| {
            list.freedoms.iter().map(|&f| &self.freedoms[f]).collect()
        })
    }

    /// [`Self::type_class`] without the check: for the make of the classes, and for a reader that checked the tables
    /// of its partition first. O(1).
    #[must_use]
    pub(crate) fn type_class_unchecked(&self, g: Id<GNode>, comp: GComp, tt: u8) -> Option<Id<TypeClass>> {
        let index = comp.entry_index()?;
        self.type_nodes.get(&(g, tt, index)).copied()
    }

    /// Panic with the first unported case of the types tables of `p` and `tt`, if they have one. A reader of the
    /// classes calls this function before it reads them. O(1).
    ///
    /// # Panics
    ///
    /// If the make of the classes met a case that the port does not have: the classes are not complete.
    pub fn assert_complete(&self, p: Id<Partition>, tt: u8, reader: &str) {
        if let Some(reason) = self.tables.get(&(p, tt)).and_then(|t| t.unported.as_ref()) {
            panic!("{reader} reads the type classes, but the make of the classes stopped at {reason}");
        }
    }

    /// [`Self::assert_complete`] for the tables of `tt` of all partitions. The panic gives the first case in the
    /// sequence of the text, thus it does not change with the order of the map. O(t) for t types tables.
    ///
    /// # Panics
    ///
    /// If the tables of `tt` of a partition are not complete.
    pub fn assert_tt_complete(&self, tt: u8, reader: &str) {
        let first = self
            .tables
            .iter()
            .filter(|&(&(_, t), _)| t == tt)
            .filter_map(|(_, tables)| tables.unported.as_ref())
            .min();
        if let Some(reason) = first {
            panic!("{reader} reads the type classes, but the make of the classes stopped at {reason}");
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{FcState, GComp, TABLE_COUNT, TtStatus};
    use crate::model::kinds::GeometryKind;

    #[test]
    fn the_component_of_each_geometry_type_agrees_with_the_constructor() {
        let expected: [u32; 28] = [
            512, 1025, 514, 519, 8193, 16385, 4353, 196_640, 196_672, 3_342_336, 196_608, 262_144, 514, 262_144,
            524_288, 0, 9, 520, 8321, 647, 4481, 16513, 0, 0, 0, 2073, 0x8000, 262_144,
        ];
        for (kind, mask) in (0..).zip(expected) {
            assert_eq!(GComp::of_kind(GeometryKind(kind)), GComp(mask), "the type {kind}");
        }
        assert_eq!(GComp::of_kind(GeometryKind(28)), GComp(2));
        assert_eq!(GComp::of_kind(GeometryKind(-1)), GComp(2));
    }

    #[test]
    fn the_rigid_mask_clears_the_sizes_and_the_shape_bits() {
        assert_eq!(GComp::CIRCLE.rigid(), GComp::POSITION);
        assert_eq!(GComp::LINE.rigid(), GComp::LINE);
        assert_eq!(GComp(519).rigid(), GComp(513), "an ellipse keeps its direction");
        assert_eq!(GComp(0x11e).rigid(), GComp::NONE);
        assert!(GComp::LINE.has_sub_component(GComp::DIRECTION));
        assert!(GComp::LINE.has_sub_component(GComp::LINE_OFFSET));
        assert!(!GComp::POSITION.has_sub_component(GComp::DIRECTION));
        assert!(GComp::POSITION.has_sub_component(GComp::NONE));
    }

    #[test]
    fn the_index_map_has_twenty_tables_and_accepts_1024_in_the_line_table() {
        for i in 0..TABLE_COUNT {
            let comp = GComp::of_index(i).expect("an index of a table");
            assert_eq!(comp.index(), Some(i), "the mask {comp:?}");
        }
        assert_eq!(GComp::of_index(TABLE_COUNT), None);
        assert_eq!(GComp::LINE_OFFSET.index(), Some(2));
        for other in [0, 2, 3, 0x400 | 0x200, 196_672, 3_342_336, 4224, 16512] {
            assert_eq!(GComp(other).index(), None, "the mask {other}");
        }
        assert_eq!(GComp::of_index(14), Some(GComp::RELATIVE_TRANSFORM));
    }

    #[test]
    fn the_type_node_entry_of_each_table_mask_is_its_table() {
        for i in 0..TABLE_COUNT {
            let comp = GComp::of_index(i).expect("an index of a table");
            assert_eq!(comp.entry_index(), Some(i), "the mask {comp:?}");
        }
        // The masks that only the switch of 0x614cc0 accepts.
        for (mask, i) in [
            (513, 1),
            (0x4000, 6),
            (0x2000, 5),
            (0x1080, 10),
            (0x1001, 9),
            (0x1100, 9),
            (0x4080, 11),
        ] {
            assert_eq!(GComp(mask).entry_index(), Some(i), "the mask {mask:#x}");
        }
        for other in [0, 2, 3, 0x400 | 0x200, 196_672, 3_342_336, 0xfff, 0x3fff] {
            assert_eq!(GComp(other).entry_index(), None, "the mask {other}");
        }
    }

    #[test]
    fn the_merge_of_two_states_agrees_with_the_36_cells_of_merge_fcs() {
        // The rows a = 0 thru 5, the columns b = 0 thru 5 (notes 124.5, from 0x330650).
        let table: [[u8; 6]; 6] = [
            [0, 1, 2, 3, 4, 5],
            [1, 1, 2, 5, 5, 5],
            [2, 2, 5, 5, 5, 5],
            [3, 5, 5, 3, 5, 5],
            [4, 5, 5, 5, 5, 5],
            [5, 5, 5, 5, 5, 5],
        ];
        let states = [
            FcState::Free,
            FcState::PartiallyDefined,
            FcState::Defined,
            FcState::Fixed,
            FcState::Frozen,
            FcState::Contradicted,
        ];
        for (a, row) in table.iter().enumerate() {
            for (b, &result) in row.iter().enumerate() {
                assert_eq!(
                    states[a].merge(states[b]),
                    states[usize::from(result)],
                    "the cell ({a}, {b})"
                );
            }
        }
    }

    #[test]
    fn the_classes_exist_only_with_the_status_1_or_2() {
        assert!(!TtStatus::NONE.classes_exist());
        assert!(TtStatus::MODIFY.classes_exist());
        assert!(TtStatus::READ_ONLY.classes_exist());
        assert!(!TtStatus::CLEANED.classes_exist());
    }
}
