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

use super::Partition;
use super::nodes::{Bond, GNode};
use crate::model::arena::{Arena, Id};
use crate::model::kinds::GeometryKind;

pub(crate) mod make;

pub use make::sub_class;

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
    /// A relative transform node
    pub const RELATIVE_TRANSFORM: Self = Self(0x8000);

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
    /// The third g node of a `DCM2_tc_rigid_star_h_node`: the g node of the first bond of the third star d node
    /// (star +544 → +120 → +8 → +24). `None` for a `DCM2_tc_h_node`.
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
}

impl Default for TypesTables {
    fn default() -> Self {
        Self {
            status: TtStatus::NONE,
            contradicted: false,
            last_numbers: [0; TABLE_COUNT],
            classes: std::array::from_fn(|_| Vec::new()),
            unported: None,
        }
    }
}

/// The type classes of all partitions: the arenas of the classes and of the bond items, the types tables of each
/// global data and tt, and the type nodes of each g node.
#[derive(Debug, Default)]
pub struct TypeClasses {
    /// The classes
    pub classes: Arena<TypeClass>,
    /// The bond items
    pub items: Arena<TcItem>,
    /// The types tables of each partition (global data +272 + 8·tt)
    pub tables: HashMap<(Id<Partition>, u8), TypesTables>,
    /// The type node of each g node, tt, and table index: the `DCM2_type_nodes` record of the `DCM2_g_type_class_data`
    /// (g +440). Slot 332 (`type_node`, 0x614cc0) is a look up here.
    pub type_nodes: HashMap<(Id<GNode>, u8, usize), Id<TypeClass>>,
    /// The bond item of each bond and tt: `DCM2_h_node::set_tc_h_node` and `tc_h_node` (0x61e920) of the
    /// `DCM2_h_type_class_data` (h +72)
    pub bond_items: HashMap<(Id<Bond>, u8), Id<TcItem>>,
    /// The component of the `DCM2_h_type_class_data` of each bond (+72 → +8): `verify_h_type_class_data` (0x61eef0)
    /// keeps the first value of `applies_to_dynamic`. The data lives as long as the bond.
    pub bond_comps: HashMap<Id<Bond>, GComp>,
}

impl TypeClasses {
    /// The types tables of `p` and `tt`, or the default tables (the status 0 and no class) if the partition has none.
    /// O(1).
    #[must_use]
    pub fn tables_of(&self, p: Id<Partition>, tt: u8) -> TypesTables {
        self.tables.get(&(p, tt)).cloned().unwrap_or_default()
    }

    /// The status of the types tables of `p` and `tt`. O(1).
    #[must_use]
    pub fn status(&self, p: Id<Partition>, tt: u8) -> TtStatus {
        self.tables.get(&(p, tt)).map_or(TtStatus::NONE, |t| t.status)
    }

    /// The classes of the table `index` of `p` and `tt`, from the head. O(k) for k classes.
    #[must_use]
    pub fn classes_of(&self, p: Id<Partition>, tt: u8, index: usize) -> Vec<Id<TypeClass>> {
        self.tables
            .get(&(p, tt))
            .map_or_else(Vec::new, |t| t.classes[index].clone())
    }

    /// Slot 332 then the class: the type class of the type node of `g` for the mask `comp` and `tt`, or `None`.
    /// `DCM2_geometry_type_class_data::type_node` (0x614cc0) selects the record entry by the mask. The masks of one
    /// table give the same entry, thus the look up uses [`GComp::index`]. O(1).
    #[must_use]
    pub fn type_class(&self, g: Id<GNode>, comp: GComp, tt: u8) -> Option<Id<TypeClass>> {
        let index = comp.index()?;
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
