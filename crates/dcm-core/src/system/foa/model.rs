//! The values of one first-order analysis: the processor (`DCM2_foa_processor`), its freedom nodes
//! (`DCM2_foa_freedom_node` and its subclasses), the dependence records between them, the FOA data of the g nodes
//! (`DCM2_foa_g_data` and its subclasses), and the constraint data (`DCM2_foa_c_data`, `DCM2_foa_d_node_data`).
//!
//! # The structure
//!
//! The original keeps each object on the heap, and the pointers form the graph: a g node has its FOA data at +408, a
//! d node its constraint data at +192, a freedom node its g node at +72, and each freedom node has two lists of
//! dependence records (+96 and +104) and a hash table (+144) from a dependee to the record. The port keeps all of them
//! in the processor:
//!
//! - The freedom nodes are in one arena ([`FoaProcessor::freedoms`]), and the six freedom lists of the processor
//!   are [`NodeList`]s of that arena. A move between two lists is `DCM2_node::move_to_list` (0x730010,
//!   [`crate::model::list::move_to_list`]), thus the order of each list is the order of the original.
//! - A dependence of the freedom A on the freedom B with the coefficient c is two records: a dependent record in the
//!   list of A (+96, `DCM2_foa_dependent_freedom_node`, +72 is c) and a dependee record in the list of B (+104,
//!   `DCM2_foa_dependee_freedom_node`). Each record refers to its partner. The hash table of A (+144) is a
//!   [`HashMap`] from B to the dependent record: the original only looks into it, and never walks it.
//! - The FOA data of a g node is an entry of [`FoaProcessor::g_data`], keyed by the arena identifier of the g node.
//!   The constraint data of a d node is an entry of [`FoaProcessor::d_data`].
//!
//! Thus the destructor of the processor (0x5366d0) and the walks of `clean_all_lists` (0x50ff10) and
//! `null_foa_data` (0x50ff70), which clear the pointers in the nodes again, have no equivalent: the processor goes
//! at the end of the test, and nothing of it stays in the nodes.

use std::collections::{HashMap, HashSet};

use d3u::geom::Vec2;

use super::super::e_node::ENode;
use super::super::nodes::{Bond, DNode, GNode, RNode, VNode};
use super::super::p_node::PNode;
use crate::model::arena::{Arena, Id};
use crate::model::list::{Linked, Links, NodeList, move_to_list, move_to_tail, nodes_of};

/// `DCM2_foa_freedom_status`: the status of a freedom node (+88).
pub const FIXED: i32 = 0;
/// The freedom depends on other freedoms (status 1).
pub const DEPENDENT: i32 = 1;
/// The freedom is independent (status 2): the constructor writes it.
pub const INDEPENDENT: i32 = 2;

/// The v node (`DCM2_v_node`) of a constraint data or of a constraint freedom: a d node, an r node, or an e node. The
/// system type [`VNode`] has no e node, thus the analysis has its own type.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum CNode {
    /// A d node
    D(Id<DNode>),
    /// An r node
    R(Id<RNode>),
    /// An e node
    E(Id<ENode>),
}

impl CNode {
    /// The system v node of a d node or an r node, or `None` for an e node. O(1).
    #[must_use]
    pub fn v_node(self) -> Option<VNode> {
        match self {
            Self::D(d) => Some(VNode::D(d)),
            Self::R(r) => Some(VNode::R(r)),
            Self::E(_) => None,
        }
    }
}

impl From<VNode> for CNode {
    fn from(v: VNode) -> Self {
        match v {
            VNode::D(d) => Self::D(d),
            VNode::R(r) => Self::R(r),
        }
    }
}

/// The class of a freedom node, with the fields of its subclass.
#[derive(Clone, Debug, PartialEq)]
pub enum FreedomKind {
    /// `DCM2_foa_freedom_node(g, list)` (0x538900): a freedom of the g node (+72)
    Plain(Id<GNode>),
    /// `DCM2_foa_auxiliary_freedom_node` (0x538b30): the parameter of the end (+160, 0 or 1) of the d node (+168)
    Auxiliary {
        /// The end of the d node (+160): −1 from the constructor
        end: i32,
        /// The d node (+168)
        d: Option<Id<DNode>>,
    },
    /// `DCM2_foa_constraint_freedom_node(v, list, index)` (0x538a60): the value of a system variable
    Constraint {
        /// The v node (+160)
        v: CNode,
        /// The index of the constraint of the v node (+168)
        index: i32,
        /// The internal preference (+172)
        internal_preference: bool,
    },
    /// `DCM2_foa_generalised_freedom(step, list)` (0x538c10): a combination of the freedoms of a node
    Generalised {
        /// The freedoms (+168) and the coefficients (+176) of `load_dependees` (0x5380d0). A freedom is `None` where
        /// the original finds no stacked freedom for the column.
        dependees: Vec<(Option<Id<FreedomNode>>, f64)>,
    },
}

/// A freedom node: `DCM2_foa_freedom_node` (vtable 0xDD40B0, 0xA0 bytes) and its subclasses.
#[derive(Debug)]
pub struct FreedomNode {
    /// The list fields: a freedom list of the processor
    pub links: Links<FreedomNode>,
    /// The class and its fields
    pub kind: FreedomKind,
    /// The component of the numeric geometry (+80): −1 from the constructor
    pub component: i32,
    /// The kind of the freedom (+84): 0 and 1 positional, 2 angular, more for the internal freedoms. −1 from the
    /// constructor.
    pub dof_kind: i32,
    /// The status (+88): [`FIXED`], [`DEPENDENT`], or [`INDEPENDENT`]
    pub status: i32,
    /// The column in a derivative matrix (+112)
    pub column: i32,
    /// The index of a support (+116)
    pub support: i32,
    /// The creation step (+124)
    pub step: i32,
    /// The order (+128)
    pub order: i32,
    /// The dependent records (+96): the freedoms that this freedom depends on. `None` until `verify_dependent_list`.
    pub dependents: Option<Id<NodeList<DependentRecord>>>,
    /// The dependee records (+104): the freedoms that depend on this freedom. `None` until `verify_dependee_list`.
    pub dependees: Option<Id<NodeList<DependeeRecord>>>,
    /// The hash table (+144): from a dependee freedom to the dependent record of this freedom
    pub table: HashMap<Id<FreedomNode>, Id<DependentRecord>>,
}

impl Linked for FreedomNode {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// `DCM2_foa_dependent_freedom_node` (vtable 0xDD45F0): the owner depends on the owner of the partner.
#[derive(Debug)]
pub struct DependentRecord {
    /// The list fields: the dependent list (+96) of the owner
    pub links: Links<DependentRecord>,
    /// The freedom of the list (list +32)
    pub owner: Id<FreedomNode>,
    /// The coefficient (+72)
    pub coefficient: f64,
    /// The partner (+80), or `None` after the erase of the partner
    pub partner: Option<Id<DependeeRecord>>,
}

impl Linked for DependentRecord {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// `DCM2_foa_dependee_freedom_node` (vtable 0xDD46D0): the owner of the partner depends on the owner.
#[derive(Debug)]
pub struct DependeeRecord {
    /// The list fields: the dependee list (+104) of the owner
    pub links: Links<DependeeRecord>,
    /// The freedom of the list (list +32)
    pub owner: Id<FreedomNode>,
    /// The partner (+72), or `None` after the erase of the partner
    pub partner: Option<Id<DependentRecord>>,
}

impl Linked for DependeeRecord {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// The class of the FOA data of a g node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataKind {
    /// `DCM2_foa_g_node_data` (vtable 0xD904D8)
    GNode,
    /// `DCM2_foa_no_constraints_data` (vtable 0xDD3DC0): `process_constraints` (0x535210) does nothing
    NoConstraints,
    /// `DCM2_foa_g_node_if_data` (vtable 0xD905C0): the internal freedoms of the data of its g node, and the radius
    /// constraints of the node (the byte +168 is 0, thus `process_constraints` skips the bonds). The g node keeps its
    /// other data at +408, and the processor deletes this data at the end of `generate`.
    GNodeIf,
    /// `DCM2_foa_p_node_data` (vtable 0xD91BC0): the one freedom of a p node (+224 of the p node). Its generation is
    /// its `initialise` (0x523af0). The g node is the parametric of the p node.
    PNode,
    /// `DCM2_foa_in_set_g_node_data` (vtable 0xD91600): a member of a set whose freedoms depend on the freedoms of
    /// the set (`collect_supports` 0x51c400, `populate_derivative_matrices` 0x52d340, `fixed` 0x51c3c0)
    InSet,
    /// `DCM2_foa_subsequent_fix_data` (vtable 0xD90F60, a `DCM2_foa_indirect`): the fixed member of a set fixes the
    /// freedoms that its own freedoms depend on. The processor deletes it at the end of `generate`.
    SubsequentFix,
    /// `DCM2_foa_subsequent_compute_data` (vtable 0xD90E60, a `DCM2_foa_indirect`): the d node of the single bond of a
    /// set that the compute of the set solves (`single_bond_compute_case`), on the freedoms that the freedoms of its
    /// ends depend on. The processor deletes it at the end of `generate`.
    SubsequentCompute,
    /// `DCM2_foa_variable_g_node_data` (vtable 0xD91060): the value of a variable g node, with the constraint of the
    /// one active cf node of the variable
    Variable,
    /// `DCM2_foa_resolved_set_data` (vtable 0xD90C30, a `DCM2_foa_indirect`): the supports of a resolved set on the
    /// freedoms that the freedoms of their ends depend on
    ResolvedSet,
    /// `DCM2_foa_regenerating_g_node_data` (vtable 0xD90A60): the freedoms of the dependees of a regenerating node, with
    /// no row (`collect_supports` 0x519f20 gives 0)
    Regenerating,
    /// A plain `DCM2_foa_data` (vtable 0xD90358): the source data (+176) of a `DCM2_foa_indirect`, with the freedoms
    /// whose dependence the indirect data writes. Its g node is the g node of its indirect data.
    Source,
    /// `DCM2_foa_numerical_g_node_data` (vtable 0xD919F0, 0x100 bytes), a `DCM2_foa_subdiagram_data`: the freedoms of
    /// the members of the subdiagram of a numerical g node, with the rows of the subdiagram. The original data has no
    /// g node (+160 is null). The port keeps the numerical g node in [`FoaData::g`], and `fixed` and
    /// `meaningful_generation_index` give the results of a null g node. Refer to the module `numerical`.
    Numerical,
}

/// The fields of a `DCM2_foa_subdiagram_data` after the fields of `DCM2_foa_g_data`. The freedoms (+104) are the
/// freedoms of the subdiagram unknowns, the auxiliary freedoms (+128, +136) the freedoms of the help parameters, and
/// the system variables (+112, +120, [`FoaData::indirect_supports`]) the constraint freedoms of the rows.
#[derive(Clone, Debug, Default)]
pub struct NumericalData {
    /// The derivative scales of the subdiagram before the analysis (the copy +208 of the subdiagram +392): the
    /// destructor (0x51d6f0) gives them back to the subdiagram
    pub saved_scales: crate::numeric::scales::DerivativeScales,
    /// The count +184: the freedoms of the fixed neighbours that `collect_supports` (0x51e0a0) gives the next unknowns
    pub fixed_supports: i32,
    /// The auxiliary freedoms with the status 1 (the count +188, the array +192): they go to the local supports
    pub dependent_auxiliary: Vec<Id<FreedomNode>>,
}

/// The FOA data of a g node: `DCM2_foa_g_data` (0xB0 bytes) and its subclasses.
#[derive(Debug)]
pub struct FoaData {
    /// The class
    pub kind: DataKind,
    /// The g node (+160)
    pub g: Id<GNode>,
    /// The constraint list (+32, `DCM2_foa_constraint_list`): `None` until `initialise`
    pub constraints: Option<Id<NodeList<CData>>>,
    /// The generation index (+48): −1 from the constructor, then the smallest singular value of a generation
    pub generation_index: f64,
    /// The creation step (+56)
    pub step: i32,
    /// The FOA centre (+72, valid with the byte +88)
    pub centre: Option<Vec2>,
    /// The freedoms (+104, the count +96)
    pub freedoms: Vec<Id<FreedomNode>>,
    /// The count of the auxiliary freedoms (+128)
    pub n_auxiliary: i32,
    /// The auxiliary freedoms (+136)
    pub auxiliary: Vec<Id<FreedomNode>>,
    /// The byte +144: the generalised freedoms (+152) replace the freedoms
    pub generalised: bool,
    /// The generalised freedoms (+152, the count +148)
    pub generalised_freedoms: Vec<Id<FreedomNode>>,
    /// The system variables of a `DCM2_foa_indirect` (+120, the count +112): the freedoms that go to the local
    /// supports in `collect_supports`
    pub indirect_supports: Vec<Id<FreedomNode>>,
    /// The source data of a `DCM2_foa_indirect` (+176)
    pub source: Option<Id<FoaData>>,
    /// The v nodes of a `DCM2_foa_subsequent_compute_data` (+184, the count +192)
    pub v_nodes: Vec<VNode>,
}

impl FoaData {
    /// The data of the class `kind` for the g node `g` as the constructors write it (`DCM2_foa_g_data`, 0x520600 and
    /// the others): no constraint list, the generation index −1, no centre, and no freedom. O(1).
    #[must_use]
    pub fn new(kind: DataKind, g: Id<GNode>) -> Self {
        Self {
            kind,
            g,
            constraints: None,
            generation_index: -1.0,
            step: 0,
            centre: None,
            freedoms: Vec::new(),
            n_auxiliary: 0,
            auxiliary: Vec::new(),
            generalised: false,
            generalised_freedoms: Vec::new(),
            indirect_supports: Vec::new(),
            source: None,
            v_nodes: Vec::new(),
        }
    }

    /// The freedoms of the present form: the generalised freedoms with the byte +144, else the freedoms.
    #[must_use]
    pub fn current(&self) -> &[Id<FreedomNode>] {
        if self.generalised {
            &self.generalised_freedoms
        } else {
            &self.freedoms
        }
    }

    /// `DCM2_foa_data::n_freedoms()` (0x519da0): the count of [`Self::current`].
    #[must_use]
    pub fn n_freedoms(&self) -> i32 {
        i32::try_from(self.current().len()).unwrap_or(i32::MAX)
    }

    /// `DCM2_foa_data::freedom_node_of_ngp(component, false)` (0x51f300): the first freedom of [`Self::current`]
    /// whose component (+80) is `component`. O(n).
    #[must_use]
    pub fn freedom_of_component(&self, component: i32, freedoms: &Arena<FreedomNode>) -> Option<Id<FreedomNode>> {
        self.current()
            .iter()
            .copied()
            .find(|&f| freedoms[f].component == component)
    }

    /// `DCM2_foa_data::has(f)` (0x520230). With the byte +144 the result is `true` only for a generalised freedom.
    /// Without it, a freedom that is not found gives the byte +144, thus `false`. O(n).
    #[must_use]
    pub fn has(&self, f: Id<FreedomNode>) -> bool {
        self.current().contains(&f)
    }
}

/// The class of a constraint data.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CDataKind {
    /// `DCM2_foa_d_node_data` (vtable 0xDCFC50)
    DNode,
    /// `DCM2_foa_r_node_data` (vtable 0xDD19A0): the fields after +96 have no meaning
    RNode,
    /// `DCM2_foa_e_node_data` (vtable 0xDD1D10, 0x68 bytes): one row, the fields after +96 have no meaning
    ENode,
}

/// The constraint data of a v node in the constraint list of a g data: `DCM2_foa_c_data` and its subclasses.
#[derive(Debug)]
pub struct CData {
    /// The list fields: the constraint list (+32) of the g data
    pub links: Links<CData>,
    /// The class
    pub kind: CDataKind,
    /// The v node (+72)
    pub v: CNode,
    /// The byte +80: the data has the variable freedoms of a system variable
    pub variable: bool,
    /// The variable freedoms (+88): one for each constraint of the v node
    pub variable_freedoms: Option<Vec<Id<FreedomNode>>>,
    /// The rows (+96): the constraints plus the parameter equations
    pub rows: i32,
    /// The bond of the end at the g node of the data (+104, `h_apply`), or `None`
    pub apply: Option<Id<Bond>>,
    /// The count of the unfixed parameters (+112)
    pub n_unfixed: i32,
    /// The unfixed parameters of the two ends (+116, +120)
    pub unfixed: [i32; 2],
    /// The auxiliary freedoms of the two ends (+128, +136)
    pub auxiliary: [Option<Id<FreedomNode>>; 2],
    /// The parameters of the two ends (+144, +148): `DCM2_d_node::n_parameters`
    pub parameters: [i32; 2],
}

impl Linked for CData {
    fn links(&self) -> &Links<Self> {
        &self.links
    }
    fn links_mut(&mut self) -> &mut Links<Self> {
        &mut self.links
    }
}

/// The six freedom lists of the processor.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FreedomLists {
    /// `dependent_freedoms` (+88)
    pub dependent: Id<NodeList<FreedomNode>>,
    /// `independent_freedoms` (+128)
    pub independent: Id<NodeList<FreedomNode>>,
    /// `fixed_freedoms` (+168)
    pub fixed: Id<NodeList<FreedomNode>>,
    /// `solving_freedoms` (+208)
    pub solving: Id<NodeList<FreedomNode>>,
    /// `local_supports` (+248)
    pub local_supports: Id<NodeList<FreedomNode>>,
    /// `system_supports` (+288)
    pub system_supports: Id<NodeList<FreedomNode>>,
}

/// `DCM2_foa_processor` (0xC38 bytes, vtable 0xDD33B0): the first-order analysis of one partition.
#[derive(Debug)]
pub struct FoaProcessor {
    /// The derivative scales (+32): S/(2π) (or 1.0), 0.01·S², 0.01·S³, S, and S
    pub scales: [f64; 5],
    /// The size S (+400): L/A, or the largest side of the model box
    pub size: f64,
    /// The freedom nodes
    pub freedoms: Arena<FreedomNode>,
    /// The freedom lists
    pub lists: Arena<NodeList<FreedomNode>>,
    /// The six lists of the processor
    pub named: FreedomLists,
    /// The dependent records
    pub dependent_records: Arena<DependentRecord>,
    /// The dependent lists
    pub dependent_lists: Arena<NodeList<DependentRecord>>,
    /// The dependee records
    pub dependee_records: Arena<DependeeRecord>,
    /// The dependee lists
    pub dependee_lists: Arena<NodeList<DependeeRecord>>,
    /// The FOA data
    pub data: Arena<FoaData>,
    /// The FOA data of each g node (g node +408)
    pub g_data: HashMap<Id<GNode>, Id<FoaData>>,
    /// The constraint data
    pub c_data: Arena<CData>,
    /// The constraint lists of the g data
    pub c_lists: Arena<NodeList<CData>>,
    /// The constraint data of each d node (d node +192)
    pub d_data: HashMap<Id<DNode>, Id<CData>>,
    /// The constraint data of each r node (r node +192)
    pub r_data: HashMap<Id<RNode>, Id<CData>>,
    /// The constraint data of each e node (e node +192)
    pub e_data: HashMap<Id<ENode>, Id<CData>>,
    /// The FOA data of each p node (p node +224)
    pub p_data: HashMap<Id<PNode>, Id<FoaData>>,
    /// The error stack (+2560, an `int` stack with the count at +3088): 0 over-defined, 1 no generation, 2 too
    /// under-defined or no data, 4 an object type with no analysis
    pub errors: Vec<i32>,
    /// The creation step (+2532)
    pub step: i32,
    /// The sum of the cubes of the generation matrix sizes (+2544)
    pub generation_cost: f64,
    /// The largest generation matrix size (+2552)
    pub largest_generation: i32,
    /// The count +408: the test subtracts it from the independent freedoms
    pub count_408: i32,
    /// The byte +3106: an unsatisfied constraint that no independent system variable covers
    pub unsatisfied_not_covered: bool,
    /// The generating objects (+392): the `DCM2_foa_g_node_if_data` of the radius nodes
    pub generating: Vec<Id<FoaData>>,
    /// The fields of each `DCM2_foa_numerical_g_node_data`
    pub numerical: HashMap<Id<FoaData>, NumericalData>,
    /// The subdiagram of the numerical g node during the generation of its data. The g node keeps it again after
    /// the generation.
    pub subdiagram: Option<Box<crate::numeric::subdiagram::Subdiagram>>,
}

impl FoaProcessor {
    /// The processor of `create_first_order_representation` (0x539430) with the size `size` and the derivative
    /// scales `scales`. O(1).
    #[must_use]
    pub fn new(size: f64, scales: [f64; 5]) -> Self {
        let mut lists = Arena::new();
        let named = FreedomLists {
            dependent: lists.insert(NodeList::new()),
            independent: lists.insert(NodeList::new()),
            fixed: lists.insert(NodeList::new()),
            solving: lists.insert(NodeList::new()),
            local_supports: lists.insert(NodeList::new()),
            system_supports: lists.insert(NodeList::new()),
        };
        Self {
            scales,
            size,
            freedoms: Arena::new(),
            lists,
            named,
            dependent_records: Arena::new(),
            dependent_lists: Arena::new(),
            dependee_records: Arena::new(),
            dependee_lists: Arena::new(),
            data: Arena::new(),
            g_data: HashMap::new(),
            c_data: Arena::new(),
            c_lists: Arena::new(),
            d_data: HashMap::new(),
            r_data: HashMap::new(),
            e_data: HashMap::new(),
            p_data: HashMap::new(),
            errors: Vec::new(),
            step: 0,
            generation_cost: 0.0,
            largest_generation: 0,
            count_408: 0,
            unsatisfied_not_covered: false,
            generating: Vec::new(),
            numerical: HashMap::new(),
            subdiagram: None,
        }
    }

    /// `DCM2_foa_data::all_freedoms_fixed()` (0x5201b0): each freedom of the present form of `data` is fixed. O(n).
    #[must_use]
    pub fn all_freedoms_fixed(&self, data: Id<FoaData>) -> bool {
        self.data[data]
            .current()
            .iter()
            .all(|&f| self.freedoms[f].status == FIXED)
    }

    /// Push an error code onto the error stack (+2560). O(1).
    pub fn push_error(&mut self, code: i32) {
        self.errors.push(code);
    }

    /// The constructor of a freedom node in the list `list`: `DCM2_node::DCM2_node(this, list, …)` puts the node at
    /// the head. The status is [`INDEPENDENT`], and +80 and +84 are −1. O(1).
    pub fn new_freedom(&mut self, kind: FreedomKind, list: Id<NodeList<FreedomNode>>) -> Id<FreedomNode> {
        let f = self.freedoms.insert(FreedomNode {
            links: Links::default(),
            kind,
            component: -1,
            dof_kind: -1,
            status: INDEPENDENT,
            column: 0,
            support: 0,
            step: 0,
            order: 0,
            dependents: None,
            dependees: None,
            table: HashMap::new(),
        });
        move_to_list(&mut self.freedoms, &mut self.lists, f, Some(list), None);
        f
    }

    /// Slot 20 of a freedom node (`DCM2_node::move_to_list(list, null)`, 0x730010). O(1).
    pub fn move_freedom(&mut self, f: Id<FreedomNode>, list: Id<NodeList<FreedomNode>>) {
        move_to_list(&mut self.freedoms, &mut self.lists, f, Some(list), None);
    }

    /// `DCM2_node::move_to_tail()` (0x7307d0) of a freedom node. O(1).
    pub fn freedom_to_tail(&mut self, f: Id<FreedomNode>) {
        move_to_tail(&mut self.freedoms, &mut self.lists, f);
    }

    /// The freedoms of a list from its head. O(n).
    #[must_use]
    pub fn list_nodes(&self, list: Id<NodeList<FreedomNode>>) -> Vec<Id<FreedomNode>> {
        nodes_of(&self.freedoms, &self.lists, list)
    }

    /// The head of a freedom list. O(1).
    #[must_use]
    pub fn head(&self, list: Id<NodeList<FreedomNode>>) -> Option<Id<FreedomNode>> {
        self.lists[list].head()
    }

    /// The list of a freedom node (+8), or `None` if it is in no list. O(1).
    #[must_use]
    pub fn list_of(&self, f: Id<FreedomNode>) -> Option<Id<NodeList<FreedomNode>>> {
        self.freedoms[f].links.list()
    }

    /// `DCM2_node_list::node_count()` of a freedom list. O(n).
    #[must_use]
    pub fn count(&self, list: Id<NodeList<FreedomNode>>) -> i32 {
        i32::try_from(self.list_nodes(list).len()).unwrap_or(i32::MAX)
    }

    /// `DCM2_foa_processor::restore_list(f)` (0x536d90): the move of `f` to the list of its status. O(1).
    pub fn restore_list(&mut self, f: Id<FreedomNode>) {
        let target = match self.freedoms[f].status {
            DEPENDENT => self.named.dependent,
            INDEPENDENT => self.named.independent,
            FIXED => self.named.fixed,
            _ => return,
        };
        self.move_freedom(f, target);
    }

    /// `DCM2_foa_processor::correct_list(list)` (0x536e00): each freedom of `list` that is not in the list of its
    /// status goes there. The walk keeps the next node before a move, and it stops when the next node is the head
    /// that it read before the node. O(n).
    pub fn correct_list(&mut self, list: Id<NodeList<FreedomNode>>) {
        let Some(mut node) = self.head(list) else {
            return;
        };
        let mut head = node;
        loop {
            let next = self.freedoms[node].links.next().unwrap_or(node);
            let target = match self.freedoms[node].status {
                DEPENDENT => Some(self.named.dependent),
                INDEPENDENT => Some(self.named.independent),
                FIXED => Some(self.named.fixed),
                _ => None,
            };
            if let Some(target) = target
                && self.list_of(node) != Some(target)
            {
                self.move_freedom(node, target);
            }
            if next == head {
                return;
            }
            let Some(new_head) = self.head(list) else {
                return;
            };
            head = new_head;
            node = next;
        }
    }

    /// `DCM2_foa_freedom_node::verify_dependent_list()` (0x537d00): make the dependent list of `f`. O(1).
    pub fn verify_dependent_list(&mut self, f: Id<FreedomNode>) -> Id<NodeList<DependentRecord>> {
        if let Some(list) = self.freedoms[f].dependents {
            return list;
        }
        let list = self.dependent_lists.insert(NodeList::new());
        self.freedoms[f].dependents = Some(list);
        list
    }

    /// `DCM2_foa_freedom_node::verify_dependee_list()` (0x537d60): make the dependee list of `f`. O(1).
    pub fn verify_dependee_list(&mut self, f: Id<FreedomNode>) -> Id<NodeList<DependeeRecord>> {
        if let Some(list) = self.freedoms[f].dependees {
            return list;
        }
        let list = self.dependee_lists.insert(NodeList::new());
        self.freedoms[f].dependees = Some(list);
        list
    }

    /// The dependent records of `f` from the head of its list (+96), or `None` with no list. O(n).
    #[must_use]
    pub fn dependent_records_of(&self, f: Id<FreedomNode>) -> Option<Vec<Id<DependentRecord>>> {
        self.freedoms[f]
            .dependents
            .map(|list| nodes_of(&self.dependent_records, &self.dependent_lists, list))
    }

    /// The dependee records of `f` from the head of its list (+104), or `None` with no list. O(n).
    #[must_use]
    pub fn dependee_records_of(&self, f: Id<FreedomNode>) -> Option<Vec<Id<DependeeRecord>>> {
        self.freedoms[f]
            .dependees
            .map(|list| nodes_of(&self.dependee_records, &self.dependee_lists, list))
    }

    /// `true` if `f` has a dependent list with a head. The original reads the head of the list +96 with no test of
    /// the list.
    ///
    /// # Panics
    ///
    /// If `f` has no dependent list: the original reads a null pointer there.
    #[must_use]
    pub fn has_dependents(&self, f: Id<FreedomNode>) -> bool {
        let list = self.freedoms[f]
            .dependents
            .expect("the original reads the head of the dependent list (+96), which is not null here");
        self.dependent_lists[list].head().is_some()
    }

    /// `DCM2_foa_dependent_freedom_node::dependee_freedom()` (0x538820): the owner of the partner record.
    ///
    /// # Panics
    ///
    /// For a record with no partner: the original reads a null pointer.
    #[must_use]
    pub fn dependee_freedom(&self, r: Id<DependentRecord>) -> Id<FreedomNode> {
        let partner = self.dependent_records[r]
            .partner
            .expect("a dependent record has its partner");
        self.dependee_records[partner].owner
    }

    /// `DCM2_foa_dependee_freedom_node::dependent_freedom()` (0x538880): the owner of the partner record.
    ///
    /// # Panics
    ///
    /// For a record with no partner: the original reads a null pointer.
    #[must_use]
    pub fn dependent_freedom(&self, r: Id<DependeeRecord>) -> Id<FreedomNode> {
        let partner = self.dependee_records[r]
            .partner
            .expect("a dependee record has its partner");
        self.dependent_records[partner].owner
    }

    /// `DCM2_foa_processor::ignorable_dependence(c)` (0x537370): `0.001·A > |c|` with the angular resolution A.
    #[must_use]
    pub fn ignorable(angular: f64, c: f64) -> bool {
        0.001 * angular > c.abs()
    }

    /// `DCM2_foa_dependent_freedom_node::erase()` (0x53a530): the removal of the hash entry of the owner, the erase of
    /// the partner (with no call back to this record), and the removal of the record from its list. O(1).
    pub fn erase_dependent(&mut self, r: Id<DependentRecord>) {
        if let Some(partner) = self.dependent_records[r].partner {
            let owner = self.dependent_records[r].owner;
            let dependee = self.dependee_records[partner].owner;
            self.freedoms[owner].table.remove(&dependee);
            self.dependee_records[partner].partner = None;
            move_to_list(
                &mut self.dependee_records,
                &mut self.dependee_lists,
                partner,
                None,
                None,
            );
        }
        move_to_list(&mut self.dependent_records, &mut self.dependent_lists, r, None, None);
    }

    /// `DCM2_foa_dependee_freedom_node::erase()` (0x53a620): the removal of the hash entry of the dependent freedom,
    /// the erase of the partner, and the removal of the record from its list. O(1).
    pub fn erase_dependee(&mut self, r: Id<DependeeRecord>) {
        if let Some(partner) = self.dependee_records[r].partner {
            let owner = self.dependee_records[r].owner;
            let dependent = self.dependent_records[partner].owner;
            self.freedoms[dependent].table.remove(&owner);
            self.dependent_records[partner].partner = None;
            move_to_list(
                &mut self.dependent_records,
                &mut self.dependent_lists,
                partner,
                None,
                None,
            );
        }
        move_to_list(&mut self.dependee_records, &mut self.dependee_lists, r, None, None);
    }

    /// `DCM2_foa_data::record_dependence(a, b, c, look)` (0x5237f0; 0x525720 is the copy with `look` = `true` and no
    /// result byte): `a` depends on `b` with the coefficient `c`. `angular` is A of the manager globals.
    ///
    /// With `look` and a record of `a` for `b` in its hash table, c goes into the coefficient of the record. If the
    /// sum is ignorable, the record and its partner go, and the result is `false`. Else, an ignorable c gives `false`,
    /// and any other c a new pair of records at the heads of the two lists. O(1).
    pub fn record_dependence(
        &mut self,
        a: Id<FreedomNode>,
        b: Id<FreedomNode>,
        c: f64,
        look: bool,
        angular: f64,
    ) -> bool {
        if look
            && self.freedoms[a].dependents.is_some()
            && let Some(&r) = self.freedoms[a].table.get(&b)
        {
            let sum = c + self.dependent_records[r].coefficient;
            self.dependent_records[r].coefficient = sum;
            if Self::ignorable(angular, sum) {
                self.erase_dependent(r);
                // Slot 30 of `b` (`a_system_variable`) has no side effect: the original ignores its result.
                return false;
            }
            return true;
        }
        if Self::ignorable(angular, c) {
            return false;
        }
        let dependents = self.verify_dependent_list(a);
        let dependent = self.dependent_records.insert(DependentRecord {
            links: Links::default(),
            owner: a,
            coefficient: c,
            partner: None,
        });
        move_to_list(
            &mut self.dependent_records,
            &mut self.dependent_lists,
            dependent,
            Some(dependents),
            None,
        );
        let dependees = self.verify_dependee_list(b);
        let dependee = self.dependee_records.insert(DependeeRecord {
            links: Links::default(),
            owner: b,
            partner: Some(dependent),
        });
        move_to_list(
            &mut self.dependee_records,
            &mut self.dependee_lists,
            dependee,
            Some(dependees),
            None,
        );
        self.dependent_records[dependent].partner = Some(dependee);
        self.freedoms[a].table.insert(b, dependent);
        true
    }

    /// The pops of a freedom stack of `replace_dependees` and `mark_dependent_on_fixed`: from the last push, each
    /// freedom with no dependent record becomes fixed and goes to the fixed list. O(n).
    fn fix_freedoms_with_no_dependence(&mut self, stack: &[Id<FreedomNode>]) {
        for &f in stack.iter().rev() {
            if !self.has_dependents(f) {
                self.freedoms[f].status = FIXED;
                let fixed = self.named.fixed;
                self.move_freedom(f, fixed);
            }
        }
    }

    /// `DCM2_foa_data::replace_dependees(f)` (0x525e90): each freedom Y that depends on `f` (with d) depends on each
    /// freedom X that `f` depends on (with c), with the coefficient c·d (`record_dependence` with the look). Then the
    /// dependee records of `f` go. Each Y whose record was ignorable goes once onto a stack, and from the last push,
    /// each Y with no dependent record becomes fixed. O(m·n) in the two lists.
    ///
    /// # Panics
    ///
    /// If `f` has a dependee list but no dependent list: the original reads a null pointer.
    pub fn replace_dependees(&mut self, f: Id<FreedomNode>, angular: f64) {
        let Some(dependees) = self.dependee_records_of(f) else {
            return;
        };
        let dependents = self
            .dependent_records_of(f)
            .expect("the original reads the dependent list (+96) of a freedom with a dependee list");
        let mut stack = Vec::new();
        let mut flagged = HashSet::new();
        for r in dependents {
            let x = self.dependee_freedom(r);
            let c = self.dependent_records[r].coefficient;
            for &e in &dependees {
                let y = self.dependent_freedom(e);
                let d = self.dependent_records[self.dependee_records[e].partner.expect("a partner")].coefficient;
                if !self.record_dependence(y, x, c * d, true, angular) && flagged.insert(y) {
                    stack.push(y);
                }
            }
        }
        while let Some(head) = self.freedoms[f].dependees.and_then(|l| self.dependee_lists[l].head()) {
            self.erase_dependee(head);
        }
        self.fix_freedoms_with_no_dependence(&stack);
    }

    /// `DCM2_foa_data::mark_dependent_on_fixed(f)` (0x51fd20): each dependee record of `f` goes (with its partner), and
    /// its dependent freedom goes onto a stack. From the last push, each freedom with no dependent record becomes
    /// fixed. O(n).
    pub fn mark_dependent_on_fixed(&mut self, f: Id<FreedomNode>) {
        let Some(list) = self.freedoms[f].dependees else {
            return;
        };
        let mut stack = Vec::new();
        while let Some(head) = self.dependee_lists[list].head() {
            stack.push(self.dependent_freedom(head));
            self.erase_dependee(head);
        }
        self.fix_freedoms_with_no_dependence(&stack);
    }

    /// The coefficient of the dependence of `a` on `b` (the hash table of `a`), or `None`. O(1).
    #[must_use]
    pub fn coefficient(&self, a: Id<FreedomNode>, b: Id<FreedomNode>) -> Option<f64> {
        self.freedoms[a]
            .table
            .get(&b)
            .map(|&r| self.dependent_records[r].coefficient)
    }

    /// `DCM2_foa_freedom_node::a_system_variable()` (slot 30): `false` for each class but a constraint freedom
    /// (`DCM2_foa_constraint_freedom_node::a_system_variable`, 0x535420), whose test the system gives in
    /// `constraint_test`. O(1).
    pub fn a_system_variable(&self, f: Id<FreedomNode>, constraint_test: impl Fn(CNode, bool) -> bool) -> bool {
        match self.freedoms[f].kind {
            FreedomKind::Constraint {
                v, internal_preference, ..
            } => constraint_test(v, internal_preference),
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The angular resolution A of the tests: the ignorable bound is 0.001·A.
    const ANGULAR: f64 = 1.0e-10;

    /// A processor with `n` generalised freedoms in the independent list (the last one is the head).
    fn processor(n: usize) -> (FoaProcessor, Vec<Id<FreedomNode>>) {
        let mut pr = FoaProcessor::new(1.0, [1.0; 5]);
        let list = pr.named.independent;
        let freedoms = (0..n)
            .map(|_| pr.new_freedom(FreedomKind::Generalised { dependees: Vec::new() }, list))
            .collect();
        (pr, freedoms)
    }

    #[test]
    fn a_new_freedom_is_independent_at_the_head_of_its_list() {
        let (pr, f) = processor(3);
        assert_eq!(pr.list_nodes(pr.named.independent), [f[2], f[1], f[0]]);
        assert!(
            f.iter()
                .all(|&x| pr.freedoms[x].status == INDEPENDENT && pr.freedoms[x].component == -1)
        );
    }

    #[test]
    fn record_dependence_sums_with_the_look_and_erases_an_ignorable_sum() {
        let (mut pr, f) = processor(2);
        assert!(pr.record_dependence(f[0], f[1], 2.0, true, ANGULAR));
        assert_eq!(pr.coefficient(f[0], f[1]), Some(2.0));
        // The look finds the record: the sum goes into it.
        assert!(pr.record_dependence(f[0], f[1], 0.5, true, ANGULAR));
        assert_eq!(pr.coefficient(f[0], f[1]), Some(2.5));
        // A sum that is ignorable erases the two records.
        assert!(!pr.record_dependence(f[0], f[1], -2.5, true, ANGULAR));
        assert_eq!(pr.coefficient(f[0], f[1]), None);
        assert_eq!(pr.dependent_records_of(f[0]), Some(Vec::new()));
        assert_eq!(pr.dependee_records_of(f[1]), Some(Vec::new()));
        // An ignorable coefficient makes no record, and no look gives a second record.
        assert!(!pr.record_dependence(f[0], f[1], 1.0e-15, true, ANGULAR));
        assert!(pr.record_dependence(f[0], f[1], 1.0, false, ANGULAR));
        assert!(pr.record_dependence(f[0], f[1], 1.0, false, ANGULAR));
        assert_eq!(pr.dependent_records_of(f[0]).map(|r| r.len()), Some(2));
    }

    #[test]
    fn replace_dependees_moves_the_dependence_through_the_freedom() {
        // y depends on x with 3, and x depends on g with 2: y then depends on g with 6, and x has no dependee.
        let (mut pr, f) = processor(3);
        let (g, x, y) = (f[0], f[1], f[2]);
        pr.record_dependence(x, g, 2.0, true, ANGULAR);
        pr.record_dependence(y, x, 3.0, true, ANGULAR);
        pr.replace_dependees(x, ANGULAR);
        assert_eq!(pr.coefficient(y, g), Some(6.0));
        assert_eq!(pr.coefficient(y, x), None);
        assert_eq!(pr.dependee_records_of(x), Some(Vec::new()));
        assert_eq!(pr.coefficient(x, g), Some(2.0));
    }

    #[test]
    fn a_cancelled_dependence_fixes_a_freedom_with_no_other_dependence() {
        // y depends on g with −6 and on x with 3, x depends on g with 2: the sum on g cancels, and y is fixed.
        let (mut pr, f) = processor(3);
        let (g, x, y) = (f[0], f[1], f[2]);
        pr.record_dependence(y, g, -6.0, true, ANGULAR);
        pr.record_dependence(x, g, 2.0, true, ANGULAR);
        pr.record_dependence(y, x, 3.0, true, ANGULAR);
        pr.freedoms[y].status = DEPENDENT;
        pr.replace_dependees(x, ANGULAR);
        assert_eq!(pr.coefficient(y, g), None);
        assert_eq!(pr.freedoms[y].status, FIXED);
        assert_eq!(pr.list_of(y), Some(pr.named.fixed));
    }

    #[test]
    fn all_freedoms_fixed_reads_the_present_form_of_the_data() {
        // `all_freedoms_fixed` (0x5201b0): `true` only if each freedom has the status 0.
        let (mut pr, f) = processor(2);
        let g = Arena::<GNode>::new().next_id();
        let mut data = FoaData::new(DataKind::GNode, g);
        data.freedoms = f.clone();
        let data = pr.data.insert(data);
        assert!(!pr.all_freedoms_fixed(data));
        pr.freedoms[f[0]].status = FIXED;
        assert!(!pr.all_freedoms_fixed(data));
        pr.freedoms[f[1]].status = FIXED;
        assert!(pr.all_freedoms_fixed(data));
    }

    #[test]
    fn correct_list_moves_each_freedom_to_the_list_of_its_status() {
        let (mut pr, f) = processor(3);
        pr.freedoms[f[0]].status = FIXED;
        pr.freedoms[f[1]].status = DEPENDENT;
        pr.correct_list(pr.named.independent);
        assert_eq!(pr.list_nodes(pr.named.independent), [f[2]]);
        assert_eq!(pr.list_nodes(pr.named.fixed), [f[0]]);
        assert_eq!(pr.list_nodes(pr.named.dependent), [f[1]]);
    }
}
