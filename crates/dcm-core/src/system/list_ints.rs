//! The integers of the node lists and the order of the lists: the backdoors `DCM2_set_ints`, `DCM2_reset_ints`,
//! `DCM2_order_lists`, `DCM2_shuffle_lists`, `DCM2_set_shuffle_partitions`, and the integers of the bonds
//! (`DCM2_h_int`, `DCM2_hr_int`, and their setters) (task C.1fm).
//!
//! Each node of the original (`DCM2_node`) has an integer at +48. The node constructor (0x730330) writes 0. The g, d,
//! r, and e nodes of the port keep it as `number`, and the bonds (`DCM2_h_node`) and the radius bonds
//! (`DCM2_hr_node`) keep it as [`Bond::number`] and [`RadiusBond::number`]. The solver of the original reads and
//! writes the integers of the g, d, r, and e nodes. No function of the solver reads the integer of a bond: only the
//! functions of this module use it.
//!
//! The four list functions of `DCM2_node_list` work on a list from its head:
//!
//! - `set_ints_as_order(n)` (0x730b00): the nodes get n + 1, n + 2, and so on.
//! - `reset_int` (0x730910): each node gets 0.
//! - `order_as_ints` (0x730940): the nodes with a positive integer go to the head of the list in the sequence of their
//!   integers, and each node gets 0.
//! - `shuffle(b, globals)` (0x730bc0): a random order with the generator of the manager globals, and with `b` an
//!   exchange of the creation numbers.
//!
//! The four functions of `DCM2_idimension_system` (`set_list_ints` 0x2b22f0, `reset_list_ints` 0x2b1ff0,
//! `order_lists_as_ints` 0x2b1ec0, and `shuffle_lists` 0x2b2640) use them on the lists of one partition, and the
//! functions of the manager (0x698050, 0x698090, 0x698010, 0x6980e0) on each partition from the head of the
//! partition list.

use dcm_frustum::app::Application;

use super::System;
use super::delete::{d_handle, g_handle, r_handle};
use super::e_node::ENode;
use super::nodes::{Bond, DNode, GNode, RNode, RadiusBond};
use crate::journal;
use crate::model::arena::{Arena, Id};
use crate::model::list::{Linked, NodeList, move_to_head, move_to_tail, nodes_of};

/// The type bits of the four set types (`0x4000380`): `set_list_ints` and the two other walks read the member list
/// (slot 26) of a node with one of these bits.
const SET_TYPE_BITS: u32 = 0x0400_0380;

/// A node with the integer +48 of `DCM2_node`.
pub trait Numbered: Linked {
    /// The integer +48
    fn number_mut(&mut self) -> &mut i32;
}

/// Implement [`Numbered`] for node types with the field `number`.
macro_rules! numbered {
    ($($node:ty),*) => {$(
        impl Numbered for $node {
            fn number_mut(&mut self) -> &mut i32 {
                &mut self.number
            }
        }
    )*};
}

numbered!(GNode, DNode, RNode, ENode, Bond, RadiusBond);

/// The partition shuffle of the manager: `DCM2_idim_sys_manager::set_shuffle_partitions` (0x6a6310) writes the two
/// values, and `shuffle_partitions` (0x6a6320) reads them at the end of `partition()`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PartitionShuffle {
    /// The dword +2516: the seed of the shuffle. 0 means no shuffle. The constructor (0x6a01c0) writes 0.
    pub seed: u32,
    /// The byte +2520: the shuffle writes 0 into the seed after one shuffle. The constructor writes 1.
    pub once: bool,
}

impl Default for PartitionShuffle {
    fn default() -> Self {
        Self { seed: 0, once: true }
    }
}

/// `DCM2_node_list::set_ints_as_order(start)` (0x730b00): the nodes of the list from the head get `start + 1`,
/// `start + 2`, and so on. O(n).
fn set_ints_as_order<N: Numbered>(nodes: &mut Arena<N>, lists: &Arena<NodeList<N>>, list: Id<NodeList<N>>) {
    let mut value = 0_i32;
    for node in nodes_of(nodes, lists, list) {
        value = value.wrapping_add(1);
        *nodes[node].number_mut() = value;
    }
}

/// `DCM2_node_list::reset_int` (0x730910) and `DCM2_v_node_list::reset_int` (0x72dc50): each node of the list gets 0.
/// O(n).
fn reset_int<N: Numbered>(nodes: &mut Arena<N>, lists: &Arena<NodeList<N>>, list: Id<NodeList<N>>) {
    for node in nodes_of(nodes, lists, list) {
        *nodes[node].number_mut() = 0;
    }
}

/// `DCM2_node_list::order_as_ints` (0x730940). O(n + r), r the range of the positive integers.
///
/// 1. The walk from the head finds the least and the largest positive integer.
/// 2. A table has one entry for each value of that range. The second walk writes 0 into the integer of each node, and
///    puts each node with a positive integer into the entry of its value, if the entry is empty. A second node with
///    the same value stays in its position.
/// 3. From the largest value to the least, each node of the table moves to the head of the list (refer to
///    [`move_to_head`]). Thus the nodes of the table are at the head in the sequence of their values, and the other
///    nodes follow in their previous sequence.
fn order_as_ints<N: Numbered>(nodes: &mut Arena<N>, lists: &mut Arena<NodeList<N>>, list: Id<NodeList<N>>) {
    let order = nodes_of(nodes, lists, list);
    let mut range: Option<(i32, i32)> = None;
    for &node in &order {
        let value = *nodes[node].number_mut();
        if value > 0 {
            range = Some(range.map_or((value, value), |(low, high)| {
                if high < value {
                    (low, value)
                } else if low > value {
                    (value, high)
                } else {
                    (low, high)
                }
            }));
        }
    }
    let Some((low, high)) = range else {
        return;
    };
    let size = usize::try_from(i64::from(high) - i64::from(low) + 1).expect("a positive range of integers");
    let mut table: Vec<Option<Id<N>>> = vec![None; size];
    for &node in &order {
        let value = core::mem::replace(nodes[node].number_mut(), 0);
        let Ok(index) = usize::try_from(i64::from(value) - i64::from(low)) else {
            continue;
        };
        if let Some(entry @ None) = table.get_mut(index) {
            *entry = Some(node);
        }
    }
    for node in table.into_iter().rev().flatten() {
        move_to_head(nodes, lists, node);
    }
}

/// The random order of `DCM2_node_list::shuffle` (0x730bc0) without the exchange of the creation numbers: the nodes
/// of the list in a random sequence. A list with less than two nodes does not change, and the function gives an empty
/// vector. O(n).
///
/// The array starts with the nodes from the head. For k = n down to 1, the entry `DCM2_rand(k)` (refer to
/// [`d3u::random::Ran::below`]) changes places with the entry k − 1. Then each node of the array, from the first,
/// moves to the tail of the list ([`move_to_tail`]). Thus the list has the sequence of the array.
fn shuffle_order<N: Linked>(
    nodes: &mut Arena<N>,
    lists: &mut Arena<NodeList<N>>,
    list: Id<NodeList<N>>,
    random: &mut d3u::random::Ran,
) -> Vec<Id<N>> {
    let mut array = nodes_of(nodes, lists, list);
    if array.len() < 2 {
        return Vec::new();
    }
    let mut k = array.len();
    while k > 0 {
        let bound = i32::try_from(k).expect("a list with less than 2^31 nodes");
        let index = usize::try_from(random.below(bound)).expect("DCM2_rand gives a value in [0, k)");
        array.swap(index, k - 1);
        k -= 1;
    }
    for &node in &array {
        move_to_tail(nodes, lists, node);
    }
    array
}

/// The exchange of the creation numbers of `DCM2_node_list::shuffle` with `b` set, on the array of the random order.
/// For each entry i, the random entry j is not i. The creation numbers of the two nodes change places with slots 176
/// (`creation_number`) and 184 (`set_creation_number`): if the write into the node i fails, nothing changes. If the
/// write into the node j fails, the node i gets its own number again. O(n) expected.
fn exchange_creation_numbers<S: ?Sized, N>(
    array: &[Id<N>],
    random: &mut d3u::random::Ran,
    s: &mut S,
    get: impl Fn(&mut S, Id<N>) -> i32,
    set: impl Fn(&mut S, Id<N>, i32) -> bool,
) {
    let count = i32::try_from(array.len()).expect("a list with less than 2^31 nodes");
    for (i, &a) in array.iter().enumerate() {
        let j = loop {
            let j = usize::try_from(random.below(count)).expect("DCM2_rand gives a value in [0, n)");
            if j != i {
                break j;
            }
        };
        let b = array[j];
        let (number_a, number_b) = (get(s, a), get(s, b));
        if set(s, a, number_b) && !set(s, b, number_a) {
            set(s, a, number_a);
        }
    }
}

/// A g node of an unknown list, and its member list (slot 26) if it has a type bit of a set.
type WithMembers = (Id<GNode>, Option<Id<NodeList<GNode>>>);

/// The lists of a partition that the walks of this module use: the unknown list (+56), the dimension list (+104),
/// the radius list (+160), and the e node list (+184). The port makes the last two at their first use.
struct PartitionLists {
    /// The unknown list (+56)
    unknown: Id<NodeList<GNode>>,
    /// The dimension list (+104)
    dimensions: Id<NodeList<DNode>>,
    /// The radius list (+160), or `None` for an empty list
    radii: Option<Id<NodeList<RNode>>>,
    /// The e node list (+184), or `None` for an empty list
    equations: Option<Id<NodeList<ENode>>>,
}

impl<F: Application> System<F> {
    /// Return the lists of the partition `p` for the walks of this module.
    fn partition_lists(&self, p: Id<super::Partition>) -> PartitionLists {
        let q = &self.partitions[p];
        PartitionLists {
            unknown: q.unknown,
            dimensions: q.dimensions,
            radii: q.radii,
            equations: q.equations,
        }
    }

    /// `true` if the g node has a type bit of a set: the test of `(g +208) +28 & 0x4000380`. O(1).
    fn has_set_type(&self, g: Id<GNode>) -> bool {
        self.geometry(g).type_bit & SET_TYPE_BITS != 0
    }

    /// Slot 26 of a g node (`g_list`): the member list of a set g node, or `None` for each other node. O(1).
    fn member_list(&self, g: Id<GNode>) -> Option<Id<NodeList<GNode>>> {
        self.g_nodes[g].app_set.as_ref().map(|set| set.members)
    }

    /// The g nodes of the unknown list of `p` from the head, and for each node with a type bit of a set, its member
    /// list (slot 26). O(n).
    ///
    /// # Panics
    ///
    /// If a node with a type bit of a set has no member list: the original reads slot 26 with no check of null.
    fn unknown_with_members(&self, p: Id<super::Partition>) -> Vec<WithMembers> {
        let unknown = self.partitions[p].unknown;
        nodes_of(&self.g_nodes, &self.g_lists, unknown)
            .into_iter()
            .map(|g| {
                let members = self.has_set_type(g).then(|| {
                    self.member_list(g).unwrap_or_else(|| {
                        panic!(
                            "a g node with a type bit of a set (0x4000380) has no member list (slot 26): the set \
                             types of the internal nodes have no port in the list walks (task C.1fm)"
                        )
                    })
                });
                (g, members)
            })
            .collect()
    }

    /// Run `bonds` on the bond list (+168) and on the list of the radius bonds (+176) of the g node, if it is not null.
    fn on_bond_lists(
        &mut self,
        g: Id<GNode>,
        bonds: impl FnOnce(&mut Arena<Bond>, &mut Arena<NodeList<Bond>>, Id<NodeList<Bond>>),
        radius_bonds: impl FnOnce(&mut Arena<RadiusBond>, &mut Arena<NodeList<RadiusBond>>, Id<NodeList<RadiusBond>>),
    ) {
        let list = self.g_nodes[g].bonds;
        bonds(&mut self.bonds, &mut self.bond_lists, list);
        if let Some(list) = self.g_nodes[g].radius_bonds {
            radius_bonds(&mut self.radius_bonds, &mut self.radius_bond_lists, list);
        }
    }

    /// `DCM2_idimension_system::set_list_ints` (0x2b22f0) of the partition `p`. O(n) in the nodes and the bonds.
    ///
    /// 1. `set_ints_as_order(0)` on the unknown list (+56).
    /// 2. For each node of the unknown list from the head: `set_ints_as_order(0)` on its bond list (+168) and on its
    ///    list of the radius bonds (+176) if it is not null. A node with a type bit of a set also gets
    ///    `set_ints_as_order(0)` on its member list (slot 26), and each member gets the step on its two bond lists.
    /// 3. `set_ints_as_order(0)` on the dimension list (+104), the radius list (+160), and the e node list (+184).
    fn set_partition_ints(&mut self, p: Id<super::Partition>) {
        let lists = self.partition_lists(p);
        set_ints_as_order(&mut self.g_nodes, &self.g_lists, lists.unknown);
        for (g, members) in self.unknown_with_members(p) {
            self.bond_ints_as_order(g);
            if let Some(members) = members {
                set_ints_as_order(&mut self.g_nodes, &self.g_lists, members);
                for member in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    self.bond_ints_as_order(member);
                }
            }
        }
        set_ints_as_order(&mut self.d_nodes, &self.d_lists, lists.dimensions);
        if let Some(list) = lists.radii {
            set_ints_as_order(&mut self.r_nodes, &self.r_lists, list);
        }
        if let Some(list) = lists.equations {
            set_ints_as_order(&mut self.e_nodes, &self.e_lists, list);
        }
    }

    /// `set_ints_as_order(0)` on the two bond lists of a g node.
    fn bond_ints_as_order(&mut self, g: Id<GNode>) {
        self.on_bond_lists(
            g,
            |nodes, lists, list| set_ints_as_order(nodes, lists, list),
            |nodes, lists, list| set_ints_as_order(nodes, lists, list),
        );
    }

    /// `DCM2_g_node_list::reset_int` (0x725570) on a list of g nodes: each node gets 0, and each node with a member
    /// list (slot 26 is not null) gets the function on that list. The original unrolls the recursion eight levels
    /// deep, and then calls itself. O(n) in the nodes and the members.
    fn reset_g_ints(&mut self, list: Id<NodeList<GNode>>) {
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            self.g_nodes[g].number = 0;
            if let Some(members) = self.member_list(g) {
                self.reset_g_ints(members);
            }
        }
    }

    /// `DCM2_idimension_system::reset_list_ints` (0x2b1ff0) of the partition `p`. O(n) in the nodes and the bonds.
    ///
    /// 1. `DCM2_g_node_list::reset_int` on the unknown list (+56) (refer to [`Self::reset_g_ints`]).
    /// 2. For each node of the unknown list from the head: `reset_int` on its two bond lists. A node with a type bit of
    ///    a set also gives the step to each node of its member list. The member list itself does not get a step: the
    ///    first step reset it.
    /// 3. `reset_int` on the dimension list (+104), the radius list (+160), and the e node list (+184).
    fn reset_partition_ints(&mut self, p: Id<super::Partition>) {
        let lists = self.partition_lists(p);
        self.reset_g_ints(lists.unknown);
        for (g, members) in self.unknown_with_members(p) {
            self.reset_bond_ints(g);
            if let Some(members) = members {
                for member in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    self.reset_bond_ints(member);
                }
            }
        }
        reset_int(&mut self.d_nodes, &self.d_lists, lists.dimensions);
        if let Some(list) = lists.radii {
            reset_int(&mut self.r_nodes, &self.r_lists, list);
        }
        if let Some(list) = lists.equations {
            reset_int(&mut self.e_nodes, &self.e_lists, list);
        }
    }

    /// `reset_int` on the two bond lists of a g node.
    fn reset_bond_ints(&mut self, g: Id<GNode>) {
        self.on_bond_lists(
            g,
            |nodes, lists, list| reset_int(nodes, lists, list),
            |nodes, lists, list| reset_int(nodes, lists, list),
        );
    }

    /// `DCM2_idimension_system::order_lists_as_ints` (0x2b1ec0) of the partition `p`: the steps of
    /// [`Self::set_partition_ints`] with `order_as_ints` (refer to [`order_as_ints`]). The walk of step 2 reads the
    /// unknown list after its new order. O(n + r) in the nodes, the bonds, and the ranges of the integers.
    fn order_partition_lists(&mut self, p: Id<super::Partition>) {
        let lists = self.partition_lists(p);
        order_as_ints(&mut self.g_nodes, &mut self.g_lists, lists.unknown);
        for (g, members) in self.unknown_with_members(p) {
            self.order_bond_lists(g);
            if let Some(members) = members {
                order_as_ints(&mut self.g_nodes, &mut self.g_lists, members);
                for member in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    self.order_bond_lists(member);
                }
            }
        }
        order_as_ints(&mut self.d_nodes, &mut self.d_lists, lists.dimensions);
        if let Some(list) = lists.radii {
            order_as_ints(&mut self.r_nodes, &mut self.r_lists, list);
        }
        if let Some(list) = lists.equations {
            order_as_ints(&mut self.e_nodes, &mut self.e_lists, list);
        }
    }

    /// `order_as_ints` on the two bond lists of a g node.
    fn order_bond_lists(&mut self, g: Id<GNode>) {
        self.on_bond_lists(g, order_as_ints, order_as_ints);
    }

    /// `DCM2_g_node::set_creation_number(n)` (slot 184, 0x5e5230): the write of the creation number of the geometry,
    /// with the test of [`Self::g_creation_number`]. A node with a type bit of 0xA703800 and no variable (slot 310 is
    /// null) gives `false` and does not change. O(1).
    fn set_g_creation_number(&mut self, g: Id<GNode>, number: i32) -> bool {
        let node = &self.g_nodes[g];
        let geometry_bits = self.geometry(g).type_bit & 0x0A70_3800 == 0;
        if geometry_bits || node.public_variable.is_some() || node.variable.is_some() {
            self.geometry_mut(g).creation_number = number;
            true
        } else {
            false
        }
    }

    /// `DCM2_idimension_system::shuffle_lists(b)` (0x2b2640) of the partition `p`: `reset(p, 0, 0, 1, 0)`, then
    /// `DCM2_node_list::shuffle(b)` on the unknown list (+56), the dimension list (+104), the radius list (+160), and the
    /// e node list (+184), with the generator of the manager globals (+312). O(n).
    ///
    /// With `b`, the creation numbers change places (refer to [`exchange_creation_numbers`]): slot 184 of a g node is
    /// [`Self::set_g_creation_number`], and slot 184 of a d, r, or e node (`DCM2_v_node::set_creation_number`,
    /// 0x287510) writes +148 and gives 1.
    fn shuffle_partition_lists(&mut self, p: Id<super::Partition>, b: bool) {
        self.reset(p, true);
        let lists = self.partition_lists(p);
        // The generator of the manager globals (+312) leaves the globals during the shuffle, and goes back at its end.
        let mut random = core::mem::replace(&mut self.globals.random, d3u::random::Ran::new(0));
        let array = shuffle_order(&mut self.g_nodes, &mut self.g_lists, lists.unknown, &mut random);
        if b {
            exchange_creation_numbers(
                &array,
                &mut random,
                self,
                |s, g| s.g_creation_number(g),
                |s, g, number| s.set_g_creation_number(g, number),
            );
        }
        let array = shuffle_order(&mut self.d_nodes, &mut self.d_lists, lists.dimensions, &mut random);
        if b {
            exchange_v_numbers(&array, &mut random, &mut self.d_nodes, |d| &mut d.creation_number);
        }
        if let Some(list) = lists.radii {
            let array = shuffle_order(&mut self.r_nodes, &mut self.r_lists, list, &mut random);
            if b {
                exchange_v_numbers(&array, &mut random, &mut self.r_nodes, |r| &mut r.creation_number);
            }
        }
        if let Some(list) = lists.equations {
            let array = shuffle_order(&mut self.e_nodes, &mut self.e_lists, list, &mut random);
            if b {
                exchange_v_numbers(&array, &mut random, &mut self.e_nodes, |e| &mut e.creation_number);
            }
        }
        self.globals.random = random;
    }
}

/// [`exchange_creation_numbers`] on d, r, or e nodes: their slot 184 (`DCM2_v_node::set_creation_number`, 0x287510)
/// always writes the number (+148) and gives 1.
fn exchange_v_numbers<N>(
    array: &[Id<N>],
    random: &mut d3u::random::Ran,
    nodes: &mut Arena<N>,
    field: impl Fn(&mut N) -> &mut i32 + Copy,
) {
    exchange_creation_numbers(
        array,
        random,
        nodes,
        |nodes, id| *field(&mut nodes[id]),
        |nodes, id, number| {
            *field(&mut nodes[id]) = number;
            true
        },
    );
}

/// A backdoor of the manager that works on each partition: the name and the work of one partition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ListBackdoor {
    /// `DCM2_set_ints(ds)` (0x2ad9b0): `set_list_ints` (0x698050)
    SetInts,
    /// `DCM2_reset_ints(ds)` (0x2adb30): `reset_list_ints` (0x698090)
    ResetInts,
    /// `DCM2_order_lists(ds)` (0x2acd00): `order_lists_as_ints` (0x698010)
    OrderLists,
}

impl ListBackdoor {
    /// Each backdoor of this kind.
    pub const ALL: [Self; 3] = [Self::SetInts, Self::ResetInts, Self::OrderLists];

    /// Return the name of the backdoor, which is also the entry name of its journal lines.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::SetInts => "DCM2_set_ints",
            Self::ResetInts => "DCM2_reset_ints",
            Self::OrderLists => "DCM2_order_lists",
        }
    }

    /// Return the backdoor with the name `name`, or `None`. O(1).
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|backdoor| backdoor.name() == name)
    }
}

impl<F: Application> System<F> {
    /// A backdoor of [`ListBackdoor`]: the journal lines `ds`, and between them the work on each partition from the
    /// head of the partition list (manager +24). O(n) in the nodes and the bonds.
    pub fn list_backdoor(&mut self, backdoor: ListBackdoor) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system);
        };
        let work = |s: &mut Self| {
            for p in s.partition_list.clone() {
                match backdoor {
                    ListBackdoor::SetInts => s.set_partition_ints(p),
                    ListBackdoor::ResetInts => s.reset_partition_ints(p),
                    ListBackdoor::OrderLists => s.order_partition_lists(p),
                }
            }
        };
        journal::backdoor(self, backdoor.name(), write, work, |l, ()| write(l));
    }

    /// `DCM2_shuffle_lists(ds, n)` (0x2ade50): `DCM2_idim_sys_manager::shuffle_lists(n != 0)` (0x6980e0), which runs
    /// `shuffle_lists` of the partition (0x2b2640, `Self::shuffle_partition_lists`) on each partition from the head of the partition list, with the journal lines
    /// `ds n`. O(n) in the nodes.
    pub fn shuffle_lists(&mut self, n: i32) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).int(n);
        };
        let work = |s: &mut Self| {
            for p in s.partition_list.clone() {
                s.shuffle_partition_lists(p, n != 0);
            }
        };
        journal::backdoor(self, "DCM2_shuffle_lists", write, work, |l, ()| write(l));
    }

    /// `DCM2_set_shuffle_partitions(ds, seed, n)` (0x2afa20): `set_shuffle_partitions(seed, n != 0)` (0x6a6310) writes
    /// the seed (+2516) and the flag (+2520) of [`PartitionShuffle`], with the journal lines `ds seed n`. The journal
    /// writes the seed as an `unsigned int`.
    pub fn set_shuffle_partitions(&mut self, seed: u32, n: i32) {
        let system = self.app.journal_system();
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(system).uint(seed).int(n);
        };
        let work = |s: &mut Self| s.partition_shuffle = PartitionShuffle { seed, once: n != 0 };
        journal::backdoor(self, "DCM2_set_shuffle_partitions", write, work, |l, ()| write(l));
    }

    /// `DCM2_idim_sys_manager::shuffle_partitions` (0x6a6320) at the end of `partition()`. O(p²) in the partitions.
    ///
    /// With a seed that is not 0 and at least three partitions, the partitions but the tail (the main partition) get a
    /// random order:
    ///
    /// 1. A new `random_generator(seed)` gives one `random_int32` to each partition, from the head.
    /// 2. The bubble sort of the original orders the pairs by the values as unsigned numbers (`jbe` at 0x6a6411). Its
    ///    pass k (from 0 to n − 3) compares
    ///    the entries k to n − 3 with their next entries. Thus the sort does not always give a full order.
    /// 3. Each partition of the array, from the first, goes to the head of the list, thus the list has the reverse
    ///    sequence of the array. The main partition stays at the tail.
    ///
    /// Then a seed with the flag `once` becomes 0.
    pub(crate) fn shuffle_partitions(&mut self) {
        let PartitionShuffle { seed, once } = self.partition_shuffle;
        let count = self.partition_list.len();
        if seed == 0 || count < 3 {
            return;
        }
        let mut random = d3u::random::Ran::new(seed);
        let tail = self.partition_list[count - 1];
        let mut array: Vec<(u32, Id<super::Partition>)> = self.partition_list[..count - 1]
            .iter()
            .map(|&p| (random.next_u32(), p))
            .collect();
        let last = count - 2;
        for pass in 0..last {
            for k in pass..last {
                if array[k].0 > array[k + 1].0 {
                    array.swap(k, k + 1);
                }
            }
        }
        self.partition_list = array.iter().rev().map(|&(_, p)| p).collect();
        self.partition_list.push(tail);
        if once {
            self.partition_shuffle.seed = 0;
        }
    }

    /// Return the bond of the d node at the g node: `DCM2_h_int` reads the first bond (d +120), and the other bond (+64)
    /// if the g node of the list of the first bond is not `g`. O(1).
    ///
    /// # Panics
    ///
    /// If the first bond is not at `g` and has no other bond: the original reads the null pointer.
    fn bond_at(&self, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
        let first = self.d_nodes[d].bonds[0];
        if self.bonds[first].g_node == g {
            return first;
        }
        self.bonds[first]
            .pair
            .expect("DCM2_h_int: the d node has no second bond (+64), and the original reads a null pointer")
    }

    /// `DCM2_h_int(d, g)` (0x2ad960): the integer +48 of the bond of `d` at `g`: the first bond (d +120), or the other bond (+64) if the g node of the first bond is not `g`.
    #[must_use]
    pub fn h_int(&self, d: Id<DNode>, g: Id<GNode>) -> i32 {
        self.bonds[self.bond_at(d, g)].number
    }

    /// `DCM2_hr_int(r)` (0x2ad990): the integer +48 of the radius bond of `r` (+120).
    #[must_use]
    pub fn hr_int(&self, r: Id<RNode>) -> i32 {
        self.radius_bonds[self.r_nodes[r].bond].number
    }

    /// `DCM2_set_h_int(d, g, n)` (0x2ad540): write `n` into the integer of the bond of `d` at `g`, with the journal
    /// lines `d g n` of the system of the node.
    pub fn set_h_int(&mut self, d: Id<DNode>, g: Id<GNode>, n: i32) {
        let pointers = (
            self.app.journal_node_pointer(d_handle(d)),
            self.app.journal_node_pointer(g_handle(g)),
        );
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(pointers.0).pointer(pointers.1).int(n);
        };
        let work = |s: &mut Self| {
            let bond = s.bond_at(d, g);
            s.bonds[bond].number = n;
        };
        journal::backdoor(self, "DCM2_set_h_int", write, work, |l, ()| write(l));
    }

    /// `DCM2_set_hr_int(r, n)` (0x2ad730): write `n` into the integer of the radius bond of `r`, with the journal lines
    /// `r n` of the system of the node.
    pub fn set_hr_int(&mut self, r: Id<RNode>, n: i32) {
        let pointer = self.app.journal_node_pointer(r_handle(r));
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.pointer(pointer).int(n);
        };
        let work = |s: &mut Self| {
            let bond = s.r_nodes[r].bond;
            s.radius_bonds[bond].number = n;
        };
        journal::backdoor(self, "DCM2_set_hr_int", write, work, |l, ()| write(l));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A list node with an integer, for the tests of the list functions.
    #[derive(Debug, Default)]
    struct Node {
        /// The list fields
        links: crate::model::list::Links<Node>,
        /// The integer
        number: i32,
    }

    impl Linked for Node {
        fn links(&self) -> &crate::model::list::Links<Self> {
            &self.links
        }
        fn links_mut(&mut self) -> &mut crate::model::list::Links<Self> {
            &mut self.links
        }
    }

    numbered!(Node);

    /// Make a list of nodes with the integers `numbers`, from the head.
    /// A test list: the nodes, the lists, the list, and the nodes from the head.
    type TestList = (Arena<Node>, Arena<NodeList<Node>>, Id<NodeList<Node>>, Vec<Id<Node>>);

    fn list_of(numbers: &[i32]) -> TestList {
        let mut nodes = Arena::new();
        let mut lists = Arena::new();
        let list = lists.insert(NodeList::new());
        let ids: Vec<Id<Node>> = numbers
            .iter()
            .map(|&number| {
                let id = nodes.insert(Node {
                    number,
                    ..Node::default()
                });
                crate::model::list::move_to_list(&mut nodes, &mut lists, id, Some(list), None);
                move_to_tail(&mut nodes, &mut lists, id);
                id
            })
            .collect();
        (nodes, lists, list, ids)
    }

    #[test]
    fn order_as_ints_puts_the_positive_integers_first_in_their_sequence() {
        let (mut nodes, mut lists, list, ids) = list_of(&[0, 5, 3, -1, 3, 9]);
        assert_eq!(nodes_of(&nodes, &lists, list), ids);
        order_as_ints(&mut nodes, &mut lists, list);
        // 3 (the first node with 3), 5, 9, then the others in their sequence: 0, −1, and the second 3.
        assert_eq!(
            nodes_of(&nodes, &lists, list),
            vec![ids[2], ids[1], ids[5], ids[0], ids[3], ids[4]]
        );
        assert!(ids.iter().all(|&id| nodes[id].number == 0));
    }

    #[test]
    fn set_ints_as_order_counts_from_one() {
        let (mut nodes, lists, list, ids) = list_of(&[7, 7, 7]);
        set_ints_as_order(&mut nodes, &lists, list);
        let numbers: Vec<i32> = ids.iter().map(|&id| nodes[id].number).collect();
        assert_eq!(numbers, vec![1, 2, 3]);
        reset_int(&mut nodes, &lists, list);
        assert!(ids.iter().all(|&id| nodes[id].number == 0));
    }

    #[test]
    fn the_shuffle_keeps_each_node_and_a_single_node_does_not_change() {
        let (mut nodes, mut lists, list, ids) = list_of(&[1, 2, 3, 4, 5]);
        let mut random = d3u::random::Ran::new(d3u::random::MANAGER_SEED);
        let array = shuffle_order(&mut nodes, &mut lists, list, &mut random);
        assert_eq!(nodes_of(&nodes, &lists, list), array);
        let mut sorted = array.clone();
        sorted.sort_by_key(|&id| nodes[id].number);
        assert_eq!(sorted, ids);
        let (mut nodes, mut lists, list, _) = list_of(&[1]);
        assert!(shuffle_order(&mut nodes, &mut lists, list, &mut random).is_empty());
    }
}
