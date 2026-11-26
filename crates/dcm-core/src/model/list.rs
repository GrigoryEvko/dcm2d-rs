//! The node lists of the original: `DCM2_node` and `DCM2_node_list`.
//!
//! A list is circular and doubly linked. Each node has three fields: its list (+8), the next node (+16),
//! and the previous node (+24). A list has a head (+8). The plan, the named lists of a partition, and
//! the temporary lists of the resolve stage all use this structure. The order of a list is part of the
//! result: the compute walk and the output follow it (notes sections 36.6, 49, and 75).
//!
//! The functions of this module copy `DCM2_node::move_to_list` (0x730010) and
//! `DCM2_node_list::move_to_list` (0x730b20) exactly, with two properties of the original:
//!
//! - A move without a position puts the node before the old head and makes it the new head. Thus a bulk
//!   move of a list reverses its order.
//! - A removal (a move to no list) keeps the list field of the node. A later move to the same list without
//!   a position then does nothing, because the original compares the list field first.
//!
//! The virtual `move_to_list` of a geometry node (vtable offset 160, `DCM2_g_node::move_to_list` at 0x5fae20)
//! calls `DCM2_s_node::move_to_list` (0x9d7780), which calls the base function first. The two overrides then
//! only update the global data of the node when the list belongs to a different partition. Thus the order
//! rules are the same for all nodes.
//!
//! The resolve stage moves each resolved node to the head of the resolved list. The compute walk starts at
//! the head. Thus the walk visits the nodes in the reverse order of the resolve stage. This is correct: the
//! resolve stage removes a node that its neighbours determine, thus the last removed node is the first to
//! construct (notes section 88, conflict 1).

use super::arena::{Arena, Id};

/// The list fields of one node.
#[derive(Debug)]
pub struct Links<N> {
    /// The list of the node (+8). A removal does not clear it.
    list: Option<Id<NodeList<N>>>,
    /// The next node (+16). `None` means that the node is in no list.
    next: Option<Id<N>>,
    /// The previous node (+24)
    prev: Option<Id<N>>,
}

// Manual implementation: the derive would require `N: Default`.
impl<N> Default for Links<N> {
    fn default() -> Self {
        Self {
            list: None,
            next: None,
            prev: None,
        }
    }
}

impl<N> Links<N> {
    /// Return the list field of the node. After a removal, this is the last list of the node.
    #[must_use]
    pub const fn list_field(&self) -> Option<Id<NodeList<N>>> {
        self.list
    }

    /// Return the list of the node, or `None` if the node is in no list.
    #[must_use]
    pub const fn list(&self) -> Option<Id<NodeList<N>>> {
        if self.next.is_some() { self.list } else { None }
    }

    /// Return the next node in the circular list.
    #[must_use]
    pub const fn next(&self) -> Option<Id<N>> {
        self.next
    }

    /// Return the previous node in the circular list.
    #[must_use]
    pub const fn prev(&self) -> Option<Id<N>> {
        self.prev
    }
}

/// A node that can be in a [`NodeList`].
pub trait Linked: Sized {
    /// Return the list fields of the node.
    fn links(&self) -> &Links<Self>;
    /// Return the list fields of the node for a change.
    fn links_mut(&mut self) -> &mut Links<Self>;
}

/// A list of nodes: `DCM2_node_list`. It holds only its head.
#[derive(Debug)]
pub struct NodeList<N> {
    head: Option<Id<N>>,
}

impl<N> Default for NodeList<N> {
    fn default() -> Self {
        Self { head: None }
    }
}

impl<N> NodeList<N> {
    /// Make an empty list.
    #[must_use]
    pub const fn new() -> Self {
        Self { head: None }
    }

    /// Return the head of the list.
    #[must_use]
    pub const fn head(&self) -> Option<Id<N>> {
        self.head
    }

    /// Return `true` if the list holds no node.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.head.is_none()
    }
}

/// Move a node to a list: `DCM2_node::move_to_list(DCM2_node_list *, DCM2_node *)` (0x730010). O(1).
///
/// - `list = None` removes the node from its list, and keeps its list field.
/// - `before = None` puts the node before the head of `list` and makes it the head.
/// - `before = Some(b)` puts the node before `b`, in the list of `b`. The head does not change.
///
/// If the list field of the node is `list` and `before` is `None`, the function does nothing.
///
/// # Panics
///
/// If an id is stale. Inside the core, this is a defect of the core.
pub fn move_to_list<N: Linked>(
    nodes: &mut Arena<N>,
    lists: &mut Arena<NodeList<N>>,
    node: Id<N>,
    list: Option<Id<NodeList<N>>>,
    before: Option<Id<N>>,
) {
    let old_list = nodes[node].links().list;
    if old_list == list && before.is_none() {
        return;
    }
    unlink(nodes, lists, node, old_list);
    let Some(target) = list else {
        let links = nodes[node].links_mut();
        links.next = None;
        links.prev = None;
        return;
    };
    nodes[node].links_mut().list = Some(target);
    if let Some(after) = before {
        // The original takes the list of `after`, not the argument.
        let after_list = nodes[after].links().list;
        let prev = nodes[after].links().prev;
        let links = nodes[node].links_mut();
        links.list = after_list;
        links.next = Some(after);
        links.prev = prev;
        nodes[after].links_mut().prev = Some(node);
        if let Some(prev) = prev {
            nodes[prev].links_mut().next = Some(node);
        }
        return;
    }
    match lists[target].head {
        Some(head) => {
            let tail = nodes[head].links().prev;
            let links = nodes[node].links_mut();
            links.next = Some(head);
            links.prev = tail;
            if let Some(tail) = tail {
                nodes[tail].links_mut().next = Some(node);
            }
            nodes[head].links_mut().prev = Some(node);
        }
        None => {
            let links = nodes[node].links_mut();
            links.next = Some(node);
            links.prev = Some(node);
        }
    }
    lists[target].head = Some(node);
}

/// Move a node of a list to the head of that list: the inline code of `sort_in_order_dcm` (0x730f60 and
/// later). O(1).
///
/// The semantics are those of [`move_to_list`] with no position, but the move always occurs: the original does
/// not compare the list field first.
///
/// # Panics
///
/// If the node is in no list, or if an id is stale.
pub fn move_to_head<N: Linked>(nodes: &mut Arena<N>, lists: &mut Arena<NodeList<N>>, node: Id<N>) {
    let list = nodes[node].links().list().expect("move_to_head needs a node in a list");
    unlink(nodes, lists, node, Some(list));
    let links = nodes[node].links_mut();
    links.next = None;
    links.prev = None;
    match lists[list].head {
        Some(head) => {
            let tail = nodes[head].links().prev;
            let links = nodes[node].links_mut();
            links.next = Some(head);
            links.prev = tail;
            if let Some(tail) = tail {
                nodes[tail].links_mut().next = Some(node);
            }
            nodes[head].links_mut().prev = Some(node);
        }
        None => {
            let links = nodes[node].links_mut();
            links.next = Some(node);
            links.prev = Some(node);
        }
    }
    lists[list].head = Some(node);
}

/// Move a node of a list to the tail of that list: `DCM2_node::move_to_tail()` (0x7307d0). O(1).
///
/// A node that is alone in its list stays the head. Another node goes before the head, and the node after it
/// becomes the head. Thus the node is the last node of a walk from the head. The partitions call it after a move
/// to a list without a position, thus each node of a bulk move goes to the tail in the order of the source.
///
/// # Panics
///
/// If the node is in no list, or if an id is stale.
pub fn move_to_tail<N: Linked>(nodes: &mut Arena<N>, lists: &mut Arena<NodeList<N>>, node: Id<N>) {
    let list = nodes[node].links().list().expect("move_to_tail needs a node in a list");
    if nodes[node].links().next == Some(node) {
        lists[list].head = Some(node);
        return;
    }
    unlink(nodes, lists, node, Some(list));
    let head = lists[list]
        .head
        .expect("the list holds a node other than the moved node");
    let tail = nodes[head].links().prev;
    let links = nodes[node].links_mut();
    links.next = Some(head);
    links.prev = tail;
    if let Some(tail) = tail {
        nodes[tail].links_mut().next = Some(node);
    }
    nodes[head].links_mut().prev = Some(node);
}

/// Remove a node from the ring of its list, if it is in one. The list field does not change.
fn unlink<N: Linked>(
    nodes: &mut Arena<N>,
    lists: &mut Arena<NodeList<N>>,
    node: Id<N>,
    old_list: Option<Id<NodeList<N>>>,
) {
    let Some(next) = nodes[node].links().next else {
        return;
    };
    // A node with a next node has a list: the move into the list set both fields.
    let Some(old_list) = old_list else {
        return;
    };
    if next == node {
        lists[old_list].head = None;
        return;
    }
    let prev = nodes[node].links().prev;
    if let Some(prev) = prev {
        nodes[prev].links_mut().next = Some(next);
    }
    nodes[next].links_mut().prev = prev;
    if lists[old_list].head == Some(node) {
        lists[old_list].head = Some(next);
    }
}

/// Move all nodes of `source` to `target`, the head first: `DCM2_node_list::move_to_list` (0x730b20).
///
/// The original calls the virtual `move_to_list` of each node (vtable offset 160) with no position.
/// `move_one` is that call. With the base [`move_to_list`], the order of the nodes reverses. O(n) moves.
///
/// # Panics
///
/// If `move_one` does not remove the head from `source`. The original loops forever in that case.
pub fn move_all<N: Linked>(
    nodes: &mut Arena<N>,
    lists: &mut Arena<NodeList<N>>,
    source: Id<NodeList<N>>,
    target: Option<Id<NodeList<N>>>,
    mut move_one: impl FnMut(&mut Arena<N>, &mut Arena<NodeList<N>>, Id<N>, Option<Id<NodeList<N>>>),
) {
    while let Some(head) = lists[source].head {
        move_one(nodes, lists, head, target);
        assert!(
            lists[source].head != Some(head),
            "the move of a node did not remove it from its list: the original loops forever here"
        );
    }
}

/// Return the nodes of a list from its head, in the order of the next fields. O(n).
///
/// The compute walk of the original visits the resolved list in this order (`do_the_compute`, 0x64aff0).
#[must_use]
pub fn nodes_of<N: Linked>(nodes: &Arena<N>, lists: &Arena<NodeList<N>>, list: Id<NodeList<N>>) -> Vec<Id<N>> {
    let mut out = Vec::new();
    let Some(head) = lists[list].head else {
        return out;
    };
    let mut current = head;
    loop {
        out.push(current);
        match nodes[current].links().next {
            Some(next) if next != head => current = next,
            _ => return out,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct Node {
        name: u32,
        links: Links<Node>,
    }

    impl Linked for Node {
        fn links(&self) -> &Links<Self> {
            &self.links
        }
        fn links_mut(&mut self) -> &mut Links<Self> {
            &mut self.links
        }
    }

    struct World {
        nodes: Arena<Node>,
        lists: Arena<NodeList<Node>>,
    }

    impl World {
        fn new() -> Self {
            Self {
                nodes: Arena::new(),
                lists: Arena::new(),
            }
        }
        fn node(&mut self, name: u32) -> Id<Node> {
            self.nodes.insert(Node {
                name,
                ..Node::default()
            })
        }
        fn list(&mut self) -> Id<NodeList<Node>> {
            self.lists.insert(NodeList::new())
        }
        fn put(&mut self, node: Id<Node>, list: Option<Id<NodeList<Node>>>, before: Option<Id<Node>>) {
            move_to_list(&mut self.nodes, &mut self.lists, node, list, before);
        }
        fn names(&self, list: Id<NodeList<Node>>) -> Vec<u32> {
            nodes_of(&self.nodes, &self.lists, list)
                .into_iter()
                .map(|n| self.nodes[n].name)
                .collect()
        }
        /// Check that the prev fields agree with the next fields of the ring.
        fn ring_is_consistent(&self, list: Id<NodeList<Node>>) -> bool {
            nodes_of(&self.nodes, &self.lists, list).into_iter().all(|n| {
                let next = self.nodes[n].links.next.expect("a node in a list has a next node");
                self.nodes[next].links.prev == Some(n) && self.nodes[n].links.list == Some(list)
            })
        }
    }

    #[test]
    fn a_move_without_a_position_makes_the_node_the_head() {
        let mut w = World::new();
        let list = w.list();
        for name in 1..=4 {
            let n = w.node(name);
            w.put(n, Some(list), None);
        }
        assert_eq!(w.names(list), [4, 3, 2, 1]);
        assert!(w.ring_is_consistent(list));
    }

    #[test]
    fn a_bulk_move_reverses_the_order() {
        let mut w = World::new();
        let (a, b) = (w.list(), w.list());
        for name in 1..=4 {
            let n = w.node(name);
            w.put(n, Some(a), None);
        }
        move_all(&mut w.nodes, &mut w.lists, a, Some(b), |nodes, lists, node, target| {
            move_to_list(nodes, lists, node, target, None);
        });
        assert!(w.lists[a].is_empty());
        assert_eq!(w.names(b), [1, 2, 3, 4]);
        assert!(w.ring_is_consistent(b));
    }

    #[test]
    fn a_move_before_a_node_keeps_the_head() {
        let mut w = World::new();
        let list = w.list();
        let n1 = w.node(1);
        let n2 = w.node(2);
        w.put(n1, Some(list), None);
        w.put(n2, Some(list), None);
        let n3 = w.node(3);
        w.put(n3, Some(list), Some(n1));
        assert_eq!(w.names(list), [2, 3, 1]);
        // Before the head: the node goes to the end of the ring, and the head stays.
        let n4 = w.node(4);
        w.put(n4, Some(list), Some(n2));
        assert_eq!(w.names(list), [2, 3, 1, 4]);
        assert!(w.ring_is_consistent(list));
    }

    #[test]
    fn a_move_to_the_same_list_without_a_position_does_nothing() {
        let mut w = World::new();
        let list = w.list();
        let (n1, n2) = (w.node(1), w.node(2));
        w.put(n1, Some(list), None);
        w.put(n2, Some(list), None);
        w.put(n1, Some(list), None);
        assert_eq!(w.names(list), [2, 1]);
    }

    #[test]
    fn a_removed_node_keeps_its_list_field_and_cannot_come_back_without_a_position() {
        let mut w = World::new();
        let list = w.list();
        let (n1, n2) = (w.node(1), w.node(2));
        w.put(n1, Some(list), None);
        w.put(n2, Some(list), None);
        w.put(n2, None, None);
        assert_eq!(w.names(list), [1]);
        assert_eq!(w.nodes[n2].links.list(), None);
        assert_eq!(w.nodes[n2].links.list_field(), Some(list));
        // The original compares the list field first, thus this move does nothing.
        w.put(n2, Some(list), None);
        assert_eq!(w.names(list), [1]);
        // A move with a position works.
        w.put(n2, Some(list), Some(n1));
        assert_eq!(w.names(list), [1, 2]);
    }

    #[test]
    fn move_to_head_always_moves() {
        let mut w = World::new();
        let list = w.list();
        let ids: Vec<_> = (1..=4).map(|name| w.node(name)).collect();
        for &n in &ids {
            w.put(n, Some(list), None);
        }
        assert_eq!(w.names(list), [4, 3, 2, 1]);
        move_to_head(&mut w.nodes, &mut w.lists, ids[1]);
        assert_eq!(w.names(list), [2, 4, 3, 1]);
        move_to_head(&mut w.nodes, &mut w.lists, ids[1]);
        assert_eq!(w.names(list), [2, 4, 3, 1]);
        move_to_head(&mut w.nodes, &mut w.lists, ids[0]);
        assert_eq!(w.names(list), [1, 2, 4, 3]);
        assert!(w.ring_is_consistent(list));
    }

    #[test]
    fn move_to_tail_puts_the_node_last_and_keeps_a_single_node_the_head() {
        let mut w = World::new();
        let (a, b) = (w.list(), w.list());
        let ids: Vec<_> = (1..=3).map(|name| w.node(name)).collect();
        for &n in &ids {
            w.put(n, Some(a), None);
        }
        assert_eq!(w.names(a), [3, 2, 1]);
        // The head goes to the tail.
        move_to_tail(&mut w.nodes, &mut w.lists, ids[2]);
        assert_eq!(w.names(a), [2, 1, 3]);
        // A node in the middle goes to the tail.
        move_to_tail(&mut w.nodes, &mut w.lists, ids[1]);
        assert_eq!(w.names(a), [1, 3, 2]);
        assert!(w.ring_is_consistent(a));
        // The move of `DCM2_ds_g_node_list::move_nodes`: a head insert, then the move to the tail, keeps the order.
        for &n in &[ids[0], ids[2], ids[1]] {
            w.put(n, Some(b), None);
            move_to_tail(&mut w.nodes, &mut w.lists, n);
        }
        assert_eq!(w.names(b), [1, 3, 2]);
        assert!(w.lists[a].is_empty());
        assert!(w.ring_is_consistent(b));
    }

    #[test]
    fn the_removal_of_the_head_makes_the_next_node_the_head() {
        let mut w = World::new();
        let (a, b) = (w.list(), w.list());
        let ids: Vec<_> = (1..=3).map(|name| w.node(name)).collect();
        for &n in &ids {
            w.put(n, Some(a), None);
        }
        w.put(ids[2], Some(b), None);
        assert_eq!(w.names(a), [2, 1]);
        assert_eq!(w.names(b), [3]);
        w.put(ids[1], Some(b), None);
        w.put(ids[0], Some(b), None);
        assert!(w.lists[a].is_empty());
        assert_eq!(w.names(b), [1, 2, 3]);
        assert!(w.ring_is_consistent(b));
    }
}
