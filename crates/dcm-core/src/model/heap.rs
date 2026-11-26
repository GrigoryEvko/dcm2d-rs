//! The binary heap of the original: `DCM2_heap`.
//!
//! The resolve stage takes its level-1 and undesirable nodes from a heap (notes section 34.1), and
//! `order_dcm` sorts the start lists with one (notes section 31.1). The comparisons are tolerant, thus
//! they are not a strict weak order, and the result depends on the exact sequence of swaps. This module
//! copies that sequence.
//!
//! The original keeps the items in arrays for each level of the tree. This module keeps them in one array
//! with 1-based indices. The two forms visit the same positions in the same order:
//!
//! - `insert` (0x617ed0): append at index `count + 1`, then move up.
//! - `move_up` (0x617e00): stop at the root, or when `greater(child, parent)` is true. Else swap.
//! - `move_down` (0x617f30): if a right child exists, take it when `greater(left, right)` is true, else take
//!   the left child. Stop when `greater(child, current)` is true. Else swap.
//! - `remove` (0x618090): take the root, put the last item at the root, then move down.
//! - `remove(object)` (0x618170): put the last item at the index of the object, then move up and down.
//!
//! `greater(a, b)` is the comparison function of the heap (`a_greater_than_b`, 0x6178b0). When it is
//! `true`, `b` must stay nearer to the root. Two equal items swap, thus the result depends on the
//! insertion order.

use super::arena::{Arena, Id};

/// An item that a [`Heap`] holds: `DCM2_heap_object`, with its heap index at +8.
pub trait HeapItem {
    /// Return the 1-based index of the item in its heap, or -1 if it is in no heap.
    fn heap_index(&self) -> i32;
    /// Set the heap index of the item.
    fn set_heap_index(&mut self, index: i32);
}

/// A binary heap of item ids. The items live in an [`Arena`] of the caller.
#[derive(Debug)]
pub struct Heap<T> {
    /// The items at the indices 1 to `count`. The position 0 is not used.
    slots: Vec<Option<Id<T>>>,
}

impl<T> Default for Heap<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> Heap<T> {
    /// Make an empty heap.
    #[must_use]
    pub fn new() -> Self {
        Self { slots: vec![None] }
    }

    /// Return the number of items.
    #[must_use]
    pub fn len(&self) -> usize {
        self.slots.len() - 1
    }

    /// Return `true` if the heap holds no item.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Return the root without a change: `DCM2_heap::enquire` (0x617dc0).
    #[must_use]
    pub fn peek(&self) -> Option<Id<T>> {
        self.slots.get(1).copied().flatten()
    }

    /// Return the item at the 0-based position `position`, or `None` outside 0 to `len - 1`:
    /// `DCM2_heap::member(int)` (0x618340).
    #[must_use]
    pub fn member(&self, position: i32) -> Option<Id<T>> {
        let index = usize::try_from(position).ok()? + 1;
        self.slots.get(index).copied().flatten()
    }
}

impl<T: HeapItem> Heap<T> {
    /// Insert an item: `DCM2_heap::insert` (0x617ed0). O(log n) comparisons.
    ///
    /// # Panics
    ///
    /// If an id is stale, or if the heap holds `i32::MAX` items.
    pub fn insert(&mut self, items: &mut Arena<T>, item: Id<T>, mut greater: impl FnMut(&T, &T) -> bool) {
        self.slots.push(Some(item));
        let index = self.len();
        items[item].set_heap_index(to_heap_index(index));
        self.move_up(items, index, &mut greater);
    }

    /// Remove the root and return it: `DCM2_heap::remove()` (0x618090). O(log n) comparisons.
    ///
    /// The heap index of the removed item becomes -1. But if it was the only item, its index stays 1, as
    /// in the original: the original writes -1 to the root, and then 1 to the last item, which is the same item.
    ///
    /// # Panics
    ///
    /// If an id is stale.
    pub fn remove_root(&mut self, items: &mut Arena<T>, mut greater: impl FnMut(&T, &T) -> bool) -> Option<Id<T>> {
        let count = self.len();
        if count == 0 {
            return None;
        }
        let root = self.slots[1]?;
        let last = self.slots[count]?;
        items[root].set_heap_index(-1);
        self.slots[1] = Some(last);
        items[last].set_heap_index(1);
        self.slots.pop();
        self.move_down(items, 1, &mut greater);
        Some(root)
    }

    /// Remove one item from any position: `DCM2_heap::remove(DCM2_heap_object *)` (0x618170).
    ///
    /// Return `false` and do nothing if the heap index of the item is not in 1 to `len`. O(log n) comparisons.
    ///
    /// # Panics
    ///
    /// If an id is stale.
    pub fn remove(&mut self, items: &mut Arena<T>, item: Id<T>, mut greater: impl FnMut(&T, &T) -> bool) -> bool {
        let count = self.len();
        let Ok(index) = usize::try_from(items[item].heap_index()) else {
            return false;
        };
        if index == 0 || index > count {
            return false;
        }
        let Some(last) = self.slots[count] else {
            return false;
        };
        self.slots[index] = Some(last);
        items[last].set_heap_index(to_heap_index(index));
        self.slots.pop();
        items[item].set_heap_index(-1);
        if index != count {
            let index = self.move_up(items, index, &mut greater);
            self.move_down(items, index, &mut greater);
        }
        true
    }

    /// Remove all items in index order, set each heap index to -1, and return the items:
    /// `DCM2_heap::kill_remains` (0x618280). The original also deletes each item. O(n).
    pub fn clear(&mut self, items: &mut Arena<T>) -> Vec<Id<T>> {
        let removed: Vec<Id<T>> = self.slots.drain(1..).flatten().collect();
        for &item in &removed {
            items[item].set_heap_index(-1);
        }
        removed
    }

    /// Move the item at `index` up while it is not greater than its parent. Return its last index.
    fn move_up(&mut self, items: &mut Arena<T>, mut index: usize, greater: &mut impl FnMut(&T, &T) -> bool) -> usize {
        while index > 1 {
            let parent = index >> 1;
            let (Some(child_id), Some(parent_id)) = (self.slots[index], self.slots[parent]) else {
                break;
            };
            if greater(&items[child_id], &items[parent_id]) {
                break;
            }
            self.swap(items, index, parent);
            index = parent;
        }
        index
    }

    /// Move the item at `index` down while a child is not greater than it.
    fn move_down(&mut self, items: &mut Arena<T>, mut index: usize, greater: &mut impl FnMut(&T, &T) -> bool) {
        loop {
            let left = 2 * index;
            let Some(Some(left_id)) = self.slots.get(left).copied() else {
                return;
            };
            let child = match self.slots.get(left + 1).copied().flatten() {
                Some(right_id) if greater(&items[left_id], &items[right_id]) => left + 1,
                _ => left,
            };
            let (Some(child_id), Some(current_id)) = (self.slots[child], self.slots[index]) else {
                return;
            };
            if greater(&items[child_id], &items[current_id]) {
                return;
            }
            self.swap(items, index, child);
            index = child;
        }
    }

    /// Exchange the items at two indices and update their heap indices.
    fn swap(&mut self, items: &mut Arena<T>, a: usize, b: usize) {
        self.slots.swap(a, b);
        for index in [a, b] {
            if let Some(id) = self.slots[index] {
                items[id].set_heap_index(to_heap_index(index));
            }
        }
    }
}

/// Convert a slot index to the stored heap index.
///
/// # Panics
///
/// If the index is more than `i32::MAX`. A heap of the core cannot get to this size.
fn to_heap_index(index: usize) -> i32 {
    i32::try_from(index).expect("a heap holds a maximum of i32::MAX items, as in the original")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Debug)]
    struct Item {
        key: i32,
        name: u32,
        index: i32,
    }

    impl HeapItem for Item {
        fn heap_index(&self) -> i32 {
            self.index
        }
        fn set_heap_index(&mut self, index: i32) {
            self.index = index;
        }
    }

    /// The root is the smallest key: `greater(a, b)` keeps `b` nearer the root when `a > b`.
    fn greater(a: &Item, b: &Item) -> bool {
        a.key > b.key
    }

    fn fill(keys: &[i32]) -> (Arena<Item>, Heap<Item>, Vec<Id<Item>>) {
        let mut items = Arena::new();
        let mut heap = Heap::new();
        let mut ids = Vec::new();
        for (name, &key) in (0..).zip(keys) {
            let id = items.insert(Item { key, name, index: -1 });
            heap.insert(&mut items, id, greater);
            ids.push(id);
        }
        (items, heap, ids)
    }

    fn drain_names(items: &mut Arena<Item>, heap: &mut Heap<Item>) -> Vec<u32> {
        let mut names = Vec::new();
        while let Some(id) = heap.remove_root(items, greater) {
            names.push(items[id].name);
        }
        names
    }

    fn indices_agree(items: &Arena<Item>, heap: &Heap<Item>) -> bool {
        (0..heap.len()).all(|p| {
            let id = heap.member(i32::try_from(p).expect("small")).expect("a member");
            items[id].index == i32::try_from(p + 1).expect("small")
        })
    }

    #[test]
    fn the_heap_gives_the_keys_in_order() {
        let (mut items, mut heap, _) = fill(&[5, 3, 8, 1, 9, 2, 7]);
        assert!(indices_agree(&items, &heap));
        let keys: Vec<i32> = drain_names(&mut items, &mut heap)
            .into_iter()
            .map(|n| [5, 3, 8, 1, 9, 2, 7][n as usize])
            .collect();
        assert_eq!(keys, [1, 2, 3, 5, 7, 8, 9]);
    }

    #[test]
    fn equal_keys_swap_on_insert_thus_the_last_insert_is_the_root() {
        let (items, heap, ids) = fill(&[4, 4, 4, 4]);
        assert_eq!(heap.peek(), Some(ids[3]));
        assert!(indices_agree(&items, &heap));
    }

    #[test]
    fn equal_keys_come_out_in_the_order_of_the_swaps() {
        // The sequence of equal keys depends on the exact moves. This test fixes the order for 5 items.
        let (mut items, mut heap, _) = fill(&[1, 1, 1, 1, 1]);
        let order = drain_names(&mut items, &mut heap);
        assert_eq!(order.len(), 5);
        let (mut items2, mut heap2, _) = fill(&[1, 1, 1, 1, 1]);
        assert_eq!(drain_names(&mut items2, &mut heap2), order);
        // Hand calculation of the original moves: 4, 3, 2, 1, 0 is not the result, because move_down
        // takes the left child when the two children are equal.
        assert_eq!(order, [4, 3, 0, 2, 1]);
    }

    #[test]
    fn the_only_item_keeps_index_1_after_its_removal() {
        let (mut items, mut heap, ids) = fill(&[7]);
        assert_eq!(heap.remove_root(&mut items, greater), Some(ids[0]));
        assert_eq!(items[ids[0]].index, 1);
        assert!(heap.is_empty());
        assert_eq!(heap.remove_root(&mut items, greater), None);
    }

    #[test]
    fn a_removed_root_of_a_larger_heap_gets_index_minus_1() {
        let (mut items, mut heap, ids) = fill(&[2, 1]);
        assert_eq!(heap.remove_root(&mut items, greater), Some(ids[1]));
        assert_eq!(items[ids[1]].index, -1);
        assert_eq!(items[ids[0]].index, 1);
    }

    #[test]
    fn the_removal_of_a_middle_item_keeps_the_heap_order() {
        let (mut items, mut heap, ids) = fill(&[5, 3, 8, 1, 9, 2, 7]);
        assert!(heap.remove(&mut items, ids[0], greater));
        assert_eq!(items[ids[0]].index, -1);
        assert!(!heap.remove(&mut items, ids[0], greater));
        assert!(indices_agree(&items, &heap));
        let names = drain_names(&mut items, &mut heap);
        assert_eq!(names, [3, 5, 1, 6, 2, 4]);
    }

    #[test]
    fn clear_returns_the_items_in_index_order() {
        let (mut items, mut heap, _) = fill(&[3, 1, 2]);
        let order: Vec<u32> = heap.clear(&mut items).into_iter().map(|id| items[id].name).collect();
        assert_eq!(order, [1, 0, 2]);
        assert!(heap.is_empty());
        assert!(items.iter().all(|(_, item)| item.index == -1));
    }
}
