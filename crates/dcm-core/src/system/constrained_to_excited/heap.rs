//! `DCM2_basic_heap` (constructor 0x616e80, package P041) with the compare of `DCM2_simple_heap` (0x617770): the
//! heap of `DCM2_constrained_to_excited::sort_constraints` (0x4a60e0).
//!
//! The original keeps a 1-based array in chunks of 32 pointers (the first chunk is in the object at +16, and each
//! next chunk doubles). The chunks change only the place of the items, not their sequence, thus the port keeps one
//! vector. The compare `c(a, b)` is negative, 0, or positive, and the heap keeps the smallest item at the root.

/// A `DCM2_basic_heap` of copies of `T`, with the items at the indices 1 thru n (the index 0 is not used).
#[derive(Debug)]
pub(super) struct BasicHeap<T> {
    /// The items: the root is `items[0]`, the item of the 1-based index i is `items[i - 1]`
    items: Vec<T>,
}

impl<T: Copy> BasicHeap<T> {
    /// The constructor (0x616e80): an empty heap. O(1).
    pub(super) const fn new() -> Self {
        Self { items: Vec::new() }
    }

    /// `DCM2_basic_heap::insert(x)` (0x617530): `x` goes to the end, then up while the compare of its parent and
    /// `x` is positive (`upheap`, 0x6171b0). O(log n) compares.
    pub(super) fn insert(&mut self, x: T, compare: &mut impl FnMut(T, T) -> i32) {
        self.items.push(x);
        let mut i = self.items.len();
        while i > 1 {
            let parent = i >> 1;
            if compare(self.items[parent - 1], self.items[i - 1]) <= 0 {
                break;
            }
            self.items.swap(parent - 1, i - 1);
            i = parent;
        }
    }

    /// `DCM2_basic_heap::remove()` (0x617660): the root, or `None` (null) for an empty heap. The last item goes to the
    /// root, then `downheap` (0x617250): with c = 2i, a right child c + 1 replaces c if `compare(c, c + 1) >= 0` (a
    /// tie takes the right child), and the item goes down while `compare(i, c)` is positive. O(log n) compares.
    pub(super) fn remove(&mut self, compare: &mut impl FnMut(T, T) -> i32) -> Option<T> {
        let last = self.items.pop()?;
        if self.items.is_empty() {
            return Some(last);
        }
        let root = std::mem::replace(&mut self.items[0], last);
        let n = self.items.len();
        let mut i = 1;
        loop {
            let mut c = 2 * i;
            if c > n {
                break;
            }
            if c != n && compare(self.items[c - 1], self.items[c]) >= 0 {
                c += 1;
            }
            if compare(self.items[i - 1], self.items[c - 1]) <= 0 {
                break;
            }
            self.items.swap(i - 1, c - 1);
            i = c;
        }
        Some(root)
    }
}

#[cfg(test)]
mod tests {
    use super::BasicHeap;

    /// The heap gives the items from the smallest, and a tie of the two children takes the right one: with the key
    /// of each item and its name, the two items of the key 1 come out in the sequence of `downheap`.
    #[test]
    fn the_heap_gives_the_smallest_item_first_and_a_tie_takes_the_right_child() {
        let mut compare = |a: (i32, char), b: (i32, char)| a.0 - b.0;
        let mut heap = BasicHeap::new();
        for x in [(3, 'a'), (1, 'b'), (2, 'c'), (1, 'd'), (5, 'e')] {
            heap.insert(x, &mut compare);
        }
        let mut out = Vec::new();
        while let Some(x) = heap.remove(&mut compare) {
            out.push(x);
        }
        // The inserts give [1b, 1d, 2c, 3a, 5e]. The first remove moves 5e to the root, and 1d (the smaller child) goes
        // up. The second remove moves 5e to the root again, and 2c (the smaller, right child) goes up.
        assert_eq!(out, [(1, 'b'), (1, 'd'), (2, 'c'), (3, 'a'), (5, 'e')]);
        let mut ties = BasicHeap::new();
        let mut by_key = |a: (i32, char), b: (i32, char)| a.0 - b.0;
        for x in [(0, 'r'), (1, 'x'), (1, 'y'), (2, 'z')] {
            ties.insert(x, &mut by_key);
        }
        assert_eq!(ties.remove(&mut by_key), Some((0, 'r')));
        // 2z goes to the root, and the tie of 1x (left) and 1y (right) takes the right child.
        assert_eq!(ties.remove(&mut by_key), Some((1, 'y')));
        assert_eq!(heap.remove(&mut compare), None);
    }
}
