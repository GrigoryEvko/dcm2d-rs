//! `DCM2_heap` (constructor 0x617bb0): the binary heap of the candidate dimensions, with the comparison function of
//! the constructor (`a_greater_than_b`, 0x6178b0, calls it).
//!
//! The original keeps the slots 1 thru n in levels of doubling size (`DCM2_heap_level`), and each object keeps its
//! slot (+8). The port keeps the slots in one vector: the slot i is the entry i − 1. The functions make the same
//! comparisons in the same sequence, thus the order of the removals is the order of the original also for a
//! comparison that is not a strict order (a tolerance).
//!
//! The comparison `greater(a, b)` gives `true` if `a` goes after `b`: the root is an object that no child is better
//! than.

/// The heap of the objects `T`.
#[derive(Clone, Debug, PartialEq)]
pub struct Heap<T> {
    /// The slots 1 thru n
    slots: Vec<T>,
}

impl<T> Default for Heap<T> {
    fn default() -> Self {
        Self { slots: Vec::new() }
    }
}

impl<T> Heap<T> {
    /// The count of the objects (+32). O(1).
    #[must_use]
    pub fn len(&self) -> usize {
        self.slots.len()
    }

    /// `true` if the heap has no object. O(1).
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.slots.is_empty()
    }

    /// `DCM2_heap::member(i)` (0x618340): the object of the slot i + 1, or `None` outside 0 thru n − 1. O(1).
    #[must_use]
    pub fn member(&self, i: usize) -> Option<&T> {
        self.slots.get(i)
    }

    /// `DCM2_heap::insert(object)` (0x617ed0): the object goes into the slot n + 1, then `move_up`. O(log n)
    /// comparisons.
    pub fn insert(&mut self, object: T, greater: impl Fn(&T, &T) -> bool) {
        self.slots.push(object);
        let n = self.slots.len();
        self.move_up(n, &greater);
    }

    /// `DCM2_heap::remove()` (0x618090): the object of the slot 1, or `None` for an empty heap. The object of the
    /// last slot goes into the slot 1, the count decreases, then `move_down(1)`. O(log n) comparisons.
    pub fn remove(&mut self, greater: impl Fn(&T, &T) -> bool) -> Option<T> {
        if self.slots.is_empty() {
            return None;
        }
        let top = self.slots.swap_remove(0);
        if !self.slots.is_empty() {
            self.move_down(1, &greater);
        }
        Some(top)
    }

    /// `DCM2_heap::kill_remains()` (0x618280): the objects go, and the count becomes 0. O(n).
    pub fn kill_remains(&mut self) {
        self.slots.clear();
    }

    /// `DCM2_heap::move_up(&i, &level)` (0x617e00): while the slot i is not the slot 1, `greater(object i, object
    /// i/2)` stops the walk, else the two objects change places. O(log n) comparisons.
    fn move_up(&mut self, mut i: usize, greater: &impl Fn(&T, &T) -> bool) {
        while i > 1 {
            let parent = i / 2;
            if greater(&self.slots[i - 1], &self.slots[parent - 1]) {
                break;
            }
            self.slots.swap(i - 1, parent - 1);
            i = parent;
        }
    }

    /// `DCM2_heap::move_down(&i, &level)` (0x617f30): the child of the slot i is the left child 2i, or the right child
    /// 2i + 1 if it exists and `greater(left, right)`. `greater(child, object i)` stops the walk, else the two objects
    /// change places. O(log n) comparisons.
    fn move_down(&mut self, mut i: usize, greater: &impl Fn(&T, &T) -> bool) {
        let n = self.slots.len();
        loop {
            let left = 2 * i;
            if left > n {
                return;
            }
            let child = if left < n && greater(&self.slots[left - 1], &self.slots[left]) {
                left + 1
            } else {
                left
            };
            if greater(&self.slots[child - 1], &self.slots[i - 1]) {
                return;
            }
            self.slots.swap(child - 1, i - 1);
            i = child;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_removals_give_the_order_of_the_comparison() {
        let mut heap = Heap::default();
        let greater = |a: &i32, b: &i32| a > b;
        for value in [5, 3, 9, 1, 7, 3, 8] {
            heap.insert(value, greater);
        }
        assert_eq!(heap.len(), 7);
        let mut out = Vec::new();
        while let Some(value) = heap.remove(greater) {
            out.push(value);
        }
        assert_eq!(out, [1, 3, 3, 5, 7, 8, 9]);
        assert!(heap.is_empty());
    }

    #[test]
    fn an_equal_object_moves_up_and_down() {
        // The pairs compare only the first value: the second value shows the slots. `move_up` stops only at a
        // greater object, thus an equal object goes to the root.
        let greater = |a: &(i32, i32), b: &(i32, i32)| a.0 > b.0;
        let mut heap = Heap::default();
        heap.insert((1, 0), greater);
        heap.insert((1, 1), greater);
        heap.insert((1, 2), greater);
        assert_eq!(heap.member(0), Some(&(1, 2)));
        assert_eq!(heap.remove(greater), Some((1, 2)));
        // The last object (1, 1) goes into the slot 1. Its child (1, 0) is not greater, thus the two change places.
        assert_eq!(heap.member(0), Some(&(1, 0)));
    }
}
