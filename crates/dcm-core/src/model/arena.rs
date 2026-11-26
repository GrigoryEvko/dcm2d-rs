//! A generational arena: the storage of the nodes of one dimension system.
//!
//! The original library allocates each node on the heap, and the address identifies the node. After an
//! erase, the original does not detect a stale address (notes section 22). This arena gives each value
//! an [`Id`] with an index and a generation. After a removal, the old id finds no value.
//!
//! The index of an id has no meaning for the solve. The original orders the nodes by their lists and by
//! a separate creation number (notes sections 31.1 and 36.6). Thus the reuse of a free index cannot
//! change a result. Code that must give the original order must not iterate an arena.

use core::cmp::Ordering;
use core::fmt;
use core::hash::{Hash, Hasher};
use core::marker::PhantomData;
use core::num::NonZeroU32;
use core::ops::{Index, IndexMut};

/// The identity of one value in an [`Arena`] of values of the type `T`.
///
/// An id is 8 bytes, and `Option<Id<T>>` is also 8 bytes. The order of ids (for a `BTreeMap`) has no
/// meaning for the solve.
pub struct Id<T> {
    /// The position in the arena, plus 1
    index: NonZeroU32,
    /// The generation of the slot when the arena made this id
    generation: u32,
    marker: PhantomData<fn() -> T>,
}

impl<T> Id<T> {
    /// Return the position of the value in its arena, from 0.
    #[must_use]
    pub const fn slot(self) -> usize {
        // The index is less than or equal to u32::MAX, thus the result fits in usize on all supported targets.
        (self.index.get() - 1) as usize
    }

    /// Return the generation of the slot when the arena made this id.
    #[must_use]
    pub const fn generation(self) -> u32 {
        self.generation
    }
}

// Manual implementations: the derives would require the same traits of `T`.
impl<T> Clone for Id<T> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<T> Copy for Id<T> {}

impl<T> PartialEq for Id<T> {
    fn eq(&self, other: &Self) -> bool {
        self.index == other.index && self.generation == other.generation
    }
}

impl<T> Eq for Id<T> {}

impl<T> PartialOrd for Id<T> {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl<T> Ord for Id<T> {
    fn cmp(&self, other: &Self) -> Ordering {
        (self.index, self.generation).cmp(&(other.index, other.generation))
    }
}

impl<T> Hash for Id<T> {
    fn hash<H: Hasher>(&self, state: &mut H) {
        self.index.hash(state);
        self.generation.hash(state);
    }
}

impl<T> fmt::Debug for Id<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Id({}v{})", self.slot(), self.generation)
    }
}

/// One position of an arena.
#[derive(Debug)]
struct Slot<T> {
    /// The generation of the value in the slot, or of the next value if the slot is free
    generation: u32,
    value: Option<T>,
}

/// A store of values with stable ids. Insert, get, and remove are O(1).
///
/// A removal increments the generation of the slot, thus the old id finds no value. A slot whose
/// generation gets to `u32::MAX` is not used again, thus an id never finds a different value.
#[derive(Debug)]
pub struct Arena<T> {
    slots: Vec<Slot<T>>,
    /// The free slots. The last entry is used first.
    free: Vec<u32>,
    len: usize,
}

impl<T> Default for Arena<T> {
    fn default() -> Self {
        Self::new()
    }
}

impl<T> Arena<T> {
    /// Make an empty arena.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            slots: Vec::new(),
            free: Vec::new(),
            len: 0,
        }
    }

    /// Return the number of values in the arena.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.len
    }

    /// Return `true` if the arena holds no value.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Return the id that the next [`Self::insert`] gives. Two values that point to each other use it: the first
    /// one gets the id of the second before the second exists. O(1).
    ///
    /// # Panics
    ///
    /// If the arena is full, as [`Self::insert`].
    #[must_use]
    pub fn next_id(&self) -> Id<T> {
        if let Some(&position) = self.free.last() {
            return Self::make_id(position, self.slots[position as usize].generation);
        }
        let position = u32::try_from(self.slots.len())
            .ok()
            .filter(|position| *position < u32::MAX)
            .expect("the arena holds u32::MAX slots, which is its limit: make the model smaller");
        Self::make_id(position, 0)
    }

    /// Put a value into the arena and return its id. Amortized O(1).
    ///
    /// # Panics
    ///
    /// If the arena already holds `u32::MAX` slots. A dimension system cannot get to this limit, because
    /// each node needs more than 16 bytes of memory.
    pub fn insert(&mut self, value: T) -> Id<T> {
        self.len += 1;
        if let Some(position) = self.free.pop() {
            let slot = &mut self.slots[position as usize];
            slot.value = Some(value);
            return Self::make_id(position, slot.generation);
        }
        let position = u32::try_from(self.slots.len())
            .ok()
            .filter(|position| *position < u32::MAX)
            .expect("the arena holds u32::MAX slots, which is its limit: make the model smaller");
        self.slots.push(Slot {
            generation: 0,
            value: Some(value),
        });
        Self::make_id(position, 0)
    }

    /// Remove the value of an id and return it. Return `None` if the id is stale or comes from a
    /// different arena. O(1).
    pub fn remove(&mut self, id: Id<T>) -> Option<T> {
        let position = u32::try_from(id.slot()).ok()?;
        let slot = self.slots.get_mut(id.slot())?;
        if slot.generation != id.generation {
            return None;
        }
        let value = slot.value.take()?;
        self.len -= 1;
        if slot.generation < u32::MAX {
            slot.generation += 1;
            self.free.push(position);
        }
        Some(value)
    }

    /// Return the value of an id, or `None` if the id is stale or comes from a different arena.
    #[must_use]
    pub fn get(&self, id: Id<T>) -> Option<&T> {
        let slot = self.slots.get(id.slot())?;
        if slot.generation == id.generation {
            slot.value.as_ref()
        } else {
            None
        }
    }

    /// Return the value of an id for a change, or `None` if the id is stale or comes from a different arena.
    #[must_use]
    pub fn get_mut(&mut self, id: Id<T>) -> Option<&mut T> {
        let slot = self.slots.get_mut(id.slot())?;
        if slot.generation == id.generation {
            slot.value.as_mut()
        } else {
            None
        }
    }

    /// Return `true` if the id finds a value.
    #[must_use]
    pub fn contains(&self, id: Id<T>) -> bool {
        self.get(id).is_some()
    }

    /// Return the id of the value in the slot `position` ([`Id::slot`]), or `None` if the slot is free or out of the
    /// arena. O(1).
    #[must_use]
    pub fn id_at(&self, position: usize) -> Option<Id<T>> {
        let slot = self.slots.get(position)?;
        slot.value.as_ref()?;
        Some(Self::make_id(u32::try_from(position).ok()?, slot.generation))
    }

    /// Return the ids and the values in the order of the slots. O(number of slots).
    ///
    /// This order is not the order of the original library. Use it only where the order has no effect,
    /// for example in a test or in a count.
    pub fn iter(&self) -> impl Iterator<Item = (Id<T>, &T)> {
        self.slots.iter().enumerate().filter_map(|(position, slot)| {
            let value = slot.value.as_ref()?;
            let position = u32::try_from(position).ok()?;
            Some((Self::make_id(position, slot.generation), value))
        })
    }

    /// Make the id of a slot position.
    fn make_id(position: u32, generation: u32) -> Id<T> {
        // The position is less than u32::MAX (refer to `insert`), thus the index is not zero.
        let index = NonZeroU32::MIN.saturating_add(position);
        Id {
            index,
            generation,
            marker: PhantomData,
        }
    }
}

impl<T> Index<Id<T>> for Arena<T> {
    type Output = T;

    /// Return the value of an id.
    ///
    /// # Panics
    ///
    /// If the id is stale or comes from a different arena. Inside the core, this is a defect of the
    /// core, not an error of the application.
    fn index(&self, id: Id<T>) -> &T {
        match self.get(id) {
            Some(value) => value,
            None => panic!("the id {id:?} finds no value: it is stale or from a different arena"),
        }
    }
}

impl<T> IndexMut<Id<T>> for Arena<T> {
    /// Return the value of an id for a change.
    ///
    /// # Panics
    ///
    /// If the id is stale or comes from a different arena.
    fn index_mut(&mut self, id: Id<T>) -> &mut T {
        match self.get_mut(id) {
            Some(value) => value,
            None => panic!("the id {id:?} finds no value: it is stale or from a different arena"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn insert_get_and_remove() {
        let mut arena = Arena::new();
        let a = arena.insert("a");
        let b = arena.insert("b");
        assert_eq!(arena.len(), 2);
        assert_eq!(arena.get(a), Some(&"a"));
        assert_eq!(arena[b], "b");
        assert_eq!(arena.remove(a), Some("a"));
        assert_eq!(arena.len(), 1);
        assert!(!arena.contains(a));
        assert_eq!(arena.remove(a), None);
    }

    #[test]
    fn a_stale_id_does_not_find_the_new_value_in_its_slot() {
        let mut arena = Arena::new();
        let old = arena.insert(1);
        arena.remove(old);
        let new = arena.insert(2);
        assert_eq!(new.slot(), old.slot());
        assert_ne!(new, old);
        assert_eq!(arena.get(old), None);
        assert_eq!(arena.get(new), Some(&2));
    }

    #[test]
    fn an_optional_id_has_the_size_of_an_id() {
        assert_eq!(size_of::<Option<Id<u64>>>(), 8);
    }

    #[test]
    fn iteration_skips_the_free_slots() {
        let mut arena = Arena::new();
        let ids: Vec<_> = (0..4).map(|v| arena.insert(v)).collect();
        arena.remove(ids[1]);
        let values: Vec<_> = arena.iter().map(|(_, v)| *v).collect();
        assert_eq!(values, [0, 2, 3]);
    }

    #[test]
    fn id_at_gives_the_live_id_of_a_slot() {
        let mut arena = Arena::new();
        let a = arena.insert('a');
        let b = arena.insert('b');
        assert_eq!((arena.id_at(a.slot()), arena.id_at(b.slot())), (Some(a), Some(b)));
        arena.remove(a);
        assert_eq!((arena.id_at(a.slot()), arena.id_at(7)), (None, None));
        let c = arena.insert('c');
        assert_eq!(arena.id_at(a.slot()), Some(c));
        assert_ne!(c, a);
    }

    #[test]
    fn a_slot_at_the_last_generation_is_not_used_again() {
        let mut arena = Arena::new();
        let id = arena.insert(0);
        arena.slots[id.slot()].generation = u32::MAX;
        let last = Arena::<i32>::make_id(0, u32::MAX);
        assert_eq!(arena.remove(last), Some(0));
        let next = arena.insert(1);
        assert_ne!(next.slot(), id.slot());
    }

    #[test]
    #[should_panic(expected = "finds no value")]
    fn index_with_a_stale_id_panics() {
        let mut arena = Arena::new();
        let id = arena.insert(0);
        arena.remove(id);
        let _ = arena[id];
    }
}
