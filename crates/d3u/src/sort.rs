//! The heap sort of the utility layer: `D3U_heapsort` (0xb72720) and its static `D3U_heapify` (0xb72100).
//!
//! The sort is not stable. Two items that the compare function gives as equal can change their sequence. Thus a
//! port of a caller must use this sort, and not `sort_by`, to get the sequence of the original.

/// `D3U_heapsort(items, n, size, compare)` (0xb72720): sort `items` in increasing sequence with a max-heap. O(n log n)
/// calls of `compare`.
///
/// `compare(a, b)` gives a negative value if a is before b, 0 if the two are equal, and a positive value if a is
/// after b. Only the sign of a negative value has an effect.
///
/// The function makes the heap from the item n/2 − 1 down to the item 0. Then it moves the item 0 to the last
/// position of the heap, and it decreases the heap by one item, until the heap has one item.
pub fn heapsort<T: Clone>(items: &mut [T], mut compare: impl FnMut(&T, &T) -> i32) {
    let n = items.len();
    let mut start = n >> 1;
    if start == 0 {
        return;
    }
    while start != 0 {
        start -= 1;
        heapify(items, n, start, &mut compare);
    }
    let mut last = n - 1;
    loop {
        items.swap(0, last);
        heapify(items, last, 0, &mut compare);
        if last == 1 {
            break;
        }
        last -= 1;
    }
}

/// `D3U_heapify(items, n, size, start, compare, temp)` (0xb72100): move the item `start` down in the heap of the
/// first `n` items. O(log n) calls of `compare`.
///
/// The child is the right child if the two children exist and `compare(left, right)` is negative, else the left
/// child. The item stops when `compare(child, item)` is negative. Thus a child that is equal to the item goes up.
fn heapify<T: Clone>(items: &mut [T], n: usize, start: usize, compare: &mut impl FnMut(&T, &T) -> i32) {
    let saved = items[start].clone();
    let mut hole = start;
    loop {
        let left = 2 * hole + 1;
        let right = left + 1;
        if n <= left {
            break;
        }
        let child = if n > right && compare(&items[left], &items[right]) < 0 {
            right
        } else {
            left
        };
        if compare(&items[child], &saved) < 0 {
            break;
        }
        items[hole] = items[child].clone();
        hole = child;
    }
    items[hole] = saved;
}

#[cfg(test)]
mod tests {
    use super::heapsort;

    /// The compare function of the tests: the first item of each pair only.
    fn by_key(a: &(i32, char), b: &(i32, char)) -> i32 {
        a.0 - b.0
    }

    #[test]
    fn the_sort_gives_the_increasing_sequence() {
        let mut items = [(5, 'a'), (3, 'b'), (9, 'c'), (1, 'd'), (7, 'e'), (2, 'f')];
        heapsort(&mut items, by_key);
        let keys: Vec<i32> = items.iter().map(|item| item.0).collect();
        assert_eq!(keys, [1, 2, 3, 5, 7, 9]);
    }

    #[test]
    fn three_equal_items_change_their_sequence() {
        // The heap of (a, b, c) gives (b, a, c). Two moves of the top then give (c, a, b): the sort is not stable.
        let mut items = [(1, 'a'), (1, 'b'), (1, 'c')];
        heapsort(&mut items, by_key);
        assert_eq!(items, [(1, 'c'), (1, 'a'), (1, 'b')]);
    }

    #[test]
    fn zero_or_one_item_does_not_change() {
        let mut empty: [(i32, char); 0] = [];
        heapsort(&mut empty, by_key);
        let mut one = [(4, 'a')];
        heapsort(&mut one, by_key);
        assert_eq!(one, [(4, 'a')]);
    }
}
