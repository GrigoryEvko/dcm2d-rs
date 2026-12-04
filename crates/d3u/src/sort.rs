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

/// `D3U_sort2(n, indices, keys)` (0xb729a0): sort `indices` by `keys` in increasing sequence. The function sorts a copy
/// of the keys, thus `keys` does not change. O(n log n).
///
/// The sort is `D3U_sort3(n, indices, copy)` (0xb72c30, its body at 0xb72270), the heap sort of Numerical Recipes
/// (`sort2`) with indices from 0. The function sorts nothing for n ≤ 1.
///
/// # Panics
///
/// If `indices` and `keys` do not have the same length.
pub fn sort2(indices: &mut [i32], keys: &[f64]) {
    assert_eq!(indices.len(), keys.len(), "D3U_sort2 sorts one key for each index");
    let mut copy = keys.to_vec();
    sort3(indices, &mut copy);
}

/// `D3U_sort3(n, indices, keys)` with integer keys (0xb72c40, its body at 0xb72380): the heap sort of Numerical
/// Recipes, which sorts `keys` and moves `indices` with them. The sort is not stable. O(n log n).
///
/// The steps are the steps of the sort of [`sort2`]: the right child needs right > left, and the item stops if
/// item ≥ child.
///
/// # Panics
///
/// If `indices` and `keys` do not have the same length.
pub fn sort3_i32(indices: &mut [i32], keys: &mut [i32]) {
    assert_eq!(indices.len(), keys.len(), "D3U_sort3 sorts one key for each index");
    sort3(indices, keys);
}

/// `D3U_sort3(n, indices, keys)` (0xb72270): the heap sort of `sort2`, which sorts `keys` and moves `indices` with
/// them. O(n log n).
///
/// The heap goes from the item n/2 − 1 down to 0, and then the top item goes to the last position of the heap. A
/// child is the right child if `comisd` with `ja` gives right > left (0xb722e6, a NaN gives the left child). The item
/// stops if `comisd` with `jbe` gives child ≤ item (0xb722f9, a NaN also stops): the item continues only if
/// child > item. The integer keys of 0xb72380 have the same compares.
fn sort3<K: Copy + PartialOrd>(indices: &mut [i32], keys: &mut [K]) {
    let n = keys.len();
    if n <= 1 {
        return;
    }
    let mut l = n >> 1;
    let mut ir = n - 1;
    loop {
        let (key, index, mut i, mut j);
        if l > 0 {
            l -= 1;
            (key, index) = (keys[l], indices[l]);
            i = l;
            j = 2 * l + 1;
            if ir < j {
                keys[i] = key;
                indices[i] = index;
                continue;
            }
        } else {
            (key, index) = (keys[ir], indices[ir]);
            keys[ir] = keys[0];
            indices[ir] = indices[0];
            ir -= 1;
            if ir == 0 {
                keys[0] = key;
                indices[0] = index;
                return;
            }
            i = 0;
            j = 1;
        }
        loop {
            let mut child = keys[j];
            if j < ir && keys[j + 1] > child {
                j += 1;
                child = keys[j];
            }
            // `comisd child, key` with `jbe`: a NaN also stops the item.
            if child.partial_cmp(&key) != Some(core::cmp::Ordering::Greater) {
                break;
            }
            keys[i] = child;
            indices[i] = indices[j];
            i = j;
            if 2 * j + 1 > ir {
                break;
            }
            j = 2 * j + 1;
        }
        keys[i] = key;
        indices[i] = index;
    }
}

#[cfg(test)]
mod tests {
    use super::{heapsort, sort2, sort3_i32};

    #[test]
    fn sort3_i32_sorts_the_keys_and_moves_the_indices_with_them() {
        let mut keys = [6, 2, 6, 4, 2];
        let mut indices = [0, 1, 2, 3, 4];
        sort3_i32(&mut indices, &mut keys);
        assert_eq!(keys, [2, 2, 4, 6, 6]);
        // The heap sort is not stable: the equal keys 6 (indices 0 and 2) change places.
        assert_eq!(indices, [1, 4, 3, 2, 0]);
        let mut same = [1, 1, 1];
        let mut three = [0, 1, 2];
        sort3_i32(&mut three, &mut same);
        assert_eq!(three, [1, 2, 0]);
    }

    #[test]
    fn sort2_sorts_the_indices_by_the_keys_and_keeps_the_keys() {
        let keys = [3.0, 1.0, 2.0, 0.5, 4.0];
        let mut indices = [0, 1, 2, 3, 4];
        sort2(&mut indices, &keys);
        assert_eq!(indices, [3, 1, 2, 0, 4]);
        assert_eq!(keys, [3.0, 1.0, 2.0, 0.5, 4.0]);
        let mut one = [0];
        sort2(&mut one, &[7.0]);
        assert_eq!(one, [0]);
    }

    #[test]
    fn sort2_is_not_stable() {
        // Numerical Recipes `sort2` of three equal keys: the heap does not move, then each top goes to the end.
        let mut indices = [0, 1, 2];
        sort2(&mut indices, &[1.0, 1.0, 1.0]);
        assert_eq!(indices, [1, 2, 0]);
    }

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
