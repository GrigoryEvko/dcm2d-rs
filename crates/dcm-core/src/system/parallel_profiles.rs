//! `DCM2_prune_parallel_profiles` (0xa30f00): the search of the parallel profiles in the class lists of
//! `prune_overconstrained` (0x644410).
//!
//! `class_buckets` of [`super::prune`] puts the nodes of `unknown_list` into the 2c + 1 lists of the c classes. Then
//! this function gives a mark to each list of points and circles, sorts these lists by the position of their head, and
//! gives each node of each list with a mark to `possible_pp_node` (0xa21480). Only a node with two active TANGENT bonds
//! or more starts the search of a pair (`DCM2_parallel_profile::pp_pair`, 0xa30980).
//!
//! Measured with `gdb` in `x2_comsol_model1`: the two calls with a TANGENT (the steps 762 and 855) give a mark to the
//! four lists 2, 3, 4, and 6 (and 2, 4, 5, and 6), and the sort gives 2, 6, 4, 3 (and 2, 5, 4, 6). `possible_pp_node`
//! gives `false` for each node, thus `pp_pair` does not run, and the function does not change the graph.

use d3u::geom::Vec2;
use d3u::sort::heapsort;
use dcm_frustum::app::Application;

use super::nodes::GNode;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};

/// The geometry types of the lists with a mark: the bits 0 (point), 2 (circle), and 12 (fixed-radius circle) of the
/// constant 4101.
const PROFILE_TYPES: u64 = 4101;

/// A record of a list with a mark (0x20 bytes, `operator new(0x20)` at 0xa31094): the index of the list (+0) and the
/// position of its head (+8 and +16). The original also writes the linear resolution into +24, which this function
/// does not read.
#[derive(Clone, Copy, Debug, PartialEq)]
struct ClassRecord {
    /// The index of the list (+0)
    list: usize,
    /// The position of the head of the list (+8 and +16): slot 169, `value(true)`
    key: Vec2,
}

/// `ppp_class_sort_fn(a, b)` (0xa210c0): the compare function of the records, first on x, then on y. O(1).
///
/// With d = a − b, the result is −1 if 0 > d.x, else 1 if d.x > 0. Else it is −1 if 0 > d.y, else 1 if d.y > 0,
/// else 0. Each compare is `comisd` with `ja`, thus a NaN gives `false`: a NaN in x goes to the compare of y, and a
/// NaN in y gives 0.
#[must_use]
pub fn ppp_class_sort(a: Vec2, b: Vec2) -> i32 {
    let dx = a.x - b.x;
    if 0.0 > dx {
        return -1;
    }
    if dx > 0.0 {
        return 1;
    }
    let dy = a.y - b.y;
    if 0.0 > dy {
        return -1;
    }
    i32::from(dy > 0.0)
}

impl<F: Application> System<F> {
    /// `DCM2_prune_parallel_profiles(data, lists, n, tangents, L)` (0xa30f00) on the n = 2c + 1 lists of
    /// `class_buckets`. Return the indexes of the lists with a mark in the sequence of the search. O(n + k + m log m +
    /// k·b) for k nodes in the lists, m lists with a mark, and b bonds of a node.
    ///
    /// 1. If the count of the TANGENT constraints of the global data (+44) is 0, the function returns.
    /// 2. A list 1 to c gets a mark if it has two nodes or more, and its head is a point, a circle, or a fixed-radius
    ///    circle. With one list with a mark or less, the function returns.
    /// 3. Each list with a mark gets a record with the position of its head (slot 169, `value(true)`), in the sequence
    ///    of the lists. `D3U_heapsort` (0xb72720) with [`ppp_class_sort`] sorts the records.
    /// 4. `DCM2_global_data::reserve_ints` (0x5a6140) writes 1 into the byte +240 of the global data. The port has no
    ///    model of this byte, and no callback occurs.
    /// 5. For each record with a mark, the mark goes to 0. Then each node of its list, from the head, gets
    ///    `possible_pp_node` (0xa21480).
    /// 6. If n is more than 1, each node of the lists 1 to n − 1 gets 0 in its integer (+48). Then `release_ints`
    ///    (0x5a6150) writes 0 into the byte +240.
    /// 7. Slot 203 of each d node of the stack of the profile. Only `pp_pair_check_identical` (0xa30290) pushes a d
    ///    node, thus the stack of the port is empty.
    ///
    /// # Panics
    ///
    /// If `possible_pp_node` gives `true` for a node: `possible_pp_node2` (0xa22000) and the search of a pair
    /// (`DCM2_parallel_profile::pp_pair`, 0xa30980) come with task L.3.
    pub(crate) fn prune_parallel_profiles(&mut self, p: Id<Partition>, buckets: &[Id<NodeList<GNode>>]) -> Vec<usize> {
        if self.partitions[p].global_data.tangents == 0 {
            return Vec::new();
        }
        let classes = buckets.len() / 2;
        let mut marks = vec![false; classes + 1];
        for (list, mark) in marks.iter_mut().enumerate().skip(1) {
            *mark = self.profile_list(buckets[list]);
        }
        let marked: Vec<usize> = (1..=classes).filter(|&list| marks[list]).collect();
        if marked.len() <= 1 {
            return Vec::new();
        }
        let view = self.bond_globals().view;
        let mut records: Vec<ClassRecord> = marked
            .into_iter()
            .map(|list| {
                let head = self.g_lists[buckets[list]]
                    .head()
                    .expect("a list with a mark has a head");
                ClassRecord {
                    list,
                    key: self.bond_geometry(head).value(&view),
                }
            })
            .collect();
        heapsort(&mut records, |a, b| ppp_class_sort(a.key, b.key));
        for record in &records {
            if !marks[record.list] {
                continue;
            }
            marks[record.list] = false;
            for g in nodes_of(&self.g_nodes, &self.g_lists, buckets[record.list]) {
                assert!(
                    !self.possible_pp_node(g),
                    "possible_pp_node2 (0xa22000) and DCM2_parallel_profile::pp_pair (0xa30980) of \
                     DCM2_prune_parallel_profiles (0xa30f00) come with task L.3"
                );
            }
        }
        for &bucket in buckets.iter().skip(1) {
            for g in nodes_of(&self.g_nodes, &self.g_lists, bucket) {
                self.g_nodes[g].number = 0;
            }
        }
        records.into_iter().map(|record| record.list).collect()
    }

    /// The mark of a list in `DCM2_prune_parallel_profiles` (0xa30f00, from 0xa31010): `true` if the list has two
    /// nodes or more, and the type of its head is 0, 2, or 12 (the unsigned test type ≤ 12, then the bit of the type
    /// in 4101). O(1).
    fn profile_list(&self, list: Id<NodeList<GNode>>) -> bool {
        let Some(head) = self.g_lists[list].head() else {
            return false;
        };
        let Ok(kind) = u32::try_from(self.geometry(head).kind.0) else {
            return false;
        };
        self.g_nodes[head].links.next() != Some(head) && kind <= 12 && PROFILE_TYPES & (1 << kind) != 0
    }

    /// `possible_pp_node(g)` (0xa21480): `false` for the types 3 to 6, else `true` if `g` has more than one active
    /// TANGENT bond (`DCM2_g_node::store_all_active(7, stack, null)`, 0x5ea880). O(n + b) in the identicals of `g`.
    pub(crate) fn possible_pp_node(&self, g: Id<GNode>) -> bool {
        if (3..=6).contains(&self.geometry(g).kind.0) {
            return false;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut bonds);
        bonds.len() > 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::list::move_to_list;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    /// A system with the geometries `shapes` (application pointers 1, 2, …) and the count of the TANGENT constraints
    /// 1. Return the system and the g nodes.
    fn system(shapes: &[Shape]) -> (System<TestApp>, Vec<Id<GNode>>) {
        let mut app = TestApp::default();
        for (a, &shape) in (1..).zip(shapes) {
            app.shapes.insert(a, shape);
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g: Vec<_> = (1..=shapes.len())
            .map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"))
            .collect();
        let main = s.main;
        s.partitions[main].global_data.tangents = 1;
        (s, g)
    }

    /// The lists `0..count`, with the nodes of `members[i]` in the list i. Each node goes to the head of its list.
    fn lists(s: &mut System<TestApp>, count: usize, members: &[&[Id<GNode>]]) -> Vec<Id<NodeList<GNode>>> {
        let lists: Vec<_> = (0..count).map(|_| s.g_lists.insert(NodeList::new())).collect();
        for (&list, nodes) in lists.iter().zip(members) {
            for &g in *nodes {
                move_to_list(&mut s.g_nodes, &mut s.g_lists, g, Some(list), None);
            }
        }
        lists
    }

    /// A vector of two doubles from their bits.
    fn bits(x: u64, y: u64) -> Vec2 {
        Vec2::new(f64::from_bits(x), f64::from_bits(y))
    }

    #[test]
    fn the_sort_gives_the_measured_sequences_of_x2_comsol_model1() {
        // The keys of gdb at 0xa310f7, in the sequence of the lists. The sort gives the sequence of 0xa31140.
        let first = [
            (2, bits(0, 0)),
            (3, bits(0x4003_3333_3333_3334, 0x3fee_6666_6666_6666)),
            (4, bits(0x4000_0000_0000_0000, 0)),
            (6, bits(0x3ffc_f222_ef72_ddfa, 0x3ff0_ddf5_2fda_7577)),
        ];
        let second = [
            (2, bits(0, 0)),
            (4, bits(0x4002_c948_6075_965c, 0x3fea_782f_945d_146b)),
            (5, bits(0x4000_0000_0000_0000, 0)),
            (6, bits(0x4007_35c9_cc1d_d98d, 0x3fe3_04ce_df0b_cbac)),
        ];
        for (keys, expected) in [(first, [2, 6, 4, 3]), (second, [2, 5, 4, 6])] {
            let mut records: Vec<ClassRecord> = keys.iter().map(|&(list, key)| ClassRecord { list, key }).collect();
            heapsort(&mut records, |a, b| ppp_class_sort(a.key, b.key));
            let lists: Vec<usize> = records.iter().map(|r| r.list).collect();
            assert_eq!(lists, expected);
        }
    }

    #[test]
    fn the_compare_reads_y_only_for_an_equal_x_and_a_nan_gives_zero() {
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(2.0, 0.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(2.0, 0.0), Vec2::new(1.0, 5.0)), 1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 0.0), Vec2::new(1.0, 5.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(1.0, 0.0)), 1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, 5.0), Vec2::new(1.0, 5.0)), 0);
        assert_eq!(ppp_class_sort(Vec2::new(f64::NAN, 0.0), Vec2::new(1.0, 5.0)), -1);
        assert_eq!(ppp_class_sort(Vec2::new(1.0, f64::NAN), Vec2::new(1.0, 5.0)), 0);
    }

    #[test]
    fn two_lists_of_points_get_the_sequence_of_their_heads_and_the_integers_go_to_zero() {
        let points = [[3.0, 0.0], [2.0, 1.0], [0.0, 4.0], [0.0, 1.0], [5.0, 5.0], [6.0, 6.0]];
        let (mut s, g) = system(&points.map(Shape::Point));
        // The list 1 has the head (2, 1), and the list 2 has the head (0, 1). The list 3 is the list of a negative
        // class, and the list 0 is not a class list.
        let lists = lists(&mut s, 5, &[&[g[5]], &[g[0], g[1]], &[g[2], g[3]], &[g[4]]]);
        for &x in &g {
            s.g_nodes[x].number = 7;
        }
        let main = s.main;
        assert_eq!(s.prune_parallel_profiles(main, &lists), [2, 1]);
        assert!(g[..5].iter().all(|&x| s.g_nodes[x].number == 0));
        assert_eq!(s.g_nodes[g[5]].number, 7);
    }

    #[test]
    fn one_marked_list_or_no_tangent_gives_no_search() {
        let (mut s, g) = system(&[[0.0, 0.0], [1.0, 0.0], [2.0, 0.0], [3.0, 0.0]].map(Shape::Point));
        // The list 2 has one node only, thus only the list 1 has a mark.
        let one = lists(&mut s, 5, &[&[], &[g[0], g[1]], &[g[2]]]);
        s.g_nodes[g[0]].number = 7;
        let main = s.main;
        assert!(s.prune_parallel_profiles(main, &one).is_empty());
        // The function returns before the reset of the integers.
        assert_eq!(s.g_nodes[g[0]].number, 7);
        // Two lists with a mark, and no TANGENT in the partition.
        let two = lists(&mut s, 5, &[&[], &[g[0], g[1]], &[g[2], g[3]]]);
        s.partitions[main].global_data.tangents = 0;
        assert!(s.prune_parallel_profiles(main, &two).is_empty());
        assert_eq!(s.g_nodes[g[0]].number, 7);
    }

    #[test]
    #[should_panic(expected = "pp_pair (0xa30980)")]
    fn a_circle_with_two_tangents_starts_the_search_of_a_pair() {
        let shapes = [
            Shape::Circle([0.0, 0.0], 1.0),
            Shape::Point([0.0, 0.0]),
            Shape::Point([3.0, 0.0]),
            Shape::Point([4.0, 0.0]),
            Shape::Line([0.0, 1.0], [1.0, 0.0]),
            Shape::Line([0.0, -1.0], [1.0, 0.0]),
        ];
        let (mut s, g) = system(&shapes);
        s.app.dimensions.insert(10, (DType::Tangent, 0.0));
        s.app.dimensions.insert(11, (DType::Tangent, 0.0));
        s.add_d(AppPtr::from_addr(10), g[0], g[4]).expect("a tangent");
        s.add_d(AppPtr::from_addr(11), g[0], g[5]).expect("a tangent");
        assert!(s.possible_pp_node(g[0]) && !s.possible_pp_node(g[4]));
        // Five lists give two classes. The circle is the head of the list 1.
        let lists = lists(&mut s, 5, &[&[], &[g[1], g[0]], &[g[2], g[3]]]);
        let main = s.main;
        s.prune_parallel_profiles(main, &lists);
    }
}
