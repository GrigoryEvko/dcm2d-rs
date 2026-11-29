//! The caches of the freedom search: the calculator caches (`DCM2_cached_dof_info` and `DCM2_cached_valid_idimsys`)
//! and the twelve support caches of a partition (`DCM2_dof_cache`, partition +3120 thru +3208).
//!
//! The calculator (`DCM2_dof_calculator`, 0x8c8 bytes, partition +2872) comes at the first `underdefined_dof` of the
//! partition (0x642bc0). It subscribes to the event observers of the partition (+3096), and event 0 clears its caches
//! (`notify`, 0x41d080). `compute_resolved` (0x64c890) sends event 0 at the start of a jiggled compute. The event 1 of
//! `reset` (0x641bd0) does not clear them. Thus a second `DCM_underdefined_dof` of the same geometry before the next
//! jiggled compute gives the result of the first.
//!
//! The support caches come with the partition, and `reset` makes twelve new ones if `e_status` is not 0 or `a2` is
//! set. The searches of the module `supports` read and write them.

use std::collections::HashMap;

use super::DofInfo;
use crate::model::arena::Id;
use crate::system::nodes::GNode;

/// The caches of one `DCM2_dof_calculator`: the freedoms of each geometry (+8, `DCM2_cached_dof_info`) and the
/// validity of the partition (+1080, `DCM2_cached_valid_idimsys`). The geometry pool (+1128) and the extended sets
/// (+2200) belong to the set path (`DCM2_calc_set_dof`), which the port does not have.
#[derive(Clone, Debug, Default)]
pub struct DofCalculator {
    /// The hash table +1064 of `DCM2_cached_dof_info`: a copy of the result of each geometry, by its creation number
    /// (slot 22). `add` (0x41ac90) does not replace an entry.
    pub infos: HashMap<i32, DofInfo>,
    /// The map of `DCM2_cached_valid_idimsys` (an `std::map` of the partition to a bool). The key is slot 28
    /// (`idim_sys`) of the point, thus the partition of the calculator.
    pub valid: Option<bool>,
}

impl DofCalculator {
    /// `DCM2_dof_calculator::notify(0)` (0x41d080) and `reset` (0x41d380): clear the caches. O(n).
    pub fn clear(&mut self) {
        self.infos.clear();
        self.valid = None;
    }
}

/// The index of a support cache in the partition (the offset is 3120 + 8 × index).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct CacheSlot(pub usize);

impl CacheSlot {
    /// `DCM2_dof_single_search::main_cache` (+3120)
    pub const SINGLE_MAIN: Self = Self(0);
    /// `DCM2_dof_single_search::equiv_cache` (+3128)
    pub const SINGLE_EQUIV: Self = Self(1);
    /// `DCM2_dof_pairwise_full_search::main_cache` (+3136). The angle search adds 5 to each slot of the full search.
    pub const FULL_MAIN: Self = Self(2);
    /// `DCM2_dof_pairwise_full_search::equiv_cache` (+3144)
    pub const FULL_EQUIV: Self = Self(3);
    /// `DCM2_dof_pairwise_full_search::equiv_supports_cache` (+3152)
    pub const FULL_EQUIV_SUPPORTS: Self = Self(4);
    /// `DCM2_dof_pairwise_full_search::adj_cache` (+3160)
    pub const FULL_ADJ: Self = Self(5);
    /// `DCM2_dof_pairwise_full_search::adj_supports_cache` (+3168)
    pub const FULL_ADJ_SUPPORTS: Self = Self(6);
}

/// One `DCM2_dof_cache` (0x20 bytes): an array of lists (`D3U_xarray_ptr_generic`) and a hash table of the creation
/// number of a geometry to the index of its list.
#[derive(Clone, Debug, Default)]
pub struct DofCache {
    /// The lists, in the sequence of `add`
    lists: Vec<Vec<Id<GNode>>>,
    /// The index of the list of each creation number. A second `add` of a key puts a new entry at the head of the
    /// chain of the hash table, thus the last `add` wins.
    keys: HashMap<i32, usize>,
}

impl DofCache {
    /// `DCM2_dof_cache::add(keys, values)` (0x41b360): a copy of `values` goes into the array, and each creation
    /// number of `keys` gets its index. O(k + v).
    pub fn add(&mut self, keys: &[i32], values: &[Id<GNode>]) {
        let index = self.lists.len();
        self.lists.push(values.to_vec());
        for &k in keys {
            self.keys.insert(k, index);
        }
    }

    /// `DCM2_dof_cache::lookup(g, out)` (0x41a8e0): if the creation number `key` has a list, append it to `out` and
    /// give `true`. O(v).
    pub fn lookup(&self, key: i32, out: &mut Vec<Id<GNode>>) -> bool {
        let Some(&index) = self.keys.get(&key) else {
            return false;
        };
        out.extend_from_slice(&self.lists[index]);
        true
    }
}

/// The twelve support caches of a partition (+3120 thru +3208).
pub type SupportCaches = [DofCache; 12];

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_frustum::app::AppPtr;

    #[test]
    fn the_last_add_of_a_key_wins_and_a_lookup_appends() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        let ids: Vec<Id<GNode>> = (1..=3)
            .map(|app| {
                s.app.shapes.insert(app, Shape::Point([0.0, 0.0]));
                s.add_g(AppPtr::from_addr(app)).expect("add_g gives a node")
            })
            .collect();
        let mut cache = DofCache::default();
        cache.add(&[7, 8], &[ids[0]]);
        cache.add(&[8], &[ids[1], ids[2]]);
        let mut out = vec![ids[2]];
        assert!(cache.lookup(7, &mut out));
        assert!(cache.lookup(8, &mut out));
        assert!(!cache.lookup(9, &mut out));
        assert_eq!(out, [ids[2], ids[0], ids[1], ids[2]]);
    }

    #[test]
    fn clear_empties_the_calculator() {
        let mut c = DofCalculator {
            valid: Some(true),
            ..DofCalculator::default()
        };
        c.infos
            .insert(1, DofInfo::new(crate::model::kinds::GeometryKind::POINT));
        c.clear();
        assert!(c.infos.is_empty() && c.valid.is_none());
    }
}
