//! The internal constraints and the star of a 2D pattern (task B.4, part q).
//!
//! Slot 194 of a 2D pattern node (`initialise`, 0x7a5fd0) makes two internal `PATT2D_EQ_LINK` (63) d nodes, one to each
//! reference. Slot 52 of a PATTERNED_2D d node (`activate`, 0x7a67f0) calls slot 89 (`prepare_for_resolve`, 0x7a6a90),
//! which makes the star: one `DCM2_patt2d_star` and three `DCM2_patt2d_star_d_node` of the type 62 (`PATT2D_INT`). The
//! first bonds of the three star d nodes are on g1, g2, and the 2D pattern node. The second bonds are on the star g node.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::view::{ViewModelMode, view_state};
use crate::system::nodes::{DNode, FixedState, GNode, Geometry};
use crate::system::rigid_star::RigidStarData;
use crate::system::star::{StarData, StarKind};
use crate::system::{Partition, System};

/// The type of the three star d nodes of a 2D pattern star: `PATT2D_INT` (62).
pub const PATTERN_2D_STAR_D: ConstraintKind = ConstraintKind::PATT2D_INT;
/// `DCM2_star_component` 3: the centre and the angle are active.
const BOTH_COMPONENTS: i32 = 3;
/// The status `REDUNDANT` that slot 29 writes into the PATTERNED_2D d node (0x7a6a90).
const REDUNDANT: i32 = 15;

impl<F: Application> System<F> {
    /// Return the star g node of a star d node of a 2D pattern star (slot 144 of the star, `patt2d_star`, 0x7ae6b0),
    /// or `None` for another d node. O(1).
    #[must_use]
    pub fn pattern_2d_star_of_d(&self, d: Id<DNode>) -> Option<Id<GNode>> {
        let star = self.star_of_d(d)?;
        let kind = self.g_nodes[star].star.as_ref()?.kind;
        (kind == StarKind::Pattern2d).then_some(star)
    }

    /// Slot 194 of a 2D pattern node: `DCM2_patt2d_g_node::initialise()` (0x7a5fd0). O(1) plus the base initialise.
    ///
    /// 1. `DCM2_g_node::initialise` (0x5fa9b0).
    /// 2. `DCM2_g_node::make_constraint(r, PATT2D_EQ_LINK, list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0) for the first reference (+528), then for the second reference (+536). The list is the system
    ///    dimension list (+144) of the partition of the node (slot 28). The type 63 gives a plain d node: refer to
    ///    `make_constraint`.
    ///
    /// # Panics
    ///
    /// If `g` is not a 2D pattern node.
    pub(crate) fn initialise_pattern_2d_node(&mut self, p: Id<Partition>, g: Id<GNode>) {
        self.initialise_base_g_node(p, g);
        let references = self.g_nodes[g]
            .pattern_2d
            .as_ref()
            .unwrap_or_else(|| panic!("initialise (0x7a5fd0) of the g node {g:?}, which is not a 2D pattern node"))
            .references;
        let list = self.partitions[p].system_dimensions;
        for reference in references {
            self.make_constraint(g, reference, ConstraintKind::PATT2D_EQ_LINK, list);
        }
    }

    /// Slot 52 of a PATTERNED_2D d node: `DCM2_patt2d_ext_d_node::activate(a1)` (0x7a67f0). `count_dimension(26)`
    /// counts nothing (the original has no counter for the type 26). If the d node has no star (+320), slot 89
    /// (`prepare_for_resolve(a1, null, null)`, 0x7a6a90) follows: refer to [`Self::prepare_patterned_2d_for_resolve`].
    /// The function does not call the base activate. The port calls it as `activate(true)`. O(1).
    pub(crate) fn activate_patterned_2d_d_node(&mut self, d: Id<DNode>) {
        if self.patterned_2d.get(&d).is_some_and(|data| data.star.is_none()) {
            self.prepare_patterned_2d_for_resolve(d, true);
        }
    }

    /// `DCM2_patt2d_ext_d_node::prepare_for_resolve(a1, null, null)` (slot 89, 0x7a6a90). O(1).
    ///
    /// 1. The star: `DCM2_rigid_star_node(unknown, global data, globals, 3)` (0x931860) with +560 = this and the vtable
    ///    0xe01e18. +320 of this gets the star. Then `DCM2_g_node::initialise` (0x5fa9b0) of the star.
    /// 2. The three star d nodes `DCM2_rigid_star_d_node(62, g, star, system_dimension_list)` with the vtable 0xe034d0:
    ///    on g1 (the g node of the first bond), on g2 (the g node of its pair), and on the 2D pattern node (slot 217).
    /// 3. `set_star(d1, d2, d3)` (0x9ccec0), slot 39 (`just_constructed`) of d1, d2, and d3, then slot 51
    ///    (`DCM2_rigid_star_d_node::initialise(false, a1, false)`, 0x9ccbf0) of d1, d2, and d3: refer to
    ///    [`Self::initialise_pattern_2d_d_node`].
    /// 4. `DCM2_d_node::make_passive` (0x4077b0) of this, then slot 29 `set_status(REDUNDANT, 0)`.
    ///
    /// Different from the PATTERNED d node (0x7bda80), the function has no constraint loop, no change of the
    /// dimension flags, no `set_alignment`, and no equal radius constraints.
    ///
    /// # Panics
    ///
    /// If `d` is not a PATTERNED_2D d node.
    pub fn prepare_patterned_2d_for_resolve(&mut self, d: Id<DNode>, a1: bool) {
        let star = self.make_pattern_2d_star(d);
        let ds = self.star_d_nodes(star);
        for x in ds {
            self.just_constructed(x);
        }
        for x in ds {
            self.initialise_pattern_2d_d_node(x, a1);
        }
        self.make_passive(d);
        self.set_d_status(d, REDUNDANT);
    }

    /// The star of [`Self::prepare_patterned_2d_for_resolve`] and its three star d nodes. The result is the star g
    /// node. O(1).
    ///
    /// The constructor of `DCM2_rigid_star_node` (0x931860) calls the star constructor (0x9cce20) with the type 15
    /// (`STAR_NODE`), which puts the node at the head of the unknown list. Then +552 = 3 (the component), +136 (the
    /// freedoms) = 0, and +144 (the identity class) = −1.
    fn make_pattern_2d_star(&mut self, d: Id<DNode>) -> Id<GNode> {
        let pattern = self
            .patterned_2d_d(d)
            .unwrap_or_else(|| panic!("prepare_for_resolve (0x7a6a90) of the d node {d:?}, which is not PATTERNED_2D"))
            .pattern;
        let p = self.partition_of_d(d);
        let mut geometry = Geometry::new(GeometryKind::STAR_NODE, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let star = self.insert_g_node(geometry, bonds);
        let unknown = self.partitions[p].unknown;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, star, Some(unknown), None);
        let node = &mut self.g_nodes[star];
        node.freedoms = 0;
        node.identity_class = -1;
        node.star = Some(Box::new(StarData {
            kind: StarKind::Pattern2d,
            d_nodes: [None; 3],
            origin: d,
        }));
        node.rigid_star = Some(RigidStarData {
            component: BOTH_COMPONENTS,
        });
        if let Some(data) = self.patterned_2d.get_mut(&d) {
            data.star = Some(star);
        }
        self.initialise_g_node(p, star);
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let list = self.partitions[p].system_dimensions;
        let d1 = self.new_star_d_node(list, PATTERN_2D_STAR_D, g1, star);
        let d2 = self.new_star_d_node(list, PATTERN_2D_STAR_D, g2, star);
        let d3 = self.new_star_d_node(list, PATTERN_2D_STAR_D, pattern, star);
        self.g_nodes[star].star.as_mut().expect("the star has its data").d_nodes = [Some(d1), Some(d2), Some(d3)];
        star
    }

    /// `DCM2_rigid_star_d_node::initialise(false, a2, false)` (slot 51, 0x9ccbf0) of a star d node of a 2D pattern
    /// star. O(1).
    ///
    /// 1. `DCM2_star_d_node::initialise` (0x9cca40): refer to `initialise_star_d_node`. Its activate calls slot 60, the
    ///    base `set_root_number` (0x4013c0) with its star branch: refer to [`Self::set_pattern_2d_star_root_number`].
    /// 2. If the third node of the star (slot 281) is the g node of the first bond, the rows (+248) become slot 64
    ///    (`n_constraints`) of d1.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a 2D pattern star.
    pub fn initialise_pattern_2d_d_node(&mut self, d: Id<DNode>, a2: bool) {
        self.initialise_star_d_node(d, a2);
        let star = self
            .pattern_2d_star_of_d(d)
            .expect("a 2D pattern d node has its star at its second bond");
        let [d1, _, d3] = self.star_d_nodes(star);
        let third = self.bonds[self.d_nodes[d3].bonds[0]].g_node;
        if third == self.bonds[self.d_nodes[d].bonds[0]].g_node {
            self.d_nodes[d].rows = self.d_nodes[d1].rows;
        }
    }

    /// The base `DCM2_d_node::set_root_number(0)` (slot 60, 0x4013c0) of a star d node of a 2D pattern star. O(1).
    ///
    /// 1. `DCM2_temp_view_model_mode` with the mode 0 and the reference 0: the state 11.
    /// 2. `DCM2_g_g_root(h1, false, null)`: the type 62 is not in its masks, thus the root is 0 and nothing changes.
    /// 3. Slot 279 (`star_node`) is not null: the data (slot 40) of each star d node gets `set_root(root(1), g2 +138,
    ///    0)`.
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a 2D pattern star.
    pub fn set_pattern_2d_star_root_number(&mut self, d: Id<DNode>) {
        let star = self
            .pattern_2d_star_of_d(d)
            .expect("the star branch of set_root_number (0x4013c0) needs a 2D pattern star");
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        let h1 = self.d_nodes[d].bonds[0];
        self.g_g_root(h1);
        let root_writes = self.globals.root_writes;
        for x in self.star_d_nodes(star) {
            let data = &mut self.d_nodes[x].data;
            let root = data.root(1);
            data.set_root(root, root_writes, 0);
        }
        self.globals.apply_state = old;
    }

    /// The case 4 of `passify_unusable_dimensions` with `a3` (0x6305b0, decompiled lines 266 to 305) for a
    /// PATT2D_EQ_LINK (63). The link does not change. O(1).
    ///
    /// The link is a plain d node (the vtable 0xdb7590). Slot 254 (`an_interp_d_node`, 0x2878c0) gives 0. Then slot
    /// 107 (`satisfied(1, 0, 0)`, 0x40f150) gives `true` for the type 63 ([`Self::d_node_satisfied`]). Then slot 276
    /// (0x3ffe90) with the graph 2 (`(2, 1, 0)` at 0x6309ac) and with the graph 0 (`(0, 2, 0)` at 0x6309d2). The
    /// computer holds the reference and the 2D pattern node. A free 2D pattern node gives the state 4 for the two
    /// graphs, thus no change. The measure with `gdb` in `p4_pattern_2d` gives 4 and 4 for the two links.
    ///
    /// # Panics
    ///
    /// For a 2D pattern node that is not free: the graph 2 needs `effective_fixed_state` (0x5e63a0), task L.3.
    pub fn passify_pattern_2d_link(&self, d: Id<DNode>) {
        if !self.d_node_satisfied(d) {
            return;
        }
        let g = self.bonds[self.d_nodes[d].bonds[0]].g_node;
        let node = &self.g_nodes[g];
        assert!(
            node.flags & 0x800_0000 == 0 && node.flags_492 & 8 == 0 && node.fixed == FixedState::FREE,
            "the graph 2 (0x5e63a0) of a PATT2D_EQ_LINK in passify_unusable_dimensions (0x6305b0) with a 2D pattern \
             node that is not free comes with task L.3"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::PATTERN_2D_STAR_D;
    use crate::model::kinds::ConstraintKind;
    use crate::model::list::nodes_of;
    use crate::system::patterns::pattern_2d::tests::patterned;

    #[test]
    fn the_initialise_of_a_2d_pattern_node_makes_two_internal_links() {
        let (mut s, g, _) = patterned();
        let main = s.main;
        s.initialise_g_node(main, g[4]);
        let system = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        let ends: Vec<_> = system
            .iter()
            .map(|&d| (s.d_nodes[d].kind, s.d_nodes[d].bonds.map(|h| s.bonds[h].g_node)))
            .collect();
        let link = ConstraintKind::PATT2D_EQ_LINK;
        assert_eq!(ends, [(link, [g[4], g[1]]), (link, [g[4], g[0]])], "the newest first");
    }

    #[test]
    fn the_activate_of_a_patterned_2d_dimension_makes_the_star_on_the_points_and_the_pattern() {
        let (mut s, g, d) = patterned();
        s.activate(d);
        let star = s.patterned_2d_d(d).and_then(|data| data.star).expect("the star");
        s.activate(d);
        assert_eq!(
            s.patterned_2d_d(d).and_then(|data| data.star),
            Some(star),
            "a second activate keeps the star"
        );
        let ds = s.star_d_nodes(star);
        let ends = ds.map(|x| s.bonds[s.d_nodes[x].bonds[0]].g_node);
        assert_eq!(ends, [g[2], g[3], g[4]]);
        assert!(ds.iter().all(|&x| s.d_nodes[x].kind == PATTERN_2D_STAR_D));
        assert!(ds.iter().all(|&x| s.pattern_2d_star_of_d(x) == Some(star)));
        assert_eq!(s.d_nodes[d].status, 0, "the public status does not change");
        assert!(s.d_nodes[d].bonds.iter().all(|&h| s.bonds[h].passive));
    }

    /// The two links of a 2D pattern node, the newest first.
    fn links() -> (
        crate::system::System<crate::system::test_app::TestApp>,
        Vec<crate::model::arena::Id<crate::system::nodes::GNode>>,
        Vec<crate::model::arena::Id<crate::system::nodes::DNode>>,
    ) {
        let (mut s, g, _) = patterned();
        let main = s.main;
        s.initialise_g_node(main, g[4]);
        let links = nodes_of(&s.d_nodes, &s.d_lists, s.partitions[main].system_dimensions);
        (s, g, links)
    }

    /// Slot 107 (0x40f150) gives `true` for the type 63 with no measure, also for a link that the geometry does not
    /// satisfy. The passify of a link with a free 2D pattern node makes no change.
    #[test]
    fn a_link_is_satisfied_with_no_measure_and_does_not_change_in_the_passify() {
        let (s, _, links) = links();
        for &d in &links {
            assert_eq!(
                s.d_satisfied_measure(d),
                crate::system::satisfied::SatisfiedMeasure::Measured
            );
            assert!(s.d_node_satisfied(d));
            let before = (s.d_nodes[d].status, s.d_nodes[d].bonds.map(|h| s.bonds[h].passive));
            s.passify_pattern_2d_link(d);
            assert_eq!(
                (s.d_nodes[d].status, s.d_nodes[d].bonds.map(|h| s.bonds[h].passive)),
                before
            );
        }
    }

    #[test]
    #[should_panic(expected = "the graph 2 (0x5e63a0) of a PATT2D_EQ_LINK")]
    fn the_passify_of_a_link_with_a_fixed_2d_pattern_node_stops() {
        let (mut s, g, links) = links();
        s.g_nodes[g[4]].fixed = crate::system::nodes::FixedState::FIXED;
        s.passify_pattern_2d_link(links[0]);
    }
}
