//! `DCM2_replace_midpoint_with_identities(dimension_list, system_dimension_list, global data)` (0x6ee770, decompiled
//! line 623 of `prune_overconstrained`) with the rules of `DCM2_midstar_preprocess` on a midpoint star. Task C.1lw.
//!
//! The function runs only if the MIDSTAR_CEN count of the global data (+92) is more than 0. It pushes the origin
//! MIDPOINT d node (+552) of the star of each MIDSTAR_CEN d node (the type 48) of `system_dimension_list`, from the
//! head. Then it pops the stack. For a MIDPOINT that still has its star (+312), and whose centre star d node (+544)
//! is not passive (slot 106), the five rules come in this sequence, and the first one that gives `true` counts:
//!
//! 1. `end_end_id` (0x6ebf60): the two ends of the star are identical. The star goes, and with a centre line, the
//!    centre gets a COINCIDENT (or with a line end an IDENTICAL) to the first end.
//! 2. `endp_cen_id` (0x6ed530): a point end identical to the centre. The star goes, and the two ends get an
//!    IDENTICAL. The case of two fixed ends that are not coincident stops by name.
//! 3. `endl_cen_coi` (0x6ec070): two line ends, and a COINCIDENT of the centre to a line identical to one end. The
//!    star goes, and the centre gets a COINCIDENT to the other end.
//! 4. `double_star_id` (0x6ec290): a second midpoint star on the same centre with identical ends. The star with
//!    the centre that has fewer active bonds goes (the second one if the counts are equal).
//! 5. `fixed_double_stars_ends` (0x6edd40): a free centre and two fixed point ends. A guard stops where the rule
//!    can act.
//!
//! The result is `true` if a rule counts. Then the rules of `prune_overconstrained` start again at 0x6447d0 with
//! only the byte `[rbp−0x1AD0]` set (the jump at 0x644ba4).
//!
//! Measured with `callgrind` on the 793 `matrix` scenarios of the seeds 0 thru 799: the result is `true` in 122
//! scenarios. Measured with `gdb` in the seed 595 (the first `re_evaluate`): `double_star_id` erases the second
//! star of the two MIDPOINT d nodes on the centre 2 (the three star d nodes, then the star g node).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::nodes_of;
use crate::system::nodes::{DNode, GNode};
use crate::system::type_classes::GComp;
use crate::system::{Partition, System};

/// The type of the centre star d node of a midpoint star (`MIDSTAR_CEN`).
const MIDSTAR_CEN: ConstraintKind = ConstraintKind(48);

impl<F: Application> System<F> {
    /// `DCM2_replace_midpoint_with_identities` (0x6ee770) for the partition `p`. Refer to the module doc. O(m·b) for
    /// m midpoint stars and b bonds of their centres, plus the erases and the makes.
    ///
    /// # Panics
    ///
    /// Where `fixed_double_stars_ends` can act, and for the fixed case of `endp_cen_id` (task B.4).
    pub(crate) fn replace_midpoint_with_identities(&mut self, p: Id<Partition>) -> bool {
        if self.partitions[p].global_data.midstar_centres <= 0 {
            return false;
        }
        let system = self.partitions[p].system_dimensions;
        let mut stack = Vec::new();
        for d in nodes_of(&self.d_nodes, &self.d_lists, system) {
            if self.d_nodes[d].kind != MIDSTAR_CEN {
                continue;
            }
            if let Some(star) = self.star_of_d(d).and_then(|s| self.g_nodes[s].star.as_ref()) {
                stack.push(star.origin);
            }
        }
        let mut count = 0;
        while let Some(midpoint) = stack.pop() {
            let Some(star) = self.d_nodes[midpoint].star else {
                continue;
            };
            if self.d_passive(self.star_d_nodes(star)[2]) {
                continue;
            }
            let acts = self.end_end_id(p, midpoint, star)
                || self.endp_cen_id(p, midpoint, star)
                || self.endl_cen_coi(p, midpoint, star)
                || self.double_star_id(p, star);
            if acts {
                count += 1;
            } else {
                self.guard_fixed_double_stars_ends(star);
            }
        }
        count > 0
    }

    /// The centre of the midpoint star `star`: the g node of the first bond of its centre star d node (+544). O(1).
    fn midstar_centre(&self, star: Id<GNode>) -> Id<GNode> {
        let cen = self.star_d_nodes(star)[2];
        self.bonds[self.d_nodes[cen].bonds[0]].g_node
    }

    /// The new constraint of the rules of the module: `make_constraint(g1, kind, g2, system_dimension_list, null,
    /// null, NOT_SPECIFIED, false, true)` (0x5f12d0), that is 0x5f0ff0 with a5 set: the alignment (slot 258) and the
    /// bond items of the type classes (slot 210). O(1), plus the type classes.
    fn make_midstar_constraint(&mut self, p: Id<Partition>, g1: Id<GNode>, g2: Id<GNode>, kind: ConstraintKind) {
        let system = self.partitions[p].system_dimensions;
        let d = self.make_constraint(g1, g2, kind, system);
        self.set_alignment(d);
        self.update_type_classes_of_new_d(p, d);
    }

    /// `DCM2_midstar_preprocess::end_end_id(star)` (0x6ebf60). O(1), plus the erase and the make.
    ///
    /// If the identity class (+144, more than 0) of the first end (gact) is the class of the second end (goth): the
    /// star goes ([`Self::erase_midpoint_star`]), and with a centre line, `make_constraint(centre, IDENTICAL for a
    /// line end or else COINCIDENT, gact)`. The result is `true`.
    fn end_end_id(&mut self, p: Id<Partition>, midpoint: Id<DNode>, star: Id<GNode>) -> bool {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        let class = self.g_nodes[gact].identity_class;
        if class <= 0 || self.g_nodes[goth].identity_class != class {
            return false;
        }
        let centre = self.midstar_centre(star);
        self.erase_midpoint_star(p, midpoint, star);
        if self.geometry(centre).kind == GeometryKind::LINE {
            if self.geometry(gact).kind == GeometryKind::LINE {
                let system = self.partitions[p].system_dimensions;
                self.make_identical(p, centre, gact, system);
            } else {
                self.make_midstar_constraint(p, centre, gact, ConstraintKind::COINCIDENT);
            }
        }
        true
    }

    /// `DCM2_midstar_preprocess::endp_cen_id(star)` (0x6ed530). O(n + b) in the identicals of the two ends.
    ///
    /// The rule acts if the first end (gact) is a point, the centre has an identity class (+144) more than 0, and
    /// one end has that class. With the fixed sets of the two ends (`fixed_set(null, null)`): if one end has no
    /// fixed set, or if the geometries of the two fixed sets are coincident (`DCM2_geometries_coincident`), the star
    /// goes, and `make_constraint(goth, IDENTICAL, gact)`. The result is `true`.
    ///
    /// # Panics
    ///
    /// For two fixed sets that are not coincident: the rule then sets the status 2 of the centre and of the
    /// MIDPOINT, makes the IDENTICAL d nodes of the centre with the status 2, and marks the COINCIDENT d nodes of the
    /// centre to fixed lines along the bisector (task B.4).
    fn endp_cen_id(&mut self, p: Id<Partition>, midpoint: Id<DNode>, star: Id<GNode>) -> bool {
        let (gact, goth) = (self.gact_node(star), self.goth_node(star));
        if self.geometry(gact).kind != GeometryKind::POINT {
            return false;
        }
        let class = self.g_nodes[self.midstar_centre(star)].identity_class;
        if class <= 0 || (self.g_nodes[gact].identity_class != class && self.g_nodes[goth].identity_class != class) {
            return false;
        }
        let fixed = (self.fixed_set_node(gact, None), self.fixed_set_node(goth, None));
        if let (Some(f1), Some(f2)) = fixed {
            assert!(
                self.nodes_coincident(f1, f2),
                "DCM2_midstar_preprocess::endp_cen_id (0x6ed530) for two fixed ends that are not coincident comes \
                 with task B.4"
            );
        }
        self.erase_midpoint_star(p, midpoint, star);
        let system = self.partitions[p].system_dimensions;
        self.make_identical(p, goth, gact, system);
        true
    }

    /// `DCM2_midstar_preprocess::endl_cen_coi(star)` (0x6ec070). O(b) in the bonds of the centre.
    ///
    /// For a line end gact: the active COINCIDENT bonds of the centre (`store_all_active(6)`, from the top of the
    /// stack) to a line with an identity class (+144) more than 0. The class of gact gives the pair (goth, gact),
    /// the class of goth the pair (gact, goth), and the last such bond of the walk wins. With a pair (a, b), the star
    /// goes, and `make_constraint(centre, COINCIDENT, a)`. The result is `true`.
    fn endl_cen_coi(&mut self, p: Id<Partition>, midpoint: Id<DNode>, star: Id<GNode>) -> bool {
        let gact = self.gact_node(star);
        if self.geometry(gact).kind != GeometryKind::LINE {
            return false;
        }
        let goth = self.goth_node(star);
        let centre = self.midstar_centre(star);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(centre, ConstraintKind::COINCIDENT, None, &mut bonds);
        let mut pair = None;
        for &h in bonds.iter().rev() {
            let line = self.other_node(h);
            let class = self.g_nodes[line].identity_class;
            if self.geometry(line).kind != GeometryKind::LINE || class <= 0 {
                continue;
            }
            if class == self.g_nodes[gact].identity_class {
                pair = Some(goth);
            } else if class == self.g_nodes[goth].identity_class {
                pair = Some(gact);
            }
        }
        let Some(other) = pair else {
            return false;
        };
        self.erase_midpoint_star(p, midpoint, star);
        self.make_midstar_constraint(p, centre, other, ConstraintKind::COINCIDENT);
        true
    }

    /// `DCM2_midstar_preprocess::double_star_id(star)` (0x6ec290). O(b) in the bonds of the centre.
    ///
    /// The active MIDSTAR_CEN bonds of the centre C (`store_all_active(48)`): with only one, the result is `false`.
    /// Else the walk goes from the top of the stack. The other node of each bond is a midpoint star S (slot 133). If
    /// S is not `star`, the ends of the two stars have the same identity classes (+144, more than 0), in one of the
    /// two sequences: then the star whose centre has fewer active bonds (the count +16 of the bond list +168) goes.
    /// With the same count, S goes. The result is `true`.
    fn double_star_id(&mut self, p: Id<Partition>, star: Id<GNode>) -> bool {
        let centre = self.midstar_centre(star);
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(centre, MIDSTAR_CEN, None, &mut bonds);
        if bonds.len() == 1 {
            return false;
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let (c3, c24) = (class(self.gact_node(star)), class(self.goth_node(star)));
        for &h in bonds.iter().rev() {
            let other = self.other_node(h);
            if other == star || c3 <= 0 {
                continue;
            }
            let (c16, c17) = (class(self.gact_node(other)), class(self.goth_node(other)));
            let same = if c3 == c16 {
                c24 > 0 && (c24 == c17 || (c16 == c17 && c16 == c24))
            } else {
                c3 == c17 && c24 > 0 && c16 == c24
            };
            if !same {
                continue;
            }
            let fewer = self.active_bonds(centre).len() < self.active_bonds(self.midstar_centre(other)).len();
            let gone = if fewer { star } else { other };
            let origin = self.g_nodes[gone]
                .star
                .as_ref()
                .expect("a midpoint star has its data")
                .origin;
            self.erase_midpoint_star(p, origin, gone);
            return true;
        }
        false
    }

    /// The guard of `DCM2_midstar_preprocess::fixed_double_stars_ends(star)` (0x6edd40). O(n + b) in the identicals
    /// and the members of the type classes.
    ///
    /// The rule goes on only for a centre with no fixed member (`DCM2_type_class::fixed_member` of the position class,
    /// or `fixed_set` with no class), a point first end, and two ends with a fixed member. Then it makes a bisecting
    /// ray of the two fixed members, and walks the active MIDSTAR_CEN bonds of the centre: a second midpoint star
    /// with a centre star d node that is not passive, a point first end, and two fixed ends gives a second bisecting
    /// ray. The intersection of the two rays gives a new internal point (`DCM2_new_internal_point`), and one such
    /// point gets a COINCIDENT to the centre and the status 14 of the two stars. More points are erased.
    ///
    /// The guard reads the tests before the second bisecting ray. A first version that stopped at the first three
    /// tests stopped 69 models that agree (CAD 23, COMSOL 32, `wide` 12, `api` 2).
    ///
    /// # Panics
    ///
    /// Where the rule gets to the second bisecting ray: task B.4.
    fn guard_fixed_double_stars_ends(&self, star: Id<GNode>) {
        let fixed = |g: Id<GNode>| match self.node_class(g, GComp::POSITION) {
            Some(c) => (self.type_classes.class(c).members.iter()).any(|&m| self.fixed_set_node(m, None).is_some()),
            None => self.fixed_set_node(g, None).is_some(),
        };
        let centre = self.midstar_centre(star);
        let fixed_point_ends = |s: Id<GNode>| {
            let (a, o) = (self.gact_node(s), self.goth_node(s));
            self.geometry(a).kind == GeometryKind::POINT && fixed(a) && fixed(o)
        };
        if fixed(centre) || !fixed_point_ends(star) {
            return;
        }
        let mut bonds = Vec::new();
        self.store_active_bonds_of_kind(centre, MIDSTAR_CEN, None, &mut bonds);
        let goes_on = bonds.iter().any(|&h| {
            let other = self.other_node(h);
            other != star
                && self.g_nodes[other].star.is_some()
                && !self.d_passive(self.bonds[h].d_node)
                && !self.d_passive(self.star_d_nodes(other)[2])
                && fixed_point_ends(other)
        });
        assert!(
            !goes_on,
            "DCM2_midstar_preprocess::fixed_double_stars_ends (0x6edd40) for two fixed ends comes with task B.4"
        );
    }
}
