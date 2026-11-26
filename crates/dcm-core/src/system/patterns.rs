//! The entries of patterns, relative transforms, and copies: the pattern nodes, the 2D pattern nodes, the relative
//! transform nodes, and the copy nodes.
//!
//! The port has no patterns yet (task B.4). Each entry stops with a panic that names the C function and its address.
//! The notes give the subsystem in section 47, from 47.9.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::GNode;
use crate::model::arena::Id;

/// Stop at an entry of the pattern subsystem that has no port.
#[cold]
#[track_caller]
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the patterns, relative transforms, and copies comes with task B.4")
}

impl<F: Application> System<F> {
    /// `DCM_add_pattern(ds, ap, g)` (0x39a8a0): a linear or a circular pattern of the reference `g`,
    /// `DCM2_idimension_system::add_pattern` (0x640fb0).
    ///
    /// # Panics
    ///
    /// Always: the port has no patterns yet (task B.4).
    pub fn add_pattern(&mut self, ap: AppPtr, g: Id<GNode>) -> ! {
        let _ = (ap, g);
        not_ported("DCM_add_pattern", 0x39_a8a0)
    }

    /// `DCM_add_pattern_2d(ds, ap, g1, g2)` (0x39a8b0): a 2D pattern of the references `g1` and `g2`,
    /// `DCM2_idimension_system::add_patt2d` (0x641030).
    ///
    /// # Panics
    ///
    /// Always: the port has no patterns yet (task B.4).
    pub fn add_pattern_2d(&mut self, ap: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> ! {
        let _ = (ap, g1, g2);
        not_ported("DCM_add_pattern_2d", 0x39_a8b0)
    }

    /// `DCM_add_relative_transform(ds, ap)` (0x39a6d0): a relative transform node,
    /// `DCM2_idimension_system::add_relative_transform` (0x94d2f0).
    ///
    /// # Panics
    ///
    /// Always: the port has no relative transforms yet (task B.4).
    pub fn add_relative_transform(&mut self, ap: AppPtr) -> ! {
        let _ = ap;
        not_ported("DCM_add_relative_transform", 0x39_a6d0)
    }

    /// `DCM_add_copy_g(ds, ap, g)` (0x39a6b0): a copy of the geometry `g`, `DCM2_idimension_system::add_copy_g`
    /// (0x31d970).
    ///
    /// # Panics
    ///
    /// Always: the port has no copies yet (task B.4).
    pub fn add_copy_g(&mut self, ap: AppPtr, g: Id<GNode>) -> ! {
        let _ = (ap, g);
        not_ported("DCM_add_copy_g", 0x39_a6b0)
    }
}
