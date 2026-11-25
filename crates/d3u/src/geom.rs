//! Plane geometry values: vectors and transforms.

use std::ops::{Add, Mul, Neg, Sub};

/// A vector or a point in the plane.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Vec2 {
    /// The x coordinate
    pub x: f64,
    /// The y coordinate
    pub y: f64,
}

impl Vec2 {
    /// Make a vector from its two coordinates.
    #[must_use]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }

    /// Return the scalar product.
    #[must_use]
    pub fn dot(self, other: Self) -> f64 {
        self.x.mul_add(other.x, self.y * other.y)
    }

    /// Return the z component of the cross product. It is positive if `other` is counterclockwise from `self`.
    #[must_use]
    pub fn cross(self, other: Self) -> f64 {
        self.x.mul_add(other.y, -(self.y * other.x))
    }

    /// Return the length.
    #[must_use]
    pub fn length(self) -> f64 {
        self.x.hypot(self.y)
    }
}

impl Add for Vec2 {
    type Output = Self;
    fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }
}

impl Sub for Vec2 {
    type Output = Self;
    fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y)
    }
}

impl Neg for Vec2 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y)
    }
}

impl Mul<f64> for Vec2 {
    type Output = Self;
    fn mul(self, factor: f64) -> Self {
        Self::new(self.x * factor, self.y * factor)
    }
}

/// A transform of the plane, as the C interface gives it: `double [3][3]`.
///
/// The C interface sends a transform as a pointer to rows of three values (`double (*)[3]`).
/// The convention of rows and columns is not verified yet, thus this type has no
/// operation that depends on it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Transform2(pub [[f64; 3]; 3]);

impl Transform2 {
    /// The transform that changes nothing.
    pub const IDENTITY: Self = Self([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
}

impl Default for Transform2 {
    fn default() -> Self {
        Self::IDENTITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cross_is_positive_counterclockwise() {
        let x = Vec2::new(1.0, 0.0);
        let y = Vec2::new(0.0, 1.0);
        assert!(x.cross(y) > 0.0);
        assert!(y.cross(x) < 0.0);
        assert_eq!(x.dot(y), 0.0);
    }

    #[test]
    fn length_of_three_four_is_five() {
        assert_eq!(Vec2::new(3.0, 4.0).length(), 5.0);
        assert_eq!((Vec2::new(1.0, 2.0) - Vec2::new(1.0, 2.0)).length(), 0.0);
    }
}
