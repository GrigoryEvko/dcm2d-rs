//! `DCM2_scalable_freedoms` (vtable 0xd99160, constructor 0x956ac0): the scale freedoms that the fixed ends of the
//! required d nodes leave to a subdiagram. `DCM2_subdiagram::correct_fix_scaling_freedom()` (0xab0e50) adds the fixed
//! end of each bond, and the state of the object then tells if the fixed ends fix the scale.
//!
//! The object holds a state (+56), a position (+16), a direction (+32), and a value (+48). Each call of `add(type,
//! position, direction, value)` (0x956ec0) changes the state by the state and the type, as the table of the function
//! gives. The states 0 to 9 are the same values as the scalable geometry types of `scalable_geometry_type`
//! (0x956be0): 1 a scalar value, 2 a direction, 3 a direction and a value, 4 a position, 5 a position and a value, 6 a
//! line, 7 a line and a value, 8 a fixed point of the scale, and 9 a fixed scale.
//!
//! `correct_fix_scaling_freedom` reads only the state. The value has no reader in this function.

use d3u::geom::Vec2;

/// The states that keep a scale freedom, as the bits of 0x155 that `correct_fix_scaling_freedom` (0xab1350) reads:
/// the states 0, 2, 4, 6, and 8.
pub const FREE_SCALE_STATES: u32 = 0x155;

/// The types of `add` that write the value at the state 0 (the bits of 682 = 0x2AA): 1, 3, 5, 7, and 9.
const VALUE_TYPES: u32 = 0x2AA;

/// The types of `add` at the state 8 that compare the position (the bits of 0x110): 4 and 8.
const POSITION_TYPES: u32 = 0x110;

/// A ray of `DCM2_ray_2d`: the position (+32) and the direction (+48).
#[derive(Clone, Copy, Debug)]
struct Ray {
    /// The position (+32)
    position: Vec2,
    /// The direction (+48)
    direction: Vec2,
}

impl Ray {
    /// `DCM2_ray_2d::distance_to_vec(p)` (0x567390): |(p − position) × direction|. O(1).
    fn distance_to_vec(self, p: Vec2) -> f64 {
        (p - self.position).cross(self.direction).abs()
    }

    /// `DCM2_ray_2d::intersects(globals, other, &point, null)` (0x567160) with the angular resolution A (manager
    /// globals +96). O(1).
    ///
    /// With c the cross product of the two directions, the rays do not intersect if |c| ≤ A. Else the point is
    /// `position + ((other.position − position) × (other.direction / c))·direction`, and the result is `true`.
    fn intersects(self, angular: f64, other: Self) -> Option<Vec2> {
        let c = self.direction.cross(other.direction);
        if c.abs() <= angular {
            return None;
        }
        let scaled = Vec2::new(other.direction.x / c, other.direction.y / c);
        let t = (other.position - self.position).cross(scaled);
        Some(self.position + Vec2::new(t * self.direction.x, t * self.direction.y))
    }
}

/// `DCM2_scalable_freedoms` (0x40 bytes): the state machine of the scale freedoms of a subdiagram.
#[derive(Clone, Copy, Debug)]
pub struct ScalableFreedoms {
    /// The linear resolution L (manager globals +88)
    linear: f64,
    /// The angular resolution A (manager globals +96)
    angular: f64,
    /// The position (+16)
    pub position: Vec2,
    /// The direction (+32)
    pub direction: Vec2,
    /// The value (+48)
    pub value: f64,
    /// The state (+56)
    pub state: u32,
}

impl ScalableFreedoms {
    /// `DCM2_scalable_freedoms(globals)` (0x956ac0): the state 0, a zero position and direction, and the value 0.0,
    /// with the resolutions L and A of the manager globals. O(1).
    #[must_use]
    pub const fn new(linear: f64, angular: f64) -> Self {
        Self {
            linear,
            angular,
            position: Vec2::ZERO,
            direction: Vec2::ZERO,
            value: 0.0,
            state: 0,
        }
    }

    /// `true` if the state keeps a scale freedom: a state of 8 or less in the bits of [`FREE_SCALE_STATES`]. O(1).
    #[must_use]
    pub const fn scale_free(&self) -> bool {
        self.state <= 8 && (FREE_SCALE_STATES >> self.state) & 1 != 0
    }

    /// `DCM2_scalable_freedoms::add(type, position, direction, value)` (0x956ec0). The result is `false` for a type
    /// that the present state does not accept. O(1).
    ///
    /// The slot 0 of the vtable (`allowed_scaling_direction`, 0x4ff150) gives 1 for this class, thus the calls of
    /// the slot in the states 6 and 8 change nothing.
    pub fn add(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        match self.state {
            0 => self.add_to_empty(kind, position, direction, value),
            1 => self.add_to_value(kind, position, direction, value),
            2 => self.add_to_direction(kind, position, direction, value),
            3 => self.add_to_direction_value(kind, position, direction, value),
            4 => self.add_to_position(kind, position, direction, value),
            5 => self.add_to_position_value(kind, position, direction),
            6 => self.add_to_line(kind, position, direction, value),
            7 => self.add_to_line_value(kind, position, direction),
            8 => self.add_to_fixed_point(kind, position, direction, value),
            _ => false,
        }
    }

    /// Write the state, and the position, the direction, and the value of the arguments that are `Some`. O(1).
    fn set(&mut self, state: u32, position: Option<Vec2>, direction: Option<Vec2>, value: Option<f64>) -> bool {
        self.state = state;
        if let Some(p) = position {
            self.position = p;
        }
        if let Some(d) = direction {
            self.direction = d;
        }
        if let Some(v) = value {
            self.value = v;
        }
        true
    }

    /// The state 0: the state becomes the type. The types 2, 3, and 6 to 9 write the direction, the types from 4
    /// write the position, and the types 1, 3, 5, 7, and 9 write the value.
    fn add_to_empty(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        self.state = kind;
        if (2..=3).contains(&kind) || (6..=9).contains(&kind) {
            self.direction = direction;
        }
        if kind > 3 {
            self.position = position;
        }
        if kind <= 9 && (VALUE_TYPES >> kind) & 1 != 0 {
            self.value = value;
        }
        kind != 0
    }

    /// The state 1 (a value).
    fn add_to_value(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        match kind {
            2 => self.set(3, None, Some(direction), None),
            3 => self.set(3, None, None, None),
            4 | 5 => self.set(5, Some(position), None, None),
            6 => self.set(7, Some(position), Some(direction), None),
            7 => self.set(7, Some(position), Some(direction), Some(value)),
            8 => self.set(9, Some(position), Some(direction), None),
            9 => self.set(9, Some(position), Some(direction), Some(value)),
            _ => false,
        }
    }

    /// The state 2 (a direction).
    fn add_to_direction(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        match kind {
            1 | 3 => self.set(3, None, None, Some(value)),
            4 | 8 => self.set(8, Some(position), None, None),
            5 | 9 => self.set(9, Some(position), None, Some(value)),
            6 => self.set(6, Some(position), Some(direction), None),
            7 => self.set(7, Some(position), Some(direction), Some(value)),
            _ => false,
        }
    }

    /// The state 3 (a direction and a value).
    fn add_to_direction_value(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        match kind {
            4 | 5 | 8 => self.set(9, Some(position), None, None),
            6 => self.set(7, Some(position), Some(direction), None),
            7 => self.set(7, Some(position), Some(direction), Some(value)),
            9 => self.set(9, Some(position), None, Some(value)),
            _ => false,
        }
    }

    /// The state 4 (a position).
    fn add_to_position(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        match kind {
            1 => self.set(5, None, None, Some(value)),
            2 | 8 => self.set(8, None, Some(direction), None),
            3 | 7 => self.set(9, None, Some(direction), Some(value)),
            4 | 5 => {
                // The distance to the position: a distance of L or more fixes the scale along the normal of the
                // difference (`normal`, 0xb801c0, is `D3U_vec2::normalised`).
                let d = position - self.position;
                let length = d.length();
                if self.linear <= length {
                    self.set(9, None, Some(d.normalised()), Some(length))
                } else if kind == 5 {
                    self.set(5, None, None, Some(value))
                } else {
                    false
                }
            }
            6 => {
                self.direction = direction;
                let distance = Ray { position, direction }.distance_to_vec(self.position);
                if self.linear <= distance {
                    self.set(9, None, None, Some(distance))
                } else {
                    self.set(8, None, None, None)
                }
            }
            9 => self.set(9, None, None, None),
            _ => false,
        }
    }

    /// The state 5 (a position and a value).
    fn add_to_position_value(&mut self, kind: u32, position: Vec2, direction: Vec2) -> bool {
        match kind {
            2 | 3 | 6 | 7 => self.set(9, None, Some(direction), None),
            4 | 5 => {
                let d = position - self.position;
                if self.linear <= d.length() {
                    self.set(9, None, Some(d.normalised()), None)
                } else {
                    false
                }
            }
            8 => self.set(8, None, Some(direction), None),
            9 => self.set(9, None, None, None),
            _ => false,
        }
    }

    /// The state 6 (a line).
    fn add_to_line(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        let old = Ray {
            position: self.position,
            direction: self.direction,
        };
        let new = Ray { position, direction };
        match kind {
            1 | 3 => self.set(3, None, None, Some(value)),
            4 => {
                self.position = position;
                let distance = old.distance_to_vec(position);
                if self.linear <= distance {
                    self.set(9, None, None, Some(distance))
                } else {
                    self.set(8, None, None, None)
                }
            }
            5 => self.set(9, Some(position), None, Some(value)),
            6 => {
                if let Some(point) = old.intersects(self.angular, new) {
                    self.set(8, Some(point), None, Some(1.0))
                } else {
                    let distance = old.distance_to_vec(position);
                    self.set(7, None, None, Some(distance))
                }
            }
            7 => {
                self.value = value;
                match old.intersects(self.angular, new) {
                    Some(point) => self.set(9, Some(point), None, None),
                    None => self.set(7, None, None, None),
                }
            }
            8 => self.set(8, Some(position), None, None),
            9 => self.set(9, Some(position), None, None),
            _ => false,
        }
    }

    /// The state 7 (a line and a value).
    fn add_to_line_value(&mut self, kind: u32, position: Vec2, direction: Vec2) -> bool {
        match kind {
            4 | 5 | 8 | 9 => self.set(9, Some(position), None, None),
            6 | 7 => {
                let old = Ray {
                    position: self.position,
                    direction: self.direction,
                };
                match old.intersects(self.angular, Ray { position, direction }) {
                    Some(point) => self.set(9, Some(point), None, None),
                    None => false,
                }
            }
            _ => false,
        }
    }

    /// The state 8 (a fixed point of the scale).
    fn add_to_fixed_point(&mut self, kind: u32, position: Vec2, direction: Vec2, value: f64) -> bool {
        if kind > 9 {
            return false;
        }
        if (VALUE_TYPES >> kind) & 1 != 0 {
            return self.set(9, None, None, Some(value));
        }
        if (POSITION_TYPES >> kind) & 1 != 0 {
            // `DCM2_vec_2d::identical` (0xb7fe50): L > |p − q|.
            let length = (self.position - position).length();
            if self.linear > length {
                return false;
            }
            return self.set(9, None, None, Some(length));
        }
        if kind == 6 {
            let distance = Ray { position, direction }.distance_to_vec(self.position);
            if distance > self.linear {
                return self.set(9, None, None, Some(distance));
            }
        }
        false
    }
}

/// `DCM2_g_component::has_gm_value()` (0x562c00): `true` if the component has a position (slot 169 of the geometry).
/// O(1).
#[must_use]
pub const fn has_gm_value(component: i32) -> bool {
    let bit_9 = component & 0x200 != 0;
    match component {
        4353 | 16513 | 16385 | 8192 | 8193 | 8321 | 16417 | 16449 | 647 | 512..=514 | 519 | 520 | 1024 | 1025 => true,
        128 | 2048 | 2073 | 0x3_0040 | 0x3_0000 | 0x3_0020 | 0x8000 | 0x4_0000 | 0x8_0000 | 0..=2 => false,
        4 | 6 | 8 | 9 | 16 | 32 | 64 => false,
        _ => bit_9,
    }
}

/// `DCM2_scalable_freedoms::scalable_geometry_type(component, flag)` (0x956be0): the type of `add` for a component.
/// `flag` is the geometry type 16 of the end. O(1).
#[must_use]
pub const fn scalable_geometry_type(component: i32, flag: bool) -> u32 {
    match component {
        512 | 520 => 4,
        513 | 0x3_0000 | 0x3_0040 => 8,
        514 => 5,
        1024 | 1025 => 6,
        519 | 4481 | 16385 | 16417 | 16449 | 16513 | 0x3_0020 | 647 | 4097 | 4353 | 8193 | 8321 => 9,
        1 => 2,
        2 | 4 => 1,
        8 if flag => 3,
        9 => 3,
        _ => 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The resolutions L and A of the tests.
    fn freedoms() -> ScalableFreedoms {
        ScalableFreedoms::new(1.0e-8, 1.0e-11)
    }

    #[test]
    fn two_fixed_points_at_a_distance_fix_the_scale() {
        let mut f = freedoms();
        assert!(f.add(4, Vec2::new(0.0, 0.0), Vec2::ZERO, 0.0));
        assert_eq!(f.state, 4);
        assert!(f.scale_free());
        assert!(f.add(4, Vec2::new(3.0, 4.0), Vec2::ZERO, 0.0));
        assert_eq!(f.state, 9);
        assert_eq!(f.value, 5.0);
        assert!(!f.scale_free());
    }

    #[test]
    fn two_coincident_fixed_points_keep_the_state() {
        let mut f = freedoms();
        let _ = f.add(4, Vec2::new(1.0, 1.0), Vec2::ZERO, 0.0);
        assert!(!f.add(4, Vec2::new(1.0, 1.0), Vec2::ZERO, 0.0));
        assert_eq!(f.state, 4);
    }

    #[test]
    fn two_lines_that_intersect_give_a_fixed_point() {
        let mut f = freedoms();
        let _ = f.add(6, Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0), 0.0);
        let _ = f.add(6, Vec2::new(2.0, 0.0), Vec2::new(0.0, 1.0), 0.0);
        assert_eq!(f.state, 8);
        assert_eq!(f.position, Vec2::new(2.0, 1.0));
        assert!(f.scale_free());
    }

    #[test]
    fn two_parallel_lines_give_a_line_and_a_value() {
        let mut f = freedoms();
        let _ = f.add(6, Vec2::new(0.0, 1.0), Vec2::new(1.0, 0.0), 0.0);
        let _ = f.add(6, Vec2::new(5.0, 3.0), Vec2::new(1.0, 0.0), 0.0);
        assert_eq!(f.state, 7);
        assert_eq!(f.value, 2.0);
        assert!(!f.scale_free());
    }

    #[test]
    fn a_state_9_accepts_no_type() {
        let mut f = freedoms();
        f.state = 9;
        assert!(!f.add(4, Vec2::ZERO, Vec2::ZERO, 0.0));
        assert_eq!(f.state, 9);
    }

    #[test]
    fn the_components_of_a_point_and_a_line() {
        assert!(has_gm_value(512) && has_gm_value(1025) && !has_gm_value(1) && !has_gm_value(2));
        assert_eq!(scalable_geometry_type(512, false), 4);
        assert_eq!(scalable_geometry_type(1025, false), 6);
        assert_eq!(scalable_geometry_type(1, false), 2);
        assert_eq!(scalable_geometry_type(8, true), 3);
        assert_eq!(scalable_geometry_type(8, false), 0);
    }
}
