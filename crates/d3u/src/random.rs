//! The random number generator: `DCubed::dcm2::common::v1::random_generator` in the original library.
//!
//! The algorithm is the "Ran" generator of Numerical Recipes, 3rd edition: a 64-bit linear
//! congruential generator, a 64-bit xorshift, and a multiply-with-carry generator.
//! The constants agree with `random_int64` (0xb68d50) and `set_seed` (0xb68de0).
//!
//! Each `DCM2_manager_globals` holds one generator at byte 312. Its constructor (0x5a6ba0) gives the
//! seed 1. An evaluation does not set the seed again, thus a draw depends on all the draws before it
//! in the same manager. Only `DCM2_seed_randomiser` (0x2adcb0) sets a different seed.

/// The multiplier of the linear congruential part.
const LCG_MULTIPLIER: u64 = 0x27BB_2EE6_87B0_B0FD;
/// The increment of the linear congruential part.
const LCG_INCREMENT: u64 = 0x61C8_8646_80B5_83BF;
/// The initial value of the xorshift part. `set_seed` also uses it as a mask on the seed.
const XORSHIFT_START: u64 = 0x38EC_AC5F_B325_1641;
/// The multiplier of the multiply-with-carry part.
const MWC_MULTIPLIER: u64 = 4_294_957_665;
/// The factor that changes a 64-bit integer into a value in `[0, 1]`: 2^-64.
const UNIT_SCALE: f64 = 5.421_010_862_427_522e-20;

/// The seed that `DCM2_manager_globals` gives to its generator (constructor 0x5a6ba0).
pub const MANAGER_SEED: u32 = 1;

/// The state of the generator: three 64-bit words.
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Ran {
    /// The linear congruential word (byte offset 0)
    u: u64,
    /// The xorshift word (byte offset 8)
    v: u64,
    /// The multiply-with-carry word (byte offset 16)
    w: u64,
}

impl Ran {
    /// Make a generator with a seed: the constructor of `random_generator` (0xb68e30).
    #[must_use]
    pub fn new(seed: u32) -> Self {
        let mut ran = Self { u: 0, v: 0, w: 0 };
        ran.set_seed(seed);
        ran
    }

    /// Make a generator from the three words of the object of the original, in the order of their offsets 0, 8, and
    /// 16.
    #[must_use]
    pub const fn from_words(words: [u64; 3]) -> Self {
        let [u, v, w] = words;
        Self { u, v, w }
    }

    /// Return the three words of the generator in the order of their offsets 0, 8, and 16 in the object of the
    /// original.
    #[must_use]
    pub const fn words(&self) -> [u64; 3] {
        [self.u, self.v, self.w]
    }

    /// Set the seed: `random_generator::set_seed` (0xb68de0).
    ///
    /// The function sets the three words from the seed, and does three steps to mix them.
    pub fn set_seed(&mut self, seed: u32) {
        self.v = XORSHIFT_START;
        self.u = u64::from(seed) ^ XORSHIFT_START;
        self.w = 1;
        self.next_u64();
        self.v = self.u;
        self.next_u64();
        self.w = self.v;
        self.next_u64();
    }

    /// Return the next 64-bit value: `random_generator::random_int64` (0xb68d50).
    pub fn next_u64(&mut self) -> u64 {
        self.u = self.u.wrapping_mul(LCG_MULTIPLIER).wrapping_add(LCG_INCREMENT);
        self.v ^= self.v >> 17;
        self.v ^= self.v << 31;
        self.v ^= self.v >> 8;
        self.w = MWC_MULTIPLIER
            .wrapping_mul(self.w & 0xFFFF_FFFF)
            .wrapping_add(self.w >> 32);
        let mut x = self.u ^ (self.u << 21);
        x ^= x >> 35;
        x ^= x << 4;
        x.wrapping_add(self.v) ^ self.w
    }

    /// Return the low 32 bits of the next 64-bit value: `random_generator::random_int32` (0xb68e50).
    pub fn next_u32(&mut self) -> u32 {
        self.next_u64() as u32
    }

    /// Return the next value in `[0, 1]`: `random_generator::random_double` (0xb68e60).
    ///
    /// The function changes the 64-bit value to the nearest `f64`, then multiplies by 2^-64.
    /// Thus the result can be exactly 1.0.
    pub fn next_f64(&mut self) -> f64 {
        self.next_u64() as f64 * UNIT_SCALE
    }

    /// Return an index in `[0, n)` for `n > 0`: `DCM2_rand(int, DCM2_manager_globals*)` (0x730b70).
    ///
    /// The function truncates `n * r` to an integer, then gives the remainder by `n`.
    /// The remainder changes the result `n` to 0 when `r` is 1.0.
    ///
    /// # Panics
    ///
    /// If `n` is zero or negative.
    pub fn below(&mut self, n: i32) -> i32 {
        assert!(n > 0, "the bound of DCM2_rand must be positive, but the bound is {n}");
        let r = self.next_f64();
        // `n * r` is in [0, n], thus the truncation to i32 cannot saturate.
        let k = (f64::from(n) * r) as i32;
        k % n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_same_seed_gives_the_same_sequence() {
        let mut a = Ran::new(MANAGER_SEED);
        let mut b = Ran::new(MANAGER_SEED);
        let first: Vec<u64> = (0..8).map(|_| a.next_u64()).collect();
        let second: Vec<u64> = (0..8).map(|_| b.next_u64()).collect();
        assert_eq!(first, second);
        assert_ne!(Ran::new(2).next_u64(), Ran::new(MANAGER_SEED).next_u64());
    }

    #[test]
    fn set_seed_starts_the_sequence_again() {
        let mut a = Ran::new(7);
        let start = a.clone();
        a.next_u64();
        a.set_seed(7);
        assert_eq!(a, start);
    }

    #[test]
    fn values_are_in_their_ranges() {
        let mut ran = Ran::new(MANAGER_SEED);
        for _ in 0..1000 {
            let r = ran.next_f64();
            assert!((0.0..=1.0).contains(&r));
            let k = ran.below(900);
            assert!((0..900).contains(&k));
        }
        let mut a = Ran::new(3);
        let mut b = Ran::new(3);
        assert_eq!(u64::from(a.next_u32()), b.next_u64() & 0xFFFF_FFFF);
    }
}
