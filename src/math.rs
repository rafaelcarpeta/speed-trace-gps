//! 3D vector/matrix math, Euler conversion, and title colour name hashing (JOAAT).

use std::ops::{Add, Mul, Neg, Sub};

pub const K_PI: f32 = std::f32::consts::PI;
pub const K_DEG: f32 = K_PI / 180.0;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Entity {
    pub a: u64,
    pub b: u64,
}

impl Entity {
    pub const NONE: Self = Self { a: 0, b: 0 };

    pub const fn valid(self) -> bool {
        self.a != 0 || self.b != 0
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V3 {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

impl V3 {
    pub const ZERO: Self = Self {
        x: 0.0,
        y: 0.0,
        z: 0.0,
    };

    pub const fn new(x: f32, y: f32, z: f32) -> Self {
        Self { x, y, z }
    }

    pub fn dot(self, o: Self) -> f32 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }

    pub fn cross(self, o: Self) -> Self {
        Self::new(
            self.y * o.z - self.z * o.y,
            self.z * o.x - self.x * o.z,
            self.x * o.y - self.y * o.x,
        )
    }

    pub fn len(self) -> f32 {
        self.dot(self).sqrt()
    }

    pub fn norm(self) -> Self {
        let l = self.len();
        if l > 1e-5 {
            self * (1.0 / l)
        } else {
            Self::ZERO
        }
    }

    pub const fn flat(self) -> Self {
        Self::new(self.x, self.y, 0.0)
    }

    pub fn dist2d(self, o: Self) -> f32 {
        (self - o).flat().len()
    }

    pub fn lerp(self, o: Self, t: f32) -> Self {
        self + (o - self) * t
    }

    pub fn to_cells(self) -> [u64; 2] {
        let c0 = u64::from(self.x.to_bits()) | (u64::from(self.y.to_bits()) << 32);
        let c1 = u64::from(self.z.to_bits());
        [c0, c1]
    }

    pub fn from_cells(c: [u64; 2]) -> Self {
        Self::new(
            f32::from_bits(c[0] as u32),
            f32::from_bits((c[0] >> 32) as u32),
            f32::from_bits(c[1] as u32),
        )
    }
}

impl Add for V3 {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}

impl Sub for V3 {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}

impl Mul<f32> for V3 {
    type Output = Self;
    fn mul(self, k: f32) -> Self {
        Self::new(self.x * k, self.y * k, self.z * k)
    }
}

impl Neg for V3 {
    type Output = Self;
    fn neg(self) -> Self {
        Self::new(-self.x, -self.y, -self.z)
    }
}

/// 3x3 rotation matrix whose columns are the world images of local axes.
#[derive(Clone, Copy, Debug, Default)]
pub struct M3 {
    pub m: [[f32; 3]; 3],
}

impl M3 {
    pub fn cols(a: V3, b: V3, c: V3) -> Self {
        Self {
            m: [[a.x, b.x, c.x], [a.y, b.y, c.y], [a.z, b.z, c.z]],
        }
    }

    pub fn mul(self, o: Self) -> Self {
        let mut r = Self::default();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] =
                    self.m[i][0] * o.m[0][j] + self.m[i][1] * o.m[1][j] + self.m[i][2] * o.m[2][j];
            }
        }
        r
    }

    pub fn transpose(self) -> Self {
        let mut r = Self::default();
        for i in 0..3 {
            for j in 0..3 {
                r.m[i][j] = self.m[j][i];
            }
        }
        r
    }

    pub fn apply(self, v: V3) -> V3 {
        V3::new(
            self.m[0][0] * v.x + self.m[0][1] * v.y + self.m[0][2] * v.z,
            self.m[1][0] * v.x + self.m[1][1] * v.y + self.m[1][2] * v.z,
            self.m[2][0] * v.x + self.m[2][1] * v.y + self.m[2][2] * v.z,
        )
    }
}

/// Euler angles (radians) for a marker's rotation: `R = Rz*Rx*Ry`, as `SET_ENTITY_ROTATION` order 2 builds it.
pub fn to_euler(r: M3) -> V3 {
    let sx = r.m[2][1].clamp(-1.0, 1.0);
    let x = sx.asin();
    if sx.abs() > 0.9999 {
        return V3::new(x, 0.0, r.m[1][0].atan2(r.m[0][0]));
    }
    V3::new(
        x,
        (-r.m[2][0]).atan2(r.m[2][2]),
        (-r.m[0][1]).atan2(r.m[1][1]),
    )
}

pub fn signed_turn(a: V3, b: V3) -> f32 {
    if a.len() < 0.1 || b.len() < 0.1 {
        return 0.0;
    }
    (a.x * b.y - a.y * b.x).atan2(a.dot(b).clamp(-1.0, 1.0))
}

pub fn orientation_for(tip_world: V3, face_world: V3, tip_local: V3, face_local: V3) -> M3 {
    let t = tip_world.norm();
    let f = (face_world - t * face_world.dot(t)).norm();
    let world = M3::cols(t, f, t.cross(f));
    let local = M3::cols(tip_local, face_local, tip_local.cross(face_local));
    world.mul(local.transpose())
}

/// Jenkins one-at-a-time 32-bit lowercase hash (JOAAT).
pub fn joaat(s: &str) -> u32 {
    let mut h = 0u32;
    for b in s.bytes() {
        h = h.wrapping_add(u32::from(b.to_ascii_lowercase()));
        h = h.wrapping_add(h << 10);
        h ^= h >> 6;
    }
    h = h.wrapping_add(h << 3);
    h ^= h >> 11;
    h = h.wrapping_add(h << 15);
    h
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hashes_match_title_constants() {
        assert_eq!(joaat("COLOR_RED"), 0x333F_C632);
    }

    #[test]
    fn euler_roundtrip_rz_rx_ry() {
        let r = orientation_for(
            V3::new(0.0, 1.0, 0.0),
            V3::new(0.0, 0.0, 1.0),
            V3::new(0.0, 0.0, 1.0),
            V3::new(0.0, -1.0, 0.0),
        );
        let e = to_euler(r);
        let (sx, cx) = e.x.sin_cos();
        let (sy, cy) = e.y.sin_cos();
        let (sz, cz) = e.z.sin_cos();
        // R = Rz * Rx * Ry
        let rx = M3 {
            m: [[1.0, 0.0, 0.0], [0.0, cx, -sx], [0.0, sx, cx]],
        };
        let ry = M3 {
            m: [[cy, 0.0, sy], [0.0, 1.0, 0.0], [-sy, 0.0, cy]],
        };
        let rz = M3 {
            m: [[cz, -sz, 0.0], [sz, cz, 0.0], [0.0, 0.0, 1.0]],
        };
        let rebuilt = rz.mul(rx).mul(ry);
        for i in 0..3 {
            for j in 0..3 {
                assert!((rebuilt.m[i][j] - r.m[i][j]).abs() < 1e-4);
            }
        }
    }
}
