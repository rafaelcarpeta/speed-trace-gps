//! Native script invocations, aligned marker structs, and guarded title memory helpers.

use pengvin_mod::Host;

use crate::math::{Entity, M3, V3, to_euler};

pub const K_BUILD: u32 = 1_794_606_036;

const N_PLAYER_PED_ID: u64 = 0x6471_F11F_F69D_8A77;
const N_IS_ENTITY_DEAD: u64 = 0x18AF_B445_82A4_E077;
const N_GET_ENTITY_MODEL: u64 = 0x6DEF_2C9A_2589_560C;
const N_GET_ENTITY_COORDS: u64 = 0x6C66_0BB2_5792_A0F9;
const N_GET_ENTITY_SPEED: u64 = 0x5ACC_207E_0494_5AEF;
const N_GET_VEHICLE_PED_IS_USING: u64 = 0xE5D1_5782_9F6B_52FE;
const N_IS_SCREEN_FADED_OUT: u64 = 0x20D0_07B8_0AB8_D37F;
const N_IS_WAYPOINT_ACTIVE: u64 = 0x3954_A11B_DFD4_E440;
const N_GET_WAYPOINT_COORDS: u64 = 0x3C08_78C4_D64C_F2F8;
const N_GET_FRAME_TIME: u64 = 0xEB31_C3C7_A18D_FDD6;
const N_DRAW_LIGHT_WITH_RANGE: u64 = 0xF206_D80B_2D26_1FB3;
const N_GET_GROUND_Z_AND_NORMAL: u64 = 0x9CE6_1954_D5D6_3565;
const N_GET_MODEL_DIMENSIONS: u64 = 0x2FAB_5818_2347_222A;
const N_CREATE_MARKER: u64 = 0x3EE3_A8ED_B00C_611A;
const N_REMOVE_MARKER: u64 = 0xAD5D_E3C4_D6CD_6A2C;

const NOT_ROAD_NATIVES: [u64; 5] = [
    0xA48B_C4EA_8663_0383, // BOAT
    0xB987_4E62_FB53_9C94, // JETSKI
    0x6241_EB3F_464A_92E9, // HELI
    0x5350_7852_9427_C5E3, // PLANE
    0x3E12_0E8B_03F7_3707, // TRAIN
];

#[inline]
fn fc(f: f32) -> u64 {
    u64::from(f.to_bits())
}

#[inline]
fn xy(x: f32, y: f32) -> u64 {
    u64::from(x.to_bits()) | (u64::from(y.to_bits()) << 32)
}

#[repr(C, align(16))]
struct AlignedBuf([u64; 4]);

impl AlignedBuf {
    fn zeroed() -> Self {
        Self([0; 4])
    }
    fn f(&self, idx: usize) -> f32 {
        let word = self.0[idx / 2];
        let bits = if idx.is_multiple_of(2) {
            word as u32
        } else {
            (word >> 32) as u32
        };
        f32::from_bits(bits)
    }
}

// ---------------------------------------------------------------------------
// Guarded title memory helpers
// ---------------------------------------------------------------------------

pub fn game_image_base(host: Host) -> usize {
    if host.title_timestamp() == K_BUILD {
        host.title_base()
    } else {
        0
    }
}

pub fn read_bytes(host: Host, addr: usize, out: &mut [u8]) -> bool {
    if addr < 0x10000 || addr.checked_add(out.len()).is_none() {
        return false;
    }
    host.memory().read(addr, out)
}

pub fn read_u32(host: Host, addr: usize) -> Option<u32> {
    let mut b = [0u8; 4];
    read_bytes(host, addr, &mut b).then(|| u32::from_le_bytes(b))
}

pub fn read_u64(host: Host, addr: usize) -> Option<u64> {
    let mut b = [0u8; 8];
    read_bytes(host, addr, &mut b).then(|| u64::from_le_bytes(b))
}

// ---------------------------------------------------------------------------
// Script natives
// ---------------------------------------------------------------------------

pub fn player_ped_id(host: Host) -> Entity {
    unsafe { host.natives().call::<2>(N_PLAYER_PED_ID, &[]) }
        .map_or(Entity::NONE, |r| Entity { a: r[0], b: r[1] })
}

pub fn is_entity_dead(host: Host, e: Entity) -> bool {
    unsafe { host.natives().call::<1>(N_IS_ENTITY_DEAD, &[e.a, e.b]) }
        .is_some_and(|r| (r[0] & 0xFF) != 0)
}

pub fn entity_model(host: Host, e: Entity) -> u64 {
    unsafe { host.natives().call::<1>(N_GET_ENTITY_MODEL, &[e.a, e.b]) }.map_or(0, |r| r[0])
}

pub fn get_entity_coords(host: Host, e: Entity) -> V3 {
    unsafe { host.natives().call::<2>(N_GET_ENTITY_COORDS, &[e.a, e.b, 0]) }
        .map_or(V3::ZERO, V3::from_cells)
}

pub fn get_entity_speed(host: Host, e: Entity) -> f32 {
    unsafe { host.natives().call::<1>(N_GET_ENTITY_SPEED, &[e.a, e.b]) }
        .map_or(0.0, |r| f32::from_bits(r[0] as u32))
}

pub fn draw_light_with_range(
    host: Host,
    pos: V3,
    r: i32,
    g: i32,
    b: i32,
    range: f32,
    intensity: f32,
) {
    let c = pos.to_cells();
    unsafe {
        host.natives().call_void(
            N_DRAW_LIGHT_WITH_RANGE,
            &[
                c[0],
                c[1],
                r as u64,
                g as u64,
                b as u64,
                fc(range),
                fc(intensity),
            ],
        );
    }
}

pub fn get_vehicle_ped_is_using(host: Host, ped: Entity) -> Entity {
    unsafe {
        host.natives()
            .call::<2>(N_GET_VEHICLE_PED_IS_USING, &[ped.a, ped.b, 0])
    }
    .map_or(Entity::NONE, |r| Entity { a: r[0], b: r[1] })
}

pub fn is_screen_faded_out(host: Host) -> bool {
    unsafe { host.natives().call::<1>(N_IS_SCREEN_FADED_OUT, &[]) }
        .is_some_and(|r| (r[0] & 0xFF) != 0)
}

pub fn is_waypoint_active(host: Host) -> bool {
    unsafe { host.natives().call::<1>(N_IS_WAYPOINT_ACTIVE, &[]) }
        .is_some_and(|r| (r[0] & 0xFF) != 0)
}

pub fn get_waypoint_coords(host: Host) -> V3 {
    unsafe { host.natives().call::<2>(N_GET_WAYPOINT_COORDS, &[]) }
        .map_or(V3::ZERO, V3::from_cells)
}

pub fn get_frame_time(host: Host) -> f32 {
    unsafe { host.natives().call::<1>(N_GET_FRAME_TIME, &[]) }
        .map_or(0.016, |r| f32::from_bits(r[0] as u32))
}

pub fn ground_at(host: Host, x: f32, y: f32, z_from: f32) -> Option<(f32, V3)> {
    let mut bz = AlignedBuf::zeroed();
    let mut bn = AlignedBuf::zeroed();
    let r = unsafe {
        host.natives().call::<1>(
            N_GET_GROUND_Z_AND_NORMAL,
            &[
                xy(x, y),
                fc(z_from),
                (&raw mut bz) as u64,
                (&raw mut bn) as u64,
            ],
        )
    }?;
    if (r[0] & 0xFF) == 0 {
        return None;
    }
    Some((bz.f(0), V3::new(bn.f(0), bn.f(1), bn.f(2))))
}

pub fn model_dims(host: Host, key: u64) -> Option<(V3, V3)> {
    let mut a = AlignedBuf::zeroed();
    let mut b = AlignedBuf::zeroed();
    unsafe {
        host.natives().call_void(
            N_GET_MODEL_DIMENSIONS,
            &[key, (&raw mut a) as u64, (&raw mut b) as u64],
        );
    }
    let mn = V3::new(a.f(0), a.f(1), a.f(2));
    let mx = V3::new(b.f(0), b.f(1), b.f(2));
    ((mx - mn).len() > 0.01).then_some((mn, mx))
}

pub fn is_model_road_vehicle(host: Host, model_key: u64) -> bool {
    for hash in NOT_ROAD_NATIVES {
        let hit = unsafe { host.natives().call::<1>(hash, &[model_key]) }
            .is_some_and(|r| (r[0] & 0xFF) != 0);
        if hit {
            return false;
        }
    }
    true
}

// ---------------------------------------------------------------------------
// Engine race markers (aligned script struct at 8 mod 16)
// ---------------------------------------------------------------------------

#[repr(C, align(16))]
struct MarkerDesc([u64; 4]);

#[repr(C, align(16))]
struct MarkerBuf([u8; 0x80]);

static MARKER_DESC: MarkerDesc = MarkerDesc([0, 0, 0x5BEA_AD65_474B_79D6, 0]);

/// Creates a race chevron marker at `pos`, rotated by `rot`, scaled, and with the given `opacity`.
///
/// `_MODIFY_MARKER` refuses model marker structs, so callers remove the old handle first and
/// create a fresh marker in the same frame via this helper.
#[allow(clippy::too_many_arguments)]
pub fn marker_create(
    host: Host,
    pos: V3,
    rot: M3,
    color: u32,
    scale: f32,
    thick: f32,
    opacity: f32,
) -> i32 {
    let mut buf = MarkerBuf([0u8; 0x80]);
    let s = &mut buf.0[8..]; // 8 mod 16 so +0x18, +0x38, +0x48 are 16-byte aligned

    let desc_ptr = (&raw const MARKER_DESC) as u64;
    s[0x00..0x08].copy_from_slice(&desc_ptr.to_le_bytes());
    let mtype: u32 = 0x0C5B_4035;
    s[0x08..0x0C].copy_from_slice(&mtype.to_le_bytes());

    let write_v4 = |dst: &mut [u8], off: usize, v: V3, w: f32| {
        dst[off..off + 4].copy_from_slice(&v.x.to_le_bytes());
        dst[off + 4..off + 8].copy_from_slice(&v.y.to_le_bytes());
        dst[off + 8..off + 12].copy_from_slice(&v.z.to_le_bytes());
        dst[off + 12..off + 16].copy_from_slice(&w.to_le_bytes());
    };

    write_v4(s, 0x18, pos, 0.0);
    s[0x28..0x2C].copy_from_slice(&color.to_le_bytes());
    write_v4(s, 0x38, to_euler(rot), 0.0);
    write_v4(s, 0x48, V3::new(scale, scale * thick, scale), scale);
    s[0x58..0x5C].copy_from_slice(&opacity.to_le_bytes());

    let s_ptr = s.as_ptr() as u64;
    unsafe { host.natives().call::<1>(N_CREATE_MARKER, &[s_ptr]) }.map_or(0, |r| r[0] as i32)
}

pub fn marker_remove(host: Host, handle: i32) {
    if handle == 0 {
        return;
    }
    unsafe {
        host.natives().call_void(N_REMOVE_MARKER, &[handle as u64]);
    }
}

// ---------------------------------------------------------------------------
// Traffic vehicle probing (resolved at runtime by native name)
// ---------------------------------------------------------------------------

#[derive(Clone, Copy, Debug)]
pub struct TrafficNatives {
    pub closest_vehicle: u64,
    pub does_entity_exist: u64,
    pub available: bool,
    resolved: bool,
}

impl Default for TrafficNatives {
    fn default() -> Self {
        Self {
            closest_vehicle: 0,
            does_entity_exist: 0,
            available: false,
            resolved: false,
        }
    }
}

impl TrafficNatives {
    pub fn resolve(&mut self, host: Host) {
        if self.resolved {
            return;
        }
        self.resolved = true;
        let n = host.natives();
        self.closest_vehicle = n.resolve("GET_CLOSEST_VEHICLE").unwrap_or(0);
        self.does_entity_exist = n.resolve("DOES_ENTITY_EXIST").unwrap_or(0);
        // Best-effort fallback name.
        if self.closest_vehicle == 0 {
            self.closest_vehicle = n.resolve("GET_RANDOM_VEHICLE_IN_SPHERE").unwrap_or(0);
        }
        self.available = self.closest_vehicle != 0;
    }
}

/// Returns the closest vehicle near `pos` within `radius`, or NONE.
/// Signature follows GTA V: (x, y, z, radius, modelHash, flags).
pub fn closest_vehicle_near(
    host: Host,
    nat: &TrafficNatives,
    pos: V3,
    radius: f32,
    model_hash: u64,
    flags: i32,
) -> Entity {
    if nat.closest_vehicle == 0 {
        return Entity::NONE;
    }
    let c = pos.to_cells();
    unsafe {
        host.natives().call::<2>(
            nat.closest_vehicle,
            &[c[0], c[1], fc(radius), model_hash, flags as u64],
        )
    }
    .map_or(Entity::NONE, |r| Entity { a: r[0], b: r[1] })
}

pub fn entity_exists(host: Host, nat: &TrafficNatives, e: Entity) -> bool {
    if !e.valid() {
        return false;
    }
    if nat.does_entity_exist == 0 {
        return true;
    }
    unsafe { host.natives().call::<1>(nat.does_entity_exist, &[e.a, e.b]) }
        .is_some_and(|r| (r[0] & 0xFF) != 0)
}
