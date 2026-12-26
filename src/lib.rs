//! GPS HUD (GpsArrows) — native PengVIn ABI v1 Linux mod in pure Rust.
//!
//! Places glowing 3D race chevrons on the road and floating turn signs before
//! sharp turns and keep left/right splits along the minimap's own GPS route.
//! Press F7 (configurable in the Mod Menu or `GpsArrows.ini`) to toggle.

mod math;
mod natives;
mod settings;

use std::fs;
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::path::PathBuf;
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant, SystemTime};

use pengvin_mod::actions::{ActionId, KeyChord};
use pengvin_mod::config::ConfigId;
use pengvin_mod::input::VK_F7;
use pengvin_mod::overlay::Overlay;
use pengvin_mod::{Host, LogLevel, NativeMod, declare_mod};

use crate::math::{Entity, K_DEG, M3, V3, joaat, orientation_for, signed_turn};
use crate::natives::{
    draw_light_with_range, entity_model, game_image_base, get_entity_coords, get_entity_speed,
    get_frame_time, get_vehicle_ped_is_using, get_waypoint_coords, ground_at, is_entity_dead,
    is_model_road_vehicle, is_screen_faded_out, is_waypoint_active, marker_create, marker_remove,
    model_dims, player_ped_id, read_bytes, read_u32, read_u64,
};
use crate::settings::{
    COLOR_LABELS, COLOR_NAMES, DEFAULT_INI, Settings, color_index_of, format_float_compact,
    ini_mtime, ini_write, load_settings,
};

// ---------------------------------------------------------------------------
// GPS manager layout (build 1.0.2.1)
// ---------------------------------------------------------------------------

const K_GPS_MGR_RVA: usize = 0x7BC_7E88;
const K_GPS_SLOT_SIZE: usize = 0x2FB90;
const K_GPS_SLOTS: usize = 8;
const K_GPS_MAX_POINTS: usize = (0x2F990 - 0x90) / 16;
const K_MARKER_MODEL_KEY: u64 = 0xCD94_10AF_4AF8_A0C9; // prop_am_ic_cr_arrow_1

const TOAST_HOLD_SECS: f32 = 1.6;
const TOAST_FADE_SECS: f32 = 0.6;

// ---------------------------------------------------------------------------
// Data structures
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct ModelInfo {
    key: u64,
    tip: V3,
    face: V3,
    ready: bool,
    mn: V3,
    mx: V3,
}

impl Default for ModelInfo {
    fn default() -> Self {
        Self {
            key: 0,
            tip: V3::new(0.0, 0.0, 1.0),
            face: V3::new(0.0, -1.0, 0.0),
            ready: false,
            mn: V3::ZERO,
            mx: V3::ZERO,
        }
    }
}

impl ModelInfo {
    fn anchor(&self) -> V3 {
        (self.mn + self.mx) * 0.5
    }
}

#[derive(Clone, Debug, Default)]
struct Route {
    pts: Vec<V3>,
    cum: Vec<f32>,
    length: f32,
    ends_at_dest: bool,
    from_gps: bool,
    to_waypoint: bool,
    dest: V3,
    id: i32,
}

impl Route {
    fn point_at(&self, s: f32) -> V3 {
        if self.pts.is_empty() {
            return V3::ZERO;
        }
        if s <= 0.0 {
            return self.pts[0];
        }
        if s >= self.length {
            return *self.pts.last().unwrap();
        }
        let mut lo = 0usize;
        let mut hi = self.cum.len() - 1;
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if self.cum[mid] <= s {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let seg = self.cum[hi] - self.cum[lo];
        let t = if seg > 1e-4 {
            (s - self.cum[lo]) / seg
        } else {
            0.0
        };
        self.pts[lo].lerp(self.pts[hi], t)
    }

    fn heading_at(&self, s: f32) -> V3 {
        (self.point_at(s + 1.5) - self.point_at(s - 1.5))
            .flat()
            .norm()
    }

    fn segment_at(&self, s: f32) -> usize {
        if self.cum.len() < 2 || s <= 0.0 {
            return 0;
        }
        let i = self.cum.partition_point(|&v| v <= s);
        if i == 0 {
            0
        } else {
            (i - 1).min(self.cum.len() - 2)
        }
    }

    fn project(&self, p: V3, s_from: f32, s_to: f32) -> (f32, f32) {
        if self.pts.len() < 2 {
            return (0.0, 1e30);
        }
        let mut best = 1e30f32;
        let mut out_s = 0.0f32;
        let mut out_off = 1e30f32;
        let q = p.flat();
        let first = if s_from > 0.0 {
            self.segment_at(s_from)
        } else {
            0
        };
        let last = if s_to < self.length {
            self.segment_at(s_to) + 1
        } else {
            self.pts.len() - 1
        };
        let limit = last.min(self.pts.len() - 1);
        for i in first..limit {
            let a = self.pts[i].flat();
            let b = self.pts[i + 1].flat();
            let ab = b - a;
            let l = ab.len();
            let t = if l > 1e-3 {
                ((q - a).dot(ab) / (l * l)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let d = (q - (a + ab * t)).len();
            let z = self.pts[i].z + (self.pts[i + 1].z - self.pts[i].z) * t;
            let score = d + ((p.z - z).abs() - 4.0).max(0.0);
            if score < best {
                best = score;
                out_off = d;
                out_s = self.cum[i] + l * t;
            }
        }
        (out_s, out_off)
    }
}

#[derive(Clone, Copy)]
struct GpsInstruction {
    at: V3,
    code: i32,
    side: i32,
}

#[derive(Clone, Copy)]
struct Turn {
    s: f32,
    dir: i32,
    incoming: V3,
    from: f32,
    to: f32,
    keep: bool,
}

#[derive(Clone, Copy)]
struct Placement {
    road: V3,
    pos: V3,
    up: V3,
    rot: M3,
    fwd: V3,
    s: f32,
    posed: bool,
    alpha: i32,
    fade: f32,
    leaving: bool,
    dir: i32,
    keep: bool,
    marker: i32,
    scale: f32,
    opacity: f32,
    thick: f32,
    color: u32,
}

impl Default for Placement {
    fn default() -> Self {
        Self {
            road: V3::ZERO,
            pos: V3::ZERO,
            up: V3::new(0.0, 0.0, 1.0),
            rot: M3::default(),
            fwd: V3::ZERO,
            s: 0.0,
            posed: false,
            alpha: -1,
            fade: 0.0,
            leaving: false,
            dir: 0,
            keep: false,
            marker: 0,
            scale: 1.0,
            opacity: 1.0,
            thick: 1.0,
            color: 0,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SpeedClass {
    Brake,
    Coast,
    Fast,
}

#[derive(Clone)]
struct OverlayState {
    debug_line: Option<String>,
    toast_text: String,
    toast_on: bool,
    toast_at: Option<Instant>,
}

impl Default for OverlayState {
    fn default() -> Self {
        Self {
            debug_line: None,
            toast_text: String::new(),
            toast_on: true,
            toast_at: None,
        }
    }
}

/// Discrete 8-step fade for engine markers (markers are recreated at each step, not every frame).
#[inline]
fn marker_fade_step(fade: f32) -> i32 {
    (fade.clamp(0.0, 1.0) * 8.0).round() as i32
}

// ---------------------------------------------------------------------------
// Core GPS HUD runtime engine (script-thread state)
// ---------------------------------------------------------------------------

struct GpsEngine {
    host: Host,
    dir: PathBuf,
    s: Settings,
    ini_mtime: Option<SystemTime>,
    custom_waypoint_color: Option<String>,
    custom_mission_color: Option<String>,
    marker_model: ModelInfo,
    marker_color: u32,

    live_markers: Vec<i32>,
    markers_dirty: bool,
    markers_saved_at: Instant,
    places: Vec<Placement>,
    signs: Vec<Placement>,

    route: Route,
    route_id: i32,
    s0: f32,
    s0_route: i32,
    back_at: Option<Instant>,
    spacing: f32,
    speed_extra: f32,
    speed_smooth: f32,
    status: String,

    gps_instr: Vec<GpsInstruction>,
    gps_instr_ok: bool,
    gps_sig: u64,
    gps_slot: i32,
    gps_slots_ptr: usize,
    gps_slots_at: Instant,
    gps_scan_at: Instant,
    gps_read_at: Instant,
    gps_miss_logged: bool,

    last_vehicle_model: u64,
    last_vehicle_road: bool,

    // Speed-trace profile cache (geometry-based).
    speed_profile: Vec<f32>,
    speed_profile_route: i32,
    speed_profile_sig: u64,
    speed_profile_ds: f32,

    started: bool,
    needs_refresh: bool,
    last_ini_check: Instant,
    last_debug_log: Instant,
    frame_ms: f64,
    peak_ms: f64,
    section_ms: [f64; 5],
}

impl GpsEngine {
    fn new(host: Host, dir: PathBuf) -> Self {
        let past = Instant::now()
            .checked_sub(Duration::from_secs(15))
            .unwrap_or_else(Instant::now);
        let mut engine = Self {
            host,
            dir,
            s: Settings::default(),
            ini_mtime: None,
            custom_waypoint_color: None,
            custom_mission_color: None,
            marker_model: ModelInfo::default(),
            marker_color: 0,
            live_markers: Vec::new(),
            markers_dirty: false,
            markers_saved_at: past,
            places: Vec::new(),
            signs: Vec::new(),
            route: Route::default(),
            route_id: 0,
            s0: 0.0,
            s0_route: -1,
            back_at: None,
            spacing: 18.0,
            speed_extra: 0.0,
            speed_smooth: 0.0,
            status: String::new(),
            gps_instr: Vec::new(),
            gps_instr_ok: false,
            gps_sig: 0,
            gps_slot: -1,
            gps_slots_ptr: 0,
            gps_slots_at: past,
            gps_scan_at: past,
            gps_read_at: past,
            gps_miss_logged: false,
            last_vehicle_model: 0,
            last_vehicle_road: true,

            speed_profile: Vec::new(),
            speed_profile_route: -1,
            speed_profile_sig: 0,
            speed_profile_ds: 0.0,

            started: false,
            needs_refresh: false,
            last_ini_check: Instant::now(),
            last_debug_log: Instant::now(),
            frame_ms: 0.0,
            peak_ms: 0.0,
            section_ms: [0.0; 5],
        };
        engine.load_settings_now();
        engine
    }

    fn log(&self, msg: &str) {
        self.host.log(LogLevel::Info, &format!("GpsArrows: {msg}"));
    }

    fn ini_path(&self) -> PathBuf {
        self.dir.join("GpsArrows.ini")
    }

    fn marker_path(&self) -> PathBuf {
        self.dir.join("GpsArrows.markers")
    }

    fn write_ini_key(&mut self, sec: &str, key: &str, val: &str) {
        let path = self.ini_path();
        if ini_write(&path, sec, key, val) {
            self.ini_mtime = ini_mtime(&path);
        } else {
            self.log(&format!(
                "could not save [{sec}] {key} to {}",
                path.display()
            ));
        }
    }

    fn load_settings_now(&mut self) {
        let (s, mtime, notes) = load_settings(&self.ini_path());
        for note in notes {
            self.log(&note);
        }
        self.s = s;
        self.ini_mtime = mtime;
        if color_index_of(&self.s.waypoint_color).is_none() {
            self.custom_waypoint_color = Some(self.s.waypoint_color.clone());
        }
        if color_index_of(&self.s.mission_color).is_none() {
            self.custom_mission_color = Some(self.s.mission_color.clone());
        }
        self.log(&format!(
            "settings: {} chevrons every {:.0} m, turn signs {}, toggle key 0x{:X}",
            self.s.max_count,
            self.s.spacing,
            if self.s.turn_signs { "on" } else { "off" },
            self.s.toggle_key,
        ));
    }

    fn reload_settings(&mut self) {
        self.hide_all();
        self.route = Route::default();
        self.load_settings_now();
        self.log("GpsArrows.ini changed: settings read again");
    }

    fn marker_model_ready(&mut self) -> bool {
        if !self.marker_model.ready {
            self.marker_model.key = K_MARKER_MODEL_KEY;
            self.marker_model.tip = V3::new(0.0, 0.0, 1.0);
            self.marker_model.face = V3::new(0.0, -1.0, 0.0);
            let measured = if let Some((mn, mx)) = model_dims(self.host, K_MARKER_MODEL_KEY) {
                self.marker_model.mn = mn;
                self.marker_model.mx = mx;
                true
            } else {
                self.marker_model.mn = V3::new(-0.499, -0.175, -0.325);
                self.marker_model.mx = V3::new(0.499, -0.017, 0.336);
                false
            };
            self.marker_model.ready = true;
            let (mn, mx) = (self.marker_model.mn, self.marker_model.mx);
            self.log(&format!(
                "marker model{}: min ({:.3} {:.3} {:.3}) max ({:.3} {:.3} {:.3})",
                if measured {
                    ""
                } else {
                    " (not loaded yet, its known size)"
                },
                mn.x,
                mn.y,
                mn.z,
                mx.x,
                mx.y,
                mx.z
            ));
        }
        true
    }

    fn save_markers(&mut self) {
        self.markers_dirty = true;
    }

    /// Writes `GpsArrows.markers` on unload (`now == true`) or at most every 10 s while markers change.
    fn flush_markers(&mut self, now: bool) {
        if !self.markers_dirty {
            return;
        }
        if !now && self.markers_saved_at.elapsed() < Duration::from_secs(10) {
            return;
        }
        self.markers_dirty = false;
        self.markers_saved_at = Instant::now();
        let mut out = format!("pid {}\n", std::process::id());
        for &h in &self.live_markers {
            out.push_str(&format!("{h}\n"));
        }
        let _ = fs::write(self.marker_path(), out);
    }

    /// Removes markers left by a previous hot-reload in the same game session (checked via PID).
    fn remove_left_markers(&mut self) {
        let path = self.marker_path();
        let Ok(text) = fs::read_to_string(&path) else {
            return;
        };
        let mut lines = text.lines();
        let mut this_game = true;
        let mut other_pid: u32 = 0;
        let mut first_handle: Option<i32> = None;

        if let Some(first) = lines.next() {
            let trimmed = first.trim();
            if let Some(rest) = trimmed.strip_prefix("pid ")
                && let Ok(pid) = rest.trim().parse::<u32>()
            {
                if pid != std::process::id() {
                    this_game = false;
                    other_pid = pid;
                }
            } else if let Ok(h) = trimmed.parse::<i32>() {
                first_handle = Some(h);
            }
        }

        let mut n = 0usize;
        if this_game {
            if let Some(h) = first_handle
                && h != 0
            {
                marker_remove(self.host, h);
                n += 1;
            }
            for line in lines {
                if let Ok(h) = line.trim().parse::<i32>()
                    && h != 0
                {
                    marker_remove(self.host, h);
                    n += 1;
                }
            }
        }

        let _ = fs::remove_file(&path);
        if !this_game {
            self.log(&format!(
                "the marker list is from another game session (process {other_pid}): left alone"
            ));
        } else if n > 0 {
            self.log(&format!("removed {n} markers left by the last load"));
        }
    }

    fn marker_at(
        &mut self,
        handle: i32,
        pos: V3,
        rot: M3,
        color: u32,
        scale: f32,
        thick: f32,
        opacity: f32,
    ) -> i32 {
        if handle != 0 {
            marker_remove(self.host, handle);
            self.live_markers.retain(|&h| h != handle);
        }
        let h = marker_create(self.host, pos, rot, color, scale, thick, opacity);
        if h != 0 {
            self.live_markers.push(h);
        }
        if h != 0 || handle != 0 {
            self.save_markers();
        }
        h
    }

    fn remove_marker(&mut self, handle: i32) {
        if handle == 0 {
            return;
        }
        marker_remove(self.host, handle);
        self.live_markers.retain(|&h| h != handle);
        self.save_markers();
    }

    fn release_place(&mut self, p: &mut Placement) {
        if p.marker != 0 {
            let h = p.marker;
            p.marker = 0;
            self.remove_marker(h);
        }
    }

    fn hide_all(&mut self) {
        let mut places = std::mem::take(&mut self.places);
        for p in &mut places {
            self.release_place(p);
        }
        let mut signs = std::mem::take(&mut self.signs);
        for p in &mut signs {
            self.release_place(p);
        }
    }

    fn orient_placement(&self, p: &mut Placement) {
        let n = p.up;
        let t = (p.fwd - n * p.fwd.dot(n)).norm();
        let a = self.s.arrow_marker_tilt * K_DEG;
        let mi = &self.marker_model;
        p.rot = orientation_for(
            t * a.cos() + n * a.sin(),
            n * a.cos() - t * a.sin(),
            mi.tip,
            mi.face,
        );
    }

    fn pose_placement(&mut self, p: &mut Placement) -> bool {
        if !self.marker_model_ready() {
            return false;
        }
        let (mn, mx, anchor) = (
            self.marker_model.mn,
            self.marker_model.mx,
            self.marker_model.anchor(),
        );
        let k = V3::new(p.scale, p.scale * p.thick, p.scale);
        let scale_v = |c: V3| V3::new(c.x * k.x, c.y * k.y, c.z * k.z);
        let n = p.up;
        let mut lo = 1e9f32;
        let mut hi = -1e9f32;
        for i in 0..8 {
            let c = V3::new(
                if (i & 1) != 0 { mx.x } else { mn.x },
                if (i & 2) != 0 { mx.y } else { mn.y },
                if (i & 4) != 0 { mx.z } else { mn.z },
            );
            let h = p.rot.apply(scale_v(c)).dot(n);
            lo = lo.min(h);
            hi = hi.max(h);
        }
        let mut centre = p.rot.apply(scale_v(anchor));
        centre = centre - n * centre.dot(n);
        p.pos = p.road - centre + n * (-lo - (hi - lo) * self.s.sink + self.s.height);
        p.posed = true;
        true
    }

    fn road_surface(&self, p: V3) -> Option<(f32, V3)> {
        const PROBES: [f32; 5] = [0.5, 1.5, 3.0, 6.0, 12.0];
        let mut best = 4.0f32;
        let mut out = None;
        for d in PROBES {
            let Some((g, gn)) = ground_at(self.host, p.x, p.y, p.z + d) else {
                continue;
            };
            if g == 0.0 {
                continue;
            }
            let e = (g - p.z).abs();
            if e < best {
                best = e;
                out = Some((g, gn));
            }
            if e < 0.6 {
                break;
            }
        }
        out
    }

    fn place_arrow(&mut self, s: f32, expected_z: f32, color: u32) -> Option<(Placement, bool)> {
        let mut road = self.route.point_at(s);
        let fwd = self.route.heading_at(s);
        if fwd.len() < 0.5 {
            return None;
        }
        road.z = expected_z;
        let (grounded, mut n) = match self.road_surface(road) {
            Some((gz, gn)) => {
                road.z = gz;
                (true, gn)
            }
            None => (false, V3::new(0.0, 0.0, 1.0)),
        };
        if self.speed_trace_active() {
            // Keep the trace flat to the road surface height but ignore slope/relief tilt.
            // Only route curves and the destination affect the trace.
            n = V3::new(0.0, 0.0, 1.0);
        } else if n.z < 0.7 {
            n = V3::new(0.0, 0.0, 1.0);
        }
        n = n.norm();

        let (scale, opacity, thick) = if self.s.speed_trace {
            (
                self.s.trace_width_scale,
                self.s.trace_opacity,
                self.s.trace_thickness,
            )
        } else {
            (
                self.s.arrow_marker_scale,
                self.s.arrow_marker_opacity,
                self.s.arrow_marker_thickness,
            )
        };

        let mut p = Placement {
            road,
            fwd,
            s,
            up: n,
            scale,
            opacity,
            thick,
            color,
            ..Placement::default()
        };
        self.orient_placement(&mut p);
        let _ = self.pose_placement(&mut p);
        Some((p, grounded))
    }

    fn arrow_step(&self, s: f32) -> f32 {
        let max_turn = self.s.curve_turn_degrees * K_DEG;
        if max_turn <= 0.0 {
            return self.spacing;
        }
        let probe = self.spacing.min(self.route.length - s);
        if probe < 0.5 {
            return self.spacing;
        }
        let change = |a: f32| {
            let h1 = self.route.heading_at(a);
            let h2 = self.route.heading_at(a + probe);
            signed_turn(h1, h2).abs()
        };
        let turn = change(s).max(change(s - probe));
        if turn < 1e-3 {
            return self.spacing;
        }
        let min_step = self.spacing.min((self.spacing * 0.5).max(2.5));
        self.spacing.min((probe * max_turn / turn).max(min_step))
    }

    fn show_placements(&mut self, is_signs: bool) {
        let len = if is_signs {
            self.signs.len()
        } else {
            self.places.len()
        };
        for idx in 0..len {
            let p = if is_signs {
                self.signs[idx]
            } else {
                self.places[idx]
            };
            if p.marker != 0 || p.leaving || !p.posed {
                continue;
            }
            let fade = if self.s.fade { 0.0 } else { 1.0 };
            let alpha = marker_fade_step(fade);
            let h = self.marker_at(
                0,
                p.pos,
                p.rot,
                p.color,
                p.scale,
                p.thick,
                p.opacity * fade,
            );
            let target = if is_signs {
                &mut self.signs[idx]
            } else {
                &mut self.places[idx]
            };
            target.fade = fade;
            target.alpha = alpha;
            target.marker = h;
        }
    }

    fn fade_placements(&mut self, is_signs: bool, dt: f32) {
        let step = if self.s.fade {
            dt * 1000.0 / self.s.fade_time_ms as f32
        } else {
            1.0
        };
        let mut i = if is_signs {
            self.signs.len()
        } else {
            self.places.len()
        };
        while i > 0 {
            i -= 1;
            let p = if is_signs {
                self.signs[i]
            } else {
                self.places[i]
            };
            if p.marker == 0 {
                if p.leaving {
                    if is_signs {
                        self.signs.remove(i);
                    } else {
                        self.places.remove(i);
                    }
                }
                continue;
            }
            let fade = (p.fade + if p.leaving { -step } else { step }).clamp(0.0, 1.0);
            if p.leaving && fade <= 0.0 {
                let mut removed = if is_signs {
                    self.signs.remove(i)
                } else {
                    self.places.remove(i)
                };
                self.release_place(&mut removed);
                continue;
            }
            let step8 = marker_fade_step(fade);
            if step8 == p.alpha {
                if is_signs {
                    self.signs[i].fade = fade;
                } else {
                    self.places[i].fade = fade;
                }
                continue;
            }
            let new_h = self.marker_at(
                p.marker,
                p.pos,
                p.rot,
                p.color,
                p.scale,
                p.thick,
                p.opacity * step8 as f32 / 8.0,
            );
            let target = if is_signs {
                &mut self.signs[i]
            } else {
                &mut self.places[i]
            };
            target.fade = fade;
            target.marker = new_h;
            target.alpha = step8;
        }
    }

    fn turn_at(&self, s: f32) -> Option<(f32, V3)> {
        let l = self.s.turn_look;
        let b1 = (s - 2.0 * l).max(0.0);
        let b0 = s.min((s - l).max(b1 + 5.0));
        let a1 = self.route.length.min(s + 2.0 * l);
        let a0 = s.max((s + l).min(a1 - 5.0));
        if b0 - b1 < 3.0 || a1 - a0 < 3.0 {
            return None;
        }
        let h1 = (self.route.point_at(b0) - self.route.point_at(b1))
            .flat()
            .norm();
        let h2 = (self.route.point_at(a1) - self.route.point_at(a0))
            .flat()
            .norm();
        if h1.len() < 0.5 || h2.len() < 0.5 {
            return None;
        }
        let mut total = 0.0f32;
        let mut prev = h1;
        let mut x = b0;
        while x <= a0 {
            let h = self.route.heading_at(x);
            if h.len() >= 0.5 {
                total += signed_turn(prev, h);
                prev = h;
            }
            x += 3.0;
        }
        total += signed_turn(prev, h2);
        Some((total, h1))
    }

    fn find_turns(&self, from: f32, to: f32) -> Vec<Turn> {
        let mut out: Vec<Turn> = Vec::new();
        let lim = self.s.turn_degrees * K_DEG;
        let to = to.min(self.route.length);
        let mut inside = false;
        let mut dir = 0i32;
        let mut start = 0.0f32;
        let mut last = 0.0f32;

        let close = |out: &mut Vec<Turn>,
                     inside: &mut bool,
                     dir: i32,
                     mut start: f32,
                     last: f32| {
            *inside = false;
            if let Some(prev) = out.last()
                && prev.dir == dir
                && start - prev.to < self.s.turn_look
            {
                start = prev.from;
                out.pop();
            }
            let mid = (start + last) * 0.5;
            let incoming = self.turn_at(mid).map(|(_, h)| h).unwrap_or_else(|| {
                (self.route.point_at(mid)
                    - self.route.point_at((mid - self.s.turn_look).max(0.0)))
                .flat()
                .norm()
            });
            if incoming.len() > 0.5 {
                out.push(Turn {
                    s: mid,
                    dir,
                    incoming,
                    from: start,
                    to: last,
                    keep: false,
                });
            }
        };

        let mut s = from.max(0.0);
        while s <= to {
            let mut a = 0.0f32;
            let sharp = if let Some((ang, _)) = self.turn_at(s) {
                a = ang;
                ang.abs() >= lim
            } else {
                false
            };
            let d = if a > 0.0 { 1 } else { -1 };
            if inside && (!sharp || d != dir) {
                close(&mut out, &mut inside, dir, start, last);
            }
            if sharp {
                if !inside {
                    inside = true;
                    dir = d;
                    start = s;
                }
                last = s;
            }
            s += 2.0;
        }
        if inside {
            close(&mut out, &mut inside, dir, start, last);
        }
        out
    }

    fn turn_debug(&self, s0: f32) -> String {
        let mut best = 0.0f32;
        let mut best_s = 0.0f32;
        let end = (s0 + 150.0).min(self.route.length);
        let mut s = s0;
        while s <= end {
            if let Some((a, _)) = self.turn_at(s)
                && a.abs() > best.abs()
            {
                best = a;
                best_s = s;
            }
            s += 2.0;
        }
        format!(
            "sharpest turn in the next 150 m: {:.0} deg {} at s={best_s:.1} (a sign takes {:.0}), route {:.0} m",
            best.abs() / K_DEG,
            if best > 0.0 { "left" } else { "right" },
            self.s.turn_degrees,
            self.route.length
        )
    }

    fn pose_sign(&mut self, p: &mut Placement) -> bool {
        if !self.marker_model_ready() {
            return false;
        }
        let (tip, face, anchor) = (
            self.marker_model.tip,
            self.marker_model.face,
            self.marker_model.anchor(),
        );
        let k = V3::new(p.scale, p.scale * p.thick, p.scale);
        let left = V3::new(0.0, 0.0, 1.0).cross(p.fwd).norm();
        let side = if p.dir > 0 { left } else { -left };
        let down = if p.keep {
            self.s.keep_angle * K_DEG
        } else {
            0.0
        };
        p.rot = orientation_for(
            side * down.cos() - V3::new(0.0, 0.0, 1.0) * down.sin(),
            -p.fwd,
            tip,
            face,
        );
        p.pos = p.road + V3::new(0.0, 0.0, self.s.sign_height)
            - p.rot.apply(V3::new(anchor.x * k.x, anchor.y * k.y, anchor.z * k.z));
        p.posed = true;
        true
    }

    fn current_route_color(&self) -> u32 {
        if self.route.to_waypoint {
            self.s.waypoint_color_hash
        } else {
            self.s.mission_color_hash
        }
    }

    fn speed_trace_active(&self) -> bool {
        self.s.speed_trace
    }

    fn speed_profile_sig(&self) -> u64 {
        let mut sig = self.route.id as u64 ^ ((self.route.pts.len() as u64) << 32);
        let q = |v: f32| (v * 100.0).round() as i64 as u64;
        sig ^= q(self.s.trace_straight_speed).rotate_left(7);
        sig ^= q(self.s.trace_max_lat_g).rotate_left(17);
        sig ^= q(self.s.trace_brake_g).rotate_left(29);
        sig ^= q(self.s.trace_accel_g).rotate_left(41);
        sig ^= q(self.s.trace_sample_step).rotate_left(53);
        sig
    }

    fn ensure_speed_profile(&mut self) {
        if !self.speed_trace_active() || self.route.pts.len() < 3 || self.route.length < 2.0 {
            self.speed_profile.clear();
            self.speed_profile_route = -1;
            self.speed_profile_sig = 0;
            return;
        }
        let sig = self.speed_profile_sig();
        let ds = self.s.trace_sample_step.clamp(1.5, 20.0);
        if self.speed_profile_route == self.route.id
            && self.speed_profile_sig == sig
            && (self.speed_profile_ds - ds).abs() < 0.01
            && !self.speed_profile.is_empty()
        {
            return;
        }

        let n = ((self.route.length / ds).ceil() as usize).max(2) + 1;
        let mut samples = Vec::with_capacity(n);
        let mut s = 0.0f32;
        for _ in 0..n {
            samples.push(s.min(self.route.length));
            s += ds;
        }
        if let Some(last) = samples.last_mut() {
            *last = self.route.length;
        }

        let look = (ds * 2.0).max(6.0);
        let vmax = self.s.trace_straight_speed.max(5.0);
        let lat_a = (self.s.trace_max_lat_g.max(0.2) * 9.81).max(0.5);

        let mut limit = vec![vmax; samples.len()];
        for (i, &si) in samples.iter().enumerate() {
            let h1 = self.route.heading_at((si - look).max(0.0));
            let h2 = self.route.heading_at((si + look).min(self.route.length));
            let turn = signed_turn(h1, h2).abs();
            if turn < 0.01 || h1.len() < 0.2 || h2.len() < 0.2 {
                continue;
            }
            let dist = ((si + look).min(self.route.length) - (si - look).max(0.0)).max(1.0);
            let radius = (dist / turn).clamp(4.0, 2000.0);
            let corner_v = (lat_a * radius).sqrt();
            limit[i] = corner_v.clamp(4.0, vmax);
        }

        // Soften single-point spikes a bit for a smoother ribbon.
        for _ in 0..2 {
            let mut smoothed = limit.clone();
            for i in 1..limit.len().saturating_sub(1) {
                smoothed[i] = (limit[i - 1] + limit[i] * 2.0 + limit[i + 1]) * 0.25;
            }
            limit = smoothed;
        }

        let mut v = limit.clone();
        let brake_a = (self.s.trace_brake_g.max(0.2) * 9.81).max(0.5);
        let accel_a = (self.s.trace_accel_g.max(0.1) * 9.81).max(0.5);
        if v.len() >= 2 {
            let last = v.len() - 1;
            v[last] = v[last].min(vmax * 0.55); // approaching route end / destination
            for i in (0..last).rev() {
                let ds_i = (samples[i + 1] - samples[i]).max(0.5);
                let allowed = (v[i + 1] * v[i + 1] + 2.0 * brake_a * ds_i).sqrt();
                if v[i] > allowed {
                    v[i] = allowed;
                }
            }
            for i in 1..v.len() {
                let ds_i = (samples[i] - samples[i - 1]).max(0.5);
                let allowed = (v[i - 1] * v[i - 1] + 2.0 * accel_a * ds_i).sqrt();
                if v[i] > allowed {
                    v[i] = allowed;
                }
            }
        }

        self.speed_profile = v;
        self.speed_profile_route = self.route.id;
        self.speed_profile_sig = sig;
        self.speed_profile_ds = ds;
    }

    fn speed_class_at(&self, s: f32) -> SpeedClass {
        let n = self.speed_profile.len();
        if n < 3 || self.speed_profile_ds <= 0.01 {
            return SpeedClass::Fast;
        }
        let s = s.clamp(0.0, self.route.length);
        let idx = (s / self.speed_profile_ds).round() as isize;
        let i = idx.clamp(0, (n - 1) as isize) as usize;
        let im = i.saturating_sub(1);
        let ip = (i + 1).min(n - 1);
        let v = self.speed_profile[i];
        let v_prev = self.speed_profile[im];
        let v_next = self.speed_profile[ip];
        let ds_back = ((i - im) as f32 * self.speed_profile_ds).max(0.5);
        let ds_fwd = ((ip - i) as f32 * self.speed_profile_ds).max(0.5);
        let dv_ds = (v_next - v_prev) / (ds_back + ds_fwd);
        let g = 9.81f32;
        let straight = self.s.trace_straight_speed.max(5.0);
        let ratio = (v / straight).clamp(0.0, 1.2);
        let braking = dv_ds < -0.035 || (v_next + 1.2 < v && ratio < 0.92);
        let hard_brake = dv_ds < -0.09
            || (v_next + 2.5 < v && (self.s.trace_brake_g * g * 0.35) > 0.0 && ratio < 0.75);
        let accelerating = dv_ds > 0.04 && v + 0.8 < v_next;

        if hard_brake || (braking && ratio < 0.70) {
            SpeedClass::Brake
        } else if braking || (!accelerating && ratio < 0.86) {
            SpeedClass::Coast
        } else {
            SpeedClass::Fast
        }
    }

    fn speed_color_at(&mut self, s: f32) -> u32 {
        self.ensure_speed_profile();
        match self.speed_class_at(s) {
            SpeedClass::Brake => self.s.trace_slow_color_hash,
            SpeedClass::Coast => self.s.trace_mid_color_hash,
            SpeedClass::Fast => self.s.trace_fast_color_hash,
        }
    }

    fn instruction_turns(&self, lo: f32, hi: f32) -> Vec<Turn> {
        let mut out = Vec::new();
        for instr in &self.gps_instr {
            if (instr.side != 1 && instr.side != 2)
                || instr.code == 0
                || instr.code == 7
                || (instr.code == 3 && !self.s.keep_signs)
            {
                continue;
            }
            let (s, d) = self.route.project(instr.at, lo - 50.0, hi + 50.0);
            if d > 5.0 || s < lo || s > hi {
                continue;
            }
            let incoming = (self.route.point_at(s)
                - self.route.point_at((s - self.s.turn_look).max(0.0)))
            .flat()
            .norm();
            if incoming.len() < 0.5 {
                continue;
            }
            out.push(Turn {
                s,
                dir: if instr.side == 2 { 1 } else { -1 },
                incoming,
                from: s,
                to: s,
                keep: instr.code == 3,
            });
        }
        out.sort_by(|a, b| a.s.total_cmp(&b.s));
        let mut merged: Vec<Turn> = Vec::new();
        for t in out {
            if let Some(prev) = merged.last_mut()
                && prev.dir == t.dir
                && t.s - prev.to < 2.0 * self.s.turn_look
            {
                prev.to = t.s;
                continue;
            }
            merged.push(t);
        }
        merged
    }

    fn turn_point(&self, t: &Turn) -> V3 {
        let mut q = self.route.point_at(t.s);
        if let Some((gz, _)) = self.road_surface(q) {
            q.z = gz;
        }
        q
    }

    fn update_signs(&mut self, s0: f32, speed_extra: f32) {
        let mut turns = Vec::new();
        if self.s.turn_signs {
            let lo = s0 + self.s.sign_min_distance;
            let hi = s0
                + (self.s.sign_max_distance + speed_extra).min(self.s.speed_max_distance + 100.0);
            if self.s.signs_from_game && self.route.from_gps && self.gps_instr_ok {
                turns = self.instruction_turns(lo, hi);
            } else {
                for t in self.find_turns(lo - 2.0 * self.s.turn_look, hi + 2.0 * self.s.turn_look) {
                    if t.s >= lo && t.s <= hi {
                        turns.push(t);
                    }
                }
            }
        }

        let mut owner: Vec<Option<usize>> = vec![None; turns.len()];
        let mut used = vec![false; self.signs.len()];
        for (k, turn) in turns.iter().enumerate() {
            let c = self.route.point_at(turn.s);
            let mut best = 25.0f32.max((turn.to - turn.from) * 0.5 + 10.0);
            for (i, sign) in self.signs.iter().enumerate() {
                if used[i] || sign.dir != turn.dir {
                    continue;
                }
                let d = c.dist2d(sign.road);
                if d < best {
                    best = d;
                    owner[k] = Some(i);
                }
            }
            if let Some(i) = owner[k] {
                used[i] = true;
            }
        }

        for (k, turn) in turns.iter().enumerate() {
            let Some(i) = owner[k] else { continue };
            let c = self.route.point_at(turn.s);
            let moved = c.dist2d(self.signs[i].road) > 2.0
                || (turn.incoming - self.signs[i].fwd).len() > 0.15
                || self.signs[i].keep != turn.keep;
            self.signs[i].s = turn.s;
            self.signs[i].leaving = false;
            if moved {
                let pt = self.turn_point(turn);
                let mut p = self.signs[i];
                p.road = pt;
                p.fwd = turn.incoming;
                p.keep = turn.keep;
                p.color = self.current_route_color();
                let posed = self.pose_sign(&mut p);
                if posed && p.marker != 0 {
                    p.marker = self.marker_at(
                        p.marker,
                        p.pos,
                        p.rot,
                        p.color,
                        p.scale,
                        p.thick,
                        p.opacity * p.alpha.max(0) as f32 / 8.0,
                    );
                }
                self.signs[i] = p;
            } else if !self.signs[i].posed {
                let mut p = self.signs[i];
                p.color = self.current_route_color();
                let _ = self.pose_sign(&mut p);
                self.signs[i] = p;
            }
        }

        let mut i = self.signs.len();
        while i > 0 {
            i -= 1;
            if used[i] || self.signs[i].leaving {
                continue;
            }
            if self.signs[i].marker == 0 || !self.s.fade {
                let mut p = self.signs.remove(i);
                self.release_place(&mut p);
            } else {
                self.signs[i].leaving = true;
            }
        }

        for (k, turn) in turns.iter().enumerate() {
            if owner[k].is_some() {
                continue;
            }
            let pt = self.turn_point(turn);
            let mut p = Placement {
                s: turn.s,
                dir: turn.dir,
                keep: turn.keep,
                scale: self.s.sign_marker_scale,
                opacity: self.s.sign_marker_opacity,
                road: pt,
                fwd: turn.incoming,
                up: V3::new(0.0, 0.0, 1.0),
                color: self.current_route_color(),
                ..Placement::default()
            };
            let _ = self.pose_sign(&mut p);
            self.signs.push(p);
        }

        self.show_placements(true);
    }

    // -----------------------------------------------------------------------
    // Minimap GPS slot reader
    // -----------------------------------------------------------------------

    fn gps_slot_addr(&mut self, i: usize, now: Instant) -> usize {
        if self.gps_slots_ptr == 0 || now.duration_since(self.gps_slots_at) > Duration::from_secs(1) {
            self.gps_slots_at = now;
            let base = game_image_base(self.host);
            let slots = if base != 0 {
                read_u64(self.host, base.wrapping_add(K_GPS_MGR_RVA))
                    .filter(|&mgr| mgr != 0)
                    .and_then(|mgr| read_u64(self.host, (mgr as usize).wrapping_add(0x30)))
                    .unwrap_or(0) as usize
            } else {
                0
            };
            self.gps_slots_ptr = slots;
        }
        if self.gps_slots_ptr != 0 {
            self.gps_slots_ptr.wrapping_add(i * K_GPS_SLOT_SIZE)
        } else {
            0
        }
    }

    fn gps_slot_fit(&mut self, i: usize, rref: V3, now: Instant) -> Option<(f32, u32)> {
        let sl = self.gps_slot_addr(i, now);
        if sl == 0 {
            return None;
        }
        let n = read_u32(self.host, sl.wrapping_add(0x10))?;
        if n < 2 || n as usize > K_GPS_MAX_POINTS {
            return None;
        }
        let mut ab = [0u8; 16];
        let mut bb = [0u8; 16];
        if !read_bytes(self.host, sl.wrapping_add(0xA0), &mut ab)
            || !read_bytes(
                self.host,
                sl.wrapping_add(0xA0 + (n as usize - 1) * 16),
                &mut bb,
            )
        {
            return None;
        }
        let va = V3::new(
            f32::from_le_bytes(ab[0..4].try_into().unwrap()),
            f32::from_le_bytes(ab[4..8].try_into().unwrap()),
            f32::from_le_bytes(ab[8..12].try_into().unwrap()),
        );
        let vb = V3::new(
            f32::from_le_bytes(bb[0..4].try_into().unwrap()),
            f32::from_le_bytes(bb[4..8].try_into().unwrap()),
            f32::from_le_bytes(bb[8..12].try_into().unwrap()),
        );
        Some((va.dist2d(rref).min(vb.dist2d(rref)), n))
    }

    fn read_gps_instructions(&mut self, sl: usize, raw: &[f32], count: u32) {
        self.gps_instr.clear();
        self.gps_instr_ok = false;
        let (Some(cap), Some(live), Some(p)) = (
            read_u32(self.host, sl.wrapping_add(0x80)),
            read_u32(self.host, sl.wrapping_add(0x84)),
            read_u64(self.host, sl.wrapping_add(0x88)).map(|v| v as usize),
        ) else {
            return;
        };
        if p == 0 || cap > 64 || live > cap {
            return;
        }
        if live > 0 {
            let mut buf = vec![0u8; live as usize * 16];
            if !read_bytes(self.host, p, &mut buf) {
                return;
            }
            for i in 0..live as usize {
                let off = i * 16;
                let idx = u32::from_le_bytes(buf[off..off + 4].try_into().unwrap());
                let kind = u32::from_le_bytes(buf[off + 4..off + 8].try_into().unwrap());
                let code = u32::from_le_bytes(buf[off + 8..off + 12].try_into().unwrap());
                let side = u32::from_le_bytes(buf[off + 12..off + 16].try_into().unwrap());
                if kind != 2 || idx >= count {
                    continue;
                }
                let r = idx as usize * 4;
                self.gps_instr.push(GpsInstruction {
                    at: V3::new(raw[r], raw[r + 1], raw[r + 2]),
                    code: code as i32,
                    side: side as i32,
                });
            }
        }
        self.gps_instr_ok = true;
    }

    fn update_gps_route(&mut self, car: V3, wp: V3, has_wp: bool, now: Instant) -> bool {
        if self.route.from_gps
            && self.route.pts.len() >= 2
            && now.duration_since(self.gps_read_at) < Duration::from_millis(250)
        {
            return true;
        }
        self.gps_read_at = now;
        let rref = if has_wp { wp } else { car };
        let limit = if has_wp { 250.0 } else { 150.0 };
        let mut best: Option<usize> = None;
        let mut best_end = limit;
        let mut best_count = 0u32;
        let mut slots_log = String::new();

        if self.gps_slot >= 0
            && now.duration_since(self.gps_scan_at) < Duration::from_secs(2)
            && let Some((e, n)) = self.gps_slot_fit(self.gps_slot as usize, rref, now)
            && e < limit
        {
            best = Some(self.gps_slot as usize);
            best_count = n;
        } else {
            self.gps_scan_at = now;
            for i in 0..K_GPS_SLOTS {
                match self.gps_slot_fit(i, rref, now) {
                    None => {
                        if self.s.debug {
                            slots_log.push_str(" -");
                        }
                    }
                    Some((e, n)) => {
                        if self.s.debug {
                            slots_log.push_str(&format!(" {n} pts (end {e:.0} m)"));
                        }
                        if e < best_end {
                            best_end = e;
                            best = Some(i);
                            best_count = n;
                        }
                    }
                }
            }
        }

        if best.is_none() && has_wp {
            let mut best_far = 1e9f32;
            for i in 0..K_GPS_SLOTS {
                if let Some((e, n)) = self.gps_slot_fit(i, car, now)
                    && e < 150.0
                    && let Some((far_end, _)) = self.gps_slot_fit(i, wp, now)
                    && far_end < best_far
                {
                    best_far = far_end;
                    best = Some(i);
                    best_count = n;
                }
            }
            if let Some(b) = best
                && self.s.debug
                && b as i32 != self.gps_slot
            {
                self.log(&format!(
                    "no GPS route ends near the waypoint: slot {b} starts at the car and ends {best_far:.0} m from it"
                ));
            }
        }

        let Some(best_idx) = best else {
            if !self.gps_miss_logged && has_wp {
                self.gps_miss_logged = true;
                self.log(&format!(
                    "no minimap route to this waypoint in the GPS slots:{slots_log}"
                ));
            }
            return false;
        };

        let sl = self.gps_slot_addr(best_idx, now);
        let float_count = best_count as usize * 4;
        let mut raw_bytes = vec![0u8; float_count * 4];
        if !read_bytes(self.host, sl.wrapping_add(0xA0), &mut raw_bytes) {
            return false;
        }
        let mut raw = Vec::with_capacity(float_count);
        for &chunk in raw_bytes.as_chunks::<4>().0 {
            raw.push(f32::from_le_bytes(chunk));
        }

        let mut sig = u64::from(best_count);
        for k in [
            0usize,
            1,
            best_count as usize * 4 - 4,
            best_count as usize * 4 - 3,
            best_count as usize * 2,
        ] {
            let u = raw[k].to_bits();
            sig = sig.wrapping_mul(1_000_003) ^ u64::from(u);
        }

        self.read_gps_instructions(sl, &raw, best_count);
        if self.route.from_gps
            && sig == self.gps_sig
            && best_idx as i32 == self.gps_slot
            && self.route.pts.len() >= 2
        {
            return true;
        }

        let mut r = Route {
            dest: wp,
            pts: Vec::with_capacity(best_count as usize + 1),
            ..Route::default()
        };
        for k in 0..best_count as usize {
            let q = V3::new(raw[k * 4], raw[k * 4 + 1], raw[k * 4 + 2]);
            if let Some(&prev) = r.pts.last()
                && prev.dist2d(q) < 0.05
            {
                continue;
            }
            r.pts.push(q);
        }
        if r.pts.len() < 2 {
            return false;
        }

        let first_pt = r.pts[0];
        let last_pt = *r.pts.last().unwrap();
        let backwards = if has_wp {
            first_pt.dist2d(car) > last_pt.dist2d(car) && last_pt.dist2d(wp) > first_pt.dist2d(wp)
        } else {
            first_pt.dist2d(car) > last_pt.dist2d(car)
        };
        if backwards {
            r.pts.reverse();
        }

        r.cum = vec![0.0; r.pts.len()];
        for k in 1..r.pts.len() {
            r.cum[k] = r.cum[k - 1] + r.pts[k - 1].dist2d(r.pts[k]);
        }
        r.length = *r.cum.last().unwrap_or(&0.0);
        if !has_wp {
            r.dest = *r.pts.last().unwrap();
        }
        r.to_waypoint = has_wp;
        r.ends_at_dest = true;
        r.from_gps = true;
        self.route_id += 1;
        r.id = self.route_id;

        let is_new = !self.route.from_gps
            || best_idx as i32 != self.gps_slot
            || self
                .route
                .pts
                .last()
                .is_none_or(|p| p.dist2d(*r.pts.last().unwrap()) > 1.0)
            || r.length > self.route.length + 5.0;

        if is_new {
            let p0 = r.pts[0];
            let p1 = *r.pts.last().unwrap();
            self.log(&format!(
                "minimap route (GPS slot {best_idx}{}): {} points, {:.0} m, from ({:.0} {:.0}) to ({:.0} {:.0}); slots:{slots_log}",
                if has_wp { "" } else { ", no map waypoint" },
                r.pts.len(),
                r.length,
                p0.x,
                p0.y,
                p1.x,
                p1.y
            ));
        }

        self.route = r;
        self.gps_sig = sig;
        self.gps_slot = best_idx as i32;
        self.gps_miss_logged = false;
        true
    }

    fn is_road_vehicle(&mut self, v: Entity) -> bool {
        let m = entity_model(self.host, v);
        if m == self.last_vehicle_model {
            return self.last_vehicle_road;
        }
        let road = is_model_road_vehicle(self.host, m);
        self.last_vehicle_model = m;
        self.last_vehicle_road = road;
        road
    }

    fn should_show(&mut self) -> Result<Entity, &'static str> {
        if !self.s.enabled {
            return Err("off (toggle key)");
        }
        let me = player_ped_id(self.host);
        if !me.valid() || is_entity_dead(self.host, me) {
            return Err("no player");
        }
        let v = get_vehicle_ped_is_using(self.host, me);
        if !v.valid() {
            return Err("not in a vehicle");
        }
        if self.s.road_only && !self.is_road_vehicle(v) {
            return Err("not a road vehicle");
        }
        if is_screen_faded_out(self.host) {
            return Err("screen faded");
        }
        Ok(v)
    }

    fn update(&mut self) {
        if self.needs_refresh {
            self.needs_refresh = false;
            self.hide_all();
            self.route = Route::default();
        }

        let veh = match self.should_show() {
            Ok(v) => v,
            Err(why) => {
                self.hide_all();
                self.route = Route::default();
                self.status = why.to_owned();
                return;
            }
        };

        let mut lap_at = Instant::now();
        let mut lap = |sec: usize, section_ms: &mut [f64; 5]| {
            let now = Instant::now();
            section_ms[sec] += now.duration_since(lap_at).as_secs_f64() * 1000.0;
            lap_at = now;
        };

        let now = Instant::now();
        let car = get_entity_coords(self.host, veh);
        let has_wp = is_waypoint_active(self.host);
        let mut wp = if has_wp {
            get_waypoint_coords(self.host)
        } else {
            V3::ZERO
        };

        if !self.update_gps_route(car, wp, has_wp, now) {
            self.hide_all();
            self.route = Route::default();
            self.status = if has_wp {
                "no minimap route to the waypoint".to_owned()
            } else {
                "no waypoint or GPS route".to_owned()
            };
            return;
        }
        if !has_wp {
            wp = self.route.dest;
        }

        if car.dist2d(wp) < self.s.arrive_distance {
            self.hide_all();
            self.status = "arrived".to_owned();
            return;
        }

        if !self.marker_model_ready() {
            self.status = "loading the marker model".to_owned();
            return;
        }

        lap(0, &mut self.section_ms);

        let (mut s0, mut off) = if self.route.id == self.s0_route {
            self.route.project(car, self.s0 - 150.0, self.s0 + 400.0)
        } else {
            (0.0, 1e30)
        };
        if self.route.id != self.s0_route || off > 20.0 {
            (s0, off) = self.route.project(car, -1.0, 1e30);
        }
        // Going back along the route (reversing): distance along this route went down since last frame.
        if self.route.id == self.s0_route && s0 < self.s0 - 0.05 {
            self.back_at = Some(now);
        }
        let going_back = self
            .back_at
            .is_some_and(|t| now.duration_since(t) < Duration::from_millis(3000));
        self.s0_route = self.route.id;
        self.s0 = s0;
        if off > 20.0 {
            self.status = "off the route".to_owned();
            self.hide_all();
            return;
        }

        let dt = get_frame_time(self.host).clamp(0.0, 0.2);
        let speed = get_entity_speed(self.host, veh).max(0.0);
        let alpha_s = 1.0 - (-dt * 1.5).exp();
        self.speed_extra += (speed * self.s.speed_lookahead - self.speed_extra) * alpha_s;
        self.speed_smooth += (speed - self.speed_smooth) * alpha_s;
        self.spacing = self.s.spacing.max(self.speed_smooth * self.s.spacing_seconds);
        let max_dist = self
            .s
            .max_distance
            .max((self.s.max_distance + self.speed_extra).min(self.s.speed_max_distance));
        let trace_mode = self.speed_trace_active();
        let (step, max_count) = if trace_mode {
            let step = self.s.trace_sample_step.clamp(1.5, 20.0);
            let count = self.s.trace_max_count.clamp(10, 120);
            (step, count)
        } else {
            let nominal = self.s.max_count
                + ((max_dist - self.s.max_distance) / self.spacing)
                    .ceil()
                    .max(0.0) as usize;
            (self.spacing, ((nominal as f32 * 1.6).ceil() as usize).min(30))
        };
        let end = (s0 + max_dist).min(if self.route.ends_at_dest {
            self.route.length - 3.0
        } else {
            self.route.length - 1.0
        });

        let colour = self.current_route_color();
        if !trace_mode && colour != self.marker_color {
            self.marker_color = colour;
            for idx in 0..self.places.len() {
                let mut p = self.places[idx];
                if p.marker != 0 {
                    p.color = colour;
                    let h = self.marker_at(
                        p.marker,
                        p.pos,
                        p.rot,
                        p.color,
                        p.scale,
                        p.thick,
                        p.opacity * p.alpha.max(0) as f32 / 8.0,
                    );
                    p.marker = h;
                    self.places[idx] = p;
                } else {
                    p.color = colour;
                    self.places[idx] = p;
                }
            }
            for idx in 0..self.signs.len() {
                let mut p = self.signs[idx];
                p.color = colour;
                if p.marker != 0 {
                    let h = self.marker_at(
                        p.marker,
                        p.pos,
                        p.rot,
                        p.color,
                        p.scale,
                        p.thick,
                        p.opacity * p.alpha.max(0) as f32 / 8.0,
                    );
                    p.marker = h;
                }
                self.signs[idx] = p;
            }
        } else if trace_mode && colour != self.marker_color {
            // In speed-trace mode only the turn signs follow the route colour.
            self.marker_color = colour;
            for idx in 0..self.signs.len() {
                let mut p = self.signs[idx];
                p.color = colour;
                if p.marker != 0 {
                    let h = self.marker_at(
                        p.marker,
                        p.pos,
                        p.rot,
                        p.color,
                        p.scale,
                        p.thick,
                        p.opacity * p.alpha.max(0) as f32 / 8.0,
                    );
                    p.marker = h;
                }
                self.signs[idx] = p;
            }
        }

        let mut i = self.places.len();
        while i > 0 {
            i -= 1;
            let road = self.places[i].road;
            let (ps, pd) =
                self.route
                    .project(road, s0 - 100.0, end + step + 100.0);
            self.places[i].s = ps;
            if self.places[i].leaving {
                continue;
            }
            if pd > 2.0 || ps < s0 + self.s.keep_distance || ps > end + step {
                if self.places[i].marker == 0 || !self.s.fade || pd > 2.0 {
                    let mut p = self.places.remove(i);
                    self.release_place(&mut p);
                } else {
                    self.places[i].leaving = true;
                }
            }
        }
        self.places.sort_by(|a, b| a.s.total_cmp(&b.s));

        let mut kept = 0usize;
        let mut first_kept: Option<(f32, f32)> = None;
        let mut last_kept: Option<(f32, f32)> = None;
        for p in &mut self.places {
            if p.leaving {
                continue;
            }
            if kept >= max_count {
                p.leaving = true;
                continue;
            }
            kept += 1;
            if first_kept.is_none() {
                first_kept = Some((p.s, p.road.z));
            }
            last_kept = Some((p.s, p.road.z));
        }

        // In speed-trace mode, recolour kept markers when the geometry profile changes class.
        if trace_mode && !self.places.is_empty() {
            self.ensure_speed_profile();
            for idx in 0..self.places.len() {
                let mut p = self.places[idx];
                if p.leaving || p.marker == 0 {
                    continue;
                }
                let desired = self.speed_color_at(p.s);
                if desired != p.color {
                    p.color = desired;
                    p.marker = self.marker_at(
                        p.marker,
                        p.pos,
                        p.rot,
                        p.color,
                        p.scale,
                        p.thick,
                        p.opacity * p.alpha.max(0) as f32 / 8.0,
                    );
                    self.places[idx] = p;
                }
            }
        }

        lap(1, &mut self.section_ms);

        let (mut ref_s, mut ref_z) = match last_kept {
            Some(pair) => pair,
            None => {
                let gz = match ground_at(self.host, car.x, car.y, car.z + 1.0) {
                    Some((g, _)) if (g - car.z).abs() < 3.0 => g,
                    _ => car.z - 0.7,
                };
                (s0 + self.s.min_distance, gz)
            }
        };

        let mut next = if last_kept.is_none() {
            s0 + self.s.min_distance + 1.0
        } else {
            ref_s + if trace_mode { step } else { self.arrow_step(ref_s) }
        };

        // Reversing along the route: backfill arrows between the car and the nearest kept arrow.
        if let Some((first_s, first_z)) = first_kept
            && going_back
        {
            let lo = s0 + self.s.min_distance + 1.0;
            let mut b_s = first_s;
            let mut b_z = first_z;
            let mut prev = b_s
                - if trace_mode {
                    step
                } else {
                    self.arrow_step((b_s - self.spacing).max(0.0))
                };
            while prev >= lo && kept < max_count {
                let expected_z =
                    b_z + self.route.point_at(prev).z - self.route.point_at(b_s).z;
                let color = if trace_mode {
                    self.speed_color_at(prev)
                } else {
                    colour
                };
                let Some((p, _grounded)) = self.place_arrow(prev, expected_z, color) else {
                    break;
                };
                b_s = prev;
                b_z = p.road.z;
                self.places.push(p);
                kept += 1;
                prev -= if trace_mode {
                    step
                } else {
                    self.arrow_step((prev - self.spacing).max(0.0))
                };
            }
        }

        while next <= end && kept < max_count {
            let expected_z =
                ref_z + self.route.point_at(next).z - self.route.point_at(ref_s).z;
            let color = if trace_mode {
                self.speed_color_at(next)
            } else {
                colour
            };
            let Some((p, grounded)) = self.place_arrow(next, expected_z, color) else {
                break;
            };
            if !grounded && p.road.dist2d(car) > 40.0 {
                break;
            }
            ref_s = next;
            ref_z = p.road.z;
            self.places.push(p);
            kept += 1;
            next += if trace_mode {
                step
            } else {
                self.arrow_step(next)
            };
        }

        lap(2, &mut self.section_ms);

        let speed_extra = self.speed_extra;
        self.update_signs(s0, speed_extra);
        for idx in 0..self.places.len() {
            if !self.places[idx].posed && !self.places[idx].leaving {
                let mut p = self.places[idx];
                let _ = self.pose_placement(&mut p);
                self.places[idx] = p;
            }
        }
        self.show_placements(false);

        lap(3, &mut self.section_ms);

        self.fade_placements(false, dt);
        self.fade_placements(true, dt);

        if self.s.glow {
            let mut lights = 0usize;
            for p in &self.places {
                if lights >= self.s.glow_max_lights {
                    break;
                }
                if p.marker == 0 || p.fade < 0.02 {
                    continue;
                }
                lights += 1;
                let l = p.road + p.up * (self.s.height + self.s.glow_offset + 0.3);
                draw_light_with_range(
                    self.host,
                    l,
                    self.s.glow_rgb.0,
                    self.s.glow_rgb.1,
                    self.s.glow_rgb.2,
                    self.s.glow_range,
                    self.s.glow_intensity * p.fade,
                );
            }
        }

        lap(4, &mut self.section_ms);

        let signs_str = if self.s.turn_signs {
            format!(", {} turn signs", self.signs.len())
        } else {
            String::new()
        };
        let marks_str = if !self.live_markers.is_empty() {
            format!(", {} markers", self.live_markers.len())
        } else {
            String::new()
        };
        let mode_str = if trace_mode { "speed trace" } else { "arrows" };
        self.status = format!(
            "minimap route (GPS slot {}): {:.0} m, at {s0:.0} m ({off:.1} m off), {} {mode_str} every {:.1} m{signs_str}{marks_str}",
            self.gps_slot,
            self.route.length,
            self.places.len(),
            if trace_mode { step } else { self.spacing },
        );
    }

    fn log_debug_summary(&mut self, me: Entity, line: &str) {
        self.log(line);
        self.log(&format!(
            "  time over 3 s: route {:.1} ms, keeping arrows {:.1}, new arrows {:.1}, markers {:.1}, rest {:.1}",
            self.section_ms[0],
            self.section_ms[1],
            self.section_ms[2],
            self.section_ms[3],
            self.section_ms[4],
        ));
        self.section_ms = [0.0; 5];
        self.peak_ms = 0.0;

        let v = get_vehicle_ped_is_using(self.host, me);
        let car = if v.valid() {
            get_entity_coords(self.host, v)
        } else {
            V3::ZERO
        };
        let p0 = self.route.pts.first().copied().unwrap_or(V3::ZERO);
        let p1 = self.route.pts.last().copied().unwrap_or(V3::ZERO);
        self.log(&format!(
            "  car ({:.1} {:.1} {:.1}), route start ({:.1} {:.1}) end ({:.1} {:.1})",
            car.x, car.y, car.z, p0.x, p0.y, p1.x, p1.y
        ));

        let mut wp_line = format!(
            "  waypoint ({} {}), first 330 m every 30 m:",
            self.route.dest.x as i32, self.route.dest.y as i32
        );
        let mut next_d = 0.0f32;
        for (i, pt) in self.route.pts.iter().enumerate() {
            if next_d > 330.0 {
                break;
            }
            if self.route.cum[i] >= next_d {
                wp_line.push_str(&format!(
                    " ({} {} {})",
                    pt.x as i32, pt.y as i32, pt.z as i32
                ));
                next_d += 30.0;
            }
        }
        self.log(&wp_line);

        for (i, p) in self.places.iter().take(4).enumerate() {
            self.log(&format!(
                "  arrow {i} s={:.1} at ({:.1} {:.1} {:.1}) marker {} fade {}/8{}",
                p.s,
                p.pos.x,
                p.pos.y,
                p.pos.z,
                p.marker,
                p.alpha,
                if p.leaving { " leaving" } else { "" }
            ));
        }

        for (i, p) in self.signs.iter().enumerate() {
            self.log(&format!(
                "  turn sign {i}: {} {} at s={:.1} (car at {:.1}), pos ({:.1} {:.1} {:.1}), marker {}, fade {}/8, leaving {}",
                if p.dir > 0 { "left" } else { "right" },
                if p.keep { "keep" } else { "turn" },
                p.s,
                self.s0,
                p.pos.x,
                p.pos.y,
                p.pos.z,
                p.marker,
                p.alpha,
                i32::from(p.leaving)
            ));
        }

        if self.route.pts.len() >= 2 {
            let td = self.turn_debug(self.s0);
            self.log(&format!("  {td}"));
        }

        if self.route.from_gps && self.gps_instr_ok {
            const KINDS: [&str; 8] = [
                "straight", "1?", "turn", "keep", "turn (4)", "turn (5)", "U-turn", "arrive",
            ];
            let mut s = String::from("  game directions:");
            for instr in &self.gps_instr {
                let (at, _) = self.route.project(instr.at, -1.0, 1e30);
                let kind = usize::try_from(instr.code)
                    .ok()
                    .and_then(|idx| KINDS.get(idx).copied())
                    .unwrap_or("?");
                let side = match instr.side {
                    2 => " left",
                    1 => " right",
                    _ => "",
                };
                s.push_str(&format!(" {kind}{side} at {:.0} m;", at - self.s0));
            }
            self.log(&s);
        }
    }
}

// ---------------------------------------------------------------------------
// PengVIn NativeMod config handles & wrapper
// ---------------------------------------------------------------------------

#[derive(Default)]
struct ConfigIds {
    enabled: AtomicU32,
    road_only: AtomicU32,
    debug: AtomicU32,
    marker_scale: AtomicU32,
    marker_opacity: AtomicU32,
    marker_thickness: AtomicU32,
    marker_tilt: AtomicU32,
    waypoint_color: AtomicU32,
    mission_color: AtomicU32,
    spacing: AtomicU32,
    spacing_seconds: AtomicU32,
    min_distance: AtomicU32,
    max_distance: AtomicU32,
    max_count: AtomicU32,
    fade: AtomicU32,
    fade_time_ms: AtomicU32,
    glow: AtomicU32,
    turn_signs: AtomicU32,
    keep_signs: AtomicU32,
    keep_angle: AtomicU32,
    sign_scale: AtomicU32,
    sign_height: AtomicU32,
    sign_max_distance: AtomicU32,

    speed_trace: AtomicU32,
    trace_sample_step: AtomicU32,
    trace_max_count: AtomicU32,
    trace_width_scale: AtomicU32,
    trace_thickness: AtomicU32,
}

struct GpsHudMod {
    host: Host,
    toggle_pending: AtomicBool,
    debug_toggle_pending: AtomicBool,
    restore_defaults_pending: AtomicBool,
    syncing_config: AtomicBool,
    cfgs: ConfigIds,
    engine: Mutex<GpsEngine>,
    overlay: Mutex<OverlayState>,
}

impl GpsHudMod {
    /// Pushes `s` back into all registered PengVIn Mod Menu controls without holding `self.engine`.
    fn sync_config_from_settings(&self, s: &Settings) {
        self.syncing_config.store(true, Ordering::Release);
        let cfg = self.host.config();

        let set_b = |slot: &AtomicU32, v: bool| {
            let id = slot.load(Ordering::Relaxed);
            if id != 0 {
                let _ = cfg.set_bool(id, v);
            }
        };
        let set_i = |slot: &AtomicU32, v: i64| {
            let id = slot.load(Ordering::Relaxed);
            if id != 0 {
                let _ = cfg.set_int(id, v);
            }
        };
        let set_f = |slot: &AtomicU32, v: f64| {
            let id = slot.load(Ordering::Relaxed);
            if id != 0 {
                let _ = cfg.set_float(id, v);
            }
        };
        let set_c = |slot: &AtomicU32, name: &str| {
            let id = slot.load(Ordering::Relaxed);
            if id != 0
                && let Some(idx) = color_index_of(name)
            {
                let _ = cfg.set_choice(id, idx as u32);
            }
        };

        set_b(&self.cfgs.enabled, s.enabled);
        set_b(&self.cfgs.road_only, s.road_only);
        set_b(&self.cfgs.debug, s.debug);
        set_f(
            &self.cfgs.marker_scale,
            f64::from(s.arrow_marker_scale.clamp(0.5, 5.0)),
        );
        set_f(
            &self.cfgs.marker_opacity,
            f64::from(s.arrow_marker_opacity.clamp(0.1, 1.0)),
        );
        set_f(
            &self.cfgs.marker_thickness,
            f64::from(s.arrow_marker_thickness.clamp(0.05, 1.0)),
        );
        set_i(
            &self.cfgs.marker_tilt,
            s.arrow_marker_tilt.round().clamp(0.0, 80.0) as i64,
        );
        set_c(&self.cfgs.waypoint_color, &s.waypoint_color);
        set_c(&self.cfgs.mission_color, &s.mission_color);
        set_f(&self.cfgs.spacing, f64::from(s.spacing.clamp(4.0, 60.0)));
        set_f(
            &self.cfgs.spacing_seconds,
            f64::from(s.spacing_seconds.clamp(0.0, 3.0)),
        );
        set_i(
            &self.cfgs.min_distance,
            s.min_distance.round().clamp(0.0, 60.0) as i64,
        );
        set_i(
            &self.cfgs.max_distance,
            s.max_distance.round().clamp(20.0, 200.0) as i64,
        );
        set_i(&self.cfgs.max_count, s.max_count.clamp(1, 30) as i64);
        set_b(&self.cfgs.fade, s.fade);
        set_i(
            &self.cfgs.fade_time_ms,
            i64::from(s.fade_time_ms.clamp(50, 2000)),
        );
        set_b(&self.cfgs.glow, s.glow);
        set_b(&self.cfgs.turn_signs, s.turn_signs);
        set_b(&self.cfgs.keep_signs, s.keep_signs);
        set_i(
            &self.cfgs.keep_angle,
            s.keep_angle.round().clamp(0.0, 80.0) as i64,
        );
        set_f(
            &self.cfgs.sign_scale,
            f64::from(s.sign_marker_scale.clamp(0.5, 10.0)),
        );
        set_f(
            &self.cfgs.sign_height,
            f64::from(s.sign_height.clamp(0.5, 30.0)),
        );
        set_i(
            &self.cfgs.sign_max_distance,
            s.sign_max_distance.round().clamp(20.0, 400.0) as i64,
        );

        set_b(&self.cfgs.speed_trace, s.speed_trace);
        set_f(
            &self.cfgs.trace_sample_step,
            f64::from(s.trace_sample_step.clamp(1.5, 20.0)),
        );
        set_i(
            &self.cfgs.trace_max_count,
            s.trace_max_count.clamp(10, 120) as i64,
        );
        set_f(
            &self.cfgs.trace_width_scale,
            f64::from(s.trace_width_scale.clamp(0.2, 6.0)),
        );
        set_f(
            &self.cfgs.trace_thickness,
            f64::from(s.trace_thickness.clamp(0.02, 1.0)),
        );

        self.syncing_config.store(false, Ordering::Release);
    }
}

impl NativeMod for GpsHudMod {
    const HAS_OVERLAY: bool = true;
    const HAS_KEY_LISTENER: bool = false;

    fn init(host: Host) -> Result<Self, String> {
        let dir = PathBuf::from(host.data_dir());
        let _ = fs::create_dir_all(&dir);

        let engine = GpsEngine::new(host, dir.clone());

        host.log(
            LogLevel::Info,
            &format!(
                "GpsArrows: v1.6.0 loaded on PengVIn native Rust ABI v1 (data dir: {}, build {})",
                dir.display(),
                host.title_timestamp()
            ),
        );

        Ok(Self {
            host,
            toggle_pending: AtomicBool::new(false),
            debug_toggle_pending: AtomicBool::new(false),
            restore_defaults_pending: AtomicBool::new(false),
            syncing_config: AtomicBool::new(false),
            cfgs: ConfigIds::default(),
            engine: Mutex::new(engine),
            overlay: Mutex::new(OverlayState::default()),
        })
    }

    fn register(&self, host: Host) -> Result<(), String> {
        let user = std::ptr::from_ref(self) as usize;
        let init = {
            let eng = self.engine.lock().unwrap_or_else(|e| e.into_inner());
            eng.s.clone()
        };

        let default_toggle = if init.toggle_key != 0 {
            KeyChord::key(init.toggle_key)
        } else {
            KeyChord::key(VK_F7)
        };
        let _ = host
            .actions()
            .action("toggle_gps", "Toggle GPS HUD")
            .description("Shows or hides 3D GPS route chevrons and turn signs.")
            .default_key(default_toggle)
            .consume(false)
            .on_trigger(on_toggle_gps, user);

        let _ = host
            .actions()
            .action("toggle_debug", "Toggle GPS debug bar")
            .description("Shows or hides the GPS HUD diagnostic overlay bar.")
            .default_key(KeyChord::key(init.debug_key))
            .consume(false)
            .on_trigger(on_toggle_debug, user);

        let cfg = host.config();
        let mut eng = self.engine.lock().unwrap_or_else(|e| e.into_inner());

        // General
        if let Some(id) = cfg.register_bool(
            "enabled",
            "Enable GPS HUD",
            "Shows 3D GPS route chevrons and turn signs along the minimap route.",
            init.enabled,
            Some(on_enabled_change),
            user,
        ) {
            self.cfgs.enabled.store(id, Ordering::Relaxed);
            eng.s.enabled = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_bool(
            "road_vehicles_only",
            "Road vehicles only",
            "Hide GPS arrows in boats, jet skis, helicopters, planes, and trains.",
            init.road_only,
            Some(on_road_only_change),
            user,
        ) {
            self.cfgs.road_only.store(id, Ordering::Relaxed);
            eng.s.road_only = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_bool(
            "debug",
            "Debug overlay",
            "Show bottom GPS diagnostic bar and periodic log summary.",
            init.debug,
            Some(on_debug_change),
            user,
        ) {
            self.cfgs.debug.store(id, Ordering::Relaxed);
            eng.s.debug = cfg.get_bool(id);
        }

        // Road chevrons
        if let Some(id) = cfg.register_float(
            "marker_scale",
            "Chevron size",
            "Size of the race chevrons on the road (1.0 = default race chevron size).",
            f64::from(init.arrow_marker_scale.clamp(0.5, 5.0)),
            0.5,
            5.0,
            0.1,
            Some(on_marker_scale_change),
            user,
        ) {
            self.cfgs.marker_scale.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.arrow_marker_scale = v.clamp(0.2, 10.0);
            }
        }
        if let Some(id) = cfg.register_float(
            "marker_opacity",
            "Chevron opacity",
            "How opaque the road chevrons are (0.1 to 1.0).",
            f64::from(init.arrow_marker_opacity.clamp(0.1, 1.0)),
            0.1,
            1.0,
            0.05,
            Some(on_marker_opacity_change),
            user,
        ) {
            self.cfgs.marker_opacity.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.arrow_marker_opacity = v.clamp(0.0, 1.0);
            }
        }
        if let Some(id) = cfg.register_float(
            "marker_thickness",
            "Chevron thickness",
            "Thickness share of the chevron. Lower values sit flatter on the road.",
            f64::from(init.arrow_marker_thickness.clamp(0.05, 1.0)),
            0.05,
            1.0,
            0.05,
            Some(on_marker_thickness_change),
            user,
        ) {
            self.cfgs.marker_thickness.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.arrow_marker_thickness = v.clamp(0.05, 1.0);
            }
        }
        if let Some(id) = cfg.register_int(
            "marker_tilt",
            "Chevron tilt (deg)",
            "Degrees the road chevrons lean back toward you, tip up.",
            init.arrow_marker_tilt.round().clamp(0.0, 80.0) as i64,
            0,
            80,
            5,
            Some(on_marker_tilt_change),
            user,
        ) {
            self.cfgs.marker_tilt.store(id, Ordering::Relaxed);
            eng.s.arrow_marker_tilt = (cfg.get_int(id) as f32).clamp(0.0, 80.0);
        }

        // Waypoint colour
        {
            let custom_label = eng
                .custom_waypoint_color
                .as_ref()
                .map(|c| format!("Other: {c}"));
            let mut opts: Vec<&str> = COLOR_LABELS.to_vec();
            let def_idx = match color_index_of(&init.waypoint_color) {
                Some(i) => i as u32,
                None => {
                    if let Some(ref lbl) = custom_label {
                        opts.push(lbl.as_str());
                        COLOR_LABELS.len() as u32
                    } else {
                        0
                    }
                }
            };
            if let Some(id) = cfg.register_choice(
                "waypoint_color",
                "Colour to waypoint",
                "Chevron colour on the way to your map waypoint.",
                &opts,
                def_idx,
                Some(on_waypoint_color_change),
                user,
            ) {
                self.cfgs.waypoint_color.store(id, Ordering::Relaxed);
                let idx = cfg.get_choice(id) as usize;
                let chosen = COLOR_NAMES
                    .get(idx)
                    .copied()
                    .map(str::to_owned)
                    .or_else(|| eng.custom_waypoint_color.clone())
                    .unwrap_or_else(|| "COLOR_PERSONAL".to_owned());
                eng.s.waypoint_color_hash = joaat(&chosen);
                eng.s.waypoint_color = chosen;
            }
        }

        // Mission colour
        {
            let custom_label = eng
                .custom_mission_color
                .as_ref()
                .map(|c| format!("Other: {c}"));
            let mut opts: Vec<&str> = COLOR_LABELS.to_vec();
            let def_idx = match color_index_of(&init.mission_color) {
                Some(i) => i as u32,
                None => {
                    if let Some(ref lbl) = custom_label {
                        opts.push(lbl.as_str());
                        COLOR_LABELS.len() as u32
                    } else {
                        1
                    }
                }
            };
            if let Some(id) = cfg.register_choice(
                "mission_color",
                "Colour on missions",
                "Chevron colour on the game's own routes, such as missions.",
                &opts,
                def_idx,
                Some(on_mission_color_change),
                user,
            ) {
                self.cfgs.mission_color.store(id, Ordering::Relaxed);
                let idx = cfg.get_choice(id) as usize;
                let chosen = COLOR_NAMES
                    .get(idx)
                    .copied()
                    .map(str::to_owned)
                    .or_else(|| eng.custom_mission_color.clone())
                    .unwrap_or_else(|| "COLOR_PINK".to_owned());
                eng.s.mission_color_hash = joaat(&chosen);
                eng.s.mission_color = chosen;
            }
        }

        if let Some(id) = cfg.register_float(
            "spacing",
            "Arrow spacing (m)",
            "Base distance in metres between consecutive road arrows when slow.",
            f64::from(init.spacing.clamp(4.0, 60.0)),
            4.0,
            60.0,
            1.0,
            Some(on_spacing_change),
            user,
        ) {
            self.cfgs.spacing.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.spacing = v.clamp(2.0, 60.0);
            }
        }
        if let Some(id) = cfg.register_float(
            "spacing_seconds",
            "Spacing at speed (s)",
            "At speed, seconds of driving between arrows (0 = always use fixed spacing).",
            f64::from(init.spacing_seconds.clamp(0.0, 3.0)),
            0.0,
            3.0,
            0.1,
            Some(on_spacing_seconds_change),
            user,
        ) {
            self.cfgs.spacing_seconds.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.spacing_seconds = v.clamp(0.0, 5.0);
            }
        }
        if let Some(id) = cfg.register_int(
            "min_distance",
            "Nearest arrow (m)",
            "No arrows closer to the car than this distance.",
            init.min_distance.round().clamp(0.0, 60.0) as i64,
            0,
            60,
            1,
            Some(on_min_distance_change),
            user,
        ) {
            self.cfgs.min_distance.store(id, Ordering::Relaxed);
            eng.s.min_distance = (cfg.get_int(id) as f32).clamp(0.0, 60.0);
        }
        if let Some(id) = cfg.register_int(
            "max_distance",
            "Farthest arrow (m)",
            "No arrows further than this when slow (extended at speed).",
            init.max_distance.round().clamp(20.0, 200.0) as i64,
            20,
            200,
            5,
            Some(on_max_distance_change),
            user,
        ) {
            self.cfgs.max_distance.store(id, Ordering::Relaxed);
            eng.s.max_distance = (cfg.get_int(id) as f32).clamp(20.0, 200.0);
        }
        eng.s.max_distance = eng.s.max_distance.max(eng.s.min_distance + 5.0);
        eng.s.keep_distance = if eng.s.keep_distance_explicit {
            eng.s.keep_distance.min(eng.s.min_distance)
        } else {
            eng.s.min_distance
        };

        if let Some(id) = cfg.register_int(
            "max_count",
            "Max road arrows",
            "Maximum number of route arrows drawn ahead at once.",
            init.max_count as i64,
            1,
            30,
            1,
            Some(on_max_count_change),
            user,
        ) {
            self.cfgs.max_count.store(id, Ordering::Relaxed);
            eng.s.max_count = cfg.get_int(id).clamp(1, 30) as usize;
        }
        if let Some(id) = cfg.register_bool(
            "fade",
            "Fade in and out",
            "Arrows and turn signs fade in and out instead of popping.",
            init.fade,
            Some(on_fade_change),
            user,
        ) {
            self.cfgs.fade.store(id, Ordering::Relaxed);
            eng.s.fade = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_int(
            "fade_time_ms",
            "Fade time (ms)",
            "How long a fade-in or fade-out takes in milliseconds.",
            i64::from(init.fade_time_ms.clamp(50, 2000)),
            50,
            2000,
            50,
            Some(on_fade_time_ms_change),
            user,
        ) {
            self.cfgs.fade_time_ms.store(id, Ordering::Relaxed);
            eng.s.fade_time_ms = cfg.get_int(id).clamp(1, 5000) as i32;
        }
        if let Some(id) = cfg.register_bool(
            "glow",
            "Road glow",
            "Light up the road surface around the nearest chevrons.",
            init.glow,
            Some(on_glow_change),
            user,
        ) {
            self.cfgs.glow.store(id, Ordering::Relaxed);
            eng.s.glow = cfg.get_bool(id);
        }

        // Speed trace (Forza-style racing line colouring)
        if let Some(id) = cfg.register_bool(
            "speed_trace",
            "Speed trace (racing line)",
            "Color the road trace by route geometry: green = fast, orange = lift, red = braking/corner. Keeps turn signs.",
            init.speed_trace,
            Some(on_speed_trace_change),
            user,
        ) {
            self.cfgs.speed_trace.store(id, Ordering::Relaxed);
            eng.s.speed_trace = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_float(
            "trace_sample_step",
            "Trace density (m)",
            "Distance between trace markers. Smaller = denser, more Forza-like (uses more markers).",
            f64::from(init.trace_sample_step.clamp(1.5, 20.0)),
            1.5,
            20.0,
            0.5,
            Some(on_trace_sample_step_change),
            user,
        ) {
            self.cfgs.trace_sample_step.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.trace_sample_step = v.clamp(1.5, 20.0);
            }
        }
        if let Some(id) = cfg.register_int(
            "trace_max_count",
            "Trace marker count",
            "Maximum number of speed-trace markers drawn ahead at once.",
            init.trace_max_count.clamp(10, 120) as i64,
            10,
            120,
            5,
            Some(on_trace_max_count_change),
            user,
        ) {
            self.cfgs.trace_max_count.store(id, Ordering::Relaxed);
            eng.s.trace_max_count = cfg.get_int(id).clamp(10, 120) as usize;
        }
        if let Some(id) = cfg.register_float(
            "trace_width_scale",
            "Trace width",
            "Width of the speed-trace chevrons (bigger = more like a ribbon).",
            f64::from(init.trace_width_scale.clamp(0.2, 6.0)),
            0.2,
            6.0,
            0.1,
            Some(on_trace_width_scale_change),
            user,
        ) {
            self.cfgs.trace_width_scale.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.trace_width_scale = v.clamp(0.2, 6.0);
            }
        }
        if let Some(id) = cfg.register_float(
            "trace_thickness",
            "Trace thickness",
            "Thickness of the speed-trace chevrons (lower = flatter on the road).",
            f64::from(init.trace_thickness.clamp(0.02, 1.0)),
            0.02,
            1.0,
            0.01,
            Some(on_trace_thickness_change),
            user,
        ) {
            self.cfgs.trace_thickness.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.trace_thickness = v.clamp(0.02, 1.0);
            }
        }

        // Turn signs
        if let Some(id) = cfg.register_bool(
            "turn_signs",
            "Floating turn signs",
            "Show a floating chevron above upcoming turns, pointing left or right.",
            init.turn_signs,
            Some(on_turn_signs_change),
            user,
        ) {
            self.cfgs.turn_signs.store(id, Ordering::Relaxed);
            eng.s.turn_signs = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_bool(
            "keep_signs",
            "Keep left / right signs",
            "Show a floating sign where game directions say keep left or right.",
            init.keep_signs,
            Some(on_keep_signs_change),
            user,
        ) {
            self.cfgs.keep_signs.store(id, Ordering::Relaxed);
            eng.s.keep_signs = cfg.get_bool(id);
        }
        if let Some(id) = cfg.register_int(
            "keep_angle",
            "Keep sign angle (deg)",
            "Degrees keep left/right signs point down toward your lane (0 = horizontal).",
            init.keep_angle.round().clamp(0.0, 80.0) as i64,
            0,
            80,
            5,
            Some(on_keep_angle_change),
            user,
        ) {
            self.cfgs.keep_angle.store(id, Ordering::Relaxed);
            eng.s.keep_angle = (cfg.get_int(id) as f32).clamp(0.0, 80.0);
        }
        if let Some(id) = cfg.register_float(
            "sign_scale",
            "Turn sign size",
            "Size of the floating turn sign chevron.",
            f64::from(init.sign_marker_scale.clamp(0.5, 10.0)),
            0.5,
            10.0,
            0.5,
            Some(on_sign_scale_change),
            user,
        ) {
            self.cfgs.sign_scale.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.sign_marker_scale = v.clamp(0.2, 10.0);
            }
        }
        if let Some(id) = cfg.register_float(
            "sign_height",
            "Turn sign height (m)",
            "How high above the road the turn sign floats.",
            f64::from(init.sign_height.clamp(0.5, 30.0)),
            0.5,
            30.0,
            0.5,
            Some(on_sign_height_change),
            user,
        ) {
            self.cfgs.sign_height.store(id, Ordering::Relaxed);
            let v = cfg.get_float(id) as f32;
            if v.is_finite() {
                eng.s.sign_height = v.clamp(0.5, 30.0);
            }
        }
        if let Some(id) = cfg.register_int(
            "sign_max_distance",
            "Turn sign distance (m)",
            "Show turn signs for turns within this distance ahead.",
            init.sign_max_distance.round().clamp(20.0, 400.0) as i64,
            20,
            400,
            10,
            Some(on_sign_max_distance_change),
            user,
        ) {
            self.cfgs.sign_max_distance.store(id, Ordering::Relaxed);
            eng.s.sign_max_distance = (cfg.get_int(id) as f32).clamp(20.0, 400.0);
        }

        let _ = cfg.register_button(
            "restore_defaults",
            "Restore defaults",
            "Resets all GPS HUD settings back to their defaults.",
            on_restore_defaults,
            user,
        );

        Ok(())
    }

    fn tick(&self, _frame: u32, _dt: f64, _player_ready: bool) {
        let mut sync_snapshot: Option<Settings> = None;
        let mut sync_enabled: Option<bool> = None;
        let mut sync_debug: Option<bool> = None;

        {
            let Ok(mut eng) = self.engine.lock() else {
                return;
            };

            let now = Instant::now();
            if now.duration_since(eng.last_ini_check) >= Duration::from_secs(1) {
                eng.last_ini_check = now;
                let mtime = ini_mtime(&eng.ini_path());
                if mtime != eng.ini_mtime {
                    eng.reload_settings();
                    sync_snapshot = Some(eng.s.clone());
                }
            }

            if self.restore_defaults_pending.swap(false, Ordering::AcqRel) {
                let path = eng.ini_path();
                let _ = fs::write(&path, DEFAULT_INI);
                eng.hide_all();
                eng.route = Route::default();
                eng.custom_waypoint_color = None;
                eng.custom_mission_color = None;
                eng.load_settings_now();
                eng.log("settings restored to defaults");
                sync_snapshot = Some(eng.s.clone());
                self.host.toast("GPS HUD: defaults restored", 2000);
            }

            let me = player_ped_id(self.host);
            if !eng.started && me.valid() {
                eng.remove_left_markers();
                eng.started = true;
            }

            if self.toggle_pending.swap(false, Ordering::AcqRel) {
                eng.s.enabled = !eng.s.enabled;
                let on = eng.s.enabled;
                sync_enabled = Some(on);
                let msg = if on {
                    "GPS HUD: ON"
                } else {
                    "GPS HUD: OFF"
                };
                self.host.toast(msg, 2000);
                if let Ok(mut ov) = self.overlay.lock() {
                    ov.toast_text = msg.to_owned();
                    ov.toast_on = on;
                    ov.toast_at = Some(now);
                }
                eng.log(if on { "toggled ON" } else { "toggled OFF" });
            }

            if self.debug_toggle_pending.swap(false, Ordering::AcqRel) {
                eng.s.debug = !eng.s.debug;
                sync_debug = Some(eng.s.debug);
            }

            if eng.started {
                let t0 = Instant::now();
                eng.update();
                eng.flush_markers(false);
                let ms = t0.elapsed().as_secs_f64() * 1000.0;
                eng.frame_ms += (ms - eng.frame_ms) * 0.05;
                if ms > eng.peak_ms {
                    eng.peak_ms = ms;
                }
            }

            if eng.s.debug {
                let line = format!(
                    "{} | {:.2} ms a frame (peak {:.1})",
                    eng.status, eng.frame_ms, eng.peak_ms
                );
                if let Ok(mut ov) = self.overlay.lock() {
                    ov.debug_line = Some(line.clone());
                }
                if now.duration_since(eng.last_debug_log) >= Duration::from_secs(3) {
                    eng.last_debug_log = now;
                    eng.log_debug_summary(me, &line);
                }
            } else if let Ok(mut ov) = self.overlay.lock() {
                ov.debug_line = None;
            }
        }

        // Sync back to PengVIn Mod Menu controls outside the engine lock.
        if let Some(ref s) = sync_snapshot {
            self.sync_config_from_settings(s);
        } else {
            if let Some(on) = sync_enabled {
                let id = self.cfgs.enabled.load(Ordering::Relaxed);
                if id != 0 {
                    self.syncing_config.store(true, Ordering::Release);
                    let _ = self.host.config().set_bool(id, on);
                    self.syncing_config.store(false, Ordering::Release);
                }
            }
            if let Some(dbg) = sync_debug {
                let id = self.cfgs.debug.load(Ordering::Relaxed);
                if id != 0 {
                    self.syncing_config.store(true, Ordering::Release);
                    let _ = self.host.config().set_bool(id, dbg);
                    self.syncing_config.store(false, Ordering::Release);
                }
            }
        }
    }

    fn overlay(&self, surface: &Overlay) {
        let Ok(ov) = self.overlay.lock() else { return };
        let s = (surface.height / 1080.0).clamp(0.75, 2.0);

        // Brief toggle status toast pill near top-center.
        if let Some(at) = ov.toast_at {
            let elapsed = at.elapsed().as_secs_f32();
            let total = TOAST_HOLD_SECS + TOAST_FADE_SECS;
            if elapsed < total {
                let alpha = if elapsed <= TOAST_HOLD_SECS {
                    1.0
                } else {
                    (1.0 - (elapsed - TOAST_HOLD_SECS) / TOAST_FADE_SECS).clamp(0.0, 1.0)
                };
                let scale = 0.92 * s;
                let (tw, th) = surface.measure(&ov.toast_text, scale);
                let dot_r = 5.0 * s;
                let pad_x = 18.0 * s;
                let pad_y = 10.0 * s;
                let box_w = tw + pad_x * 2.0 + dot_r * 2.0 + 10.0 * s;
                let box_h = th + pad_y * 2.0;
                let bx = (surface.width - box_w) * 0.5;
                let by = 42.0 * s;

                let accent = if ov.toast_on {
                    [0.25, 0.78, 0.42, alpha]
                } else {
                    [0.90, 0.35, 0.32, alpha]
                };
                surface.rect(
                    bx,
                    by,
                    box_w,
                    box_h,
                    [0.05, 0.07, 0.10, 0.88 * alpha],
                    6.0 * s,
                );
                surface.outline(bx, by, box_w, box_h, accent, 6.0 * s, 1.2 * s);
                surface.circle(
                    bx + pad_x + dot_r,
                    by + box_h * 0.5,
                    dot_r,
                    accent,
                    0.0,
                );
                surface.text(
                    bx + pad_x + dot_r * 2.0 + 10.0 * s,
                    by + (box_h - th) * 0.5,
                    &ov.toast_text,
                    scale,
                    [0.95, 0.96, 0.98, alpha],
                    0,
                );
            }
        }

        // Optional bottom debug bar when Debug=1.
        if let Some(ref debug_line) = ov.debug_line {
            let bar_h = 30.0 * s;
            let bar_y = surface.height - bar_h - 18.0 * s;
            let text = format!("GpsArrows  {debug_line}");
            let scale = 0.78 * s;
            let (_, th) = surface.measure(&text, scale);
            surface.rect(0.0, bar_y, surface.width, bar_h, [0.0, 0.0, 0.0, 0.65], 0.0);
            surface.text(
                surface.width * 0.5,
                bar_y + (bar_h - th) * 0.5,
                &text,
                scale,
                [1.0, 1.0, 1.0, 1.0],
                1,
            );
        }
    }

    fn shutdown(&self) {
        if let Ok(mut eng) = self.engine.lock() {
            if !eng.live_markers.is_empty() {
                eng.markers_dirty = true;
            }
            eng.flush_markers(true);
            eng.log("shutting down");
        }
    }
}

// ---------------------------------------------------------------------------
// Action & Config callbacks
// ---------------------------------------------------------------------------

fn with_mod<F: FnOnce(&GpsHudMod)>(user: usize, f: F) {
    let _ = catch_unwind(AssertUnwindSafe(|| {
        if user == 0 {
            return;
        }
        // SAFETY: `user` is the live pinned `&GpsHudMod` registered in `register`.
        let m = unsafe { &*(user as *const GpsHudMod) };
        f(m);
    }));
}

fn with_engine_cfg<F: FnOnce(&mut GpsEngine)>(user: usize, f: F) {
    with_mod(user, |m| {
        if m.syncing_config.load(Ordering::Acquire) {
            return;
        }
        if let Ok(mut eng) = m.engine.lock() {
            f(&mut eng);
        }
    });
}

unsafe extern "C" fn on_toggle_gps(user: usize, _id: ActionId) {
    with_mod(user, |m| m.toggle_pending.store(true, Ordering::Release));
}

unsafe extern "C" fn on_toggle_debug(user: usize, _id: ActionId) {
    with_mod(user, |m| {
        m.debug_toggle_pending.store(true, Ordering::Release)
    });
}

unsafe extern "C" fn on_restore_defaults(user: usize, _id: ConfigId) {
    with_mod(user, |m| {
        m.restore_defaults_pending.store(true, Ordering::Release)
    });
}

unsafe extern "C" fn on_enabled_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.enabled = value;
        eng.write_ini_key("General", "Enabled", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_road_only_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.road_only = value;
        eng.needs_refresh = true;
        eng.write_ini_key("General", "RoadVehiclesOnly", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_debug_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.debug = value;
        eng.write_ini_key("General", "Debug", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_marker_scale_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.2, 10.0);
        eng.s.arrow_marker_scale = v;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MarkerScale", &format_float_compact(v, 0.1));
    });
}

unsafe extern "C" fn on_marker_opacity_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.0, 1.0);
        eng.s.arrow_marker_opacity = v;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MarkerOpacity", &format_float_compact(v, 0.05));
    });
}

unsafe extern "C" fn on_marker_thickness_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.05, 1.0);
        eng.s.arrow_marker_thickness = v;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MarkerThickness", &format_float_compact(v, 0.05));
    });
}

unsafe extern "C" fn on_marker_tilt_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(0, 80);
        eng.s.arrow_marker_tilt = v as f32;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MarkerTilt", &v.to_string());
    });
}

unsafe extern "C" fn on_waypoint_color_change(user: usize, _id: ConfigId, index: u32) {
    with_engine_cfg(user, |eng| {
        let chosen = COLOR_NAMES
            .get(index as usize)
            .copied()
            .map(str::to_owned)
            .or_else(|| eng.custom_waypoint_color.clone())
            .unwrap_or_else(|| "COLOR_PERSONAL".to_owned());
        eng.s.waypoint_color_hash = joaat(&chosen);
        eng.s.waypoint_color = chosen.clone();
        eng.write_ini_key("Arrows", "WaypointColor", &chosen);
    });
}

unsafe extern "C" fn on_mission_color_change(user: usize, _id: ConfigId, index: u32) {
    with_engine_cfg(user, |eng| {
        let chosen = COLOR_NAMES
            .get(index as usize)
            .copied()
            .map(str::to_owned)
            .or_else(|| eng.custom_mission_color.clone())
            .unwrap_or_else(|| "COLOR_PINK".to_owned());
        eng.s.mission_color_hash = joaat(&chosen);
        eng.s.mission_color = chosen.clone();
        eng.write_ini_key("Arrows", "MissionColor", &chosen);
    });
}

unsafe extern "C" fn on_spacing_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(2.0, 60.0);
        eng.s.spacing = v;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "Spacing", &format_float_compact(v, 1.0));
    });
}

unsafe extern "C" fn on_spacing_seconds_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.0, 5.0);
        eng.s.spacing_seconds = v;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "SpacingSeconds", &format_float_compact(v, 0.1));
    });
}

unsafe extern "C" fn on_min_distance_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(0, 60);
        eng.s.min_distance = v as f32;
        eng.s.max_distance = eng.s.max_distance.max(eng.s.min_distance + 5.0);
        eng.s.keep_distance = if eng.s.keep_distance_explicit {
            eng.s.keep_distance.min(eng.s.min_distance)
        } else {
            eng.s.min_distance
        };
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MinDistance", &v.to_string());
    });
}

unsafe extern "C" fn on_max_distance_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(20, 200);
        eng.s.max_distance = (v as f32).max(eng.s.min_distance + 5.0);
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MaxDistance", &v.to_string());
    });
}

unsafe extern "C" fn on_max_count_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(1, 30);
        eng.s.max_count = v as usize;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "MaxCount", &v.to_string());
    });
}

unsafe extern "C" fn on_fade_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.fade = value;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "Fade", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_fade_time_ms_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(50, 2000);
        eng.s.fade_time_ms = v as i32;
        eng.needs_refresh = true;
        eng.write_ini_key("Arrows", "FadeTimeMs", &v.to_string());
    });
}

unsafe extern "C" fn on_glow_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.glow = value;
        eng.write_ini_key("Arrows", "Glow", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_speed_trace_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.speed_trace = value;
        eng.needs_refresh = true;
        eng.write_ini_key("SpeedTrace", "Enabled", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_trace_sample_step_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(1.5, 20.0);
        eng.s.trace_sample_step = v;
        eng.needs_refresh = true;
        eng.write_ini_key("SpeedTrace", "SampleStep", &format_float_compact(v, 0.5));
    });
}

unsafe extern "C" fn on_trace_max_count_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(10, 120);
        eng.s.trace_max_count = v as usize;
        eng.needs_refresh = true;
        eng.write_ini_key("SpeedTrace", "MaxCount", &v.to_string());
    });
}

unsafe extern "C" fn on_trace_width_scale_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.2, 6.0);
        eng.s.trace_width_scale = v;
        eng.needs_refresh = true;
        eng.write_ini_key("SpeedTrace", "WidthScale", &format_float_compact(v, 0.1));
    });
}

unsafe extern "C" fn on_trace_thickness_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.02, 1.0);
        eng.s.trace_thickness = v;
        eng.needs_refresh = true;
        eng.write_ini_key("SpeedTrace", "Thickness", &format_float_compact(v, 0.01));
    });
}

unsafe extern "C" fn on_turn_signs_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.turn_signs = value;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "Enabled", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_keep_signs_change(user: usize, _id: ConfigId, value: bool) {
    with_engine_cfg(user, |eng| {
        eng.s.keep_signs = value;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "Keep", if value { "1" } else { "0" });
    });
}

unsafe extern "C" fn on_keep_angle_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(0, 80);
        eng.s.keep_angle = v as f32;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "KeepAngle", &v.to_string());
    });
}

unsafe extern "C" fn on_sign_scale_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.2, 10.0);
        eng.s.sign_marker_scale = v;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "MarkerScale", &format_float_compact(v, 0.5));
    });
}

unsafe extern "C" fn on_sign_height_change(user: usize, _id: ConfigId, value: f64) {
    if !value.is_finite() {
        return;
    }
    with_engine_cfg(user, |eng| {
        let v = (value as f32).clamp(0.5, 30.0);
        eng.s.sign_height = v;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "Height", &format_float_compact(v, 0.5));
    });
}

unsafe extern "C" fn on_sign_max_distance_change(user: usize, _id: ConfigId, value: i64) {
    with_engine_cfg(user, |eng| {
        let v = value.clamp(20, 400);
        eng.s.sign_max_distance = v as f32;
        eng.needs_refresh = true;
        eng.write_ini_key("TurnSigns", "MaxDistance", &v.to_string());
    });
}

declare_mod!(GpsHudMod);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fade_step_bounds() {
        assert_eq!(marker_fade_step(-0.5), 0);
        assert_eq!(marker_fade_step(0.0), 0);
        assert_eq!(marker_fade_step(0.5), 4);
        assert_eq!(marker_fade_step(1.0), 8);
        assert_eq!(marker_fade_step(1.5), 8);
    }
}
