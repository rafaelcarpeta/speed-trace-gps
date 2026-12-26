//! `GpsArrows.ini` parsing, creation, comment-preserving updates, and hot-reload tracking.

use std::collections::HashMap;
use std::fs;
use std::path::Path;
use std::time::SystemTime;

use pengvin_mod::input::{
    VK_ADD, VK_DECIMAL, VK_DELETE, VK_DIVIDE, VK_END, VK_F1, VK_F7, VK_HOME, VK_INSERT,
    VK_MULTIPLY, VK_NEXT, VK_NUMPAD0, VK_PRIOR, VK_SUBTRACT,
};

use crate::math::joaat;

pub const COLOR_LABELS: [&str; 7] = [
    "Waypoint colour",
    "Pink",
    "Red",
    "Blue",
    "Orange",
    "Green",
    "Yellow",
];
pub const COLOR_NAMES: [&str; 7] = [
    "COLOR_PERSONAL",
    "COLOR_PINK",
    "COLOR_RED",
    "COLOR_BLUE",
    "COLOR_ORANGE",
    "COLOR_GREEN",
    "COLOR_YELLOW",
];

pub fn color_index_of(name: &str) -> Option<usize> {
    COLOR_NAMES
        .iter()
        .position(|c| c.eq_ignore_ascii_case(name.trim()))
}

pub const DEFAULT_INI: &str = "\
; Speed Trace GPS settings. Delete this file to get the defaults back. Saving it re-reads it (within a second).
[General]
Enabled=1
ToggleKey=F7            ; F1..F24, A..Z, 0..9, NUMPAD0..9, HOME, END, ... or 0xNN
DebugKey=NONE
Debug=0                 ; 1: route info on screen and in mod log
RoadVehiclesOnly=1      ; hide the arrows in boats, jet skis, helicopters, planes and trains

[Route]
; the arrows follow the minimap's own GPS route, and only that: with none, they hide
ArriveDistance=20       ; hide the arrows this close to the waypoint

[Arrows]
; the arrows are the game's glowing race chevrons, lying on the road
Height=0.08             ; the arrow's bottom above the road (slightly above asphalt to avoid clipping)
Sink=0                  ; share of the arrow's thickness pushed into the road (0..0.9)
Spacing=18              ; metres between arrows ...
SpacingSeconds=0.8      ; ... or at speed, this many seconds of driving (0: always Spacing)
MinDistance=15          ; no arrows closer to the car than this
MaxDistance=65          ; ... or further than this (more at speed, below)
MaxCount=10
CurveTurnDegrees=15     ; arrows bunch up in bends, at most this much heading change between two
SpeedLookahead=2        ; seconds of driving added to MaxDistance (and to [TurnSigns] MaxDistance)
SpeedMaxDistance=160
Fade=1                 ; fade the arrows and turn signs in when placed and out when dropped ...
FadeTimeMs=400          ; ... over this many milliseconds
KeepDistance=           ; drop an arrow when it is this close ahead (negative: behind the car). Empty: MinDistance
MarkerScale=1.5         ; the chevrons this big (1: the race chevron's own size)
MarkerOpacity=1         ; ... this opaque (0 to 1)
MarkerThickness=0.2     ; ... and this thick, a share of the chevron's own thickness (lower: flatter on the road)
MarkerTilt=0            ; ... and leaning back toward you this many degrees, tip up (easier to see the shape)
WaypointColor=COLOR_PERSONAL ; ... coloured by this colour name on the way to your map waypoint (your waypoint colour)
MissionColor=COLOR_PINK ; ... and by this one on the game's own routes (missions). Also COLOR_RED, COLOR_BLUE, ...
Glow=0                  ; 1: the nearest arrows light the road around them
GlowColor=255,110,0
GlowIntensity=5
GlowRange=5
GlowOffset=0.6          ; the light this high above the arrow
GlowMaxLights=3

[SpeedTrace]
; Racing-line style trace on the road, coloured by the route geometry ahead (like Forza's driving line).
; Red = braking / sharp corner, Orange = lift / medium corner, Green = flat out / straight.
; Only route curves and the destination affect the trace (road relief/slope does not).
Enabled=1               ; 1: draw a dense, coloured speed trace instead of uniform route arrows
SampleStep=2.5          ; metres between trace samples (smaller = denser, more markers)
MaxCount=60             ; maximum trace markers drawn ahead at once
WidthScale=2.4          ; trace chevron width (bigger = wider ribbon on the road)
Thickness=0.05          ; trace chevron thickness (lower = flatter on the asphalt)
Opacity=0.95            ; trace opacity (0 to 1)
StraightSpeedKmh=140    ; speed assumed possible on a straight (used to rate corners)
MaxLatG=0.85            ; cornering grip used for the speed estimate (higher = corners rated faster)
BrakeG=0.75             ; braking limit used to mark braking zones ahead of corners
AccelG=0.35             ; acceleration limit used to mark getting back on power
FastColor=COLOR_GREEN   ; colour for fast / accelerating sections
MidColor=COLOR_ORANGE   ; colour for medium / transition sections
SlowColor=COLOR_RED     ; colour for braking / slow corner sections

[TurnSigns]
; Before a sharp turn, a bigger chevron floats high above the turn, facing you and pointing left or right.
Enabled=1
Source=Game             ; Game: where the game's own directions say turn (the minimap route). Shape: wherever the
                        ; route bends sharply (also used when the game gives no directions)
Keep=1                  ; Game: a sign at \"keep left / right\" too
KeepAngle=30            ; ... pointing this many degrees down from sideways, toward the lane (0: like a turn)
MarkerScale=3           ; the sign this big
MarkerOpacity=1         ; ... this opaque (0 to 1)
TurnDegrees=60          ; Shape: how sharp a turn needs a sign: the route's heading before it vs after it, each over
TurnLook=15             ; ... the stretch TurnLook to 2 x TurnLook metres from the turn
Height=5                ; the floating arrow's centre above the road
MaxDistance=130         ; signs show for turns this far ahead (more at speed)
MinDistance=8           ; ... and go once the car is this close to the turn
";

#[derive(Clone, Debug)]
pub struct Settings {
    pub enabled: bool,
    pub toggle_key: u8,
    pub debug_key: u8,
    pub debug: bool,
    pub road_only: bool,
    pub arrive_distance: f32,
    pub height: f32,
    pub sink: f32,
    pub spacing: f32,
    pub min_distance: f32,
    pub max_distance: f32,
    pub spacing_seconds: f32,
    pub max_count: usize,
    pub curve_turn_degrees: f32,
    pub speed_lookahead: f32,
    pub speed_max_distance: f32,
    pub arrow_marker_scale: f32,
    pub arrow_marker_opacity: f32,
    pub arrow_marker_thickness: f32,
    pub arrow_marker_tilt: f32,
    pub sign_marker_scale: f32,
    pub sign_marker_opacity: f32,
    pub waypoint_color: String,
    pub mission_color: String,
    pub waypoint_color_hash: u32,
    pub mission_color_hash: u32,
    pub turn_signs: bool,
    pub signs_from_game: bool,
    pub keep_signs: bool,
    pub keep_angle: f32,
    pub turn_degrees: f32,
    pub turn_look: f32,
    pub sign_height: f32,
    pub sign_max_distance: f32,
    pub sign_min_distance: f32,
    pub fade: bool,
    pub fade_time_ms: i32,
    pub keep_distance: f32,
    pub keep_distance_explicit: bool,
    pub glow: bool,
    pub glow_rgb: (i32, i32, i32),
    pub glow_intensity: f32,
    pub glow_range: f32,
    pub glow_offset: f32,
    pub glow_max_lights: usize,

    // Speed trace (racing-line style colouring by route geometry)
    pub speed_trace: bool,
    pub trace_sample_step: f32,
    pub trace_max_count: usize,
    pub trace_width_scale: f32,
    pub trace_thickness: f32,
    pub trace_opacity: f32,
    pub trace_straight_speed: f32,
    pub trace_max_lat_g: f32,
    pub trace_brake_g: f32,
    pub trace_accel_g: f32,
    pub trace_fast_color: String,
    pub trace_mid_color: String,
    pub trace_slow_color: String,
    pub trace_fast_color_hash: u32,
    pub trace_mid_color_hash: u32,
    pub trace_slow_color_hash: u32,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            enabled: true,
            toggle_key: VK_F7,
            debug_key: 0,
            debug: false,
            road_only: true,
            arrive_distance: 20.0,
            height: 0.08, // slightly above asphalt to avoid clipping/z-fighting
            sink: 0.0,
            spacing: 18.0,
            min_distance: 15.0,
            max_distance: 65.0,
            spacing_seconds: 0.8,
            max_count: 10,
            curve_turn_degrees: 15.0,
            speed_lookahead: 2.0,
            speed_max_distance: 160.0,
            arrow_marker_scale: 1.5,
            arrow_marker_opacity: 1.0,
            arrow_marker_thickness: 0.2,
            arrow_marker_tilt: 0.0,
            sign_marker_scale: 3.0,
            sign_marker_opacity: 1.0,
            waypoint_color: "COLOR_PERSONAL".to_owned(),
            mission_color: "COLOR_PINK".to_owned(),
            waypoint_color_hash: joaat("COLOR_PERSONAL"),
            mission_color_hash: joaat("COLOR_PINK"),
            turn_signs: true,
            signs_from_game: true,
            keep_signs: true,
            keep_angle: 30.0,
            turn_degrees: 60.0,
            turn_look: 15.0,
            sign_height: 5.0,
            sign_max_distance: 130.0,
            sign_min_distance: 8.0,
            fade: true,
            fade_time_ms: 400,
            keep_distance: 15.0,
            keep_distance_explicit: false,
            glow: false,
            glow_rgb: (255, 110, 0),
            glow_intensity: 5.0,
            glow_range: 5.0,
            glow_offset: 0.6,
            glow_max_lights: 3,

            // Speed trace ON by default: dense, wide, flat on the asphalt.
            speed_trace: true,
            trace_sample_step: 2.5,
            trace_max_count: 60,
            trace_width_scale: 2.4,
            trace_thickness: 0.05,
            trace_opacity: 0.95,
            trace_straight_speed: 38.9, // ~140 km/h
            trace_max_lat_g: 0.85,
            trace_brake_g: 0.75,
            trace_accel_g: 0.35,
            trace_fast_color: "COLOR_GREEN".to_owned(),
            trace_mid_color: "COLOR_ORANGE".to_owned(),
            trace_slow_color: "COLOR_RED".to_owned(),
            trace_fast_color_hash: joaat("COLOR_GREEN"),
            trace_mid_color_hash: joaat("COLOR_ORANGE"),
            trace_slow_color_hash: joaat("COLOR_RED"),
        }
    }
}

pub fn key_from_name(raw: &str, default: u8) -> u8 {
    let k: String = raw
        .chars()
        .filter(|c| !c.is_ascii_whitespace())
        .map(|c| c.to_ascii_uppercase())
        .collect();
    if k.is_empty() || k == "NONE" {
        return 0;
    }
    if let Some(rest) = k.strip_prefix('F')
        && !rest.is_empty()
        && let Ok(n) = rest.parse::<u8>()
        && (1..=24).contains(&n)
    {
        return VK_F1 + n - 1;
    }
    if k.len() == 1 {
        let b = k.as_bytes()[0];
        if b.is_ascii_alphanumeric() {
            return b;
        }
    }
    if let Some(hex) = k.strip_prefix("0X")
        && let Ok(v) = u8::from_str_radix(hex, 16)
    {
        return v;
    }
    if let Some(rest) = k.strip_prefix("NUMPAD")
        && rest.len() == 1
    {
        let b = rest.as_bytes()[0];
        if b.is_ascii_digit() {
            return VK_NUMPAD0 + (b - b'0');
        }
    }
    match k.as_str() {
        "INSERT" => VK_INSERT,
        "DELETE" => VK_DELETE,
        "HOME" => VK_HOME,
        "END" => VK_END,
        "PRIOR" | "PAGEUP" => VK_PRIOR,
        "NEXT" | "PAGEDOWN" => VK_NEXT,
        "MULTIPLY" => VK_MULTIPLY,
        "ADD" => VK_ADD,
        "SUBTRACT" => VK_SUBTRACT,
        "DIVIDE" => VK_DIVIDE,
        "DECIMAL" => VK_DECIMAL,
        _ => default,
    }
}

fn parse_rgb(raw: &str, default: (i32, i32, i32)) -> (i32, i32, i32) {
    let mut parts = raw.split(',').map(|p| p.trim().parse::<i32>());
    if let (Some(Ok(r)), Some(Ok(g)), Some(Ok(b))) = (parts.next(), parts.next(), parts.next()) {
        (r, g, b)
    } else {
        default
    }
}

struct IniMap(HashMap<(String, String), String>);

impl IniMap {
    fn parse(text: &str) -> Self {
        let mut map = HashMap::new();
        let mut sec = String::new();
        for line in text.lines() {
            let t = line.trim();
            if t.is_empty() || t.starts_with(';') || t.starts_with('#') {
                continue;
            }
            if t.starts_with('[') && t.ends_with(']') {
                sec = t[1..t.len() - 1].trim().to_ascii_lowercase();
                continue;
            }
            if let Some((k, v)) = t.split_once('=') {
                let k = k.trim().to_ascii_lowercase();
                let v = match v.find(';') {
                    Some(i) => v[..i].trim(),
                    None => v.trim(),
                };
                map.insert((sec.clone(), k), v.to_owned());
            }
        }
        Self(map)
    }

    fn str<'a>(&'a self, sec: &str, key: &str, def: &'a str) -> &'a str {
        self.0
            .get(&(sec.to_ascii_lowercase(), key.to_ascii_lowercase()))
            .map(String::as_str)
            .filter(|s| !s.is_empty())
            .unwrap_or(def)
    }

    fn opt_str(&self, sec: &str, key: &str) -> Option<&str> {
        self.0
            .get(&(sec.to_ascii_lowercase(), key.to_ascii_lowercase()))
            .map(String::as_str)
            .filter(|s| !s.is_empty())
    }

    fn f32(&self, sec: &str, key: &str, def: f32) -> f32 {
        self.opt_str(sec, key)
            .and_then(|s| s.parse::<f32>().ok())
            .filter(|v| v.is_finite())
            .unwrap_or(def)
    }

    fn i32(&self, sec: &str, key: &str, def: i32) -> i32 {
        self.opt_str(sec, key)
            .and_then(|s| s.parse::<i32>().ok())
            .unwrap_or(def)
    }
}

pub fn ini_mtime(path: &Path) -> Option<SystemTime> {
    fs::metadata(path).ok().and_then(|m| m.modified().ok())
}

pub fn format_float_compact(val: f32, step: f32) -> String {
    let mut dec = 0usize;
    let mut s = step;
    while dec < 4 && (s - s.round()).abs() > 0.001 {
        s *= 10.0;
        dec += 1;
    }
    let mut t = format!("{val:.dec$}");
    if t.contains('.') {
        while t.ends_with('0') {
            t.pop();
        }
        if t.ends_with('.') {
            t.pop();
        }
    }
    t
}

/// Updates a single key in `GpsArrows.ini`, preserving comments, alignment, and line endings.
/// Inserts a missing key at the end of its section, or appends a missing section at EOF.
pub fn ini_write(path: &Path, sec: &str, key: &str, val: &str) -> bool {
    let mut text = fs::read_to_string(path).unwrap_or_default();
    let nl = if text.contains("\r\n") { "\r\n" } else { "\n" };

    let mut pos = 0usize;
    let mut insert_at: Option<usize> = None;
    let mut in_sec = false;
    let mut done = false;

    while pos < text.len() && !done {
        let end = text[pos..].find('\n').map(|o| pos + o);
        let next = end.map_or(text.len(), |e| e + 1);
        let mut line_end = end.unwrap_or(text.len());
        if line_end > pos && text.as_bytes()[line_end - 1] == b'\r' {
            line_end -= 1;
        }
        let line = &text[pos..line_end];
        let trimmed_start = line.find(|c: char| c != ' ' && c != '\t');

        if let Some(a) = trimmed_start {
            let first = line.as_bytes()[a];
            if first == b'[' {
                let name = match line[a + 1..].find(']') {
                    Some(b) => &line[a + 1..a + 1 + b],
                    None => &line[a + 1..],
                };
                in_sec = name.trim().eq_ignore_ascii_case(sec);
                if in_sec {
                    insert_at = Some(next);
                }
            } else if in_sec {
                if first != b';'
                    && let Some(eq) = line.find('=')
                {
                    let k = line[a..eq].trim_end_matches([' ', '\t']);
                    if k.eq_ignore_ascii_case(key) {
                        let mut v = val.to_owned();
                        if let Some(c_rel) = line[eq..].find(';') {
                            let c = eq + c_rel;
                            let avail = c.saturating_sub(eq + 1);
                            if v.len() + 1 < avail {
                                v.extend(std::iter::repeat_n(' ', avail - v.len()));
                            } else {
                                v.push(' ');
                            }
                            v.push_str(&line[c..]);
                        }
                        let replacement = format!("{}{}", &line[..=eq], v);
                        text.replace_range(pos..line_end, &replacement);
                        done = true;
                        break;
                    }
                }
                insert_at = Some(next);
            }
        }
        pos = next;
    }

    if !done {
        let mut add = format!("{key}={val}{nl}");
        match insert_at {
            None => {
                if !text.is_empty() && !text.ends_with('\n') {
                    text.push_str(nl);
                }
                text.push_str(nl);
                text.push('[');
                text.push_str(sec);
                text.push(']');
                text.push_str(nl);
                text.push_str(&add);
            }
            Some(at) => {
                if at == text.len() && !text.is_empty() && !text.ends_with('\n') {
                    add.insert_str(0, nl);
                }
                text.insert_str(at, &add);
            }
        }
    }

    if let Some(parent) = path.parent() {
        let _ = fs::create_dir_all(parent);
    }
    let tmp = path.with_extension("ini.tmp");
    if fs::write(&tmp, text.as_bytes()).is_err() {
        let _ = fs::remove_file(&tmp);
        return false;
    }
    if fs::rename(&tmp, path).is_err() {
        let _ = fs::remove_file(&tmp);
        return false;
    }
    true
}

pub fn load_settings(path: &Path) -> (Settings, Option<SystemTime>, Vec<String>) {
    let mut notes = Vec::new();
    if !path.exists() {
        if let Some(parent) = path.parent() {
            let _ = fs::create_dir_all(parent);
        }
        if fs::write(path, DEFAULT_INI).is_ok() {
            notes.push(format!("wrote the default {}", path.display()));
        }
    }
    let mtime = ini_mtime(path);
    let text = fs::read_to_string(path).unwrap_or_else(|_| DEFAULT_INI.to_owned());
    let ini = IniMap::parse(&text);
    let mut s = Settings::default();

    s.enabled = ini.i32("General", "Enabled", 1) != 0;
    s.toggle_key = key_from_name(ini.str("General", "ToggleKey", "F7"), VK_F7);
    s.debug_key = key_from_name(ini.str("General", "DebugKey", "NONE"), 0);
    s.debug = ini.i32("General", "Debug", 0) != 0;
    s.road_only = ini.i32("General", "RoadVehiclesOnly", 1) != 0;

    s.arrive_distance = ini.f32("Route", "ArriveDistance", s.arrive_distance);

    if ini.i32("Arrows", "Marker", 1) == 0 || ini.i32("TurnSigns", "Marker", 1) == 0 {
        notes.push(
            "the LED arrow props are gone: Marker=0 is ignored, the arrows are always race chevrons"
                .to_owned(),
        );
    }

    s.height = ini.f32("Arrows", "Height", 0.08);
    s.sink = ini.f32("Arrows", "Sink", 0.0).clamp(0.0, 0.9);
    s.spacing = ini.f32("Arrows", "Spacing", 18.0).max(2.0);
    s.spacing_seconds = ini.f32("Arrows", "SpacingSeconds", 0.8).clamp(0.0, 5.0);
    s.min_distance = ini.f32("Arrows", "MinDistance", 15.0);
    s.max_distance = ini.f32("Arrows", "MaxDistance", 65.0).max(s.min_distance + 5.0);
    s.max_count = ini.i32("Arrows", "MaxCount", 10).clamp(1, 30) as usize;
    s.curve_turn_degrees = ini.f32("Arrows", "CurveTurnDegrees", 15.0).clamp(0.0, 90.0);
    s.speed_lookahead = ini.f32("Arrows", "SpeedLookahead", 2.0).clamp(0.0, 10.0);
    s.speed_max_distance = ini.f32("Arrows", "SpeedMaxDistance", 160.0);
    s.fade = ini.i32("Arrows", "Fade", 1) != 0;
    s.fade_time_ms = ini.i32("Arrows", "FadeTimeMs", 400).max(1);
    s.keep_distance_explicit = ini.opt_str("Arrows", "KeepDistance").is_some();
    s.keep_distance = ini
        .f32("Arrows", "KeepDistance", s.min_distance)
        .min(s.min_distance);
    s.glow = ini.i32("Arrows", "Glow", 0) != 0;
    s.glow_rgb = parse_rgb(ini.str("Arrows", "GlowColor", "255,110,0"), (255, 110, 0));
    s.glow_intensity = ini.f32("Arrows", "GlowIntensity", 5.0).clamp(0.0, 2000.0);
    s.glow_range = ini.f32("Arrows", "GlowRange", 5.0).clamp(0.5, 40.0);
    s.glow_offset = ini.f32("Arrows", "GlowOffset", 0.6);
    s.glow_max_lights = ini.i32("Arrows", "GlowMaxLights", 3).max(0) as usize;
    s.arrow_marker_scale = ini.f32("Arrows", "MarkerScale", 1.5).clamp(0.2, 10.0);
    s.arrow_marker_opacity = ini.f32("Arrows", "MarkerOpacity", 1.0).clamp(0.0, 1.0);
    s.arrow_marker_thickness = ini.f32("Arrows", "MarkerThickness", 0.2).clamp(0.05, 1.0);
    s.arrow_marker_tilt = ini.f32("Arrows", "MarkerTilt", 0.0).clamp(0.0, 80.0);
    s.waypoint_color = ini.str("Arrows", "WaypointColor", "COLOR_PERSONAL").to_owned();
    s.mission_color = ini.str("Arrows", "MissionColor", "COLOR_PINK").to_owned();
    s.waypoint_color_hash = joaat(&s.waypoint_color);
    s.mission_color_hash = joaat(&s.mission_color);
    if joaat("COLOR_RED") != 0x333F_C632 {
        notes.push(format!(
            "BUG: the colour name hash is wrong (COLOR_RED gives {:08X})",
            joaat("COLOR_RED")
        ));
    }

    s.turn_signs = ini.i32("TurnSigns", "Enabled", 1) != 0;
    s.sign_marker_scale = ini.f32("TurnSigns", "MarkerScale", 3.0).clamp(0.2, 10.0);
    s.sign_marker_opacity = ini.f32("TurnSigns", "MarkerOpacity", 1.0).clamp(0.0, 1.0);
    s.signs_from_game = !ini
        .str("TurnSigns", "Source", "Game")
        .eq_ignore_ascii_case("Shape");
    s.keep_signs = ini.i32("TurnSigns", "Keep", 1) != 0;
    s.keep_angle = ini.f32("TurnSigns", "KeepAngle", 30.0).clamp(0.0, 80.0);
    s.turn_degrees = ini.f32("TurnSigns", "TurnDegrees", 60.0).clamp(10.0, 170.0);
    s.turn_look = ini.f32("TurnSigns", "TurnLook", 15.0).clamp(4.0, 60.0);
    s.sign_height = ini.f32("TurnSigns", "Height", 5.0).clamp(0.5, 30.0);
    s.sign_max_distance = ini.f32("TurnSigns", "MaxDistance", 130.0).clamp(20.0, 400.0);
    s.sign_min_distance = ini.f32("TurnSigns", "MinDistance", 8.0).clamp(-20.0, 100.0);

    // Speed trace (racing-line style colouring by route geometry)
    s.speed_trace = ini.i32("SpeedTrace", "Enabled", 1) != 0;
    s.trace_sample_step = ini.f32("SpeedTrace", "SampleStep", 2.5).clamp(1.5, 20.0);
    s.trace_max_count = ini.i32("SpeedTrace", "MaxCount", 60).clamp(10, 120) as usize;
    s.trace_width_scale = ini.f32("SpeedTrace", "WidthScale", 2.4).clamp(0.2, 6.0);
    s.trace_thickness = ini.f32("SpeedTrace", "Thickness", 0.05).clamp(0.02, 1.0);
    s.trace_opacity = ini.f32("SpeedTrace", "Opacity", 0.95).clamp(0.05, 1.0);
    let straight_kmh = ini.f32("SpeedTrace", "StraightSpeedKmh", 140.0).clamp(40.0, 320.0);
    s.trace_straight_speed = straight_kmh / 3.6;
    s.trace_max_lat_g = ini.f32("SpeedTrace", "MaxLatG", 0.85).clamp(0.2, 2.5);
    s.trace_brake_g = ini.f32("SpeedTrace", "BrakeG", 0.75).clamp(0.2, 3.0);
    s.trace_accel_g = ini.f32("SpeedTrace", "AccelG", 0.35).clamp(0.1, 2.0);
    s.trace_fast_color = ini.str("SpeedTrace", "FastColor", "COLOR_GREEN").to_owned();
    s.trace_mid_color = ini.str("SpeedTrace", "MidColor", "COLOR_ORANGE").to_owned();
    s.trace_slow_color = ini.str("SpeedTrace", "SlowColor", "COLOR_RED").to_owned();
    s.trace_fast_color_hash = joaat(&s.trace_fast_color);
    s.trace_mid_color_hash = joaat(&s.trace_mid_color);
    s.trace_slow_color_hash = joaat(&s.trace_slow_color);

    (s, mtime, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pengvin_mod::input::VK_F10;

    #[test]
    fn key_names_parse() {
        assert_eq!(key_from_name("F7", VK_F7), VK_F7);
        assert_eq!(key_from_name("F10", VK_F7), VK_F10);
        assert_eq!(key_from_name("NONE", VK_F7), 0);
        assert_eq!(key_from_name("0x76", VK_F7), VK_F7);
    }

    #[test]
    fn float_formatting_matches_upstream() {
        assert_eq!(format_float_compact(1.5, 0.1), "1.5");
        assert_eq!(format_float_compact(1.0, 0.05), "1");
        assert_eq!(format_float_compact(0.25, 0.05), "0.25");
        assert_eq!(format_float_compact(0.8, 0.1), "0.8");
    }

    #[test]
    fn ini_write_preserves_comments_and_inserts_missing() {
        let dir = std::env::temp_dir().join(format!("gps_hud_test_{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let path = dir.join("GpsArrows.ini");
        fs::write(&path, DEFAULT_INI).unwrap();

        assert!(ini_write(&path, "TurnSigns", "KeepAngle", "45"));
        assert!(ini_write(&path, "Arrows", "MarkerScale", "2.2"));
        assert!(ini_write(&path, "Arrows", "NewKey", "123"));

        let text = fs::read_to_string(&path).unwrap();
        assert!(text.contains("KeepAngle=45            ; ... pointing this many degrees down"));
        assert!(text.contains("MarkerScale=2.2         ; the chevrons this big"));
        assert!(text.contains("NewKey=123"));

        let (s, _, notes) = load_settings(&path);
        assert!((s.keep_angle - 45.0).abs() < 1e-4);
        assert!((s.arrow_marker_scale - 2.2).abs() < 1e-4);
        assert!(notes.is_empty());

        // Legacy Marker=0 warning check
        assert!(ini_write(&path, "Arrows", "Marker", "0"));
        let (_, _, notes2) = load_settings(&path);
        assert!(notes2.iter().any(|n| n.contains("LED arrow props are gone")));

        let _ = fs::remove_dir_all(&dir);
    }
}
