# Speed Trace GPS

Forza-style **speed trace** on the road for your active minimap GPS route (PengVIn native Linux mod for GTA VI).

Instead of plain route arrows, it draws a **dense, wide, flat ribbon on the asphalt** colored by the route ahead:

- 🟢 **Green** = fast / accelerate
- 🟠 **Orange** = lift / transition
- 🔴 **Red** = braking / sharp corner

It also shows **2D turn-direction icons** on screen for upcoming turns (left/right, sharp, keep, U-turn) instead of 3D floating arrows.

## How it works

- Reads the game's own **minimap GPS route** (the same route the minimap uses).
- Estimates speed/braking zones from the **route geometry ahead** (corner curvature -> target speed -> braking/acceleration profile), so it highlights corners and the destination.
- **Road relief/slope does not affect the trace** — the trace is laid flat at road/asphalt height and only route curves + the destination drive the coloring.
- This is a driving guide (a GPS-route speed trace), not the game's hidden "perfect racing line" and not real grip/physics.

## Install

Copy the built `libspeed_trace_gps.so` and `mod.toml` to your PengVIn mods folder (same as other PengVIn native mods), or build from source:

```bash
cargo build --release
# output: target/release/libspeed_trace_gps.so
```

## Controls & config

- **F7** toggles on/off (configurable in `GpsArrows.ini`).
- In-game: **Pause → Settings → PengVIn → Mods → Speed Trace GPS**
  - **Enable** – show/hide the route guide.
  - **Speed trace mode** – ON = colored speed trace (Forza-style). OFF = classic waypoint arrows.

Default setup is **dense, wide, and at asphalt height**.

## Notes / limits

- Colors use the game's named marker colors (`COLOR_GREEN/ORANGE/RED`), so the gradient is stepped (3 colors), not a continuous RGB gradient.
- The trace is rendered as dense 3D chevron markers (game engine markers).
- Built against the GPS route layout for the game build this mod targets (see source).

## Credits

- **Original project (base):** [garuspl/gta6-gps-hud](https://github.com/garuspl/gta6-gps-hud) (GPS HUD / GpsArrows) — the minimap-route reading and 3D chevron rendering this mod is built on.
- Speed-trace (braking/acceleration coloring), dense flat trace, and simplifications in this repository.
