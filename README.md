# Speed Trace GPS

Racing-line style **speed trace** on the road for your active minimap GPS route (PengVIn native Linux mod for the title).

Instead of plain route arrows, it draws a **dense, wide, flat ribbon on the asphalt** colored by the route ahead:

- 🟢 **Green** = fast / accelerate
- 🟠 **Orange** = lift / transition
- 🔴 **Red** = braking / sharp corner

It also keeps the floating turn / keep-left-right signs, with an option to turn them off.

## How it works

- Reads the game's own **minimap GPS route** (the same route the minimap uses).
- Estimates speed/braking zones from the **route geometry ahead**:
  - corner curvature gives a lateral-grip corner speed limit;
  - a **backward braking pass** starts red braking zones early enough for each corner and the destination;
  - a **forward acceleration pass** makes the section after each corner exit green again (speed builds up on corner exit, tapering near straight-line top speed);
  - **traffic detected on the route ahead** caps the profile at that vehicle's speed and propagates braking backward when a collision is imminent, so the trace turns red early enough.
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
  - **Speed trace mode** – ON = colored speed trace (racing-line style). OFF = classic waypoint arrows.
  - **Turn signs** – ON = floating 3D turn / keep-left-right signs; OFF = hide them (works in both modes).
    Also `[TurnSigns] Enabled=0/1` in `GpsArrows.ini`.

Default setup is **dense, wide, and at asphalt height**.

## Notes / limits

- Colors use the game's named marker colors (`COLOR_GREEN/ORANGE/RED`), so the gradient is stepped (3 colors), not a continuous RGB gradient.
- The title's marker pool is small, so trace markers are capped (48 by default, at most 56) and only the nearest few turn signs are shown; raising `MaxCount` in the INI past the cap has no effect.
- The trace is rendered as dense 3D chevron markers (game engine markers).
- Built against the GPS route layout for the game build this mod targets (see source).

## Credits

- **Original project (base):** [garuspl/gta6-gps-hud](https://github.com/garuspl/gta6-gps-hud) (GPS HUD / GpsArrows) — the minimap-route reading and 3D chevron rendering this mod is built on. The upstream author granted permission for this fork and added an MIT licence upstream; see the [permission comment](https://github.com/garuspl/gta6-gps-hud/issues/2#issuecomment-8122270525).
- Speed-trace (braking/acceleration coloring), dense flat trace, and simplifications in this repository.
