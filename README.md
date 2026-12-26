# Speed Trace GPS

Forza-style **speed trace** on the road for your active minimap GPS route (PengVIn native Linux mod).

Instead of plain route arrows, it draws a **dense, wide, flat ribbon on the asphalt** colored by the route ahead:

- 🟢 **Green** = fast / accelerate
- 🟠 **Orange** = lift / transition
- 🔴 **Red** = braking / sharp corner

It also keeps the floating turn / keep-left-right signs.

## How it works

- Reads the game's own **minimap GPS route** (the same route the minimap uses).
- Estimates speed/braking zones from the **route geometry ahead** (corner curvature -> target speed -> braking/acceleration profile), so it highlights corners and the destination.
- **Road relief/slope does not affect the trace** — the trace is laid flat at road height and only route curves + destination drive the coloring.
- This is a driving guide (a GPS-route speed trace), not the game's hidden "perfect racing line" and not real grip/physics.

## Install

Copy the built `libgps_hud.so` and `mod.toml` to your PengVIn mods folder (same as other PengVIn native mods), or build from source:

```bash
cargo build --release
# output: target/release/libgps_hud.so
```

## Controls & config

- Toggle on/off: **F7** (configurable in **Pause → Settings → PengVIn → Mods** or `GpsArrows.ini`).
- The mod (re)reads `GpsArrows.ini` on save. Delete the file to regenerate defaults.

Default tuning is **dense + wide + on the asphalt** (`[SpeedTrace] Enabled=1, SampleStep=2.5, WidthScale=2.4, Thickness=0.05, Height=0.01`).

## Notes / limits

- Colors use the game's named marker colors (`COLOR_GREEN/ORANGE/RED`), so the gradient is stepped (3 colors), not a continuous RGB gradient.
- The trace is rendered as dense 3D chevron markers (game engine markers), so very dense settings use more markers.
- Built against the GPS route layout for the game build this mod targets (see source).

## Credits

Based on **GPS HUD / GpsArrows** by [garuspl](https://github.com/garuspl/gta6-gps-hud). Speed-trace recolor/density adaptation in this repo.
