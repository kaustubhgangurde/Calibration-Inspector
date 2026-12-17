# Calibration Inspector

A Foxglove / Lichtblick panel extension that answers one question from a
recorded rosbag (MCAP): **are this robot's depth cameras still aligned with
the ground?**

Instead of opening a full calibration toolbox just to check, load the
recording, open the panel, and read the verdict per camera in seconds.
The tool is **offline and read-only** — it never changes robot
configuration, extrinsics, or calibration.

![Panel preview](preview.html) — open `preview.html` in any browser to see
the panel layout with synthetic sample data (header with overall status,
one card per camera with a big green percentage, stacked
green/above/below bar, metrics grid, and a rotatable point-cloud plot).

## How scoring works

1. **Reference ground.** If the recording contains a 3D LiDAR cloud, the
   floor plane is fitted from it (RANSAC + PCA refinement) and vertical
   walls are extracted for an offset cross-check. Without a 3D LiDAR, a
   model ground plane is used at a ground-z you enter (or that is
   configured per robot model — see below).
2. **Camera floor.** Each depth camera's point cloud is transformed into
   the root frame via TF, its floor points are fitted, and every floor
   point is classified against the reference plane:
   - 🟢 **green** — within the green band (default ±30 mm)
   - 🔴 **red** — above the plane
   - 🔵 **blue** — below the plane
3. **Score.** Green percentage pooled over several frames, with
   per-frame spread (min–max and σ) so disagreement between frames is
   visible instead of hidden. Status labels: Excellent (>90%), Good
   (>80%), Partial (≥60%), Poor (≥40%), Misaligned (<40%).
4. **Stationary frames only.** Cleaning/operation snapshots are mostly
   motion, and motion smears floor points. The panel auto-selects
   stationary frames using the best available signal — odometry,
   dynamic TF, or LaserScan frame-to-frame stability — and scores only
   those, reporting e.g. "Scored on 5 stationary frames (of 55 seen, 50
   moving skipped)". If the robot never paused, the result is marked
   provisional instead of presenting a false verdict.
5. **Extras.** Floor height offset (mm), floor tilt angle, wall offsets
   vs the reference LiDAR, a drag-to-orbit Top/Side/3D point plot
   (wheel = zoom, right-drag = pan, Fit = reset), and one-click CSV
   export of every result for tracking calibration drift over time.

## Install

Requires [Foxglove Studio](https://foxglove.dev/) or
[Lichtblick](https://github.com/lichtblick-suite/lichtblick). If your
point clouds are Cloudini-compressed, also install a Cloudini converter
extension so clouds arrive as `sensor_msgs/msg/PointCloud2`.

- **From a release:** download `calibration-inspector-0.8.0.foxe` and
  install it via the extensions panel (or drag it into the app).
- **From source:** zip `package.json`, `README.md`, and
  `dist/extension.js` into a `.foxe` file and install that.

Then open an MCAP recording and add the **Calibration Inspector** panel.

## Usage

1. Load a recording containing TF, depth-camera point clouds, and
   ideally a 3D LiDAR cloud or LaserScans.
2. Pick the reference LiDAR (auto-selected if only one is present).
3. Set the ground z if asked: the height of the ground plane in the
   root frame, e.g. `-0.10` if `base_link` sits 10 cm above the floor.
4. Read the per-camera cards. Click a card to view that camera in the
   plot; export CSV to log the result.

### Robot identification (optional)

If topics follow a `/<MODEL><UNIT>/...` namespace convention (model =
two letters + 2–3 digits, e.g. `/AB123XYZ9/camera/points`), the panel
shows the model/unit and can default the ground z from a per-model
base-link height. `MODEL_CONFIG` in `dist/extension.js` ships empty —
add your own robot:

```js
const MODEL_CONFIG = {
  AB123: { config: "AB123_example", baseLinkHeight: 0.10 },
};
```

Unconfigured robots simply use the manually entered ground z.

## Limitations — read before trusting a verdict

- **Thresholds are unvalidated.** The status cut-offs and ±30 mm band
  are engineering starting points, not acceptance limits. See
  [VALIDATION.md](VALIDATION.md) for the procedure to validate them
  against known-good and known-misaligned robots.
- **Stationary frames required.** Scores from moving frames are
  meaningless; the panel filters them out, but a snapshot with no pause
  yields only a provisional result.
- **Floor slope vs robot pitch** cannot be separated from a single
  recording without a reference LiDAR; a known-flat stationary
  recording is the reference check.
- Model-ground mode (no 3D LiDAR) checks floor alignment only — not
  X/Y translation or yaw. Wall checks need a reference LiDAR and walls
  in view.
- Slow creep, vibration, and parking on a slope are not detected by the
  stationary-frame filter.

## Development

No build step: `dist/extension.js` is the extension. Pure functions are
exported under `_test` for unit tests with synthetic point clouds
(known floor height/tilt/offset, stationary-frame selection, scoring).

```bash
node --check dist/extension.js
node --test "test/*.test.js"
```

## License

MIT
