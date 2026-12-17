"use strict";
const test = require("node:test");
const assert = require("node:assert/strict");
const { _test } = require("../dist/extension.js");
const { reference, score, pool, statusOf, direction, identify, physical, CFG } = _test;

// Synthetic floor grid at height z, optionally tilted about the y axis.
function floor(z, tiltDeg = 0, step = 0.04, extent = 2) {
  const pts = [], t = Math.tan(tiltDeg * Math.PI / 180);
  for (let x = -extent; x <= extent; x += step)
    for (let y = -extent; y <= extent; y += step)
      pts.push([x, y, z + x * t]);
  return pts;
}
const refAt = z => ({ n: [0, 0, 1], a: [0, 0, z], walls: [], lid: new Float32Array(0), band: CFG.band });

test("reference finds a level floor at the known height", () => {
  const r = reference(floor(-0.10));
  assert.ok(!r.fail, r.fail);
  assert.ok(Math.abs(r.lidarFloorZ - (-0.10)) < 0.005, `floor z ${r.lidarFloorZ}`);
  assert.ok(r.tilt < 0.5, `tilt ${r.tilt}`);
});

test("camera aligned with ground plane scores ~100% green", () => {
  const s = score(floor(-0.10), refAt(-0.10));
  assert.ok(!s.fail, s.fail);
  assert.ok(100 * s.g / s.n > 99);
  assert.ok(Math.abs(s.height) < 5, `height ${s.height} mm`);
  assert.ok(s.angle < 0.5);
});

test("camera floor 100 mm too high scores red, height ~+100 mm", () => {
  const s = score(floor(0.0), refAt(-0.10));
  assert.ok(!s.fail, s.fail);
  assert.ok(100 * s.r / s.n > 99);
  assert.ok(Math.abs(s.height - 100) < 5, `height ${s.height} mm`);
});

test("camera floor 100 mm too low scores blue", () => {
  const s = score(floor(-0.20), refAt(-0.10));
  assert.ok(100 * s.b / s.n > 99);
});

test("tilted camera floor reports the known tilt angle", () => {
  const s = score(floor(-0.10, 3), refAt(-0.10));
  assert.ok(!s.fail, s.fail);
  assert.ok(Math.abs(s.angle - 3) < 0.5, `angle ${s.angle}`);
  assert.ok(100 * s.g / s.n < 60, "tilt should push points out of the green band");
});

test("pool computes per-frame spread and flags disagreement", () => {
  const frame = g => ({ n: 1000, g, r: 1000 - g, b: 0, angle: 0, height: 0 });
  const stable = pool([frame(950), frame(960), frame(940)]);
  assert.equal(stable.status, "Excellent alignment");
  assert.ok(stable.spread.range <= 15 && !stable.spread.unstable);
  const unstable = pool([frame(950), frame(500), frame(940)]);
  assert.ok(unstable.spread.unstable, `range ${unstable.spread.range}`);
  assert.equal(unstable.spread.min, 50);
  assert.equal(unstable.spread.max, 95);
  assert.ok(unstable.spread.stddev > 15);
});

test("pool needs at least minFrames frames", () => {
  const frame = { n: 1000, g: 1000, r: 0, b: 0, angle: 0, height: 0 };
  assert.equal(pool([frame, frame]).status, undefined);
});

test("status thresholds unchanged (not yet validated)", () => {
  assert.equal(statusOf(95), "Excellent alignment");
  assert.equal(statusOf(85), "Good alignment");
  assert.equal(statusOf(70), "Partial alignment");
  assert.equal(statusOf(50), "Poor alignment");
  assert.equal(statusOf(10), "Misaligned");
  assert.equal(direction(30, 5), "mostly above the ground plane");
  assert.equal(direction(5, 30), "mostly below the ground plane");
});

test("identify parses model and unit from namespace; unconfigured model needs manual ground z", () => {
  const id = identify(["/AB123XYZ9/camera/cloud", "/AB123XYZ9/lidar/cloud"]);
  assert.equal(id.model, "AB123");
  assert.equal(id.id, "XYZ9");
  assert.equal(id.baseLinkHeight, null); // MODEL_CONFIG ships empty by design
  assert.ok(identify(["/camera/cloud"]).problem);
  assert.ok(identify(["/AB123XYZ9/a", "/CD456UVW8/b"]).problem); // ambiguous
});

test("physical() merges decoder copies of one camera", () => {
  const list = [
    { topic: "/r/cam/cloud", frame: "cam_depth_optical_frame" },
    { topic: "/r/cam/cloud/cloudini", frame: "cam_color_optical_frame" },
  ];
  const out = physical(list, true);
  assert.equal(out.length, 1);
  assert.equal(out[0].also.length, 1);
});

const { projectPoint, VIEW_PRESETS, clampPitch } = _test;
const near = (a, b) => Math.abs(a - b) < 1e-9;

test("Top preset: forward (+x) is up-screen, left (+y) is left, height ignored", () => {
  const { az, elev } = VIEW_PRESETS.top;
  const fwd = projectPoint(2, 0, 0, az, elev);
  assert.ok(near(fwd[0], 0) && near(fwd[1], -2), `fwd ${fwd}`);
  const left = projectPoint(0, 1, 0, az, elev);
  assert.ok(near(left[0], -1) && near(left[1], 0), `left ${left}`);
  const raised = projectPoint(2, 0, 5, az, elev);
  assert.ok(near(raised[0], fwd[0]) && near(raised[1], fwd[1]));
});

test("Side preset: height is up-screen; orbiting yaw reveals the other side", () => {
  const { az, elev } = VIEW_PRESETS.side;
  const up = projectPoint(0, 0, 1, az, elev);
  assert.ok(near(up[0], 0) && near(up[1], -1), `up ${up}`);
  // A point on the robot's left (+y) is hidden behind the centre line from the
  // side, but a 90-degree yaw orbit brings it fully into view.
  const side = projectPoint(0, 2, 0, az, elev);
  assert.ok(near(side[0], 0) && near(side[1], 0), `side ${side}`);
  const orbited = projectPoint(0, 2, 0, az + Math.PI / 2, elev);
  assert.ok(Math.abs(Math.abs(orbited[0]) - 2) < 1e-9, `orbited ${orbited}`);
});

test("pitch is clamped so the view cannot flip over the poles", () => {
  assert.equal(clampPitch(10), 1.55);
  assert.equal(clampPitch(-10), -1.55);
  assert.equal(clampPitch(0.8), 0.8);
});

const { odomMotion, poseMotion, scanStability, classifyMotion, selectStationaryFrames, motionSourceOf } = _test;
const hdr = t => ({ stamp: { sec: Math.floor(t), nsec: Math.round((t % 1) * 1e9) } });
const odom = (t, vx, wz = 0) => ({ header: hdr(t), twist: { twist: { linear: { x: vx, y: 0, z: 0 }, angular: { x: 0, y: 0, z: wz } } } });
const scan = (t, base) => ({ header: hdr(t), range_min: 0.1, range_max: 12,
  ranges: Array.from({ length: 360 }, (_, i) => base + (i % 7) * 0.01) });

test("odometry: cleaning speed is moving, near-zero twist is stationary", () => {
  assert.equal(odomMotion(odom(1, 0.35)).stationary, false);
  assert.equal(odomMotion(odom(1, 0.0)).stationary, true);
  assert.equal(odomMotion(odom(1, 0.0, 0.4)).stationary, false, "turning in place is motion");
  assert.equal(odomMotion({}), null);
});

test("dynamic TF pose speed detects driving and pausing", () => {
  const drive = poseMotion({ t: 0, x: 0, y: 0, yaw: 0 }, { t: 1, x: 0.4, y: 0, yaw: 0 });
  assert.equal(drive.stationary, false);
  const pause = poseMotion({ t: 0, x: 1, y: 2, yaw: 0.5 }, { t: 1, x: 1.001, y: 2, yaw: 0.501 });
  assert.equal(pause.stationary, true);
  assert.equal(poseMotion({ t: 1, x: 0, y: 0, yaw: 0 }, { t: 1, x: 0, y: 0, yaw: 0 }), null);
});

test("LaserScan stability: mm changes stationary, cm shifts moving", () => {
  const still = scanStability(scan(0, 2.0), scan(0.1, 2.004));
  assert.ok(still && still.stationary, JSON.stringify(still));
  const driving = scanStability(scan(0, 2.0), scan(0.1, 1.96));
  assert.ok(driving && !driving.stationary, JSON.stringify(driving));
  assert.equal(scanStability(scan(0, 2), { header: hdr(0.1), ranges: [1, 2] }), null);
});

test("classifyMotion: priority odom > tf > scan, window, unknown fallback", () => {
  const tl = { odom: [{ t: 10, stationary: true }], tf: [], scan: [{ t: 10, stationary: false }] };
  assert.deepEqual(classifyMotion(10, tl), { state: "stationary", source: "odom" });
  // a moving sample inside +-0.25 s spoils the frame even if centre is still
  const tl2 = { odom: [{ t: 10, stationary: true }, { t: 10.2, stationary: false }], tf: [], scan: [] };
  assert.equal(classifyMotion(10, tl2).state, "moving");
  assert.deepEqual(classifyMotion(99, tl), { state: "unknown", source: null });
  assert.equal(motionSourceOf({ odom: [], tf: [{ t: 1 }], scan: [{ t: 1 }] }), "tf");
  assert.equal(motionSourceOf({ odom: [], tf: [], scan: [] }), null);
});

test("selectStationaryFrames finds the pause in the middle of a snapshot", () => {
  // drive 0-4 s, pause 5-8 s, drive again 9-12 s (1 Hz samples)
  const odomTl = Array.from({ length: 13 }, (_, t) => ({ t, stationary: t >= 5 && t <= 8 }));
  const tl = { odom: odomTl, tf: [], scan: [] };
  const frames = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
  // t=5 and t=8 have moving neighbours within the +-0.25 s window? No: samples
  // are 1 s apart, so only the sample at the frame time itself is in-window.
  assert.deepEqual(selectStationaryFrames(frames, tl), [5, 6, 7, 8]);
  const allMoving = { odom: frames.map(t => ({ t, stationary: false })), tf: [], scan: [] };
  assert.deepEqual(selectStationaryFrames(frames, allMoving), []);
});

test("provisional pool scores 1-2 stationary frames when asked", () => {
  const frame = g => ({ n: 1000, g, r: 1000 - g, b: 0, angle: 0, height: 0 });
  assert.equal(pool([frame(950), frame(960)]).status, undefined);
  const p = pool([frame(950), frame(960)], 1);
  assert.equal(p.status, "Excellent alignment");
  assert.equal(p.frames, 2);
});
