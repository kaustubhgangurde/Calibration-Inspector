# Validating the alignment thresholds

The status thresholds (>90 / >80 / ≥60 / ≥40 % green) and the ±30 mm green
band are engineering guesses, **not** validated acceptance limits. Only
real robot data can validate them. Do not change the thresholds in code
until this procedure has been run.

## What to collect

For each robot model you support, record stationary MCAPs on a flat floor
facing at least one wall, in three known states:

1. **Known-good** — freshly calibrated with the manufacturer's calibration
   procedure, verified by the normal acceptance check.
2. **Known-misaligned** — deliberately offset one camera (e.g. shim or
   rotate the mount by a measured amount, or apply a known wrong
   extrinsic in a test config) so the true error is known in mm/degrees.
   Restore the correct calibration afterwards.
3. **Borderline** — robots that just pass / just fail the official check,
   if available.

Aim for at least 5 recordings per state per model, different robots if
possible. Note robot ID, model, camera, date, floor type and the official
calibration verdict for each recording.

## How to analyse

1. Run Calibration Inspector on each recording with the default
   ±30 mm band; export the CSV for every run.
2. Plot green % (and floor height / angle / wall offset) grouped by
   known state. Check separation: do known-good robots all score above
   known-misaligned ones? Where do borderline robots fall?
3. Pick thresholds in the gaps between groups, with margin for the
   per-frame spread (σ) you observe. If groups overlap, green % alone is
   not a sufficient acceptance metric — combine with height/angle/walls.
4. Repeat with a couple of green-band values (e.g. ±20 / ±30 / ±50 mm)
   to see which band separates the groups best.
5. Sanity-check repeatability: same robot, same spot, three recordings —
   scores should agree within a few points; if not, fix the recording
   procedure before trusting thresholds.

## Recording the outcome

Write the chosen thresholds, band, dataset (robot IDs, dates, counts per
state) and separation results into this file, bump the version, and only
then update `statusOf()` / `CFG.band` in `dist/extension.js` and the
threshold test in `test/extension.test.js`.
