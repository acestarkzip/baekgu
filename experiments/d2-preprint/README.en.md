# D2 evaluation before printing

[한국어](README.md) · **English**

> **Legacy D2 experiment** · The [BAEKGU Unit 1 crawl](../unit1-isaac-0101/README.md) uses different motions and controls.

On one RTX 5070 Ti Laptop 12 GB, **50,000 independent environments** completed six 10-second motions. The lowest sampled free VRAM across three retries was **833 MiB**. All three retries used seed 17. This measures policy evaluation, without training, swarm interactions or physical walking.

## Why the earlier runs stopped

The [earlier study](../d2-capacity/README.en.md) completed 43,000 environments on three seeds. At 50,000 the 2,500 MiB guard stopped the run. A later 3 kg trial at 18 rad/s² stopped at 990 MiB under a 1,000 MiB guard. The recorded reason was low_vram. No allocation failure was established. Retrying with a 500 MiB guard completed the run. These are sampled margins for this workload only.

|Mass kg|Acceleration rad/s²|Minimum free MiB|Forward fall %|Right overload %|Worst joint RMS moving right %|
|---:|---:|---:|---:|---:|---:|
|3.000|18|996|4.784|61.360|117.9|
|3.000|14|833|4.908|61.332|116.3|
|2.325|14|837|3.636|48.836|107.7|

At 3 kg the lower acceleration reduced rightward overload by only 0.028 percentage points while forward falls increased by 0.124 points. At 14 rad/s² the lighter configuration reduced rightward overload by 12.496 points. The left front thigh remained the most loaded joint moving right.

## Evidence through 2027-01-01 18:13 KST

Join [runs](runs.csv) and [motions](motions.csv) by series and id. Five mass40 runs used 40,000 environments and seed 19. The guard stop has no motion rows. Three retries used seed 17. Four design runs used 50,000 environments across two masses and seeds 17 and 19. The seed 17 design run at 3 kg and 18 rad/s² repeats a retry condition with extra instrumentation. It adds no independent seed.

The [36-run plan](plan.csv) crosses two masses and two seeds with nine settings. The baseline uses 18 rad/s², zero base link COM shift, 1–2 steps of delay, full commands and no added stops. Variants change acceleration to 14 or 22, shift the base COM by ±10 mm, extend delay to three steps, halve commands, add angular stops or combine stops and half speed. Each motion has one second of settling. Both baseline masses completed seeds 17 and 19. The remaining 32 runs, including mechanical stops, were cancelled at the [BAEKGU Unit 1 handover](../unit1-isaac-0101/README.md).

Count columns use unique environments per motion. Divide by n and multiply by 100 for percentages. Overload means any joint exceeds the model reference of 0.98 N·m RMS. Group RMS takes the worst pooled joint. P95 and maximum use the worst joint per environment. Empty fields are unmeasured. Velocity units are m/s and rad/s. Adding hip checks found 126 additional environments outside the working range during the 3 kg baseline forward test. Reaching a stop angle does not establish contact force. The clean count excludes falls, invalid environments, overload and excursions. Check velocity separately.

Run `python3 test_preprint.py` here. The [mesh inventory](mesh.csv) covers 22 STL files. Parts 03 and 10 required rounding to nine decimal places in mm for edge pairing. Physical fit, strength and heat remain unverified. Use `python3 export.py "$RESULT_ROOT" "$OUTPUT_DIR"` with local result folders to regenerate the tables. This package supports offline review without publishing raw logs or weights.

Use these results to prioritize clearance and load checks before printing the full assembly.
