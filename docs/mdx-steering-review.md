# MDX 2022–24 steering review

## Decision

Keep this investigation offline. Leave vehicle commands, firmware, limits, warnings and factory cruise configuration unchanged. No deployment or merge. The baseline is bfcd2ec. This review concerns ACURA_MDX_4G only. The 2025 refresh has a different configuration.

## What MVL changed

The [slowsteer3 revision](https://github.com/mvl-boston/openpilot/commit/4edbdf1d1134bc7db8eaf4878d30485d64c183c4) pins [opendbc](https://github.com/mvl-boston/opendbc/tree/79e411a7b6489b357b26657fe1ffd44d3d4097b6) and [Panda](https://github.com/mvl-boston/panda/tree/c8379207cd68f90d48a26286dc69f41378689cb9). ACpilot normally sends its steering request through the radar-side path when factory cruise is retained. MVL experiments with an additional path to the steering controller and uses steering feedback and firmware timing to coordinate it with factory traffic. The MDX profile, low-speed eligibility, steering tuning and safety configuration also differ. A speed setting alone cannot reproduce that experiment.

The [author's discussion](https://community.sunnypilot.ai/t/looking-to-test-all-speed-steering-for-honda-bosch-models/8589) describes success on some Odysseys and problems including steering vibration. A 2022 MDX tester reported no low-speed centering with factory longitudinal control on December 14. That report does not establish behavior on every revision. No verified result for this particular 2023 vehicle or proof of collision mitigation compatibility was found. No part of that control strategy was imported.

## Display behavior

The native enabled state includes independent MADS operation. The supplemental MDX badge reports the current lateral request separately. Fresh steering faults take precedence over requests. Stale control data yields unknown. The native warning, blind-spot, view-size and temporary speed-display guards may suppress the badge entirely. The existing manual overlay stays in place when fully disengaged. The label never promises physical steering. The baseline Honda interface can clear both fault flags for the MDX traffic-jam low-speed lockout, so a clean fault summary cannot establish steering availability.

## Offline review

Run with Python 3.14 or newer from the checkout root. Use a local ten-character suffix and only full rlogs from this build. The default segment set covers selected intervals, not the entire drive.

~~~sh
python tools/test_mdx_eps.py
python tools/mdx_eps.py ROUTE_SUFFIX --folder PATH_TO_DOWNLOADS
~~~

The reader checks build and platform, requires a segment end marker, and uses a narrow schema-specific decoder. Unsupported pointers or incomplete frames can reject a segment. Review missing coverage before making comparisons. This is a diagnostic tool, not a validated vehicle-state decoder.

* The three speed bands are empirical comparison bins. They never set an operating threshold.
* Times are relative to the first message of each segment. The report uses the latest preceding samples within 30 ms and counts valid carState observations, not independent maneuvers. No interpolation or carry-over between files.
* Compare the nonzero controller output subset with no driver steering flag across bands. The flag uses a threshold and can miss light driver input. Inspect EPS status and active feedback separately from the steering request. No fresh response stays unknown. A nonzero output is a software command. The active bit cannot establish delivery of an individual command, and the column sensor is not measured assist motor torque.
* Use the raw status transition rows to examine fault onset, driver input, output and angle together. A status change while steering is off does not demonstrate a speed-triggered disengagement. Validate interpretations against the native decoder and independently recorded rack feedback if available.

Validate the display off-device with native alerts, missing inputs, stale samples, alternate vehicles and display scaling. Do not infer ACC, AEB or FCW readiness from this analysis.
