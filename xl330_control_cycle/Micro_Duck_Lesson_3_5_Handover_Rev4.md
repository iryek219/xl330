# Micro Duck project handover · Revision 4

**Lesson 3.5 — Combined Feedback and Command Cycle**  
**Status on 19 December 2026** — Short torque-disabled benchmarks complete. Begin Lesson 3.6.1 with an ordinary Sync Read endurance test.

One OpenRB-150 ran 18 XL330 actuators at **50.000 Hz for 500 measured cycles**, about 10 seconds. No measured deadline misses or skipped releases were reported. The slowest observed response was **15.386 ms**, leaving **4.614 ms** before the 20 ms deadline. Longer runs, fault handling within a deadline and powered motion remain untested.

## Where to resume

Read `xl330_control_cycle.ino` and `xl330_cycle_report.py` before implementing Lesson 3.6. Keep the original benchmark as a reference. The eight runs are consolidated in `xl330_lesson_3_5_results.csv`. The USB diagnostic and its measurements are in `xl330_usb_timing.ino` and `usb_timing.csv`. The eight `control_cycle_*_report.txt` files are statistical reports with a manually recorded supply current at the end of each. Raw cycle logs were unavailable for independent per-cycle verification.

## Preserve the bench setup and fault handling

- One OpenRB-150 bus master, Dynamixel2Arduino, `Serial1`, automatic direction (`-1`), Protocol 2.0, 1 Mbps, USB monitor 115200. Keep the existing wiring. Configure exactly the attached IDs, 1 through N for N = 2, 8, 12 or 18.
- XL330-M288-T, model 1200. Keep the 500 µs Return Delay Time, Operating Mode 3, Drive Mode 0 and 30 ms receive timeout for the baseline. Keep 5.0 V, 1.0 A current limit, VIN(DXL) and unloaded shafts. Switch off actuator power before rewiring.
- **Torque must already be off. Never write Torque Enable, Goal Position or EEPROM. No firmware updates.** The only actuator write is four-byte Profile Velocity RAM at address 112, including restoration.
- Preserve preflight checks for configuration, startup torque, watchdog, limits, torque, hardware errors and telemetry. Save the original profiles. Reject incomplete feedback, packet errors, alerts and out-of-range positions before issuing a command.
- On a clean finish, verify the final commands, check safety, restore the original profiles and verify restoration and safety. On a fault, detected USB loss or operator stop, halt bus traffic without retries or automatic restoration. Report any unverified profile changes. Power off and inspect before restarting. The existing sketch uses `r` to run once and `s` to abort.

## What ran

Each cycle uses one ordinary Sync Read of 10 bytes per ID starting at 126. Decode signed little-endian Present Current (2 bytes), Present Velocity (4) and Present Position (4). JointState retains raw values, radians, rad/s, validity and the host acquisition-end timestamp. The timestamp does not establish simultaneous sampling.

The simulated policy alternates a reference ±64 counts around each initial position. A bounded position-error correction contributes 0–8 to alternating ID-dependent Profile Velocity bands. Encode four bytes per ID, set `writer.info.is_info_changed = true` and issue one Sync Write. No motion goal is sent.

- **A, 200 ms** — Five warm-ups plus 100 measured cycles per count. Full safety checks, command read-back and telemetry each cycle. USB logging follows execution.
- **C, 20 ms** — Five warm-ups plus 500 measured cycles per count. Full checks at run boundaries, feedback validation every cycle, final command read-back and verified restoration. No scheduled USB printing. This reduced checking is confined to the torque-disabled bench.
- **B, 200 ms with reduced checks** — No separate reports supplied. A and C changed both frequency and diagnostics, so their individual effects cannot be isolated.

## Measured baseline

Communication is the mean of `read_us + write_us`. Policy and safety checks are excluded. Current is the observed bench supply reading, distinct from per-joint Present Current. The two values in each paired column follow the order 5 Hz / 50 Hz.

| IDs | Predicted communication (ms) | Measured communication (ms) | Supply (mA) | 50 Hz mean execution (ms) | 50 Hz maximum response (ms) | 50 Hz P99 absolute jitter (µs) |
|---:|---:|---:|---:|---:|---:|---:|
| 2 | 2.022 | 2.0066 / 2.0204 | 46 / 50 | 2.0779 | 2.173 | 8 |
| 8 | 6.880 | 6.8498 / 6.8490 | 146 / 149 | 7.0005 | 7.131 | 9 |
| 12 | 10.118 | 10.0681 / 10.0679 | 211 / 214 | 10.2867 | 10.436 | 9 |
| 18 | 14.985 | 14.9067 / 14.8941 | 310 / 312 | 15.2140 | 15.386 | 10 |

All eight reports marked the runs complete. Across 400 measured cycles at 5 Hz and 2,000 at 50 Hz there were zero reported misses and zero skipped releases. All communication means were within 0.76% of the model. Only 500 of the 50 Hz cycles used 18 actuators.

**18 actuators at 50 Hz.** Mean read 13.6026 ms, policy 0.2912 ms, write 1.2915 ms. Sync Read took 91.3% of communication time. Mean response 15.2294 ms, P99 15.347 ms. Period jitter ranged from −14 to +10 µs with 4.0 µs standard deviation. Observed 312 mA at 5 V corresponds to 1.56 W with torque disabled. This does not size a supply for motion.

**USB delay resolved.** Across 100 connected samples, the Boolean Serial check averaged 10,005.80 µs, direct `Serial.dtr() || Serial.rts()` averaged 2.14 µs and `Serial.available()` averaged 6.40 µs. The Boolean check accounts for 98.4–99.7% of the previous residual. Avoid `if (Serial)` and `if (!Serial)` in the periodic path. Line flags alone cannot guarantee cable-loss detection. Live logging at 18 IDs averaged 47.118 ms and peaked at 67.358 ms.

## Lesson 3.6.1 — Proposed first experiment

1. Establish a 10-minute ordinary Sync Read reference with 18 IDs at 50 Hz, five warm-ups and 30,000 measured jobs. First validate the new instrumentation in a short two-ID trial. Preserve the Lesson 3.5 command policy, hardware and safety boundaries.
2. Replace the 40-byte record per job. Retaining 30,000 records needs 1.2 MB against 32 KB of SRAM. Use Welford online statistics, extrema, fixed histograms with documented percentile precision, counters and a small bounded buffer of exceptional cycles. Account for monitoring overhead. Defer USB output until the run ends.
3. Preserve absolute 20,000 µs releases and skip expired slots without catch-up bursts. Track misses and skipped releases separately. Execution is finish minus actual start. Response is finish minus scheduled release. A miss means response exceeds 20,000 µs. Jitter is consecutive measured start spacing minus 20,000 µs. Exclude the warm-up transition. Report actual duration and achieved frequency.
4. Compare with the 18-ID baseline above. Provisional targets are zero misses, skips, communication faults and alerts, maximum response ≤20 ms, P99 absolute jitter <100 µs and successful final verification and restoration. Record the supply current. Label all new hardware results pending until measured.

**Later in Lesson 3.6** — Check firmware and library support for Fast Sync Read before benchmarking it against ordinary Sync Read. Then revisit the latency model and fault handling. The current 30 ms receive timeout exceeds the 20 ms deadline. A clean endurance run alone cannot establish a fault-time guarantee.
