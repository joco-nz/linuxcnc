# PlasmaC Decomposition Analysis

## Table of Contents

1. [Overview](#1-overview)
   - [1.4 Arc Radius Consideration](#14-arc-radius-consideration-motioninterparc-radius)
2. [Current Architecture Analysis](#2-current-architecture-analysis)
3. [Functional Decomposition](#3-functional-decomposition)
4. [Component Specifications](#4-component-specifications)
5. [Signal Mapping Between Components](#5-signal-mapping-between-components)
6. [Migration Strategy](#6-migration-strategy)
7. [TODOs and Open Questions](#7-todos-and-open-questions)
8. [Testing and Verification Strategy](#8-testing-and-verification-strategy)
9. [Original Component Logic Audit](#9-original-component-logic-audit)

---

## 1. Overview

### 1.1 Current State

`plasmac.comp` is a single monolithic HAL component (2,564 lines in the current master checkout, version 016) that implements a complete plasma cutting table controller. It contains:

- **144 input pins** (current master; the original analysis counted 130)
- **50 output pins** (current master; the original analysis counted 32)
- **3 temporary/added pins** (`low-cut-volts`, `target-samples`, `target-volts`)
- **114 internal variables**
- **28 states** in the main state machine (lines 362-390)
- **5 enumerated types** for state/stop/move/probe/tool/laser_recovery classification
- **1 arc voltage ring buffer** of 1000 samples

Counts and component specifications below were derived from the earlier revision. The current master adds pins and variables, so use the pin-manifest test and the current source as the authoritative surface.

> **Document baseline:** The original analysis was written against a 2,546-line revision (2026-07/09). The current master `plasmac.comp` is 2,564 lines; line references in this document may differ by a few lines. Verify them against the revision recorded in `plasmac_decomp/baseline.sha` (to be created in Phase 0 of §8.10) before implementing or citing a finding.

### 1.2 Problem Statement

The component is monolithic: all functionality lives in a single `FUNCTION(_)` block executed every servo period. This makes:

- Code review difficult
- Independent testing impossible
- Reuse of individual features in other contexts impractical
- Understanding the data flow challenging

### 1.3 Decomposition Goal

Split `plasmac.comp` into **10 focused HAL components** linked by HAL signals (pins). Each component will have a clear single responsibility.

### 1.4 Arc Radius Consideration (`motion.interp.arc-radius`)

The LinuxCNC motion component exposes `motion.interp.arc-radius` (and `motion.interp.arc-center-x/y/z`) as HAL output pins. These are set by the interpreter when executing G2/G3 arc blocks and are zero when not on an arc. **Access to arc radius is recommended for the decomposed PlasmaC components.** Below is a detailed analysis of where and why it is useful.

#### 1.4.1 Source and Availability

| Pin                          | Direction | Type | Set By                                                            |
| ---------------------------- | --------- | ---- | ----------------------------------------------------------------- |
| `motion.interp.arc-radius`   | out       | real | `emcmot/control.c:2232` — copied from `GM_FIELD_FLOAT_ARC_RADIUS` |
| `motion.interp.arc-center-x` | out       | real | `emcmot/motion.c:615` — set to 0.0 initially                      |
| `motion.interp.arc-center-y` | out       | real | `emcmot/motion.c:616` — set to 0.0 initially                      |
| `motion.interp.arc-center-z` | out       | real | `emcmot/motion.c:617` — set to 0.0 initially                      |

The arc radius is computed in `rs274ngc/interp_convert.cc:1386` as `hypot(dx, dy)` for the active plane, and stored in `block->arc_radius` at line 6624. It is propagated to the HAL pin via `control.c:2232`. When not executing an arc block, the value is set to 0.0 (`control.c:2232` uses the current block's value; `command.c:584` resets it to 0.0 during non-arc transitions).

#### 1.4.2 Plasma Cutting Use Cases for Arc Radius

**A. Inside vs Outside Arc Detection**

For plasma cutting, inside arcs (cutting a hole) and outside arcs (cutting an external profile) have fundamentally different effective cutting speeds at the torch position:

- **Outside arc** (convex): The inside radius of the cut path is `R - kerf/2`, the torch (at kerf/2 offset) travels at a **higher** effective speed than the commanded feed rate.
- **Inside arc** (concave): The inside radius of the cut path is `R + kerf/2`, the torch travels at a **lower** effective speed than commanded.

The inside/outside distinction requires knowing the arc center relative to the torch position. With `arc-center-x/y` and the current X/Y position, the component can determine:

- Is the arc center to the left or right of the direction of travel?
- Is this a G2 (CW) or G3 (CCW) arc? (G-code mode is available from `motion.interp.current-line-type` or can be inferred from the arc direction.)

This detection feeds into:

- **Effective speed calculation**: `effective_speed = commanded_speed * (R_torch / R_path)` where `R_torch = R_path ± kerf/2`
- **Power/velocity matching**: Plasma power should be adjusted for the effective cutting speed, which differs on inside vs outside arcs.

**B. THC Behavior on Arcs**

The torch height control (C2 component) may need arc-radius awareness:

- **Centrifugal effect on plasma stream**: On tight arcs (small radius), the plasma stream may be deflected outward by the combination of gas flow dynamics and the curved path. This can cause the arc voltage to read differently than on a straight line at the same standoff distance.
- **Voltage fluctuation threshold**: The `thc_sample_threshold` and `ok_sample_threshold` parameters might need to be wider for small-radius arcs. A heuristic could be:
  
  ```
  effective_threshold = base_threshold * (1 + k / arc_radius)
  ```
  
  where `k` is a tuning constant. This would prevent false arc-ok failures on tight arcs.
- **PID gain scheduling**: On very tight arcs, the THC PID might need reduced gain to avoid oscillation caused by the combined effect of arc voltage variation and mechanical vibration from the curved path.

**C. Cornerlock on Arcs**

The cornerlock logic (C2) currently checks if `current_velocity * 60 < requested_feed_rate * cornerlock_threshold`. On arcs:

- The **linear** velocity is the same, but the **angular** velocity is `omega = v / R`. Tighter arcs produce higher angular rates, which means more frequent direction changes.
- Cornerlock might need to consider the **rate of change of direction**, not just the linear velocity. A small-radius arc at high feed rate produces the same angular rate as a large-radius arc at proportionally higher feed rate.
- Proposed enhancement: When `arc_radius > 0`, also check `angular_velocity = current_velocity / arc_radius` against a threshold. If angular velocity exceeds a limit, temporarily lock THC to prevent oscillation.

**D. Kerf Compensation (Currently a Placeholder)**

The existing `kerf_width` pin (line 70) is documented as "placeholder for better G-code portability between GUIs." Arc radius enables proper kerf-aware THC behavior:

- On arcs, the kerf offset changes the effective cutting radius. For inside arcs, the kerf effectively **reduces** the cutting radius (torch is farther from the arc center). For outside arcs, the kerf **increases** the cutting radius.
- This affects the standoff distance: if the plasma arc has a physical radius (the plasma stream is not a perfect line), the effective cutting point is offset from the torch tip by the arc radius. This is distinct from kerf (which is a width measurement).
- The `arc-radius` pin, combined with a `plasma-arc-radius` parameter pin, would enable:
  - **Arc radius compensation**: Adjust the THC target height based on the curvature of the cut path. Tighter arcs may require a slightly different standoff to maintain consistent kerf width.
  - **Kerf-based height adjustment**: When cutting inside arcs, the material between the torch and the arc center is narrower, potentially affecting heat dissipation and arc stability.

**E. Pierce Motion on Arc Lead-ins**

When pierce-type is 1 (wiggle) or 2 (ramp), and the lead-in to the pierce point is an arc:

- The wiggle pattern should be oriented relative to the arc tangent, not the global X/Y axes. With arc radius and arc center, the tangent angle at any point on the arc is computable: `tangent_angle = atan2(center_y - y, center_x - x) + PI/2`.
- For ramp pierce (type 2), the ramp direction should follow the arc tangent to avoid cutting into uncut material.

**F. Arc Voltage Sampling on Arcs**

The arc voltage ring buffer (C1) samples at every servo period. On arcs:

- The arc voltage may have a periodic component related to the arc length variation around the curve. The plasma arc tends to be longer on the outside of a curve and shorter on the inside (due to the geometry of the standoff).
- This periodic variation could be distinguished from genuine arc instability by checking if the variation frequency matches the expected arc traversal frequency: `f_variation = velocity / (2 * PI * arc_radius)`.
- If the variation frequency matches, the sampling threshold could be relaxed. If not, it indicates genuine instability.

**G. Feed Rate Adjustment for Arc Cutting**

Some plasma cutting systems reduce feed rate on small-radius arcs to maintain consistent power density at the cut point. This is a well-known practice in CNC machining (called "arc feed reduction" or "corner feed reduction"). With arc radius available:

```
arc_feed_reduction = 1.0 - max_reduction * max(0, (1.0 - min_arc_radius / arc_radius))
```

Where `max_reduction` and `min_arc_radius` are configurable parameters. This would be applied to `requested_feed_rate` during CUT_MODE_01/02.

#### 1.4.3 Recommended Pin Additions

Based on the above analysis, the following pins should be added to the decomposed PlasmaC components:

| Pin                      | Type | Direction | Description                                                           | Used By                         |
| ------------------------ | ---- | --------- | --------------------------------------------------------------------- | ------------------------------- |
| `interp-arc-radius`      | real | in        | Arc radius from `motion.interp.arc-radius` (0 when not on arc)        | C2 (THC), C6 (cut), C5 (pierce) |
| `interp-arc-center-x`    | real | in        | Arc center X from `motion.interp.arc-center-x`                        | C2 (THC), C5 (pierce)           |
| `interp-arc-center-y`    | real | in        | Arc center Y from `motion.interp.arc-center-y`                        | C2 (THC), C5 (pierce)           |
| `plasma-arc-radius`      | real | in        | Physical plasma arc radius (standoff offset) — configurable parameter | C2 (THC), C6 (cut)              |
| `min-arc-radius`         | real | in        | Minimum arc radius before feed reduction kicks in                     | C6 (cut)                        |
| `max-arc-feed-reduction` | real | in        | Maximum feed reduction percentage on small arcs (0-100)               | C6 (cut)                        |

#### 1.4.4 Impact on Component Decomposition

The arc radius pins would be connected as follows in the decomposed architecture:

```
motion.interp.arc-radius ──────────────────────────────────────────┐
motion.interp.arc-center-x ────────────────────────────────────────┤
motion.interp.arc-center-y ────────────────────────────────────────┤
                                                                   ▼
plasma-arc-radius ────────────────────────────────────────────┐    ┌──────────────┐
max-arc-feed-reduction ───────────────────────────────────────┼───►│  C6: plasma_cut │
min-arc-radius ───────────────────────────────────────────────┼───►│               │
plasma-arc-radius ────────────────────────────────────────────┼───►└──────────────┘
                                                               │    ┌──────────────┐
interp-arc-radius ────────────────────────────────────────────┼───►│  C2: plasma_thc │
interp-arc-center-x ──────────────────────────────────────────┼───►│               │
interp-arc-center-y ──────────────────────────────────────────┼───►└──────────────┘
                                                               │
interp-arc-radius ────────────────────────────────────────────┼───►┌──────────────┐
interp-arc-center-x ──────────────────────────────────────────┼───►│  C5: pierce  │
interp-arc-center-y ──────────────────────────────────────────┼───►└──────────────┘
```

#### 1.4.5 Implementation Notes

- Arc radius is only non-zero during G2/G3 arc execution. The component must handle the transition from arc to non-arc (radius goes to 0) gracefully.
- The arc center coordinates are in the G-code work coordinate system. They must be interpreted consistently with the current coordinate system (G54-G59, G54.1, etc.). LinuxCNC's motion component provides these in machine coordinates when `motion.interp.arc-center-*` is set, so no coordinate transformation is needed.
- For the inside/outside arc detection, the component needs to know the G2/G3 mode. This can be inferred from the relationship between arc center, current position, and direction of travel:
  - If `(center - current) × (direction)` is positive, it's one arc direction; if negative, the other.
  - Alternatively, the component can use `motion.interp.current-line-type` if available, or track the last G2/G3 command through a state variable.

---

## 2. Current Architecture Analysis

### 2.1 Execution Model

The entire component runs in one `FUNCTION(_)` call per servo period. The execution flow within this single function is:

```
FUNCTION(_) {
    1. Message level setup (debug_print)
    2. Sample count validation (mode-dependent)
    3. Arc voltage input validation (inf/nan check)
    4. Scaling calculations (resolution, velocity_scale, offset_res)
    5. Active tool detection (cutting/spotting/scribe)
    6. Sensor active detection (breakaway/float/ohmic)
    7. Offset limit violation handling
    8. Z height calculation and output
    9. Current feed rate output
    10. Feed rate to velocity conversion (setup/probe/thc)
    11. Torch off timer processing
    12. External torch off handling
    13. THC enabled status calculation
    14. THC active status calculation
    15. Ohmic detected state
    16. Adaptive feed calculation
    17. Manual cut detection
    18. Abort/pause/wait handling (auto_cut path)
    19. Manual cut abort handling
    20. Arc voltage filtering (lowpass) and output scaling
    21. Low cut voltage safety check
    22. Ohmic sensing debounce logic
    23. Offset probing deployment timer
    24. Arc OK synthesis or passthrough (mode-dependent)
    25. Program state statistics tracking
    26. Puddle jump percent calculation
    27. Jog inhibit logic
    28. Offset set (probe/scribe deployment) logic
    29. MACHINE IS ON/OFF branching
        └── switch(state) { 28 case states }
    30. Status pin output (state_out, stop_type_out)
    31. Debug print (state change tracking)
}
```

### 2.2 State Machine (28 states)

| #   | State                 | Purpose                                                 |
| --- | --------------------- | ------------------------------------------------------- |
| 0   | IDLE                  | Waiting for commands, sensor checks, state transitions  |
| 1   | PROBE_HEIGHT          | Move to probe start height, handle probe offsets        |
| 2   | PROBE_DOWN            | Lower Z to find material surface (float/ohmic)          |
| 3   | PROBE_UP              | Raise Z after probe contact, set zero/target heights    |
| 4   | ZERO_HEIGHT           | Waypoint (currently unused, passes through)             |
| 5   | PIERCE_HEIGHT         | Move to pierce height, prepare for torch ignition       |
| 6   | TORCH_ON              | Ignite torch, manage arc start attempts                 |
| 7   | ARC_OK                | Wait for arc to establish, handle spotting              |
| 8   | PIERCE_DELAY          | Pierce timer with wiggle/ramp motion support            |
| 9   | PUDDLE_JUMP           | Transition from pierce to puddle jump height            |
| 10  | CUT_HEIGHT            | Descend to cut height, enable THC                       |
| 11  | CUT_MODE_01           | Active cutting with PID-based THC (modes 0 & 1)         |
| 12  | CUT_MODE_2            | Active cutting with manual up/down THC (mode 2)         |
| 13  | PAUSE_AT_END          | Delay at end of cut before raising                      |
| 14  | SAFE_HEIGHT           | Raise to safe traverse height                           |
| 15  | MAX_HEIGHT            | Raise to maximum (estop/sensor trigger recovery)        |
| 16  | END_CUT               | Clean up after a single cut                             |
| 17  | END_JOB               | Clean up after entire job, reset all state              |
| 18  | TORCHPULSE            | Torch pulse operation (start/hold/abort)                |
| 19  | PAUSED_MOTION         | Reverse run / paused motion with speed control          |
| 20  | OHMIC_TEST            | Test for shorted torch via ohmic                        |
| 21  | PROBE_TEST            | Probe test sequence                                     |
| 22  | SCRIBING              | Air scribe arm-on/delay/motion sequence                 |
| 23  | CONSUMABLE_CHANGE_ON  | Move X/Y to consumable change position                  |
| 24  | CONSUMABLE_CHANGE_OFF | Return X/Y to zero from consumable change               |
| 25  | CUT_RECOVERY_ON       | Begin cut recovery (laser offset setup)                 |
| 26  | CUT_RECOVERY_OFF      | Return from cut recovery offsets to zero                |
| 27  | DEBUG                 | Debug holding state (never reached in normal operation) |

### 2.3 Identified Functional Modules

From the code analysis, the following distinct functional areas are identified:

| #   | Module                       | Lines                                    | Description                                                   |
| --- | ---------------------------- | ---------------------------------------- | ------------------------------------------------------------- |
| F1  | Arc Voltage Processing       | 787-896                                  | Low-pass filter, scaling, ring buffer, arc_ok synthesis       |
| F2  | Torch Height Control (THC)   | 1757-1900                                | PID controller, cornerlock, voidlock, height override         |
| F3  | Probe & Height Management    | 975-1435                                 | All probe states (PROBE_HEIGHT/DOWN/UP/ZERO), height targets  |
| F4  | Cut State Machine Core       | 967-2448                                 | Main switch statement orchestrating all states                |
| F5  | Torch Ignition & Arc Control | 1495-1571                                | TORCH_ON, ARC_OK states, arc start attempts                   |
| F6  | Pierce Motion Control        | 1572-1729                                | PIERCE_DELAY with wiggle/ramp, PUDDLE_JUMP, CUT_HEIGHT        |
| F7  | Cut Mode Execution           | 1730-1993                                | CUT_MODE_01 and CUT_MODE_2 cutting loops                      |
| F8  | Height Transitions           | 1994-2065                                | PAUSE_AT_END, SAFE_HEIGHT, MAX_HEIGHT                         |
| F9  | Cleanup & Reset              | 2066-2119                                | END_CUT, END_JOB state handling                               |
| F10 | Torch Pulse                  | 2120-2142                                | TORCHPULSE state                                              |
| F11 | Paused Motion                | 2143-2157                                | PAUSED_MOTION for reverse run                                 |
| F12 | Ohmic Test & Probe Test      | 2158-2186                                | OHMIC_TEST, PROBE_TEST                                        |
| F13 | Scribe Control               | 2187-2224                                | SCRIBING state                                                |
| F14 | Consumable Change            | 2225-2343                                | CONSUMABLE_CHANGE_ON/OFF                                      |
| F15 | Cut Recovery                 | 2344-2443                                | CUT_RECOVERY_ON/OFF with laser recovery                       |
| F16 | Program & Statistics         | 898-926                                  | Program state tracking, statistics accumulation               |
| F17 | Sensor & Safety              | 552-575, 672-785                         | Sensor detection, abort handling, error responses             |
| F18 | Feed Rate Management         | 599-617, 1738-1751, 1913-1926            | Feed rate calculation and output                              |
| F19 | Offset Probing               | 838-849, 1084-1120, 1191-1202, 1445-1456 | X/Y probe offset deployment                                   |
| F20 | Global Setup                 | 483-575                                  | Message level, scaling, velocity calculations, tool detection |

### 2.4 Internal Variable Groups

| Group           | Variables                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       | Purpose                                |
| --------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------- |
| Arc voltage     | `arc_voltage_raw`, `arc_voltage_buffer[]`, `arc_voltage_buffer_index`, `last_arc_voltage`, `target_volts`, `target_total`                                                                                                                                                                                                                                                                                                                                                                                       | Arc voltage filtering and sampling     |
| Timers          | `arc_fail_timer`, `arc_lost_timer`, `arc_valid_timer`, `torch_off_timer`, `pierce_timer`, `puddle_jump_timer`, `cut_height_delay_timer`, `pierce_motion_delay_timer`, `pause_at_end_timer`, `paused_motion_timer`, `scribe_arm_timer`, `scribe_on_timer`, `spotting_timer`, `thc_delay_timer`, `thc_activated_timer`, `restart_timer`, `offset_probe_timer`, `ohmic_sense_counts`                                                                                                                               | All delay/timer functionality          |
| Probe/Height    | `probe_start_target`, `probe_velocity`, `probe_offset`, `zero_target`, `cut_target`, `pierce_target`, `pierce_end_target`, `puddle_jump_target`, `safe_target`, `safe_preferred`, `safe_min`, `safe_available`, `safe_alarm`, `safe_height_is_limited`, `offset_min`, `offset_max`, `offset_datum`, `z_pierce`, `z_max`, `cut_height_first`, `cut_height_last`, `height_ovr_counts`, `height_ovr_old`, `probe_at_bottom`, `probe_retry`, `probe_required`, `probe_inhibit`, `probe_testing`, `probe_test_error` | Probe sequence and Z height management |
| Offset          | `x_offset_counts`, `y_offset_counts`, `z_offset_counts`, `x_offset`, `y_offset`, `x_offset_current`, `y_offset_current`, `z_offset_current`, `offset_scale`, `offset_scale_set()`, `res`, `resolution`, `offset_res`, `op_x_target`, `op_y_target`, `op_x_start`, `op_y_start`, `op_x_velocity`, `op_y_velocity`, `op_xy_angle`, `xy_offset_enable`, `z_offset_enable`                                                                                                                                          | X/Y/Z offset management                |
| THC/PID         | `pid_error_now`, `pid_error_old`, `pid_output`, `thc_velocity`, `thc_enabled`, `thc_active`, `thc_activated`, `cornerlock_is_locked`, `voidlock_is_locked`, `voidlock_threshold`, `voidlock_change`, `voidlock_on_count`, `voidlock_off_count`, `target_volts`, `height_override`, `height_ovr_old`, `height_per_volt`                                                                                                                                                                                          | THC PID and safety locks               |
| Arc OK          | `arc_ok_out`, `arc_lost_timer`, `ok_sampler_samples`, `ok_sample_threshold`, `thc_sampler_samples`, `thc_sample_threshold`, `arc_starts`, `arc_max_starts`                                                                                                                                                                                                                                                                                                                                                      | Arc OK detection                       |
| Cut tracking    | `cut_started`, `cut_length`, `first_cut_finished`, `cut_offset`, `cut_recovering`, `auto_cut`, `manual_cut`                                                                                                                                                                                                                                                                                                                                                                                                     | Cut state tracking                     |
| Laser recovery  | `laser_recovery_state`, `laser_x_target`, `laser_y_target`, `laser_x_offset`, `laser_y_offset`                                                                                                                                                                                                                                                                                                                                                                                                                  | Laser alignment recovery               |
| Statistics      | `run_time`, `cut_time`, `torch_time`, `probe_time`, `rapid_time`, `paused_time`, `cut_length`, `pierce_count`                                                                                                                                                                                                                                                                                                                                                                                                   | Job statistics                         |
| Motion/Feed     | `velocity_scale`, `setup_velocity`, `offset_velocity`, `probe_velocity`, `thc_velocity`, `recovery_velocity`, `x_velocity`, `y_velocity`, `requested_feed_rate`, `current_feed_rate`, `adaptive_feed`                                                                                                                                                                                                                                                                                                           | Velocity calculations                  |
| Tool/State      | `state`, `state_old`, `stop_type`, `tool`, `tool_t`, `angle_x_y`, `feed_reduction`, `feed_override`                                                                                                                                                                                                                                                                                                                                                                                                             | State machine and tool tracking        |
| Sensor          | `sensor_active`, `float_detected`, `ohmic_detected`, `ohmic_sense_out`, `ohmic_sense_counts`, `float_switch`, `breakaway`                                                                                                                                                                                                                                                                                                                                                                                       | Sensor handling                        |
| Scribe/Spotting | `scribe_arm`, `scribe_on`, `scribe_pause`, `spotting`, `spotting_timer`                                                                                                                                                                                                                                                                                                                                                                                                                                         | Scribe and spotting control            |
| Pierce motion   | `pierce_type`, `gouge_speed_dist_travelled`, `creep_speed_dist_travelled`, `gouge_speed_scale`, `creep_speed_scale`, `pierce_old_x`, `pierce_old_y`                                                                                                                                                                                                                                                                                                                                                             | Pierce wiggle/ramp motion              |
| Program control | `program_pause`, `program_resume`, `program_run`, `program_stop`, `program_is_idle`, `program_is_paused`, `program_is_running`                                                                                                                                                                                                                                                                                                                                                                                  | Program state management               |

---

## 3. Functional Decomposition

### 3.1 Proposed Component Split

The following 10 components are proposed:

| #   | Component           | Source Module                                         | Responsibility                                   |
| --- | ------------------- | ----------------------------------------------------- | ------------------------------------------------ |
| C1  | `plasma_arc`        | F1 + Arc OK tracking                                  | Arc voltage filtering, scaling, arc_ok synthesis |
| C2  | `plasma_thc`        | F2 + THC-related                                      | Torch Height Control PID, cornerlock, voidlock   |
| C3  | `plasma_probe`      | F3, F19                                               | Probe sequence management, height targeting      |
| C4  | `plasma_torch`      | F5, F10, F12 (partial)                                | Torch ignition, arc control, pulse, ohmic test   |
| C5  | `plasma_pierce`     | F6                                                    | Pierce motion (wiggle/ramp), puddle jump         |
| C6  | `plasma_cut`        | F7, F8, F9                                            | Cut mode execution, height transitions, cleanup  |
| C7  | `plasma_recovery`   | F14, F15, F11                                         | Consumable change, cut recovery, paused motion   |
| C8  | `plasma_scribe`     | F13                                                   | Scribe and spotting control                      |
| C9  | `plasma_program`    | F16, F17, F18, F20                                    | Program control, statistics, feed rate, safety   |
| C10 | `plasma_controller` | F4 (state machine orchestrator) + Global coordination | Master state machine, inter-component routing    |

### 3.2 Rationale for Each Split

#### C1: `plasma_arc` — Arc Voltage Processing

**Why separate:** Arc voltage processing is a self-contained signal chain: raw input → lowpass filter → ring buffer → scaling → arc_ok synthesis. It has no dependency on the state machine; it runs continuously whenever `torch_on` is true.

**Key logic extracted:**

- Low-pass filter (line 788-792)
- Ring buffer management (line 855-861)
- Arc OK synthesis for mode 0 (line 873-891)
- Arc OK passthrough for mode 1/2 (line 863-871)
- Arc voltage scaling (line 793-796)
- Buffer read function `read_arc_voltage_buffer()` (line 444-469)

#### C2: `plasma_thc` — Torch Height Control

**Why separate:** THC is a PID control loop with additional safety features (cornerlock, voidlock, height override). It operates during cutting states but is conceptually independent of the cut state machine.

**Key logic extracted:**

- PID calculation (line 1841-1848)
- PID output clamping (line 1849-1853)
- Cornerlock logic (line 1806-1814 for mode 01, 1933-1941 for mode 2)
- Voidlock logic (line 1815-1838)
- Height override (line 1791-1802)
- LED indicators (line 1873-1880)
- Target voltage setup (line 1758-1788)
- Safe height tracking during cut (line 1883-1899)

#### C3: `plasma_probe` — Probe & Height Management

**Why separate:** The probe sequence (PROBE_HEIGHT → PROBE_DOWN → PROBE_UP) is a well-defined sub-routine with clear entry/exit points. It sets up all height targets (zero_target, cut_target, pierce_target, etc.) used by other components.

**Key logic extracted:**

- Probe height movement (line 1175-1261)
- Probe down with float/ohmic detection (line 1262-1340)
- Probe up and height target calculation (line 1341-1430)
- Offset probing (X/Y probe deployment) (line 838-849, 1084-1120, 1191-1202, 1445-1456)
- Height target initialization (line 1374-1393)
- Safe height limit calculations (line 1381-1390)

#### C4: `plasma_torch` — Torch Ignition & Arc Control

**Why separate:** Torch ignition is a distinct sub-sequence (TORCH_ON → ARC_OK) with its own retry logic, arc fail detection, and spotting/ohmic test states.

**Key logic extracted:**

- Torch ignition with retry count (line 1495-1532)
- Arc fail timer and restart delay (line 1555-1560)
- Arc OK wait (line 1533-1571)
- Spotting logic (line 1538-1554)
- Torch pulse (TORCHPULSE) (line 2120-2142)
- Ohmic test (OHMIC_TEST) (line 2158-2168)
- Torch off timer (line 619-631)

#### C5: `plasma_pierce` — Pierce Motion Control

**Why separate:** Pierce motion has its own complex sub-state machine for wiggle/ramp modes, puddle jump, and cut height transition. It bridges the gap between torch ignition and cutting.

**Key logic extracted:**

- Pierce delay with wiggle/ramp modes (line 1572-1680)
- Gouge/creep speed profiles (line 1602-1635)
- Z ramp-down during pierce (line 1644-1651)
- Puddle jump (line 1681-1698)
- Cut height descent (line 1699-1729)

#### C6: `plasma_cut` — Cut Mode & Height Transitions

**Why separate:** This handles the actual cutting operation and the height transitions between cuts/jobs.

**Key logic extracted:**

- CUT_MODE_01 cutting loop (line 1730-1904)
- CUT_MODE_2 cutting loop (line 1905-1993)
- Pause at end (line 1994-2006)
- Safe height raise (line 2007-2030)
- Max height raise (line 2031-2065)
- End cut cleanup (line 2066-2081)
- End job cleanup (line 2082-2119)

#### C7: `plasma_recovery` — Recovery & Offset Operations

**Why separate:** Consumable change, cut recovery, and paused motion are all offset-based operations that share similar X/Y movement patterns but serve different recovery purposes.

**Key logic extracted:**

- Consumable change on/off (line 2225-2343)
- Cut recovery on/off (line 2344-2443)
- Laser recovery offset (line 1121-1143, 2365-2384)
- Paused motion (line 2143-2157)
- Probe test (PROBE_TEST) (line 2169-2186)

#### C8: `plasma_scribe` — Scribe & Spotting

**Why separate:** Scribe control is a self-contained sequence (arm → delay → on → delay → motion) with its own timers. Spotting is a simpler variant.

**Key logic extracted:**

- Scribe arm and on sequence (line 2187-2224)
- Scribe pause handling (line 2192-2216)
- Spotting is handled within C4 (TORCH_ON/ARC_OK)

#### C9: `plasma_program` — Program Control & Statistics

**Why separate:** Program control, statistics tracking, feed rate management, and safety handling are cross-cutting concerns that don't belong to any single state.

**Key logic extracted:**

- Program state tracking (line 898-926)
- Statistics accumulation (line 905-925)
- Feed rate calculation (line 599-617, 1738-1751, 1913-1926)
- Abort/pause handling (line 672-785)
- Sensor abort handling (line 672-693, 736-771)
- Jog inhibit (line 931-936)
- Offset set (probe/scribe deployment) (line 938-949)
- Machine on/off reset (line 951-965)
- Offset limit violation (line 560-575)
- Low cut voltage safety (line 799-811)

#### C10: `plasma_controller` — Master State Machine

**Why separate:** This is the orchestrator that routes between all other components based on the current state. It replaces the large `switch(state)` statement.

**Key logic extracted:**

- Main switch/state routing (line 967-2448)
- Tool detection (line 541-550)
- Sensor active detection (line 552-558)
- Global setup (scaling, velocity) (line 483-540)
- State output pin (line 2452)
- Debug print (line 2456-2544)

---

## 4. Component Specifications

### 4.1 C1: `plasma_arc` — Arc Voltage Processing

**Description:** Processes raw arc voltage input through filtering, scaling, and ring-buffer sampling to produce a clean arc voltage output and an arc_ok digital signal.

**Input Pins:**

| Pin                    | Type      | Description                                              |
| ---------------------- | --------- | -------------------------------------------------------- |
| `arc-voltage-in`       | real      | Raw arc voltage from hardware                            |
| `lowpass-frequency`    | real      | Low-pass cutoff frequency (0 = bypass)                   |
| `arc-voltage-offset`   | real      | Offset to set arc voltage to 0 at 0 volts                |
| `arc-voltage-scale`    | real      | Scale factor for arc voltage                             |
| `arc-ok-in`            | bool      | External arc ok signal [mode 1 & 2]                      |
| `arc-ok-low`           | real      | Minimum voltage for arc ok [mode 0]                      |
| `arc-ok-high`          | real      | Maximum voltage for arc ok [mode 0]                      |
| `ok-sample-counts`     | si32      | Number of valid samples required [mode 0]                |
| `ok-sample-threshold`  | real      | Maximum voltage deviation [mode 0]                       |
| `thc-sample-counts`    | si32      | Samples for the THC voltage average                     |
| `thc-sample-threshold` | real      | Maximum deviation for a valid THC average                |
| `thc-sample-counts`    | si32      | Number of valid samples for THC [auto THC]               |
| `thc-sample-threshold` | real      | Maximum voltage deviation for THC [auto THC]             |
| `zero-window`          | real      | Window for zero voltage detection                        |
| `torch-on`             | bool      | Torch is on (enables buffer writing)                     |
| `mode`                 | si32      | Operating mode (0=auto voltage, 1=external OK, 2=manual) |
| `target-volts`         | real (in) | Target voltage for arc ok validation                     |
| `ignore-arc-ok-0`      | bool      | Ignore arc ok requirement                                |
| `ignore-arc-ok-1`      | bool      | Ignore arc ok requirement                                |
| `arc-lost-delay`       | real      | Timer for arc lost detection                             |

**Output Pins:**

| Pin               | Type       | Description                             |
| ----------------- | ---------- | --------------------------------------- |
| `arc-voltage-out` | real       | Filtered and scaled arc voltage         |
| `arc-ok-out`      | bool       | Arc is OK (digital signal)              |
| `arc-voltage-average` | real   | Average of the stable THC sample window |
| `arc-voltage-average-valid` | bool | THC sample window is stable       |

> `target-volts` is an input to C1. C6 owns the target-voltage calculation and
> publishes it to C1 and C2; C1 does not drive the original `target-volts`
> output pin.

**Internal Variables:**

- `arc_voltage_raw` — filtered voltage
- `arc_voltage_buffer[1000]` — ring buffer
- `arc_voltage_buffer_index` — write pointer
- `last_arc_voltage` — previous sample
- `arc_lost_timer` — arc lost countdown

**Functions:**

- `read_arc_voltage_buffer(caller, size, index, target, threshold)` — sample validation

**Execution:** Every servo period when `torch_on` is true. Continuous operation regardless of state.

---

### 4.2 C2: `plasma_thc` — Torch Height Control

**Description:** PID-based torch height control with cornerlock, voidlock, and height override features. Operates during cutting states.

> **Implemented interface (2026-12-15):** C2 takes `active` (cut mode),
> `enable` (THC allowed), `arc-voltage`, `target-volts`, gains, feed context,
> and the current Z offset. It outputs new Z offset counts and enables for
> C10 arbitration, plus `thc-active`, lock indicators, LEDs, and
> `limit-paused`. The original non-accumulating `pid-i-gain` law is preserved
> deliberately; see LA-02 and the `pid-i` regression test.

**Input Pins:**

| Pin                    | Type | Description                                   |
| ---------------------- | ---- | --------------------------------------------- |
| `pid-p-gain`           | real | Proportional gain                             |
| `pid-i-gain`           | real | Integral gain                                 |
| `pid-d-gain`           | real | Derivative gain                               |
| `thc-threshold`        | real | Voltage change threshold (no effect below)    |
| `thc-velocity`         | int  | Maximum THC move velocity                     |
| `target-volts`         | real | Target arc voltage                            |
| `height-override`      | real | Height override adjustment                    |
| `height-per-volt`      | real | Torch height change per volt                  |
| `cornerlock-enable`    | bool | Enable corner lock                            |
| `cornerlock-threshold` | real | Feed rate % threshold for corner lock         |
| `voidlock-enable`      | bool | Enable voidlock                               |
| `voidlock-slope`       | si32 | Voidlock slope (V/s)                          |
| `voidlock-on-cycles`   | si32 | Cycles to activate voidlock                   |
| `voidlock-off-cycles`  | si32 | Cycles to deactivate voidlock                 |
| `arc-voltage-out`      | real | Current arc voltage (from plasma_arc)         |
| `current-velocity`     | real | Current machine velocity                      |
| `requested-feed-rate`  | real | Requested feed rate                           |
| `thc-enabled`          | bool | THC is enabled                                |
| `offset-scale`         | real | Scale factor for offset moves                 |
| `offset-min`           | int  | Minimum Z offset                              |
| `offset-max`           | int  | Maximum Z offset                              |
| `laser-mode`           | bool | Laser mode (bypasses some checks)             |
| `cut-feed-rate`        | real | Feed rate for velocity calculations           |
| `gcode-scale`          | real | Current G-code scale factor                   |
| `feed-reduction`       | real | Adaptive feed reduction %                     |
| `feed-upm`             | real | Feed rate from G-code                         |
| `feed-override`        | real | Feed override from GUI                        |
| `thc-auto`             | bool | Enable automatic THC activation               |
| `use-auto-volts`       | bool | Use calculated voltage for THC baseline       |
| `thc-delay`            | real | Delay from cut feed rate to THC activate      |
| `cut-volts`            | real | Fixed cut voltage (when not using auto volts) |
| `target-samples`       | si32 | Number of samples for target voltage          |
| `low-cut-volts`        | real | Low cut voltage safety threshold (candidate)   |
| `resolution`           | si32 | Resolution multiplier                         |
| `units-per-mm`         | real | Units per mm scale                            |
| `fperiod`              | real | Servo period (auto)                           |

**Output Pins:**

| Pin                      | Type | Description                      |
| ------------------------ | ---- | -------------------------------- |
| `z-offset-counts-set`    | si32 | Set Z offset counts (PID output) |
| `cornerlock-is-locked`   | bool | Cornerlock active indicator      |
| `voidlock-is-locked`     | bool | Voidlock active indicator        |
| `led-up`                 | bool | THC moving up indicator          |
| `led-down`               | bool | THC moving down indicator        |
| `safe-height-is-limited` | bool | Safe height reduced warning      |
| `safe-available`         | int  | Available safe height            |
| `adaptive-feed`          | real | Adaptive feed multiplier         |
| `requested-feed-rate`    | real | Calculated requested feed rate   |
| `current-feed-rate`      | real | Current actual feed rate         |
| `target-volts`           | real | Target voltage output            |
| `cut-length`             | real | Cut length accumulator           |
| `cut-time`               | real | Cut time accumulator             |

**Internal Variables:**

- `pid_error_now`, `pid_error_old`, `pid_output`
- `height_ovr_counts`, `height_ovr_old`
- `voidlock_threshold`, `voidlock_change`, `voidlock_on_count`, `voidlock_off_count`
- `cornerlock_is_locked`, `voidlock_is_locked`
- `target_volts`, `target_total`, `count`
- `thc_delay_timer`, `thc_activated_timer`, `thc_activated`
- `offset_datum`, `safe_target`, `safe_alarm`

**Functions:**

- PID calculation with clamping
- Cornerlock state machine
- Voidlock state machine
- Height override calculation

**Execution:** Every servo period during CUT_MODE_01 or CUT_MODE_2 states.

---

### 4.3 C3: `plasma_probe` — Probe & Height Management

**Description:** Manages the probe sequence to determine material surface, calculates all height targets (zero, pierce, cut, safe), and handles X/Y offset probing.

**Input Pins:**

| Pin                     | Type | Description                  |
| ----------------------- | ---- | ---------------------------- |
| `float-switch`          | bool | Float switch input           |
| `ohmic-detected`        | bool | Ohmic probe detected         |
| `ohmic-probe-enable`    | bool | Enable ohmic probing         |
| `ohmic-probe`           | bool | Ohmic probe input            |
| `ohmic-probe-offset`    | real | Z offset for ohmic probe     |
| `float-switch-travel`   | real | Float switch travel distance |
| `pierce-height`         | real | Pierce height                |
| `cut-height`            | real | Cut height                   |
| `pierce-end-height`     | real | Height at end of pierce      |
| `puddle-jump-height`    | real | Puddle jump height %         |
| `safe-height`           | real | Safe traverse height         |
| `max-offset`            | si32 | Maximum Z height offset      |
| `axis-z-position`       | real | Current Z axis position      |
| `axis-z-min-limit`      | real | Z axis minimum limit         |
| `axis-z-max-limit`      | real | Z axis maximum limit         |
| `probe-feed-rate`       | real | Probe down velocity          |
| `setup-feed-rate`       | real | Setup move velocity          |
| `offset-feed-rate`      | real | Offset probe velocity        |
| `probe-final-speed`     | si32 | Final probe speed            |
| `probe-start-height`    | real | Probe starting height        |
| `material-thickness`    | real | Material thickness           |
| `slat-height`           | real | Slat height                  |
| `offset-probe-x`        | real | X offset for probe           |
| `offset-probe-y`        | real | Y offset for probe           |
| `offset-probe-delay`    | real | Probe deployment delay       |
| `ohmic-sense-on-delay`  | si32 | Ohmic sense debounce (on)    |
| `ohmic-sense-off-delay` | si32 | Ohmic sense debounce (off)   |
| `ohmic-max-attempts`    | si32 | Max ohmic probe attempts     |
| `x-offset-counts`       | si32 | Current X offset             |
| `y-offset-counts`       | si32 | Current Y offset             |
| `z-offset-counts`       | si32 | Current Z offset             |
| `resolution`            | si32 | Resolution multiplier        |
| `units-per-mm`          | real | Units per mm scale           |
| `axis-x-min-limit`      | real | X axis minimum limit         |
| `axis-x-max-limit`      | real | X axis maximum limit         |
| `axis-y-min-limit`      | real | Y axis minimum limit         |
| `axis-y-max-limit`      | real | Y axis maximum limit         |
| `axis-x-position`       | real | Current X position           |
| `axis-y-position`       | real | Current Y position           |
| `state`                 | si32 | Current state                |
| `probe-testing`         | bool | Probe test active            |
| `probe-test`            | bool | Probe test input             |
| `breakaway`             | bool | Breakaway switch             |
| `tube-cut`              | bool | Tube cutting mode            |
| `fperiod`               | real | Servo period (auto)          |

**Output Pins:**

| Pin                   | Type | Description                              |
| --------------------- | ---- | ---------------------------------------- |
| `z-offset-counts-set` | si32 | Set Z offset counts                      |
| `x-offset-counts-set` | si32 | Set X offset counts                      |
| `y-offset-counts-set` | si32 | Set Y offset counts                      |
| `z-offset-enable`     | bool | Enable Z offsets                         |
| `xy-offset-enable`    | bool | Enable X/Y offsets                       |
| `zero-target`         | si32 | Zero height target                       |
| `cut-target`          | si32 | Cut height target                        |
| `pierce-target`       | si32 | Pierce height target                     |
| `puddle-jump-target`  | si32 | Puddle jump target                       |
| `safe-target`         | si32 | Safe height target                       |
| `safe-min`            | si32 | Minimum safe height                      |
| `safe-preferred`      | si32 | Preferred safe height                    |
| `offset-min`          | si32 | Minimum offset                           |
| `offset-max`          | si32 | Maximum offset                           |
| `safe-available`      | int  | Available safe height                    |
| `safe-alarm`          | int  | Safe alarm threshold                     |
| `cut-height-first`    | si32 | First cut height target                  |
| `cut-height-last`     | si32 | Last cut height target                   |
| `probe-time`          | real | Probe time accumulator                   |
| `probe-out`           | bool | Tube cutting probe output                |
| `probe-test-error`    | bool | Probe test error flag                    |
| `z-height`            | real | Current Z height relative to probed zero |
| `z-relative`          | real | Distance of Z from last probed height    |

**Internal Variables:**

- `probe_start_target`, `probe_velocity`, `probe_offset`
- `zero_target`, `cut_target`, `pierce_target`, `pierce_end_target`
- `puddle_jump_target`, `safe_target`, `safe_preferred`
- `offset_min`, `offset_max`, `offset_datum`, `safe_available`
- `op_x_target`, `op_y_target`, `op_x_start`, `op_y_start`
- `op_x_velocity`, `op_y_velocity`, `op_xy_angle`
- `probe_retry`, `probe_required`, `probe_inhibit`
- `probe_type`, `float_detected`, `ohmic_attempts`
- `offset_probe_timer`, `offset_probing`
- `z_pierce`, `z_max`, `probe_at_bottom`

**Functions:**

- `offset_move(offset, vel, target)` — atomic offset move

**Execution:** During PROBE_HEIGHT, PROBE_DOWN, PROBE_UP states and offset probing operations.

---

### 4.4 C4: `plasma_torch` — Torch Ignition & Arc Control

**Description:** Manages torch ignition (with retry logic), arc OK waiting, torch pulse, spotting, and ohmic test operations.

> **Implemented interface (2026-12-15):** C4 is a command/status component, not
> a state-enum consumer. It takes `start`, `abort`, and `operation`
> (0=ignition, 1=pulse, 2=ohmic), consumes `arc-ok-in` from C1, and exposes
> `busy`, `done`, `failed`, `arc-established`, `pulse-done`, and
> `ohmic-done`. C10 owns the global state and routes the status flags.

**Input Pins:**

| Pin                   | Type | Description                                  |
| --------------------- | ---- | -------------------------------------------- |
| `torch-enable`        | bool | Enable torch                                 |
| `torch-off`           | bool | External torch off                           |
| `torch-pulse-start`   | bool | Torch pulse start                            |
| `torch-pulse-hold`    | bool | Torch pulse hold                             |
| `torch-pulse-abort`   | bool | Torch pulse abort                            |
| `torch-pulse-time`    | real | Torch pulse duration                         |
| `arc-ok-out`          | bool | Arc OK from plasma_arc                       |
| `ignore-arc-ok-0`     | bool | Ignore arc ok for start                      |
| `ignore-arc-ok-1`     | bool | Ignore arc ok for start                      |
| `arc-fail-delay`      | real | Arc start failure timeout                    |
| `arc-max-starts`      | si32 | Maximum arc start attempts                   |
| `restart-delay`       | real | Delay between restart attempts               |
| `pierce-delay`        | real | Pierce delay time                            |
| `cut-height-delay`    | real | Delay at end of pierce                       |
| `pierce-motion-delay` | real | Pierce motion delay %                        |
| `pierce-type`         | si32 | Pierce type (0=none, 1=wiggle, 2=ramp)       |
| `tool`                | si32 | Current tool (CUTTING/SPOTTING/SCRIBE/EMPTY) |
| `cut-volts`           | real | Cut voltage for spotting                     |
| `spotting-threshold`  | real | Spotting voltage threshold                   |
| `spotting-time`       | real | Spotting time                                |
| `ohmic-test`          | bool | Ohmic short test                             |
| `ohmic-probe-enable`  | bool | Enable ohmic probing                         |
| `cut-recovering`      | bool | Currently recovering from cut error          |
| `probe-testing`       | bool | Probe test active                            |
| `state`               | si32 | Current state                                |
| `fperiod`             | real | Servo period (auto)                          |

**Output Pins:**

| Pin            | Type | Description               |
| -------------- | ---- | ------------------------- |
| `torch-on`     | bool | Torch on command          |
| `pierce-count` | si32 | Pierce attempt counter    |
| `torch-time`   | real | Torch on time accumulator |
| `cutting-stop` | bool | Stop manual cut           |

**Internal Variables:**

- `arc_starts`, `arc_fail_timer`, `restart_timer`
- `torch_off_timer`
- `spotting`, `spotting_timer`
- `error_message`
- `tool` (tool_t enum)

**Execution:** During TORCH_ON, ARC_OK, TORCHPULSE, OHMIC_TEST states.

---

### 4.5 C5: `plasma_pierce` — Pierce Motion Control

**Description:** Handles the pierce motion sequence including wiggle/ramp modes, puddle jump, and cut height descent.

> **Implemented interface (2026-12-15):** C5 is a command/status component.
> It takes `start`, `abort`, `arc-established` (from C4), height targets, and
> current offset counts. It outputs *new* Z/X/Y offset counts plus enables;
> C10 arbitrates the single writer and feeds the current counts back through
> the `*-in` pins. Tube-cut handling is limited to completing the height
> sequence in this slice.

**Input Pins:**

| Pin                    | Type | Description               |
| ---------------------- | ---- | ------------------------- |
| `pierce-height`        | real | Pierce height             |
| `cut-height`           | real | Cut height                |
| `use-auto-volts`       | bool | Use auto volts            |
| `cut-volts`            | real | Cut voltage               |
| `pierce-type`          | si32 | Pierce type (0/1/2)       |
| `pierce-motion-delay`  | real | Pierce motion delay %     |
| `gouge-speed`          | real | Gouge speed               |
| `gouge-speed-distance` | real | Gouge distance            |
| `creep-speed`          | real | Creep speed               |
| `creep-speed-distance` | real | Creep distance            |
| `cut-feed-rate`        | real | Cut feed rate             |
| `puddle-jump-delay`    | real | Puddle jump delay         |
| `puddle-jump-height`   | real | Puddle jump height %      |
| `pierce-delay`         | real | Pierce delay time         |
| `cut-height-delay`     | real | Cut height delay          |
| `pierce-end-height`    | real | End pierce height         |
| `probe-testing`        | bool | Probe test active         |
| `offset-probing`       | bool | Offset probing active     |
| `op-x-start`           | si32 | X probe start offset      |
| `op-y-start`           | si32 | Y probe start offset      |
| `x-offset-counts`      | si32 | Current X offset          |
| `y-offset-counts`      | si32 | Current Y offset          |
| `x-offset-current`     | real | Current X offset (scaled) |
| `y-offset-current`     | real | Current Y offset (scaled) |
| `ohmic-probe-enable`   | bool | Ohmic probe enabled       |
| `offset-probe-delay`   | real | Offset probe delay        |
| `torch-enable`         | bool | Torch enabled             |
| `tool`                 | si32 | Current tool type         |
| `tube-cut`             | bool | Tube cutting mode         |
| `cut-recovering`       | bool | Cut recovering            |
| `z-offset-counts`      | si32 | Current Z offset          |
| `pierce-target`        | si32 | Pierce target             |
| `puddle-jump-target`   | si32 | Puddle jump target        |
| `cut-target`           | si32 | Cut target                |
| `resolution`           | si32 | Resolution                |
| `offset-scale`         | real | Offset scale              |
| `setup-feed-rate`      | real | Setup feed rate           |
| `velocity-scale`       | real | Velocity scale            |
| `axis-x-position`      | real | Current X position        |
| `axis-y-position`      | real | Current Y position        |
| `gcode-scale`          | real | G-code scale              |
| `fperiod`              | real | Servo period (auto)       |

**Output Pins:**

| Pin                   | Type | Description             |
| --------------------- | ---- | ----------------------- |
| `z-offset-counts-set` | si32 | Set Z offset            |
| `x-offset-counts-set` | si32 | Set X offset            |
| `y-offset-counts-set` | si32 | Set Y offset            |
| `z-offset-enable`     | bool | Enable Z offset         |
| `xy-offset-enable`    | bool | Enable X/Y offset       |
| `requested-feed-rate` | real | Set requested feed rate |
| `adaptive-feed`       | real | Set adaptive feed       |
| `feed-hold`           | bool | Feed hold command       |

**Internal Variables:**

- `pierce_timer`, `puddle_jump_timer`, `cut_height_delay_timer`
- `pierce_motion_delay_timer`
- `gouge_speed_dist_travelled`, `creep_speed_dist_travelled`
- `gouge_speed_scale`, `creep_speed_scale`
- `pierce_old_x`, `pierce_old_y`

**Execution:** During PIERCE_HEIGHT, PIERCE_DELAY, PUDDLE_JUMP, CUT_HEIGHT states.

---

### 4.6 C6: `plasma_cut` — Cut Mode & Height Transitions

**Description:** Manages active cutting (CUT_MODE_01/02), height transitions between cuts (SAFE_HEIGHT, MAX_HEIGHT), and cleanup (END_CUT, END_JOB).

**Input Pins:**

| Pin                      | Type | Description               |
| ------------------------ | ---- | ------------------------- |
| `program-is-idle`        | bool | Program is idle           |
| `program-is-running`     | bool | Program is running        |
| `program-is-paused`      | bool | Program is paused         |
| `cutting-start`          | bool | Cut start command         |
| `torch-on`               | bool | Torch is on               |
| `laser-mode`             | bool | Laser mode                |
| `mesh-enable`            | bool | Mesh cutting mode         |
| `ignore-arc-ok-0`        | bool | Ignore arc ok             |
| `ignore-arc-ok-1`        | bool | Ignore arc ok             |
| `thc-enabled`            | bool | THC enabled               |
| `cornerlock-is-locked`   | bool | Cornerlock active         |
| `voidlock-is-locked`     | bool | Voidlock active           |
| `move-down`              | bool | THC move down [mode 2]    |
| `move-up`                | bool | THC move up [mode 2]      |
| `cut-recovering`         | bool | Cut recovering            |
| `consumable-changing`    | bool | Consumable changing       |
| `pause-at-end`           | real | Pause at end time         |
| `safe-height`            | real | Safe height               |
| `z-offset-counts`        | si32 | Current Z offset          |
| `safe-target`            | si32 | Safe target               |
| `zero-target`            | si32 | Zero target               |
| `offset-scale`           | real | Offset scale              |
| `setup-feed-rate`        | real | Setup feed rate           |
| `velocity-scale`         | real | Velocity scale            |
| `cut-feed-rate`          | real | Cut feed rate             |
| `current-velocity`       | real | Current velocity          |
| `fperiod`                | real | Servo period (auto)       |
| `units-per-mm`           | real | Units per mm              |
| `offset-max`             | si32 | Maximum offset            |
| `safe-alarm`             | si32 | Safe alarm threshold      |
| `safe-height-is-limited` | bool | Safe height limited flag  |
| `state`                  | si32 | Current state             |
| `mode`                   | si32 | Operating mode            |
| `stop-type`              | si32 | Stop type                 |
| `probe-test-error`       | bool | Probe test error          |
| `probe-testing`          | bool | Probe test active         |
| `consumable-change`      | bool | Consumable change request |
| `cut-recovery`           | bool | Cut recovery request      |
| `laser-recovery-state`   | si32 | Laser recovery state      |
| `x-offset-current`       | real | Current X offset          |
| `y-offset-current`       | real | Current Y offset          |
| `offset-probe-x`         | real | Offset probe X            |
| `offset-probe-y`         | real | Offset probe Y            |
| `x-offset-counts`        | si32 | Current X offset          |
| `y-offset-counts`        | si32 | Current Y offset          |
| `op-x-velocity`          | si32 | X probe velocity          |
| `op-y-velocity`          | si32 | Y probe velocity          |

**Output Pins:**

| Pin                      | Type | Description                      |
| ------------------------ | ---- | -------------------------------- |
| `torch-on`               | bool | Torch on command                 |
| `feed-hold`              | bool | Feed hold command                |
| `cornerlock-is-locked`   | bool | Cornerlock indicator             |
| `voidlock-is-locked`     | bool | Voidlock indicator               |
| `led-up`                 | bool | THC up indicator                 |
| `led-down`               | bool | THC down indicator               |
| `safe-height-is-limited` | bool | Safe height limited              |
| `target-volts`           | real | Target voltage (set to 0 on end) |
| `ohmic-enable`           | bool | Ohmic enable                     |
| `probe-test-error`       | bool | Probe test error                 |
| `cutting-stop`           | bool | Cut stop command                 |
| `program-run`            | bool | Program run command              |
| `program-pause`          | bool | Program pause command            |
| `program-stop`           | bool | Program stop command             |
| `program-resume`         | bool | Program resume command           |
| `consumable-changing`    | bool | Consumable changing indicator    |
| `cut-recovering`         | bool | Cut recovering indicator         |
| `laser-recovery-state`   | si32 | Laser recovery state             |
| `z-offset-counts-set`    | si32 | Set Z offset                     |
| `x-offset-counts-set`    | si32 | Set X offset                     |
| `y-offset-counts-set`    | si32 | Set Y offset                     |
| `z-offset-enable`        | bool | Enable Z offset                  |
| `xy-offset-enable`       | bool | Enable X/Y offset                |
| `adaptive-feed`          | real | Adaptive feed                    |
| `cut-length`             | real | Cut length accumulator           |
| `cut-time`               | real | Cut time accumulator             |
| `paused-motion`          | bool | Paused motion flag               |

**Internal Variables:**

- `first_cut_finished`, `auto_cut`, `manual_cut`
- `height_ovr_old`
- `cut_height_first`, `cut_height_last`

**Execution:** During CUT_MODE_01, CUT_MODE_2, PAUSE_AT_END, SAFE_HEIGHT, MAX_HEIGHT, END_CUT, END_JOB states.

---

### 4.7 C7: `plasma_recovery` — Recovery & Offset Operations

**Description:** Manages consumable change, cut recovery (with laser alignment), paused motion, and probe test operations.

**Input Pins:**

| Pin                    | Type | Description                        |
| ---------------------- | ---- | ---------------------------------- |
| `consumable-change`    | bool | Consumable change request          |
| `consumable-changing`  | bool | Consumable changing indicator      |
| `cut-recovery`         | bool | Cut recovery request               |
| `cut-recovering`       | bool | Cut recovering indicator           |
| `laser-recovery-start` | si32 | Start laser recovery               |
| `laser-recovery-state` | si32 | Laser recovery state               |
| `laser-x-offset`       | si32 | Laser X offset                     |
| `laser-y-offset`       | si32 | Laser Y offset                     |
| `x-offset`             | si32 | X offset for consumable change     |
| `y-offset`             | si32 | Y offset for consumable change     |
| `x-offset-counts`      | si32 | Current X offset                   |
| `y-offset-counts`      | si32 | Current Y offset                   |
| `x-offset-current`     | real | Current X offset (scaled)          |
| `y-offset-current`     | real | Current Y offset (scaled)          |
| `xy-feed-rate`         | real | XY feed rate for consumable change |
| `cut-feed-rate`        | real | Cut feed rate                      |
| `recovery-velocity`    | real | Recovery velocity                  |
| `velocity-scale`       | real | Velocity scale                     |
| `resolution`           | si32 | Resolution                         |
| `offset-scale`         | real | Offset scale                       |
| `z-offset-counts`      | si32 | Current Z offset                   |
| `setup-feed-rate`      | real | Setup feed rate                    |
| `paused-motion-speed`  | real | Paused motion speed multiplier     |
| `program-is-running`   | bool | Program is running                 |
| `program-is-paused`    | bool | Program is paused                  |
| `feed-hold`            | bool | Feed hold status                   |
| `torch-pulse-start`    | bool | Torch pulse start                  |
| `torch-enable`         | bool | Torch enabled                      |
| `ohmic-test`           | bool | Ohmic test                         |
| `ohmic-probe-enable`   | bool | Ohmic probe enabled                |
| `breakaway`            | bool | Breakaway switch                   |
| `float-switch`         | bool | Float switch                       |
| `ohmic-probe`          | bool | Ohmic probe                        |
| `sensor-active`        | bool | Any sensor active                  |
| `state`                | si32 | Current state                      |
| `stop-type`            | si32 | Stop type                          |
| `homed`                | bool | Machine homed                      |
| `tube-cut`             | bool | Tube cutting mode                  |
| `tool`                 | si32 | Current tool                       |
| `fperiod`              | real | Servo period (auto)                |

**Output Pins:**

| Pin                    | Type | Description                   |
| ---------------------- | ---- | ----------------------------- |
| `consumable-changing`  | bool | Consumable changing indicator |
| `cut-recovering`       | bool | Cut recovering indicator      |
| `laser-recovery-state` | si32 | Laser recovery state          |
| `paused-motion`        | bool | Paused motion flag            |
| `feed-hold`            | bool | Feed hold command             |
| `adaptive-feed`        | real | Adaptive feed                 |
| `program-pause`        | bool | Program pause                 |
| `program-resume`       | bool | Program resume                |
| `ohmic-enable`         | bool | Ohmic enable                  |
| `z-offset-counts-set`  | si32 | Set Z offset                  |
| `x-offset-counts-set`  | si32 | Set X offset                  |
| `y-offset-counts-set`  | si32 | Set Y offset                  |
| `xy-offset-enable`     | bool | Enable X/Y offset             |
| `z-offset-enable`      | bool | Enable Z offset               |

**Internal Variables:**

- `x_velocity`, `y_velocity`
- `laser_x_target`, `laser_y_target`
- `angle_x_y`

**Execution:** During CONSUMABLE_CHANGE_ON/OFF, CUT_RECOVERY_ON/OFF, PAUSED_MOTION, PROBE_TEST states.

---

### 4.8 C8: `plasma_scribe` — Scribe & Spotting

**Description:** Manages the air scribe sequence (arm → delay → on → delay → motion) and spotting operations.

**Input Pins:**

| Pin                 | Type | Description                 |
| ------------------- | ---- | --------------------------- |
| `scribe-start`      | bool | Scribe start command        |
| `tool`              | si32 | Current tool (SCRIBE/EMPTY) |
| `program-is-paused` | bool | Program is paused           |
| `scribe-arm-delay`  | real | Scribe arm delay            |
| `scribe-on-delay`   | real | Scribe on delay             |
| `scribe-arm`        | bool | Scribe arm detected         |
| `scribe-on`         | bool | Scribe on detected          |
| `feed-hold`         | bool | Feed hold status            |
| `fperiod`           | real | Servo period (auto)         |

**Output Pins:**

| Pin          | Type | Description       |
| ------------ | ---- | ----------------- |
| `scribe-arm` | bool | Arm the scribe    |
| `scribe-on`  | bool | Turn scribe on    |
| `feed-hold`  | bool | Feed hold command |

**Internal Variables:**

- `scribe_arm_timer`, `scribe_on_timer`, `scribe_pause`

**Execution:** During SCRIBING state.

---

### 4.9 C9: `plasma_program` — Program Control & Statistics

**Description:** Manages program state tracking, statistics accumulation, feed rate management, safety handling, and global setup.

**Input Pins:**

| Pin                   | Type | Description              |
| --------------------- | ---- | ------------------------ |
| `program-is-idle`     | bool | Program is idle          |
| `program-is-paused`   | bool | Program is paused        |
| `program-is-running`  | bool | Program is running       |
| `program-run`         | bool | Program run command      |
| `machine-is-on`       | bool | Machine is on            |
| `homed`               | bool | Machine is homed         |
| `current-velocity`    | real | Current machine velocity |
| `cut-feed-rate`       | real | Cut feed rate            |
| `setup-feed-rate`     | real | Setup feed rate          |
| `offset-feed-rate`    | real | Offset feed rate         |
| `probe-feed-rate`     | real | Probe feed rate          |
| `thc-feed-rate`       | real | THC feed rate            |
| `pid-p-gain`          | real | PID P gain               |
| `feed-upm`            | real | Feed rate from G-code    |
| `feed-override`       | real | Feed override            |
| `feed-reduction`      | real | Feed reduction %         |
| `gcode-scale`         | real | G-code scale             |
| `cutting-start`       | bool | Cut start                |
| `scribe-start`        | bool | Scribe start             |
| `spotting-start`      | bool | Spotting start           |
| `multi-tool`          | bool | Multi-tool enabled       |
| `dry-run`             | bool | Dry run mode             |
| `torch-on`            | bool | Torch is on              |
| `laser-mode`          | bool | Laser mode               |
| `mesh-enable`         | bool | Mesh mode                |
| `ignore-arc-ok-0`     | bool | Ignore arc ok            |
| `ignore-arc-ok-1`     | bool | Ignore arc ok            |
| `thc-enable`          | bool | THC enable               |
| `thc-disable`         | bool | THC disable              |
| `arc-lost-delay`      | real | Arc lost delay           |
| `torch-enable`        | bool | Torch enable             |
| `sensor-active`       | bool | Sensor active            |
| `breakaway`           | bool | Breakaway switch         |
| `float-switch`        | bool | Float switch             |
| `ohmic-detected`      | bool | Ohmic detected           |
| `program-is-paused`   | bool | Program paused           |
| `program-pause`       | bool | Program pause pin        |
| `stop-type`           | si32 | Stop type                |
| `probe-required`      | bool | Probe required           |
| `cut-started`         | bool | Cut started              |
| `consumable-changing` | bool | Consumable changing      |
| `cut-recovering`      | bool | Cut recovering           |
| `pause-at-end`        | real | Pause at end time        |
| `offsets-limited`     | bool | Offsets limited          |
| `offsets-active`      | bool | Offsets active           |
| `mode`                | si32 | Operating mode           |
| `motion-type`         | si32 | Motion type              |
| `override-jog`        | bool | Override jog inhibit     |
| `state`               | si32 | Current state            |
| `debug-print`         | bool | Debug print enable       |
| `resolution`          | si32 | Resolution               |
| `units-per-mm`        | real | Units per mm             |
| `fperiod`             | real | Servo period (auto)      |

**Output Pins:**

| Pin                      | Type | Description               |
| ------------------------ | ---- | ------------------------- |
| `program-pause`          | bool | Program pause command     |
| `program-resume`         | bool | Program resume command    |
| `program-run`            | bool | Program run command       |
| `program-stop`           | bool | Program stop command      |
| `torch-on`               | bool | Torch on command          |
| `feed-hold`              | bool | Feed hold command         |
| `jog-inhibit`            | bool | Jog inhibit               |
| `adaptive-feed`          | real | Adaptive feed             |
| `requested-feed-rate`    | real | Requested feed rate       |
| `current-feed-rate`      | real | Current feed rate         |
| `run-time`               | real | Run time accumulator      |
| `cut-time`               | real | Cut time accumulator      |
| `torch-time`             | real | Torch on time accumulator |
| `probe-time`             | real | Probe time accumulator    |
| `rapid-time`             | real | Rapid time accumulator    |
| `paused-time`            | real | Paused time accumulator   |
| `cut-length`             | real | Cut length accumulator    |
| `pierce-count`           | si32 | Pierce count              |
| `offset-scale`           | real | Offset scale              |
| `thc-enabled`            | bool | THC enabled               |
| `thc-active`             | bool | THC active                |
| `ohmic-detected`         | bool | Ohmic detected            |
| `ohmic-enable`           | bool | Ohmic enable              |
| `scribe-arm`             | bool | Scribe arm                |
| `scribe-on`              | bool | Scribe on                 |
| `consumable-changing`    | bool | Consumable changing       |
| `cut-recovering`         | bool | Cut recovering            |
| `safe-height-is-limited` | bool | Safe height limited       |
| `cut-height-last`        | si32 | Last cut height           |

**Internal Variables:**

- `auto_cut`, `manual_cut`, `cut_started`, `first_cut_finished`
- `run_time`, `cut_time`, `torch_time`, `probe_time`, `rapid_time`, `paused_time`, `cut_length`, `pierce_count`
- `statistics_reset`
- `velocity_scale`, `setup_velocity`, `offset_velocity`, `probe_velocity`, `thc_velocity`
- `offset_scale`, `res`, `offset_res`
- `probe_inhibit`, `probe_required`
- `error_message`
- `offset_limit_error`

**Execution:** Every servo period. Cross-cutting logic applied before and after state machine execution.

---

### 4.10 C10: `plasma_controller` — Master State Machine

**Description:** The central orchestrator that manages the main state machine, routes between all other components, handles machine on/off transitions, and outputs status.

**Input Pins:**

| Pin                  | Type | Description              |
| -------------------- | ---- | ------------------------ |
| `mode`               | si32 | Operating mode           |
| `program-is-idle`    | bool | Program idle             |
| `program-is-running` | bool | Program running          |
| `machine-is-on`      | bool | Machine is on            |
| `homed`              | bool | Machine homed            |
| `state`              | si32 | Current state (internal) |
| `stop-type`          | si32 | Stop type (internal)     |
| `debug-print`        | bool | Debug print enable       |
| `fperiod`            | real | Servo period (auto)      |

> *Note: Also receives all routed output pins from sub-components (C1-C8) as inputs.*

**Output Pins:**

| Pin             | Type | Description       |
| --------------- | ---- | ----------------- |
| `state-out`     | si32 | Current state     |
| `stop-type-out` | si32 | Current stop type |

> *Note: Also outputs all input pins of the original plasmac.comp (passthrough to external HAL pins).*

**Internal Variables:**

- `state` (state_t enum)
- `stop_type` (stop_type_t enum)

**Execution:** Every servo period. The state machine switch statement is distributed across sub-components; this component handles the top-level routing and machine on/off transitions.

---

## 5. Signal Mapping Between Components

### 5.1 Inter-Component Signal Connections

```
┌─────────────────────────────────────────────────────────────────────────┐
│                        plasma_controller (C10)                          │
│  (Master state machine, machine on/off, status output)                  │
└────┬────────────┬────────────┬────────────┬────────────┬───────────────┘
     │            │            │            │            │
     ▼            ▼            ▼            ▼            ▼
┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐  ┌─────────┐
│plasma_  │  │plasma_  │  │plasma_  │  │plasma_  │  │plasma_  │
│  arc    │  │  thc    │  │  probe  │  │  torch  │  │  pierce │
│  (C1)   │  │  (C2)   │  │  (C3)   │  │  (C4)   │  │  (C5)   │
└────┬────┘  └────┬────┘  └────┬────┘  └────┬────┘  └────┬────┘
     │            │            │            │            │
     ▼            ▼            │            │            │
┌─────────────────────────┐    │            │            │
│     plasma_program      │    │            │            │
│       (C9)              │    │            │            │
└────┬────────────────────┘    │            │            │
     │                         │            │            │
     ▼                         ▼            ▼            ▼
┌─────────────────────────────────────────────────────────────┐
│              plasma_cut (C6) + plasma_recovery (C7)         │
│              plasma_scribe (C8)                              │
└─────────────────────────────────────────────────────────────┘
```

### 5.2 Key Signal Flows

#### Arc Voltage Path

```
arc-voltage-in → plasma_arc → arc-voltage-out → plasma_thc
                                    ↓
                              arc-ok-out → plasma_controller
                                    ↓
                              plasma_torch (arc OK wait)
```

#### Height Control Path

```
plasma_probe → zero_target, cut_target, pierce_target → plasma_pierce
                        ↓
              z-offset-counts-set → plasma_thc (PID adjusts)
                        ↓
              plasma_controller (state routing)
```

#### THC Control Path

```
plasma_arc → arc-voltage-out → plasma_thc → pid_output
                                    ↓            ↓
                        target-volts ←───┘    z-offset-counts-set
                        (from plasma_program)       ↓
                                    plasma_probe (height targets)
```

#### State Machine Routing

```
plasma_controller (state switch)
    ├── IDLE → plasma_program (sensor checks, tool detection)
    ├── PROBE_* → plasma_probe
    ├── PIERCE_* → plasma_pierce
    ├── TORCH_ON, ARC_OK → plasma_torch
    ├── CUT_MODE_* → plasma_cut + plasma_thc
    ├── SAFE_HEIGHT, MAX_HEIGHT → plasma_cut
    ├── END_CUT, END_JOB → plasma_cut
    ├── TORCHPULSE → plasma_torch
    ├── PAUSED_MOTION → plasma_recovery
    ├── OHMIC_TEST → plasma_torch
    ├── PROBE_TEST → plasma_recovery
    ├── SCRIBING → plasma_scribe
    └── CONSUMABLE_*/CUT_RECOVERY_* → plasma_recovery
```

### 5.3 Shared Configuration Pins

These pins are shared across multiple components and must be connected to all relevant components:

| Pin                 | Used By            |
| ------------------- | ------------------ |
| `resolution`        | C1, C2, C3, C5, C9 |
| `units-per-mm`      | C2, C3, C5, C6, C9 |
| `fperiod`           | C2, C3, C4, C5, C8 |
| `cut-feed-rate`     | C2, C5, C6, C7, C9 |
| `setup-feed-rate`   | C3, C5, C6, C9     |
| `current-velocity`  | C2, C6, C9         |
| `program-is-*`      | C6, C7, C9, C10    |
| `torch-on`          | C1, C4, C6, C9     |
| `z-offset-counts`   | C3, C5, C6, C7     |
| `x/y-offset-counts` | C3, C5, C6, C7     |
| `state`             | All components     |

---

## 6. Migration Strategy

### 6.1 Phase 1: Independent Components (No State Machine Changes)

Create components that can operate independently of the state machine:

1. **plasma_arc (C1)** — Can be built and tested first. It has no dependencies on other new components (only external input pins and internal state). Its component test harness (§8.4) is the pilot for the rest of the suite.
2. **plasma_program (C9)** — Mostly independent. Handles program state, statistics, and global setup. Can run in parallel with the existing state machine.

Phase 1 is not complete until the C1/C9 component tests and the corresponding differential scenarios in §8.6 pass.

### 6.2 Phase 2: Sub-Components with Clear Interfaces

3. **plasma_torch (C4)** — Encapsulates TORCH_ON, ARC_OK, TORCHPULSE, OHMIC_TEST states. Clean interface via arc-ok-out from C1.
4. **plasma_pierce (C5)** — Encapsulates PIERCE_HEIGHT, PIERCE_DELAY, PUDDLE_JUMP, CUT_HEIGHT states.

### 6.3 Phase 3: Core Cutting Components

5. **plasma_probe (C3)** — Encapsulates PROBE_HEIGHT, PROBE_DOWN, PROBE_UP states.
6. **plasma_thc (C2)** — Encapsulates PID control used during cutting.
7. **plasma_cut (C6)** — Encapsulates CUT_MODE_01, CUT_MODE_2, SAFE_HEIGHT, MAX_HEIGHT, END_CUT, END_JOB.

### 6.4 Phase 4: Recovery & Auxiliary

8. **plasma_recovery (C7)** — Consumable change, cut recovery, paused motion.
9. **plasma_scribe (C8)** — Scribe and spotting.

### 6.5 Phase 5: Controller Integration

10. **plasma_controller (C10)** — The master state machine that wires everything together. This is the final piece that replaces the monolithic switch statement.

### 6.6 Migration Risks

- **Timing:** All components run at the same servo period, but splitting one `FUNCTION()` into several introduces scheduling order and cross-component propagation delays. The order of `addf` calls becomes part of the behavior and must be treated as a tested interface (§8.8).
- **Shared state:** Variables like `cut_started`, `auto_cut`, `stop_type` need careful migration to avoid race conditions. Ownership must be explicit; see §5.3 and the TODOs in §7.
- **Error messages:** `rtapi_print_msg` calls scattered throughout need to be preserved in their new locations. The differential harness compares the emitted error sequence as well as pins.
- **The `offset_move()` function:** Used by multiple components; should be duplicated or made available via a shared header.
- **Behavioral defects:** The original has at least the confirmed findings in §9.2. Decide per finding whether to preserve, fix, or defer; never fix silently during a mechanical split.

A migration phase is not complete until the test gates in §8.4 and §8.9 for that phase are green, including the baseline-versus-candidate differential run.

---

## 7. TODOs and Open Questions

### TODO-1: Arc voltage buffer ownership

The `arc_voltage_buffer[1000]` is currently a static array in the main component. In the decomposed design, it belongs to `plasma_arc` (C1). However, `plasma_thc` also reads from this buffer via `read_arc_voltage_buffer(READ_THC, ...)`. **Question:** Should the buffer be shared (C1 provides a read API) or duplicated? **Recommendation:** C1 provides a read API; single buffer owned by C1.

### TODO-2: `target_volts` pin direction

In the original component, `target_volts` is an **output pin only** (`plasmac.comp:349`). The nearby `target_samples` input (`:348`) controls how many samples are averaged to produce it. `target_volts` is produced by the target-voltage calculation in the cutting logic (`CUT_MODE_01`/`CUT_MODE_2`) and consumed by the arc-OK logic (C1) and the THC PID (C2). **Question:** Which decomposed component owns the averaging state? **Recommendation:** keep the calculation in C6 (`plasma_cut`) and publish `target-volts` to C1 and C2. If C2 owns it instead, C1 must consume it after C2 in the `addf` order; document the schedule explicitly. The original analysis incorrectly described this pin as bidirectional; corrected on 2026-12-14.

### TODO-3: `read_arc_voltage_buffer()` function

This function serves dual purposes: `READ_OK` for arc_ok validation and `READ_THC` for THC target voltage. **Question:** Should this be a single function with a caller parameter (current approach) or two separate functions? **Recommendation:** Keep as single function with caller parameter for code reuse.

### TODO-4: `offset_move()` function availability

The `offset_move()` function (line 472-481) is used by multiple components (C3, C5, C6, C7). **Question:** How to share this function across components? **Recommendation:** Each component that needs it includes its own copy, or create a shared `plasma_utils` component with common helper functions.

### TODO-5: `state` variable distribution

Currently, `state` is a single variable in the main component. In the decomposed design, each sub-component needs to know the current state to determine its behavior. **Question:** Should the state be broadcast to all components, or should each component receive state-specific triggers? **Recommendation:** Broadcast `state` to all components; each component only acts when its relevant states are active.

### TODO-6: `stop_type` variable distribution

Similar to `state`, `stop_type` (NONE/STOP/WAIT/PAUSE) is used throughout. **Question:** Same as TODO-5. **Recommendation:** Broadcast `stop_type` to all components.

### TODO-7: `tool` variable (tool_t enum)

The `tool` variable (EMPTY/CUTTING/SCRIBE/SPOTTING) is set in the main component (line 541-550) and consumed by multiple sub-components. **Question:** Should tool detection move to C10 (controller) or to each consuming component? **Recommendation:** C10 sets `tool` and broadcasts to all components.

### TODO-8: Ohmic sense debounce

The ohmic sense debounce logic (line 814-835) is currently in the main FUNCTION block. **Question:** Should this move to C1 (arc) or C4 (torch)? **Recommendation:** C4 (torch), as it's related to torch operation.

### TODO-9: Safe height tracking during cut

Safe height tracking (lines 1883-1899 in CUT_MODE_01, 1972-1988 in CUT_MODE_2) is duplicated in both cut modes. **Question:** Should this be extracted into a separate helper component or remain in C6? **Recommendation:** Keep in C6 (plasma_cut) as it's tightly coupled with cut mode execution.

### TODO-10: `z_height` vs `z_relative`

The code has comments (lines 577-597) indicating confusion about `z_relative` vs `z_height`. **Question:** Can `z_relative` be removed entirely? **Recommendation:** Remove `z_relative`; use `z_height` for both purposes. Mark for cleanup in implementation.

### TODO-11: Pierce motion delay timer calculation

The `pierce_motion_delay_timer` is calculated as a percentage of `pierce_delay` (line 1468). **Question:** Is this the correct interpretation? The comment says "Only used when pierce-type is 2." **Recommendation:** Verify with QtPlasmaC configuration examples.

### TODO-12: Tube cutting mode

Tube cutting has special handling (line 995-1004, 1662-1673) that bypasses normal probing. **Question:** Should tube cutting be a separate component or remain in C7 (recovery)? **Recommendation:** Keep in C7 as it's part of the cut recovery/startup sequence.

### TODO-13: `laser_recovery_state` enum

The `laser_recovery_state_t` enum (OFF/SET/SETTING/ON/RESET/RESETTING) is used in C4, C6, and C7. **Question:** Should this enum be defined in a shared header? **Recommendation:** Define in a shared header included by all relevant components.

### TODO-14: Message level setting

The message level is set in the main FUNCTION block (line 486-490). **Question:** Should this be in C9 (program) or C10 (controller)? **Recommendation:** C10 (controller), as it's a global setting.

### TODO-15: `velocity_scale` calculation

`velocity_scale` (line 538) is calculated once per servo period and used by all motion-related components. **Question:** Should this be computed in C10 and broadcast, or computed independently in each component? **Recommendation:** C10 computes and broadcasts; all motion components use the shared value.

### TODO-16: Low cut voltage safety check

The low cut voltage check (lines 799-811) is currently in the main FUNCTION block. **Question:** Should this be in C1 (arc) or C2 (THC)? **Recommendation:** C2 (THC), as it's a THC-related safety check.

### TODO-17: Consumable change velocity calculation

The X/Y velocity calculation for consumable change (lines 2239-2251) uses `atan2` and trigonometric functions. **Question:** Should this be in C7 (recovery) or a separate utility? **Recommendation:** C7 (recovery), as it's specific to consumable change motion.

### TODO-18: `probe_inhibit` variable

`probe_inhibit` is set in multiple places throughout the state machine and consumed in IDLE state. **Question:** Where should probe inhibit logic live? **Recommendation:** C3 (probe), with C10 setting/clearing based on sensor events.

### TODO-19: `cut_offset` calculation

`cut_offset` (lines 1016-1021) calculates distance from last cut end. **Question:** Should this be in C6 (cut) or C10 (controller)? **Recommendation:** C6 (cut), as it's cut-specific tracking.

### TODO-20: IHS skip optimization

The IHS (Initial Height Sequence) skip logic (lines 1023-1031) optimizes between closely-spaced pierce points. **Question:** Should this be in C5 (pierce) or C6 (cut)? **Recommendation:** C5 (pierce), as it affects pierce target calculation.

### TODO-21: `requested_feed_rate` pin deprecation

Line 121-122 marks `requested_velocity` as deprecated in favor of `feed_upm`. **Question:** Should the deprecated pin be removed in the decomposed version? **Recommendation:** Keep for backward compatibility but mark as deprecated in documentation.

### TODO-22: Cross-component error handling

Error messages (`rtapi_print_msg`) are scattered throughout all states. **Question:** Should error handling be centralized in C10? **Recommendation:** Keep error messages in the component where the error occurs, but C10 can provide a centralized error logging function.

### TODO-23: `sensor_active` computation

`sensor_active` (lines 553-557) is computed from breakaway/float/ohmic. **Question:** Should this be in C9 (program) or C10 (controller)? **Recommendation:** C9 (program), as it's a safety/status computation.

### TODO-24: `thc_activated` tracking

`thc_activated` (lines 640-650) tracks when THC was last active. **Question:** Should this be in C2 (THC) or C9 (program)? **Recommendation:** C2 (THC), as it's THC-specific state.

### TODO-25: `cut_height_last` tracking

`cut_height_last` is updated at the end of CUT_MODE_01 and CUT_MODE_2 (lines 1901, 1990). **Question:** Should this be in C6 (cut)? **Recommendation:** C6 (cut), naturally belongs there.

### TODO-26: `feed_upm` vs `cut_feed_rate` priority

Lines 1738-1751 and 1913-1926 show `feed_upm` takes priority over `cut_feed_rate`. **Question:** Should this priority logic be in C9 (program) or C6 (cut)? **Recommendation:** C6 (cut), as it's part of the cutting feed rate calculation.

### TODO-27: `adaptive_feed` calculation

`adaptive_feed` is set based on state (lines 657-663). **Question:** Should this be in C9 (program) or C6 (cut)? **Recommendation:** C9 (program), as it's a global motion parameter.

### TODO-28: `paused_motion` state

`paused_motion` (lines 2143-2157) handles reverse run and paused motion. **Question:** Should this be in C7 (recovery)? **Recommendation:** C7 (recovery), as it's a recovery/pause operation.

### TODO-29: `cornerlock_is_locked` and `voidlock_is_locked` as output pins

These are output pins that other components might read. **Question:** Should they be output from C2 (THC) only, or can other components set them? **Recommendation:** C2 (THC) is the sole owner; other components read only.

### TODO-30: Component initialization order

When multiple components are loaded, initialization order matters. **Question:** Should there be a defined initialization sequence? **Recommendation:** C10 (controller) should wait for all sub-components to be ready before enabling the state machine.

### TODO-31: `BUFFERSIZE` constant

`BUFFERSIZE` is defined as 1000 (line 438). **Question:** Should this be configurable via a pin? **Recommendation:** Keep as constant; 1000 samples is sufficient for typical servo rates.

### TODO-32: `debug_print` functionality

Debug print (lines 2456-2544) logs state transitions. **Question:** Should this be in C10 (controller)? **Recommendation:** C10 (controller), as it logs state changes.

### TODO-33: `angle_x_y` variable usage

`angle_x_y` is used for X/Y velocity calculations in multiple places (lines 1085, 1125, 1710, 2248, 2368, 2404). **Question:** Should this be a per-component variable or shared? **Recommendation:** Per-component local variable; no sharing needed.

### TODO-34: `consumable_changing` state variable

`consumable_changing` is set/cleared in C7 (recovery) and read by C6 (cut) and C9 (program). **Question:** Should this be an output pin from C7? **Recommendation:** Yes, output pin from C7, read by C6 and C9.

### TODO-35: `cut_recovering` state variable

`cut_recovering` is set/cleared in C7 (recovery) and read by C5 (pierce) and C6 (cut). **Question:** Same as TODO-34. **Recommendation:** Yes, output pin from C7, read by C5 and C6.

### TODO-36: `first_cut_finished` variable

`first_cut_finished` is set in C6 (cut) and read in C4 (torch) and C6 itself. **Question:** Should this be an output pin from C6? **Recommendation:** Yes, output pin from C6.

### TODO-37: `ohmic_detected` variable

`ohmic_detected` is set in C9 (program, line 653) but consumed by C3 (probe) and C7 (recovery). **Question:** Should this computation move to C4 (torch)? **Recommendation:** C4 (torch) owns ohmic detection; C9 reads the output.

### TODO-38: `float_detected` variable

`float_detected` is set in C3 (probe) and consumed by C3 itself. **Question:** Should this remain internal to C3? **Recommendation:** Yes, internal to C3.

### TODO-39: `probe_testing` variable

`probe_testing` is set in C10 (controller, line 1013) and consumed by C3, C4, C5, C6, C7. **Question:** Should this be an output pin from C10? **Recommendation:** Yes, output pin from C10.

### TODO-40: `offset_probing` variable

`offset_probing` is set in C9 (program, line 838-842) and consumed by C3, C5. **Question:** Should this computation move to C3 (probe)? **Recommendation:** C3 (probe) owns offset probing; C9 sets the input pins that C3 reads.

### TODO-41: `motion.interp.arc-radius` integration

The LinuxCNC motion component exposes `motion.interp.arc-radius`, `motion.interp.arc-center-x/y/z` as HAL output pins. **Question:** Which components need access to arc radius? **Recommendation:** C2 (THC), C5 (pierce), and C6 (cut) need arc radius data. See Section 1.4 for detailed use cases. The arc radius is zero when not on an arc; components must handle the transition gracefully.

### TODO-42: Inside vs outside arc detection

Determining whether a cut is an inside arc (hole) or outside arc (profile) requires knowing the arc center relative to the torch position and the G2/G3 direction. **Question:** How to determine arc orientation? **Recommendation:** Compute `cross_product = (center_x - x) * dir_y - (center_y - y) * dir_x`. Positive = one arc direction, negative = the other. The direction vector can be derived from `current_velocity` and the last known G-code direction. Alternatively, use the sign of `interp_arc_radius` combined with G2/G3 mode tracking.

### TODO-43: Arc-aware THC threshold scaling

On tight arcs, the plasma arc voltage may fluctuate more due to centrifugal effects on the plasma stream. **Question:** How to scale the THC sample threshold based on arc radius? **Recommendation:** Use `effective_threshold = base_threshold * (1 + k / arc_radius)` where `k` is a tunable constant. When `arc_radius = 0` (not on arc), use the base threshold. The constant `k` should be determined empirically.

### TODO-44: Arc-aware cornerlock

Cornerlock currently uses linear velocity. On arcs, the angular velocity `omega = v / R` may be a better indicator of when to lock THC. **Question:** Should cornerlock consider angular velocity? **Recommendation:** When `arc_radius > 0`, compute `angular_velocity = current_velocity / arc_radius`. If `angular_velocity > angular_threshold`, temporarily lock THC. The `angular_threshold` should be a configurable parameter.

### TODO-45: Arc feed rate reduction

Plasma cutting systems often reduce feed rate on small-radius arcs to maintain consistent power density. **Question:** Should PlasmaC implement arc-based feed reduction? **Recommendation:** Yes, as an optional feature. Use `arc_feed_reduction = 1.0 - max_reduction * max(0, (1.0 - min_arc_radius / arc_radius))`. Apply during CUT_MODE_01/02 when `arc_radius > 0`. The `max_reduction` and `min_arc_radius` should be configurable input pins.

### TODO-46: Pierce wiggle orientation on arc lead-ins

When pierce-type is 1 (wiggle) and the lead-in is an arc, the wiggle pattern should follow the arc tangent. **Question:** How to compute the arc tangent? **Recommendation:** `tangent_angle = atan2(center_y - y, center_x - x) + PI/2`. Use this angle to orient the wiggle pattern relative to the arc, not the global X/Y axes.

### TODO-47: Plasma arc radius parameter

The physical plasma arc has a radius (the plasma stream is not a perfect line). This affects the effective cutting point. **Question:** Should PlasmaC expose a `plasma-arc-radius` parameter? **Recommendation:** Yes, as a configurable input pin. This parameter, combined with `motion.interp.arc-radius`, enables arc-aware kerf compensation and standoff adjustment. The plasma arc radius is typically 0.5-2mm depending on the plasma process and gas type.

### TODO-48: Arc voltage variation frequency detection

On arcs, arc voltage may have a periodic component related to arc length variation around the curve. **Question:** Can we distinguish arc-related voltage variation from genuine instability? **Recommendation:** Compute expected variation frequency `f = velocity / (2 * PI * arc_radius)`. If the observed voltage fluctuation frequency matches this, relax the sampling threshold. If not, treat as genuine instability. This requires FFT or zero-crossing analysis, which may be too expensive for servo-period execution. **Alternative:** Use a simpler heuristic — when on an arc, increase the `thc_sample_threshold` by a factor proportional to `1/arc_radius`.

### TODO-49: `kerf_width` pin enhancement

The existing `kerf_width` pin (line 70) is a placeholder. **Question:** How to enhance kerf handling with arc radius? **Recommendation:** Keep `kerf_width` as a scalar parameter. When `arc_radius > 0`, the effective kerf at the cut point is `kerf_effective = kerf_width * (arc_radius / (arc_radius ± kerf_width/2))` where the sign depends on inside/outside arc detection. This enables more accurate kerf compensation on arcs.

### TODO-50: Arc radius pin connection in decomposed architecture

The arc radius pins (`motion.interp.arc-radius`, `motion.interp.arc-center-x/y`) are single source outputs from the motion component. **Question:** How to wire them to multiple consuming components? **Recommendation:** Use HAL signal wiring: connect `motion.interp.arc-radius` to a common signal name, then fan out to C2, C5, C6. In the HAL file: `net arc-radius motion.interp.arc-radius plasmac-arc-radius <= C2.arc-voltage <= C5.arc-radius <= C6.arc-radius`. The C10 controller component can also broadcast these as internal signals to sub-components.

---

## 8. Testing and Verification Strategy

### 8.1 Purpose and acceptance criteria

This section defines how the decomposed implementation is proven to behave like `plasmac.comp`, how regressions are caught, and how intentional fixes are kept separate from compatibility work.

The decomposition is accepted only when all of the following hold:

1. **External equivalence** — For every scenario in §8.6, the candidate produces the same externally observable state and actuator sequence as the baseline within the tolerances in §8.7, except for changes explicitly approved under §9.4.
2. **Interface compatibility** — The candidate exposes the original external `plasmac.*` pin names, types, and directions, either on C10 or through a `plasmac` facade (§8.3). The unmodified QtPlasmaC HAL netlist must run.
3. **Safety invariants** — No new torch-on, torch-off, offset-enable, probe-deploy, or program-control sequence occurs in any scenario, including fault injection.
4. **Timing** — Each component and the full chain executes within the configured servo period, with no new overruns. The candidate's total realtime cost and worst-case `tmax` are recorded against the baseline.
5. **Coverage** — Every reachable state in §2.2 and every pin in Appendix A is exercised by at least one automated test (the `DEBUG` hold state is excluded unless a test can reach it). Every TODO that changes behavior has a dedicated test.
6. **Traceability** — Every intentional behavior change has an issue ID and a test that demonstrates the old and new behavior.

The default is **bug-for-bug compatibility**. The original component is in production use; preserving odd or undocumented behavior is safer than “cleaning it up” during a mechanical split. A defect from §9 may be fixed, but only as an explicit, separately reviewed change.

No test may require root, a display, or real hardware. The component and differential suites must run headless under `scripts/rip-environment runtests`.

Execution order: build the Phase 0 harness (§8.10), add the component tests (§8.4–§8.5) before extracting each component, and require the differential gate (§8.7) after each phase. A component is not extracted until its baseline behavior is captured.

### 8.2 Vocabulary

- **Baseline** — the unmodified `plasmac.comp` at the commit recorded in `plasmac_decomp/baseline.sha` (created in Phase 0).
- **Candidate** — the C1–C10 component set at the same commit.
- **Input trace** — a time-ordered sequence of values for every external input pin, one row per servo period.
- **Output trace** — a time-ordered sequence of every external output pin plus `state-out`, `stop-type-out`, and the test-only observability pins.
- **Equivalence** — same state and actuator sequence, same integer/bool outputs, numeric outputs within tolerance, and no undocumented timing lag.
- **Intentional divergence** — a behavior change approved and recorded in §9.4.

### 8.3 Compatibility contract and facade

Back-to-back testing and user migration both require the candidate to be a drop-in replacement at the HAL boundary:

- **Preferred:** C10 (`plasma_controller`) is instantiated with the component name `plasmac` (e.g. `loadrt plasma_controller names=plasmac`) and exposes every original `plasmac.*` pin with the original name, type, and direction. Sub-components use distinct names. All existing `net` lines and QtPlasmaC files continue to work.
- **Alternative:** a thin `plasmac_compat` facade component owns the original pin surface and connects to C1–C10. This keeps compatibility logic out of the orchestrator and makes the facade independently testable.

Do not rename external pins during decomposition. Internal inter-component pins may use new names; they are not part of the compatibility contract.

A facade that copies an input pin to an internal output introduces a producer→consumer edge. If it adds a servo cycle, record it in the schedule manifest and test it; otherwise wire the shared external signal directly to the consuming sub-components so they all read it in the same cycle.

Add a **pin-manifest test**:

```sh
halcmd show pin > pins.actual
# normalize and diff against the baseline manifest
tests/plasmac_decomp/compat/check-pins.py pins.baseline pins.actual
```

The manifest records component name, pin name, direction, type, and default. This catches accidental renames, direction changes, and type changes (`sint` vs `si32`, `real` vs `sint`, and so on). The compatibility test must load the candidate with a copy of `configs/sim/qtplasmac/qtplasmac_metric.hal` where only the `loadrt` lines have changed.

### 8.4 Test levels and gates

| Level | Scope | Harness | Gate |
| --- | --- | --- | --- |
| **L0 Build/static** | Every new `.comp`; HAL pin surface | `halcompile`, `--enable-werror`, `scripts/cppcheck.sh`, `scripts/shellcheck.sh`, `halrun` load/unload | Builds clean; all components load; pin manifest matches; no duplicate pins |
| **L1 Component** | One component at a time | `test.hal` + `threads` + `streamer` + `sampler` + `halsampler`, or a `test`/`test.sh` driver | Expected trace exact; every input exercised; every output toggled |
| **L2 Subsystem** | Producer/consumer groups: C1+C2, C3+C5+C6, C4+C1, C6+C7, C8, C9+C10 | Multiple components in one `test.hal`; sample every inter-component signal | Interface contract holds; state handoff has no missing/extra cycle |
| **L3 System** | Full LinuxCNC config and G-code | Headless QtPlasmaC sim config + `test-ui.py` + `sim-torch` | Complete cut, pause/resume, recovery, scribe/spotting scenarios pass |
| **L4 Differential** | Baseline vs candidate | Same input trace and sampler map; `checkresult` comparator | Equivalence report clean under §8.7 |
| **L5 Stress/fault/performance** | Randomized inputs, faults, soak, timing | L1/L2 harness plus fault generator; `.tmax` sampling | Invariants hold; no hangs; timing budget met |

**L0** includes a component lifecycle test: load, `show pin`, `show funct`, `addf`, `start`, `stop`, unload. Any component that cannot be unloaded cleanly fails.

**L1** is the primary correctness suite. It must be deterministic: fixed inputs, fixed thread period, no wall-clock dependencies, no random noise. Use `setp` to place all configuration pins at known values before `start`.

**L2** samples every signal that crosses a component boundary, not just external pins. This is how interface loss, double-driving, and one-cycle skew are detected.

**L3** is the integration suite. It uses the real `motmod`, `trivkins`, `halui`, `sim-torch`, and the QtPlasmaC sim HAL, but a custom `test-ui.py` instead of the Qt GUI. It is allowed to be slower and less deterministic than L1/L2; it is not the authority for numeric equivalence.

### 8.5 Harness architecture and test layout

Reuse the established LinuxCNC test framework (`docs/src/code/writing-tests.adoc`):

- `test.hal` is executed by `runtests` as `halrun -f test.hal`.
- `streamer` + `halstreamer` replay input traces into HAL at servo-period rate.
- `sampler` + `halsampler -t` capture output traces with sample numbers.
- `checkresult` is an executable that validates the captured output; it gets the test output file as its argument.
- `expected` is used only for short, stable, human-readable traces.
- `skip` / `musthave` control build-tree and config dependencies.

None of this test tree exists yet; Phase 0 (§8.10) creates the skeleton, baseline recorder, pin manifest, and comparator before any component is extracted.

Recommended layout:

```text
tests/plasmac_decomp/
├── common/
│   ├── trace.py              # parse halsampler -t output, align, slice
│   ├── compare.py            # transition/numeric comparison, tolerance rules
│   ├── scenarios/            # reusable input traces and G-code
│   └── pins.baseline         # normalized pin manifest
├── compat/
│   ├── test.hal              # unmodified QtPlasmaC netlist, candidate loadrt
│   └── check-pins.py
├── component/
│   ├── arc/
│   ├── thc/
│   ├── probe/
│   ├── torch/
│   ├── pierce/
│   ├── cut/
│   ├── recovery/
│   ├── scribe/
│   └── program/
├── subsystem/
│   ├── arc-thc/
│   ├── probe-pierce-cut/
│   └── cut-recovery/
├── differential/
│   ├── mode0/
│   ├── thc/
│   ├── probing/
│   ├── cut/
│   └── recovery/
└── system/
    ├── probe-cut/
    ├── cut-recovery/
    └── scribe-spotting/
```

A component test follows the pattern used by `tests/biquad/test.hal` and `tests/multiclick/test.hal`:

```hal
loadrt threads name1=servo period1=1000000
loadrt sampler cfg=... depth=65536
loadrt streamer cfg=... depth=65536
loadrt plasma_arc names=arc

# inputs from streamer, outputs to sampler
net in-arc-voltage streamer.0.pin.0 => arc.arc-voltage-in sampler.0.pin.0
net out-arc-ok      arc.arc-ok-out     => sampler.0.pin.1
# ... remaining pins ...

addf streamer.0 servo
addf arc        servo
addf sampler.0  servo

loadusr -w halstreamer inputs
start
loadusr -w halsampler -t -n 2000
```

For longer scenarios, preload the input with `loadusr -w halstreamer inputs` before `start` (as in `tests/multiclick`), or run `runstreamer` after `start` (as in `tests/biquad`). Pick one convention and document it in `common/README`.

**Recommended canonical output columns** (split across multiple `sampler` FIFOs if the width becomes impractical):

```text
state-out stop-type-out torch-on arc-ok-out arc-voltage-out target-volts
z-offset-counts z-offset-enable xy-offset-enable x-offset-counts y-offset-counts
adaptive-feed feed-hold program-pause program-resume program-run program-stop
thc-active thc-enabled cornerlock-is-locked voidlock-is-locked led-up led-down
sensor-active ohmic-enable probe-out pierce-count current-feed-rate
requested-feed-rate z-height
```

The exact `cfg` string is derived mechanically from that list and the pin types. Do not hand-edit it; generate it from `common/trace.py` or a small manifest so the baseline and candidate always sample the same columns.

**Baseline observability:** use the existing pins first. If an internal timer or flag is required for a test, build a test-only `plasmac_trace.comp` copy with extra `pin out` declarations and assignments; keep the logic identical and prove the copy has the same external trace as the unmodified baseline on T01. Never add trace pins to the production component just for tests.

For full-system tests, base the config on `configs/sim/qtplasmac/qtplasmac_*_metric.ini` and replace `[DISPLAY] DISPLAY` with `./test-ui.py`. The `test-ui.py` follows `tests/spindle_limits/test-ui.py` and `tests/abort/g64/test-ui.py`: it uses the `linuxcnc` Python module to home, switch modes, run MDI or a program, poll status, and fail on unexpected errors. `sim-torch` supplies arc voltage; set its noise pins to zero for deterministic runs. For tests that need height-dependent voltage, add a small test-only userspace component rather than adding test logic to production components.

### 8.6 Scenario matrix

The matrix is the minimum required coverage. Add cases when a TODO changes behavior or a defect is found.

| ID | Scenario | States / features exercised | Key assertions |
| --- | --- | --- | --- |
| **T01** | Power-up, machine off/on, home, program idle/running/paused | `IDLE`, `END_JOB`, machine guard | Off resets offsets and torch; on returns to `IDLE`; no actuator pulses |
| **T02** | Mode 0 arc voltage and arc-OK synthesis | `TORCH_ON`, `ARC_OK`, `CUT_MODE_01/2` | Arc OK window, sample counts, zero window, scaling/offset, arc-fail and arc-lost delays, retry count |
| **T03** | Mode 1 external arc OK | `ARC_OK`, `CUT_MODE_01/2` | External `arc-ok-in` controls state; voltage still controls THC |
| **T04** | Mode 2 external up/down THC | `CUT_MODE_2` | `move-up`/`move-down`, `led-up`/`led-down`, `thc-active`; no internal PID output |
| **T05** | THC PID and limits | `CUT_MODE_01/2`, `MAX_HEIGHT` | P/I/D step response, threshold deadband, `thc-velocity`, height override, top/bottom limit pause |
| **T06** | Cornerlock and voidlock | `CUT_MODE_01/2` | Lock/unlock thresholds, on/off cycle counts, hysteresis, interaction with THC |
| **T07** | Probing and sensors | `PROBE_HEIGHT`, `PROBE_DOWN`, `PROBE_UP`, `ZERO_HEIGHT`, `PROBE_TEST`, `OHMIC_TEST` | Float, ohmic, breakaway, probe test, ohmic test, fallback/retry, offset probing, tube cut |
| **T08** | Pierce and puddle jump | `PIERCE_HEIGHT`, `PIERCE_DELAY`, `PUDDLE_JUMP`, `CUT_HEIGHT` | Pierce height/delay, pierce-with-motion wiggle/ramp, puddle delay/percent, skip-IHS distance |
| **T09** | Cutting and feed control | `CUT_MODE_01`, `CUT_MODE_2`, `SAFE_HEIGHT`, `END_CUT` | `cut-feed-rate` vs `feed-upm`, adaptive feed, feed override, pause-at-end, cut height transitions |
| **T10** | Torch control | `TORCH_ON`, `TORCHPULSE`, `OHMIC_TEST` | Torch enable/disable, pulse timing/abort/hold, max starts, restart delay |
| **T11** | Program control and statistics | `IDLE`, `END_CUT`, `END_JOB` | Run/stop/pause/resume outputs, cut length/time, pierce count, statistics reset |
| **T12** | Recovery and consumable change | `CUT_RECOVERY_ON/OFF`, `CONSUMABLE_CHANGE_ON/OFF`, `PAUSED_MOTION` | Recovery offsets, laser alignment, consumable X/Y velocity, paused-motion speed, resume path |
| **T13** | Scribe, spotting, laser, tube | `SCRIBING`, spotting path, laser recovery | Scribe arm/on, spotting threshold/time, laser recovery state, tube-specific height path |
| **T14** | Faults and safety | Any state, `MAX_HEIGHT` | Soft/hard limits, offset-limit violation, external estop, sensor trip during cut, invalid/zero/negative inputs |
| **T15** | Randomized and soak | All reachable states | No illegal transition, no stuck state, no unbounded timer/counter, no output oscillation |
| **T16** | Performance | All components | `.tmax` within budget; no sampler overruns; `show thread` order matches manifest |

**Coverage rule:** a scenario is not complete until its input trace, expected state sequence, expected actuator sequence, and comparator are all committed. A trace without assertions is not a test.

**Audit regressions:** add one focused test per finding in §9 before any fix is accepted: `z-relative` (LA-01), PID law (LA-02), multi-cut target averaging (LA-03), `target-samples` boundaries (LA-04), and `low-cut-volts` threshold (LA-05). These tests document the baseline even if the decision is to preserve the behavior.

### 8.7 Differential/back-to-back procedure

The baseline and candidate must be driven from the same input trace and captured with the same sampler configuration.

1. **Freeze the baseline.** Record the source commit in `plasmac_decomp/baseline.sha`; build `plasmac.comp` and the candidate from that commit.
2. **Build both HAL configurations.** They differ only in the `loadrt`/`net` section. The sampler map, thread period, `addf` order where applicable, and input file are identical.
3. **Run the baseline.** Capture stdout/stderr and the `halsampler -t` trace. The baseline emits the original error messages.
4. **Run the candidate.** Capture the same artifacts.
5. **Normalize.** Strip timestamps, component prefixes, and pointer values from error messages. Keep message order and text.
6. **Align.** Drop the first two samples as startup; align by sample number. Do not globally shift traces to hide a real delay.
7. **Compare.** Apply the rules below.
8. **Report.** On failure, print the first divergent sample, signal, baseline value, candidate value, and the preceding 10 samples. Store the report as a CI artifact.

Comparison rules:

| Observable class | Rule |
| --- | --- |
| Sample count | Equal, unless the scenario manifest declares an early stop; an unexpected short trace is a failure |
| Booleans | Exact equality at every sample |
| `state-out`, `stop-type-out` | Exact transition sequence; dwell time within ±1 servo period; no missing/extra transitions |
| Integer counts (`z-offset-counts`, `pierce-count`, etc.) | Exact equality, except when a documented producer→consumer boundary allows a one-period lag |
| Real values (`arc-voltage-out`, `target-volts`, feed rates, `z-height`) | `abs(a-b) <= abs_tol + rel_tol*max(abs(a),abs(b))`; defaults `abs_tol=1e-6`, `rel_tol=1e-9` for counts, `abs_tol=1e-3` for volts, `abs_tol=1e-4` for velocities |
| Output transitions | Same order and same cause; a transition that occurs in only one trace fails |
| Error messages | Same normalized message sequence; a changed message is a divergence until reviewed |
| Timing lag | Zero samples for external outputs. A one-sample lag is allowed only on explicitly listed internal producer→consumer edges in the schedule manifest |

Why zero-lag by default: the original component computes everything in one `FUNCTION()` call. If the split introduces a one-cycle delay at an external output, that is a behavior change. It may be acceptable, but it must be listed and tested, not silently tolerated.

**Open-loop differential tests** (L1/L2) drive every input from `streamer`; they are deterministic and authoritative for comparing logic. **Closed-loop system differential tests** (L3) run the same G-code and the same simulated sensor model; they catch integration errors that open-loop tests cannot. Do not use closed-loop traces as the only evidence for logic equivalence, because feedback can hide a changed transfer function.

A differential test wrapper:

```sh
#!/bin/sh
set -eu

halrun -f baseline.hal   > baseline.log   2>&1
halrun -f candidate.hal  > candidate.log  2>&1
./common/compare.py baseline.log candidate.log
```

`compare.py` exits non-zero on the first violation and prints a compact fault report. Keep the raw logs for failed CI runs; delete them on success.

### 8.8 Scheduling and timing equivalence

Splitting one component into ten changes the execution model. The schedule is part of the behavior:

- Maintain a **schedule manifest** (`plasmac_decomp/schedule.yaml` or a generated HAL comment) listing every component, its `addf` order, and every producer→consumer edge.
- Keep the generated connection graphs (`plasmac_decomp/c10_component_graph.dot/.svg`, `c10_pin_graph.dot/.svg`, and the design-level `c10_design_overview.dot/.svg`) in sync with the link file using `plasmac_decomp/graph_links.py`.
- Mark each edge as **same-period** or **next-period**. Same-period means the producer must execute before the consumer in the same servo cycle; next-period means a one-cycle delay is part of the contract.
- Generate the realtime part of the HAL file from the manifest. Do not hand-edit `addf` order in individual test files or sample configs.
- Add a test that runs `halcmd show thread` and asserts that order and thread membership match the manifest.
- Sample inter-component signals in L2 and assert the same-period/next-period contract at every cycle.
- Measure `.tmax` for every component after a warm-up (set `tmax` to 0, run, read). Record the baseline `plasmac.tmax` and the candidate sum. A reasonable initial budget is: each component under 20% of the servo period, total under 50%, and no new overrun; tighten after the first measurements.
- Run a period-boundary stress test: change inputs on consecutive periods and at the exact period edge; compare against the baseline. This catches order-dependent bugs that a slow-changing scenario misses.

### 8.9 CI and regression workflow

- Add the suite under `tests/plasmac_decomp/` and make it discoverable by `scripts/runtests`.
- **Per PR:** L0, L1, L2 for touched components; L4 for the affected scenarios; pin-manifest compatibility.
- **Nightly:** L3 full-system scenarios and a short L5 soak.
- **Weekly/release:** full T01–T16 matrix, longer soak, timing report, and hardware-in-the-loop validation on a real table (outside CI).
- Use `skip`/`musthave` like `tests/halcompile`: a test that needs a build tree is skipped for installed-package runs.
- Store these artifacts for failures: normalized input trace, baseline trace, candidate trace, comparator report, `halcmd show pin` diff, `halcmd show thread`, and the `.tmax` report.

Commands:

```sh
scripts/rip-environment runtests tests/plasmac_decomp/component
scripts/rip-environment runtests tests/plasmac_decomp/differential
scripts/rip-environment runtests tests/plasmac_decomp/system
```

### 8.10 Definition of done per migration phase

| Phase | Components | Required tests | Exit criterion |
| --- | --- | --- | --- |
| **0. Harness** | None | Baseline recorder, pin manifest, comparator, CI job | Baseline and candidate both build and produce comparable traces |
| **1** | C1, C9 | L1 for each; L2 C1 with a signal stub; L4 mode 0 arc scenarios | Arc detection and program-control behavior equivalent |
| **2** | C4, C5 | L1 each; L2 C4+C1, C5+C6; L4 torch/pierce scenarios | Torch and pierce sequences equivalent, including retries |
| **3** | C3, C2, C6 | L1 each; L2 probe/pierce/cut; L3 first complete cut; L4 cut scenarios | Full cut cycle and THC equivalent |
| **4** | C7, C8 | L1 each; L2 recovery/scribe; L3 recovery/scribe scenarios | Recovery, consumable change, scribe/spotting equivalent |
| **5** | C10 | L2 all; L3 full matrix; L4 all; L5 timing/soak | Drop-in candidate; full matrix green; no timing regression |
| **6** | Cleanup | Regression suite remains | Deprecated shims and dead pins removed only with approval and tests |

A phase is not “done” because the code compiles or a happy-path sim runs. It is done when its gate, differential scenarios, and pin compatibility checks pass.

**Phase 1 status (2026-12-15):** first slices of C1 `plasma_arc` and C9 `plasma_program` are implemented in `src/hal/components/`. C1 covers filtering/scaling and mode-0/mode-1/2 arc-ok; its voltage output is differentially compared with `plasmac`, and arc-ok has a standalone timing test. C9 currently covers program pulse clearing, run/paused/rapid statistics, scaling, and feed-rate math; cut/torch/probe statistics and state-machine actions remain for a later slice.

**Phase 2 status (2026-12-15):** C4 `plasma_torch` and C5 `plasma_pierce` are implemented as command/status components. C4 covers ignition retry/fail, torch pulse, and ohmic test; C5 covers normal, ramp, and puddle-jump pierce sequences plus invalid-configuration rejection. C1→C4 is tested as a subsystem. C5’s offset outputs are designed for C10 arbitration, and its tube-cut path is only a completion stub pending C6. Torch/pierce differential tests against the original state machine remain to be added with the C10 harness.

**Phase 3 status (2026-12-15, in progress):** the execution schedule is recorded in `plasmac_decomp/schedule.yaml`. C1 `plasma_arc` exposes `arc-voltage-average` and `arc-voltage-average-valid` for C6 target averaging, with a window-validity test. C2 `plasma_thc` is implemented with the original non-accumulating PID law preserved, plus cornerlock, voidlock, height override, and soft-limit handling; its component tests and a C1→C2 subsystem test pass. C3 `plasma_probe` is implemented for the float/ohmic probe sequence and height-target calculation, with a basic float-probe test; full probe-test/offset-probe/tube coverage remains. C9 `plasma_program` now accumulates torch/pierce/cut statistics and C4 emits a `pierce-event` pulse. C6 `plasma_cut` is implemented for CUT_MODE_01/02, fixed/auto target voltage, safe-height/MAX_HEIGHT/END_CUT/END_JOB, and mode-2 manual moves; its basic and mode-2 tests pass. The first C6 slice deliberately preserves the original LA-03 `target_total`/`count` leakage across cuts, noted in the C6 comments and audit notes with a separate fix planned later. A test-only C10-lite facade/arbiter exists in `tests/plasmac_decomp/common/plasma_test_controller.comp`; its sequencing/offset-mux test and a full component cut-cycle test (`subsystem/cut-cycle`) pass. Full LinuxCNC/motion differential cut scenarios remain for Phase 5 integration.

**Phase 4 status (2026-12-15):** C7 `plasma_recovery` and C8 `plasma_scribe` are implemented as command/status components. C7 owns consumable change, cut recovery/laser recovery, paused motion, and probe-test orchestration; C8 is scribe-only and spotting remains in C4. C6 has recovery request/hold/resume pins. The test-only C10-lite facade extends recovery/scribe sequencing and offset mux selection. Component tests for C7 consumable/probe-test/cut-recovery/paused-motion and C8 sequence/pause/invalid-tool pass, the C6+C7 recovery-cycle and C8 scribe-cycle subsystem tests pass, and LA-03/LB-01/LB-06 audit baselines plus recovery/scribe expected-trace differential tests are in place. Full LinuxCNC motion differential remains the Phase 5 integration gate.

**Phase 5 status (2026-12-15, complete):** production C10 `plasma_controller.comp` is loaded as `plasmac` with the full original 196-pin surface; its generated component links, orchestration, offset multiplexing, peripheral feature-gap closure (spotting, tube cut, skip-IHS, laser recovery, dry run, offset-set probe/scribe, ohmic sense, external torch-off), full headless LinuxCNC differential matrix, and timing/soak validation are all in place. Phase 5 exit criteria are met at commit `fe584a27f9`; Phase 6 cleanup remains pending explicit approval.

**Phase 5 final gate results (2026-12-15):**

- **Full suite:** `Runtest: 78 tests run, 78 successful, 0 failed, 0 skipped, 0 shmem errors` across `tests/plasmac_decomp`.
- **Interface compatibility:** `compat` pin-manifest test passes against all 196 baseline `plasmac.*` pins; `c10-links` regenerates and verifies both the component link file and the system candidate link file; the real QtPlasmaC drop-in test (`system/dropin`) loads `configs/sim/qtplasmac/qtplasmac_metric.hal` with only controller `loadrt`/`addf` changes (and the headless Tk manual-toolchange helper omitted) and passes a full-cut baseline-vs-candidate differential.
- **Differential matrix:** all T01–T16 scenarios pass with exact sampler transition-sequence equivalence and zero sampler overruns.
- **Coverage audit:** 194/196 baseline pins covered by automated tests (the two exemptions are the halcompile timing pins `plasmac.time` and `plasmac.tmax-increased`); 27/28 states observed in both baseline and candidate traces (the sole exemption is `DEBUG`, which has no assignment in the baseline state machine), recorded in `tests/plasmac_decomp/coverage/observed_states.jsonl`.
- **Timing/soak:** T15 soak and T16 performance pass; component `.tmax` values remain within the 20%-of-period per-component and 50%-of-period total budgets using the documented POSIX non-realtime short-window minimum methodology, and thread order matches the schedule.
- **Intentional divergence:** `plasmac.external-estop` aborts C10 immediately for safety while baseline only exposes the pin; this is tested by `component/controller/c10-machine-guard` and documented in `tests/plasmac_decomp/README.md`.
- **Out of scope:** hardware-in-the-loop validation (real torch voltage/ohmic/breakaway timing and servo dynamics) remains outside Phase 5 acceptance.

**Phase 6 status (2026-12-17, complete):** signed off with no removals. No deprecated or dead pins were removed: `z-relative` is preserved as a deprecated no-op (LA-01), and `kerf-width`, `requested-velocity`, and `mesh-arc-ok` are kept for drop-in compatibility. The untouched baseline `plasmac.comp` is retained as the differential/baseline reference. The `external-estop` safety divergence is approved and recorded with LA-03, LA-04, and LA-05 in `tests/plasmac_decomp/compat/behavior-divergences.json`, which the coverage audit checks. Any future pin removal or retirement of the baseline component is a separate release-boundary decision requiring explicit approval and tests. Generated documentation artifacts (`plasmac_decomposition.html`, PDF/DOT/SVG) are not regenerated in this change. Hardware-in-the-loop validation remains outside the plan's acceptance scope.

**Post-Phase-5 strengthening (2026-12-18):** added a generated per-pin behavior map (`tests/plasmac_decomp/coverage/pin_behavior.json`, 196 pins: 41 asserted, 153 covered, 2 exempt) and a per-state behavior map (`state_behavior.json`, 28 states: 13 value-asserted, 14 sequence-asserted, 1 exempt; 50 of 71 source-declared transitions observed), a T18 bottom soft-limit system differential, a T19 stock-sample cut test, tiny-nonzero-target and zero/negative-velocity boundary tests, additional probe bottom-limit/probe-test/tube tests, and opt-in gcov line/branch measurement of both stacks over the same 19 scenarios plus all component tests. Measured: baseline `plasmac.comp` 71.0% lines / 63.2% branches; candidate system scenarios 86.7% lines / 72.2% branches; component-test bucket 73.4% / 46.6%. Combined per-component line coverage includes probe 90.9%, scribe 100.0%, recovery 92.9% and cut 92.3%. Reports are in `tests/plasmac_decomp/coverage/measure/coverage-report.md` and `tests/plasmac_decomp/coverage/state_behavior.md`.

### 8.11 Limitations and non-goals

- **No hardware in CI.** Arc voltage shape, ohmic sense, breakaway, RS485/PMX, and real torch timing need hardware-in-the-loop validation. The plan produces the software evidence; it does not replace a real table.
- **Python userspace timing.** `sim-torch`, `test-ui.py`, and the Python HAL layer are not realtime. Component-level L1/L2 traces are authoritative for exact logic; full-system traces are for integration.
- **Randomness.** `sim-torch` uses `random`; set all noise inputs to zero for equivalence runs. Record any seed used by a randomized test.
- **Baseline internals.** The original does not expose every timer or internal flag. Use `state-out`/`stop-type-out` and infer timer behavior from dwell times. If a timer cannot be observed, add a test-only observability pin to the candidate and compare inferred behavior only.
- **Scope.** The testing plan covers the LinuxCNC HAL/software behavior. It does not certify cut quality, consumable life, or electrical safety.

---

## 9. Original Component Logic Audit

### 9.1 Method

The audit is deliberately separate from the decomposition. Its job is to find behavior that the split might accidentally preserve, change, or hide. It uses:

1. **Pin-contract review** — every input is read where intended; every output is written; direction and type match the documented contract.
2. **State and timer tables** — entry/exit actions, timer reset/abandon points, counter resets, and state-specific invariants.
3. **Static review** — dead writes/reads, uninitialized values, shared counters and flags, division by zero, integer/real conversions, rounding, overflow, negative/zero inputs, and duplicate branches.
4. **Dynamic checks** — differential traces, invariant assertions, fault injection, and randomized inputs.
5. **Reproduction** — a finding is not “confirmed” until a test reproduces it against the baseline (or the code path is unambiguous and the test demonstrates the observable effect).

Severity guidance:

- **High** — wrong actuator action, wrong safety response, or a control law that does not match its documented pin contract.
- **Medium** — wrong value/status in a supported configuration, silent non-operation, or a configuration-dependent divergence.
- **Low** — dead API, precision loss without a safety impact, or a maintainability risk with no demonstrated behavior change.

### 9.2 Confirmed findings

These are confirmed by code inspection against the current master revision. Each still needs the listed test to pin down the observable effect before any fix is accepted.

| ID | Finding | Evidence | Impact | Required test |
| --- | --- | --- | --- | --- |
| **LA-01** | `z_relative` output pin is declared but never written; it is always 0. | `plasmac.comp:222`; comment at `:609` says “we don't use z_relative anywhere”; no assignment remains. | Any consumer of `plasmac.z-relative` gets a false 0. Dead API and a silent migration trap. | **Disposition: Preserve (approved 2026-12-16).** Kept as a deprecated no-op on C10 for drop-in compatibility; no pin removal. Baseline capture `differential/audit/z-relative`; candidate check `component/controller/c10-z-relative`. |
| **LA-02** | `pid_i_gain` is not an integral term. The I contribution is `error * gain * fperiod`, and `pid_output` is added directly to `z_offset_counts`, so it is a per-period increment (a velocity); there is no accumulated error state. | `plasmac.comp:1863-1866`; no `pid_i_term`/integrator variable exists. | The “I” gain is effectively a second P gain scaled by the servo period. It cannot provide integral action or be tuned independently; the pin name is misleading. | **Disposition: Preserve (approved 2026-12-16).** The original non-accumulating law is kept for compatibility; a true integrator would change THC behavior and require retuning. Covered by `component/thc/pid-p` and `component/thc/pid-i`, and documented in the C2 header. |
| **LA-03** | Auto-voltage averaging leaks `target_total` across cuts in the `use_auto_volts && !thc_auto` path. `count` is reset at the end of `PUDDLE_JUMP`/`CUT_HEIGHT` (just before entering the cut mode), but `target_total` is reset only when a target is successfully computed. | `plasmac.comp:1704`, `:1726` reset `count`; `:1792-1798` is the only place `target_total` is reset; `END_CUT` (`:2086`) clears `target_volts` but not `target_total`. | If a cut ends before `target_samples` samples are collected, the next cut averages in stale voltage samples and computes a wrong `target_volts`. | **Approved candidate divergence (2026-12-16):** candidate C6 resets both `count` and `target_total` on every new-cut `start_edge`, preserving the partial average only across cut recovery/resume. Baseline `plasmac.comp` is unchanged. Covered by T17 (`system/matrix/t17-auto-volts`), `component/cut/auto-volts-reset`, and `component/cut/auto-volts-recovery`. |
| **LA-04** | `target_samples` is not validated or clamped. Unlike `ok_sample_counts` and `thc_sample_counts` (`:510-530`), it has no range check. | `plasmac.comp:348`, used at `:1794-1795`. | With `use_auto_volts` true, `target_samples <= 0` means `count == target_samples` is never reached; `target_volts` stays 0, so `thc_active` (which requires a nonzero target in modes 0/1) never becomes true. Very large values silently delay THC. | **Approved candidate divergence (2026-12-16):** C6 clamps the effective lower bound to 1 for the internal average; the external `sint` pin is unchanged and no upper clamp is applied. Baseline `plasmac.comp` is unchanged. Covered by `component/cut/target-samples-invalid` and T17 (`system/matrix/t17-auto-volts`). |
| **LA-05** | `low_cut_volts` is a `sint` threshold compared against a real arc voltage. | `plasmac.comp:347`, compared at `:817-827`. | HAL rejects fractional values in the baseline (`setp plasmac.low-cut-volts 75.9` → `invalid argument`), so only whole-volt thresholds can be configured there. | Baseline capture: `differential/audit/low-cut-volts`. **Approved candidate divergence (2026-12-16):** C10/C2 use `real`; baseline `plasmac.comp` is unchanged. Fractional threshold logic is covered by `component/controller/c10-low-cut-volts`, `component/thc/low-cut`, and the T14 low-cut trip differential. |

### 9.3 Suspected and risk findings

These are not yet proven behavioral defects. They are audit backlog items that the decomposition and test suite must resolve.

| ID | Finding | Evidence / why it matters | Required test |
| --- | --- | --- | --- |
| **LB-01** | `pid_error_old` is not reset when THC is locked, disabled, or re-entered; the derivative term can kick on unlock/re-enable. | `pid_error_old` declared at `:277`, updated only at `:1866`; no reset in cornerlock/voidlock/end-cut paths. | Cornerlock/voidlock transition test: change voltage while locked, unlock, measure the first PID output sample for a spike. |
| **LB-02** | `thc_velocity` is forced to at least 1 count/period. | `:633-635`. A configured THC feed rate of 0 still allows motion. | Set `thc_feed_rate=0`, enable THC, observe `z_offset_counts`; decide whether 0 means “stop” or “minimum.” |
| **LB-03** | `probe_inhibit` is a single flag with 11 write sites (17 references) and is cleared mainly in `IDLE`. | `:282`, `:585`, `:710`, `:761-779`, `:827`, `:997-998`, `:1051-1078`, `:2198`. A sensor or state sequence can leave it stuck or clear it too early. | L2 sensor sequence matrix: each sensor active during probe/cut/idle; assert probe deploy is inhibited exactly when intended. |
| **LB-04** | `CUT_MODE_01` and `CUT_MODE_2` duplicate feed, cornerlock, safe-height, and statistics logic. | Two large branches; small edits can diverge. Existing behavior may already differ. | Diff the two branches line by line; run the same cut in both modes and compare non-mode-specific outputs. |
| **LB-05** | Status outputs are computed before the `machine_is_on` guard, which then resets state/offsets. | Output updates around `:657-663`; guard at `:969-985`. A power-off edge can leave a one-cycle stale `thc_active`, LED, or status value. | T01 power-off transient trace, sample-to-sample; assert no actuator pulse and document any one-cycle status lag. |
| **LB-06** | `pierce_motion_delay` is a percentage of `pierce_delay`, but the timer start/reset path is not covered by tests. | Pin `:165`; calculation `:1486`, `:1582`; use `:1658-1668`. | T08 timer boundary test: 0%, 50%, 100%, >100%; verify delay and motion start point. |
| **LB-07** | `target_volts == 0` is an exact floating-point test. | `:1776`. A computed target that is very small but nonzero is treated differently from exactly zero. | L1: drive voltage to 0 and to a tiny nonzero value; verify target acquisition and state. |
| **LB-08** | `read_arc_voltage_buffer(READ_THC, ...)` returns 0 if any sample is outside the window. | `:462-488`; caller at `:1782`. The caller treats 0 as “not ready,” so one bad sample can delay target acquisition. | L1: inject a single out-of-window sample in an otherwise stable buffer; measure target acquisition delay. |
| **LB-09** | `offset_move()` assumes a positive velocity. | `:490-499`. Negative or zero `vel` inputs can move away from the target or stall; most callers pass positive values, but the function has no guard. | L1 boundary test with `vel=0`, negative, and larger than the remaining distance. |
| **LB-10** | Real/integer conversions and rounding are used for offset comparisons. | `offset_res`, `offset_scale`, and casts at `:1495-1497`, `:1724-1726`. Rounding can make a target comparison fail for one or more cycles. | L1: sweep heights across a count boundary; assert the state reaches the target within one cycle of the baseline. |

#### 9.3.1 Dispositions (2026-12-16)

All LB items are **Preserve** for the candidate unless noted; checks are
recorded here so later changes are visible. The baseline `plasmac.comp` is not
modified.

| ID | Disposition | Evidence / test |
| --- | --- | --- |
| **LB-01** derivative kick | Preserve | `component/thc/derivative-kick` |
| **LB-02** minimum THC velocity | Preserve; 0 still means the 1-count minimum | `component/thc/velocity-zero` |
| **LB-03** `probe_inhibit` | Preserve for compatibility; C10 routes the sensor states | `system/matrix/t07-probing`, `t14-faults` |
| **LB-04** cut-mode duplication | Preserve; no refactor during compatibility work | `component/cut/basic`, `component/cut/mode2`, T04, T09 |
| **LB-05** power-off status | Preserve; one-cycle status lag documented | T01 power off/on |
| **LB-06** pierce timer | Preserve | `component/pierce/delay-boundary`, T08 |
| **LB-07** exact zero test | Preserve; exact `target_volts == 0` semantics documented | `component/cut/target-tiny`, `component/thc/tiny-target`, T17 |
| **LB-08** buffer zero return | Preserve | `component/arc/average` |
| **LB-09** `offset_move` velocity | Preserve; all current callers pass positive velocity | `component/cut/thc-velocity-zero`, `component/pierce/offset-velocity-boundary`, `component/probe/offset-velocity-boundary`, `component/recovery/velocity-boundary` |
| **LB-10** real/integer rounding | Preserve | component pierce/cut tests, T-matrix |

Bottom Z soft limit is covered by `component/thc/limit-bottom` (the top limit
is `component/thc/limit` and T05).

### 9.4 Disposition policy

For every audit finding, record one of:

- **Preserve** — keep the original behavior for compatibility; document it and add a regression test.
- **Fix separately** — a distinct PR/commit with a test that fails before and passes after. Update the baseline only after review.
- **Defer** — keep the behavior, file an issue, and add a TODO with a test that documents the current behavior.
- **Remove** — only for a truly dead API with no users; require a compatibility note.

Rules:

1. No finding may be “fixed” silently as part of the mechanical split.
2. Any change to `state-out`, `stop-type-out`, actuator pins, or safety trips is a behavior change and needs explicit approval.
3. The differential suite must distinguish approved divergences from regressions. Keep an allow-list keyed by finding ID; the comparator fails on any unlisted difference.
4. When a fix changes the baseline, regenerate the golden/baseline traces in the same commit and note the reason in the commit message.

### 9.5 Audit checklist for each new component

Before a component is merged, verify:

- [ ] Every input pin listed in its specification is read, and no unlisted input is read.
- [ ] Every output pin is written on every path, including error and power-off paths.
- [ ] Pin direction, type, units, and default match the original contract.
- [ ] Every state entry resets the timers it owns; every state exit abandons or preserves them deliberately.
- [ ] Counters and accumulators are reset at the start of a new job/cut, not only on success.
- [ ] No division by zero, no unvalidated sample count, no negative sample count.
- [ ] No shared counter or flag is written by more than one component.
- [ ] No behavior depends on the order of two components unless the edge is in the schedule manifest.
- [ ] Error paths set the same actuator-safe outputs as the original.
- [ ] The runtime `.tmax` is within budget and no `rtapi_print_msg` is on the hot path.

### 9.6 Finding ownership in the decomposed design

| Finding | Likely owner | Notes |
| --- | --- | --- |
| LA-01 `z_relative` | C6/C10 | Preserve as a deprecated no-op on C10; baseline and candidate tests in place |
| LA-02 PID I-term | C2 | Preserve the original non-accumulating law; tests document it |
| LA-03 `target_total` leak | C6 | Candidate only: reset `count`/`target_total` at new-cut `start_edge`; baseline `plasmac.comp` unchanged; T17 records the divergence |
| LA-04 `target_samples` | C6 | Candidate only: clamp the effective lower bound to 1; pin unchanged; baseline unchanged |
| LA-05 `low_cut_volts` | C2/C10 | Candidate only: real threshold in C10/C2; baseline remains `sint` and unchanged; documented in `compat/divergences.json` |
| LB-01 derivative kick | C2 | Reset derivative history on lock/unlock |
| LB-02 minimum THC velocity | C2 | Document or make zero mean stop |
| LB-03 `probe_inhibit` | C3/C4/C10 | Single owner; explicit set/clear reasons |
| LB-04 cut-mode duplication | C6 | Extract shared helpers only after equivalence tests |
| LB-05 power-off status | C10 | Define output-safe order at the guard |
| LB-06 pierce timer | C5 | Timer table and boundary tests |
| LB-07 exact zero test | C1/C6 | Define a tolerance or a “not ready” flag; test tiny nonzero voltage |
| LB-08 buffer zero return | C1 | Define “not ready” separately from a real 0 V average |
| LB-09 `offset_move` velocity | C3/C5/C6/C7 | Guard zero/negative velocity; boundary tests |
| LB-10 real/integer rounding | C3/C5/C6 | Count-boundary sweep against the baseline |

### 9.7 Current audit status

As of 2026-12-16: five confirmed findings (LA-01–LA-05) and ten suspected/risk findings (LB-01–LB-10). No fixes have been applied to `plasmac.comp`. LA-01 and LA-02 are preserved by decision; LA-03 and LA-05 are approved candidate-only divergences; LA-04 is an approved candidate-only divergence (lower-bound clamp); all LB items are preserved per §9.3.1. Approved behavior divergences are recorded in `tests/plasmac_decomp/compat/behavior-divergences.json`. The baseline components and their manifests remain unchanged.

The harness under `tests/plasmac_decomp/` includes the pin manifest, trace comparator, baseline-vs-baseline smoke test, baseline captures for LA-01, LA-04, and LA-05, C2 PID-law tests for LA-02, and T17 plus C6 component tests for LA-03. See `tests/plasmac_decomp/differential/audit/README.md` for the finding-to-test map.

---

## Appendix A: Original Pin Reference

### All Input Pins (144)

See original file lines 28-171 and 347-348.

### All Output Pins (50)

See original file lines 174-222 and 349.

### All Variables (114)

See original file lines 225-343.

## Appendix B: State Transition Diagram (Original)

```
IDLE → PROBE_HEIGHT → PROBE_DOWN → PROBE_UP → ZERO_HEIGHT → PIERCE_HEIGHT
                                                        ↓
                                                    TORCH_ON → ARC_OK
                                                        ↓                    │
                                                    PIERCE_DELAY             │
                                                        ↓                    │
                                                   PUDDLE_JUMP                │
                                                        ↓                    │
                                                    CUT_HEIGHT ────────────────┘
                                                        ↓
                                                 CUT_MODE_01 / CUT_MODE_2
                                                        ↓
                                                   SAFE_HEIGHT → END_CUT
                                                                        ↓
                                                                    END_JOB → IDLE

Error/Exception paths:
  Any cutting state → MAX_HEIGHT (sensor trigger, limit violation)
  MAX_HEIGHT → END_CUT → END_JOB → IDLE
  MAX_HEIGHT → CONSUMABLE_CHANGE_ON/OFF (consumable change request)
  MAX_HEIGHT → CUT_RECOVERY_ON/OFF (cut recovery request)

Special states:
  IDLE → TORCHPULSE (torch pulse request)
  IDLE → OHMIC_TEST (ohmic test request)
  IDLE → SCRIBING (scribe request)
  IDLE → PAUSED_MOTION (paused motion request)
  PAUSED_MOTION → CUT_RECOVERY_ON (resume after paused motion)
```

## Appendix C: Component Dependency Graph

```
C1 (plasma_arc)          — No dependencies on other new components
C2 (plasma_thc)          — Depends on: C1 (arc-voltage-out, target-volts)
C3 (plasma_probe)        — Depends on: C10 (state, stop_type)
C4 (plasma_torch)        — Depends on: C1 (arc-ok-out)
C5 (plasma_pierce)       — Depends on: C3 (height targets), C10 (state)
C6 (plasma_cut)          — Depends on: C2 (THC output), C7 (cut_recovering), C10 (state)
C7 (plasma_recovery)     — Depends on: C10 (state, stop_type)
C8 (plasma_scribe)       — Depends on: C10 (state)
C9 (plasma_program)      — No dependencies on other new components
C10 (plasma_controller)  — Depends on: C1-C8 (outputs), routes to all
```

## Appendix D: Pin Count Summary by Component

| Component             | Input Pins | Output Pins           | Internal Variables |
| --------------------- | ---------- | --------------------- | ------------------ |
| C1 plasma_arc         | ~18        | 3                     | ~5                 |
| C2 plasma_thc         | ~28        | ~12                   | ~15                |
| C3 plasma_probe       | ~45        | ~20                   | ~25                |
| C4 plasma_torch       | ~22        | 4                     | ~8                 |
| C5 plasma_pierce      | ~40        | ~7                    | ~10                |
| C6 plasma_cut         | ~45        | ~22                   | ~5                 |
| C7 plasma_recovery    | ~35        | ~13                   | ~8                 |
| C8 plasma_scribe      | ~8         | 3                     | 3                  |
| C9 plasma_program     | ~40        | ~20                   | ~20                |
| C10 plasma_controller | ~10        | ~2 (plus passthrough) | 2                  |

Note: Input pin counts include both external pins and inter-component signal pins. Output pin counts reflect pins that must be wired to other components or external HAL pins.
