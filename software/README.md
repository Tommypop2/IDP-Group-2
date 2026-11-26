# IDP Level 1: dynamic routes + existing simple reverse

This merge uses the **25 November 2026 user-uploaded code** as the motion-control baseline. It incorporates the `routes.py` Level 1 traversal/route planner from the other `software.zip`, **without** its physical-model reverse estimator, PWM replay experiment, or distance-sensor dependency.

## What is retained

- Original `reverse_controller.py` **byte for byte**: on black, retain the previous wheel command; with 1–2 white sensors, call `LineFollower.update(values, reverse=True)`; at 3+ white sensors, consume the next route action; wait 100 ms before turning.
- Original `line_follow.py` **byte for byte**: reverse P-controller and its existing overshoot correction (`REVERSE_PROPORTIONAL_GAIN`, `REVERSE_OVERSHOOT_MS`, `REVERSE_OVERSHOOT_FACTOR`). **No** `ReverseSteering` or physics observer.
- Original IR/motor/servo/gripper/straight controller GPIO logic, speeds and timings. The uploaded turner's **normal and tight** speed pairs and 900 ms pre-drive remain unchanged.
- One non-blocking `while True` in production `main.py`. Standalone test scripts still have their own loops but are **not imported** by main.

## What is merged

- `routes.py`: `route_for(origin,destination)` for Level 1, plus independent A/B rack progress in `LevelOneTraversal`.
- `turner.py`: two additional route actions `NEXT_BRANCH_LEFT/RIGHT` and `RACK_270_LEFT/RIGHT`, reusing exactly the original tight-turn wheel-speed pair and 900 ms approach; only their minimum line-capture gates differ.
- `main.py`: one Level 1 mission covering A1L–A6L and B1L–B6L, and visiting each pickup and (when cargo is classified) its appropriate depot. At the end, the vehicle returns to Start.
- **No VL53L0X/ToF hardware is required** to decide which rack to visit; navigation uses the four existing IR sensors.

## No Hall readings? Default is safe route-only mode

In `config.py`:

```python
HALL_MODE = "DISABLED"
SIMULATED_HALL_RESULTS = {}
```

The robot will **visit all 12 slots, leave the jaw open, and skip cargo**, without reading or inventing a Hall classification. It prints a warning. This is a **route-only trial**, not proof of completing the cargo-sorting mission. Before powering the wheels, make sure this is the behaviour you intend.

For a **deliberately simulated** end-to-end mission, use:

```python
HALL_MODE = "SIMULATED"
SIMULATED_HALL_RESULTS = {"A1L": "SOUTH", "B2L": "NORTH"}
```

Any rack not included in the dictionary is considered neutral for the simulation. The robot can physically attempt to close the jaw and drive to a depot based on these **fake** results. Do not mistake these for real measurements; only use when your physical test setup matches the simulation.

For **real Hall readings**, set:

```python
HALL_MODE = "REAL"
HALL_NORTH_MIN = ...  # calibrated ADC threshold
HALL_SOUTH_MAX = ...  # calibrated ADC threshold
```

Both thresholds must be measured with the real Hall sensor, at the pickup distance, with each magnet and a neutral object; `SOUTH_MAX` must be less than `NORTH_MIN`. `REAL` mode refuses to start when either threshold is unset.

## Starting and loading

1. **Back up your current Pico files** before replacing anything.
2. Check the uploaded `config.py` GPIO setup against the actual board. In this uploaded version: `IR_PINS = [8,9,10,11]`, left motor (4,5), right motor (7,6), jaw servo GPIO15, cargo LEDs GPIO16/17, blinker GPIO14.
3. In VS Code / MicroPico, **Upload** the Python modules in this folder to the Pico with their exact ordinary names (`main.py`, `routes.py`, etc.). `Run` alone may not replace the Pico's files. Avoid simultaneously keeping stale versions under alternative names.
4. Place the vehicle on the **centre Start junction, facing the ramp/north**, as in the Level 1 map. Ensure wheels and jaw have clearance for a powered test.
5. Soft reset after upload; run `main.py`. The RUN reset handler can deliberately abort a run with a red LED; a return from `main()` in that condition is intentional.

## Parameters to check on the real track

Values in `config.py` retain the user-uploaded motor speeds (`REVERSE_LEFT_SPEED = REVERSE_RIGHT_SPEED = 55`, `REVERSE_PROPORTIONAL_GAIN = 40`, `STRAIGHT_MIN_MS = 65`, `TIGHT_ARC_MIN_MS = 3000`). Additional route gates are `NEXT_BRANCH_MIN_MS = 800`, `RACK_270_MIN_MS = 3000`, and `DEPOT_ENTRY_MIN_MS = 400` (matches the existing STOP-1111 tight-turn special case).

The **800 ms 40/40 reverse clearance at a rack** and **1500 ms 40/50 reverse clearance at a depot** are retained from the older mission sequence. After this, the user's simple reverse controller follows the line and triggers on a 3+/4-white junction. PWM replay is **not used**, so do not add a second replay or remove the existing clearance without a physical reason.

## Validation and limitations

- Python syntax check passed for all project modules.
- Checked 210 distinct route pairs for exceptions and supported action names.
- Stubbed Pico hardware tests covered reverse-to-turn handoff, original normal/tight motor commands, Hall-mode selection and simulated traversal (12 rack visits and two test deliveries).
- **No real-track test was performed.** Dynamic route geometry (especially neighbouring racks and 270-degree turns) and reverse exit pose must be verified on the vehicle.
- The original single-slot `main.py` was a B1L distance-sensor test. It has been replaced here by the integrated Level 1 entry point; that old experiment is not active in this package.
