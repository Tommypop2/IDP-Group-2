# IDP Group 2 — One-Move Navigator + Integrated Controller

The normal execution chain is now:

```
main.py                              # hardware construction, controller loop, cleanup
    -> controller.py / Controller    # entire execution FSM
        -> navigation/navigator.py   # movement, target, rack/depot route, stop condition
        -> movement_turn.py / movement_reverse.py / straight_controller.py
        -> line_follow.py, hall.py, gripper.py and LEDs
```

There is **no** `mission_navigation.py` or `RobotRuntime` in the active run path.
`old_controller.py`, `routes.py`, `turner.py`, and `reverse_controller.py` are
kept for reference only. The supplied `navigator(4).py` is byte-for-byte
unchanged, and it owns all route decisions and cargo-dependent destinations.

## Controller's two state machines

- **Execution phase**: `IDLE` → `PREPARING` → `DRIVING` → `READ_HALL`
  → (`GRIPPING` or next movement) → `DROPPING` → `DEPOT_EXIT_PREP` →
  next movement. Terminal phases: `COMPLETE` and `FAILED`.
- **Motion mode**, advanced by `update_motion()`: `IDLE`, `CROSSING`,
  `TURNING`, `ALIGNING`, `REVERSING`, `RACK_PRE_REVERSE`,
  `RACK_PRE_FOLLOW`, `FOLLOWING`, `AWAITING_CONFIRMATION`, `FAILED`.

Call `Controller.start()` once and then call **`Controller.update()`** every
20 ms, or every `HALL_SAMPLE_INTERVAL_MS` during a real Hall pickup window.
Its result is `RUNNING`, `COMPLETE` or `FAILED`. Main is no longer
responsible for hardware phases or Navigator cargo transitions.

`start_next_move()` / `update_motion()` / `confirm_move()` remain available for
isolated movement testing. These return the lower-level `MOVING`,
`MOVE_COMPLETE` and `CONFIRMED` states. `test_reverse.py` uses this test API.

### Cargo notifications and state confirmations

- At a Rack: Controller waits for Hall sampling. Distractor/disabled Hall:
  confirm position and continue. If a box is found, it waits for the gripper
  to finish before confirming Rack and calling
  `navigator.set_box_polarity("red"/"green")`.
- At a Depot: Controller waits for gripper to lower, release and raise; then
  calls `navigator.clear_box_polarity()` **before** `confirm_move()`, avoiding
  the unchanged Navigator trying to remove Depot from the Rack visit list.
- At ordinary nodes: immediately confirm the returned node/heading.
- Every movement stops only on the Navigator-provided IR stop predicate;
  a completed physical turn is followed by ordinary line following.
- `next_move()` is read once per started movement (reused when starting the
  selected motion), not twice for planning and driving.

## Unchanged Navigator limitations

- The supplied `Navigator.Map.path(A6L, B1L)` cannot find the cross-side path
  using only rack-specific edges. After confirming A6L, the integrated
  Controller reports `FAILED / NO_MOVE` and stops, **not** `COMPLETE`.
- `next_move() == None` is ambiguous. Controller considers the run complete
  only after Navigator has exhausted its target, at a confirmed START.
- Real-world motor timing, line capture, stop predicates and Pico firmware
  compatibility are not established by host-only tests.

## Hardware run

Copy `software/` onto the Pico, including `navigation/`,
check `config.py`, start at START facing north and run `main.py`.
`HALL_MODE = "DISABLED"` is route-only and does not test pickup/delivery;
`SIMULATED` uses predefined pole outcomes; `REAL` reads the physical Hall.
Keep the test table clear and supervise motor motion.

For a stationary Hall check, run `test_hall_pickup.main()` from the Pico REPL.
Keep magnets away during calibration, then present each known pole. Each window
prints the ADC value, baseline, delta and result. NORTH lights red, SOUTH lights
green, and DISTRACTOR turns both LEDs off.

## Host-only tests

```
python tests/test_one_move_controller.py
python tests/test_controller_integration.py
```

Both use fake motors/sensors and do not exercise actual hardware.
