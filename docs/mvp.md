# 2D Route MVP

## Design boundary

The browser is a route dispatcher and local simulation viewer, not a vehicle control endpoint. A route consists of an ordered set of XY points in meters with a distinct start and goal. The C++ custom-map parser validates the input, then creates a FollowRoute mission. The existing Runtime, ReferencePathPlanner, PurePursuit controller, velocity planner, SafetyManager, and simulated Ackermann vehicle are reused. A conservative MVP planner adapter asks the existing planner for a nominal route and rejects a blocked upcoming path rather than attempting experimental obstacle avoidance. The shared safety manager handles planning failure and latches the stop. Legacy simulations retain their existing planner behavior.

Only static circular obstacles and synthetic inputs are supported. The fault selector injects localization dropout, simulated obstacle feed timeout or software emergency stop at three simulation seconds. Safety reports the real fault code, severity and final action from C++, rather than assigning a verdict in frontend logic. The emergency stop is software-only. The model uses its existing steering angle and slew constraints; no physical certification, real sensor, vehicle bus or medical/safety-critical vehicle claim is made.

## Verification

- Straight and gently curved routes must reach the goal within the configured tolerance and stop.
- A roadside obstacle outside the conservative circular clearance must not halt the sample.
- A blocking obstacle produces PLANNING_FAILED / ERROR / STOP; positive simulated clearance is checked across the recording.
- Localization loss and stale obstacle feed trigger ERROR / STOP; software emergency stop triggers FATAL / EMERGENCY_STOP.
- Invalid, duplicate and closed routes are rejected instead of claiming completion.
- The browser reports the actual end state, maximum cross-track deviation to the draft route, traveled distance and minimum simulated clearance. If the goal is not achieved within the time budget, the outcome is incomplete, not a pass. The conservative circular clearance is not a full vehicle footprint/collision guarantee.
- The simulation is computed locally, then replayed; playback pause is not a vehicle pause command.

CSV is optional (numeric X,Y coordinates, header x,y optional). The workbench accepts 2–500 points, open routes up to 150 m, and up to 100 obstacles. Longer paths, loops, reverse driving, dynamic actors, real sensor processing and 3D simulation remain outside this MVP; tight turns can fail to track and are not automatically certified feasible. Drawn paths are interpreted as a reference, not a guaranteed drivable trajectory.

## Native test

```sh
cmake -S native -B build-native
cmake --build build-native
ctest --test-dir build-native -R native_mvp_routes --output-on-failure
```

The historical baseline is tagged `pre-mvp-20270101`; the older scenario selector remains available at `studio/legacy.html` and original algorithms and fixtures are preserved.
