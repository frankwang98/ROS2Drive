# ROS2Drive

A lightweight 2D route-dispatch and autonomous vehicle simulation workbench for low-speed robotics.

[**Open the 2D Route Lab**](https://frankwang98.asia/ROS2Drive/) · [中文](README.zh-CN.md)

![Actual browser simulation](https://frankwang98.asia/ROS2Drive/studio-preview.png)

## Try it

1. Draw a route on the map (or choose the example / import an XY CSV).
2. Place circular simulated obstacles, then dispatch the route.
3. Watch the C++ runtime plan and control an Ackermann vehicle. Inspect tracking error, mission outcome, safety action and fault codes.

Everything runs locally in your browser via WebAssembly. No server or real vehicle is connected.

## Run locally

C++17 and CMake:

```sh
cmake -S native -B build-native
cmake --build build-native
ctest --test-dir build-native --output-on-failure
```

For the ROS 2 / RViz examples, see [architecture](docs/architecture.md) and [scenario guide](docs/scenarios.md).

## Scope

Route → planning → control → safety → simulated Ackermann vehicle.

This is an educational engineering simulator, not a production vehicle controller, automotive-grade qualification, real perception system or safety certification. Historical scenarios and experiments remain available in [Studio](https://frankwang98.asia/ROS2Drive/legacy.html) and the [preserved documentation](docs/legacy-readme.md).

[MVP details and verification](docs/mvp.md) · [Native simulation](docs/native-simulation.md)
