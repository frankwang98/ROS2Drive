# ROS2Drive

轻量级二维路线下发与低速无人车仿真工作台。

[**在线体验**](https://frankwang98.asia/ROS2Drive/) · [English](README.md)

![Actual browser simulation](https://frankwang98.asia/ROS2Drive/studio-preview.png)

## 使用

1. 在地图上自由绘制路线，或使用示例、导入 XY CSV。
2. 手动添加圆形模拟障碍物，然后下发路线。
3. 观察阿克曼车辆仿真、规划与实际轨迹、跟踪误差、任务状态和故障处理。

C++ 核心通过 WebAssembly 在浏览器本地运行，无需服务器，不连接实车。

## 本地验证

C++17 与 CMake：

```sh
cmake -S native -B build-native
cmake --build build-native
ctest --test-dir build-native --output-on-failure
```

ROS 2 / RViz 示例参见[架构](docs/architecture.md)和[场景指南](docs/scenarios.md)。

## 范围

路线 → 规划 → 控制 → 安全 → 阿克曼车辆仿真。

这是教学与工程仿真工具，不代表真实感知、量产控制器、车规认证或实车安全验证。历史场景和实验保留在[旧版工作台](https://frankwang98.asia/ROS2Drive/legacy.html)和[原技术文档](docs/legacy-readme.md)。

[详细说明与验收](docs/mvp.md) · [原生仿真](docs/native-simulation.md)
