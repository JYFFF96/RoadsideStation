# RoadsideStation

路侧协同感知工程。当前首版包含 **LiDARPerception / RoboSense Fairy 48TX** 网络接收及报文监控入口。此仓库是从空仓库初始化的，不包含旧版 RoadsideStation 业务代码。

## 构建环境

- Ubuntu 22.04，GCC 11，CMake 3.22+，C++17
- Qt 6（Widgets + Network）
- 第一阶段无需 CUDA、PCL、PyTorch、TensorRT

```bash
sudo apt update
sudo apt install -y build-essential cmake ninja-build qt6-base-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/RoadsideStation
```

> 支持从源码构建的最小监控界面：UDP 接收、MSOP/DIFOP 头及长度校验、点云测距点的二维俯视投影、实时统计。**尚不具备真实三维点云标定、CenterPoint 检测或 RSM 输出**。

## Fairy 出厂网络参数

| 参数 | 默认值 |
|---|---|
| 雷达 IP | 192.168.1.200 |
| 接收主机 IP | 192.168.1.102 |
| MSOP | UDP 6699 |
| DIFOP | UDP 7788 |
| IMU | UDP 6688（暂不解析） |
| MSOP/DIFOP 有效负载 | 1248 字节 |
| 标称帧率 | 10 Hz |

具体依据：RoboSense《Fairy 产品手册 V1.0》，4.4 节。接收主机需要配置同一网段，雷达的目标地址应指向接收主机。

## 当前限制与后续里程碑

- MSOP 的方位角是每个 Block 中第一通道的角度。各通道水平偏角、垂直角标定及发射时间延迟，须依据 DIFOP / 厂商标定数据进行三维重建，不允许直接用均匀角度代替真实标定。
- 此阶段仅显示简化 **XY 水平俯视图（原始距离×Block 方位角）**，主要用于检查数据接收、帧流连续性，并非精确的点云位置。
- 数据包丢失需要结合包计数器和设备运行模式判断；Fairy 正常运行时可能周期性出现约 30° 扫描缺口。
- 下一阶段：DIFOP 垂直/水平角标定、精确 XYZ、组帧、PCAP 录制/回放、PCL/OpenGL 三维显示、模型推理、目标跟踪、WGS84、RSM。
- 请使用真实 Fairy PCAP/设备数据验证通道偏角、时间戳、双回波与组帧逻辑。

## 测试

```bash
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

## Camera RTSP module (Phase 1)

The Qt window now includes a dockable RTSP camera preview. Capture occurs on a worker thread via OpenCV FFmpeg, with reconnect on stream failure. LiDAR monitoring remains available, but can be left idle if no device is connected.

Install additional dependency:

```bash
sudo apt install -y libopencv-dev
```

Configure your camera **locally only**. Copy `Camera/config/camera.example.ini` to `Camera/config/camera.ini` and set `[Camera] rtsp_url`. This private file is ignored by Git. Alternatively, set `ROADSIDE_CAMERA_RTSP` in the process environment. Do not add camera passwords to commits or issue reports.

The initial RTSP viewer displays image resolution, observed UI frame rate, and connection status. It is not yet a detection or tracking pipeline. RTSP availability depends on your local network, camera permissions, and the OpenCV video backend.

> When Qt Creator runs from a build folder, the viewer searches both `<executable directory>/config/camera.ini` and `<current working directory>/Camera/config/camera.ini`. Prefer the environment variable if your working directory differs from the project root.
