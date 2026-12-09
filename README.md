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

Temporary zero-configuration RTSP mode:

- The test camera RTSP URL is compiled directly into `Camera/include/CameraLocalCredentials.h`.
- Start the program and it immediately attempts to connect (no INI setup and no button click required).
- The UI also provides disconnect/reconnect buttons and status/FPS/resolution.
- This repository is **public**: embedded credentials are visible in Git history. Rotate the test camera password before using the device on a less isolated network.
- The IP `192.168.1.6` must be reachable from the Ubuntu machine. OpenCV needs FFmpeg backend support.

Build with:

```bash
sudo apt install -y build-essential cmake ninja-build qt6-base-dev libopencv-dev
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build -j
./build/RoadsideStation
```

The RTSP viewer is a live preview only; YOLO detection and tracking are future work.


## Camera V0.2 — YOLOv8 detection

The camera dock includes an **Enable YOLOv8 detection** button. RTSP capture remains in its own Qt worker thread; inference runs in a separate Python process. The Qt app sends JPEG samples (max 5 FPS, resized to width 640) through JSON-lines stdin and receives normalized bounding boxes through stdout. Frames continue displaying if the Python process or model fails.

### Classes and defaults

- Model: `yolov8n.pt` (Ultralytics COCO pretrained; downloaded on first run)
- Input size: 640
- Confidence threshold: 0.40
- Classes: person, bicycle, car, motorcycle, bus, truck
- Device: CUDA 0 when PyTorch CUDA is available, otherwise CPU
- UI: boxes, class labels, inference FPS and per-class counts

### Python setup (Ubuntu 22.04)

Create a virtual environment and install PyTorch matching the local NVIDIA driver/CUDA setup first (use the official PyTorch installation selector). Then:

```bash
cd ~/RoadsideStation
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
# Install torch/torchvision for your CUDA environment first.
pip install -r Camera/python/requirements.txt
```

Qt Creator must inherit an environment where `python3` can import `torch`, `cv2`, `numpy`, and `ultralytics`. If using the virtual environment, launch Qt Creator from the activated terminal or configure the application environment accordingly.

Build the C++ application as before, launch it, then click **开启 YOLOv8 检测**. The first activation downloads `yolov8n.pt` if absent and may take longer. Model files are excluded from Git.

This version is a first-pass detector only. COCO's bicycle class does not reliably distinguish electric bicycles and three-wheelers in every scene. ByteTrack, calibrated road-plane coordinates and metric speed estimation are not part of V0.2.


### V0.2 crash fix (SIGPIPE / broken pipe)

A failed Python launch/import or model-load exception could close the inference worker's stdin while Qt kept sending JPEG frames. The application now waits for the worker's JSON `ready` status, limits outstanding frames to one, captures Python stderr, and ignores Unix SIGPIPE so a closed child pipe cannot terminate the main GUI. The RTSP preview remains available if inference fails.

After pulling main, rebuild in **Qt Creator** and run again. When YOLO fails to start, read the detection status line for the process exit code and Python error. Common causes are missing `ultralytics`, `torch`, `cv2`, or an unavailable model file. Ensure `~/RoadsideStation/.venv/bin/python3` can import those dependencies (or that system `python3` can if no .venv exists).

Qt Creator's GDB debugger can independently stop on an ignored SIGPIPE; if this happens, verify that the application actually exits or simply pauses at the signal. To avoid an unnecessary debugger pause, configure the GDB startup command `handle SIGPIPE nostop noprint pass` (the application itself ignores this signal on Unix). Do not use this as a substitute for fixing missing Python packages or model failures.


## Camera V0.21 — per-object speed on the green box

V0.21 preserves the existing YOLOv8 green detection boxes and camera preview. Each box label now displays the class plus the target's **image-plane speed in px/s**, for example `car  26.4 px/s`. It does **not** add a separate speed dashboard or a Track ID label.

- Ultralytics ByteTrack runs internally to associate detections across frames; no extra UI tracking controls are needed.
- Speed uses the detected bounding box's approximate bottom-center, original frame pixel dimensions, and capture-side sample timestamps. A 0.35 exponential moving average helps reduce frame-to-frame jitter.
- A newly detected / untracked target shows `-- px/s` until at least two valid observations can be matched.
- Speed is intentionally **not shown in km/h**. A 2 m roadside camera's perspective prevents converting pixel displacement into true road speed without calibrated ground-plane coordinates. When the future 5 m mount is installed, recalibration will be required.
- If YOLOv8 is disabled, green boxes and speed annotations disappear, while RTSP live preview continues.

### Lightweight speed calculator tests

This component requires only Python's standard library:

```bash
python3 -m unittest discover -s Camera/python/tests -v
```

In Qt Creator: pull the latest main branch, rebuild as usual (Ctrl+B), run (Ctrl+R), and click **开启 YOLOv8 检测**. No additional INI changes or extra video widgets are needed.


## CV2X 设备管理与展示界面（2026-12）

Qt Creator 打开项目根目录的 `CMakeLists.txt`，选择已配置的 Qt 6 / GCC Kit，直接构建运行。无需切换为 qmake。第一版 UI 根据设备管理原型提供：

- 一级菜单：设备管理、场景展示、RSU配置、车辆模拟、RSU数据、设备展示。
- 设备管理二级菜单：摄像机、激光雷达、毫米波雷达、RSU、设备列表。
- 摄像机页面：空白栅格 + 添加新设备按钮；添加后自动切换至摄像机页面，在栅格中自动拉取视频，并尝试启动 YOLOv8 检测。
- 设备列表：摄像机的添加 / 修改 / 删除；密码列脱敏，其他设备分类及一级业务模块目前为入口占位（原来的 LiDAR 模块源码仍保留）。
- 摄像机管理持久化：本地用户目录的 `AppConfigLocation/devices.json`，不提交到 Git。当前密码以明文保存在**本机受文件权限保护的 JSON** 中，适用于受控测试环境，不适合直接用于多用户或生产部署。

### 摄像机地址格式

支持两种输入：

1. 只输入 IP / 主机名 / `IP:端口`：选择厂商预设或自动尝试常见路径。
2. 直接输入完整 `rtsp://...`：按原样使用其路径和查询参数，必要时补充独立填写的用户凭据。

| 厂商/格式 | 主码流路径（示例） |
| --- | --- |
| 海康旧版 | `/h264/ch1/main/av_stream` |
| 海康新版 | `/Streaming/Channels/101` |
| 海康新版子码流 | `/Streaming/Channels/102` |
| 大华 | `/cam/realmonitor?channel=1&subtype=0` |
| 宇视 | `/media/video1` |
| Axis | `/axis-media/media.amp` |
| 其他设备 | 粘贴完整 RTSP URL |

选择“自动尝试常见格式”时，将逐个尝试上述常见路径。这不等同于 ONVIF 自动发现，也不保证任意型号或 NVR 通道可用。后续可通过 ONVIF GetStreamUri 获取设备真实的流地址。

新增摄像机后，每路画面对应一个独立的视频接收线程及 Python YOLOv8 进程；多个摄像机可能占用较多显存。建议先添加一台验证，观察 GPU 显存和推理 FPS，再逐步增加。当前视频没有融合或统一跟踪。

运行环境只需先按 Camera V0.2 的说明在工程目录部署 Python 依赖（例如 `.venv`）。日常操作使用 Qt Creator 的“构建 / 运行”即可。

### 设备 URL 逻辑测试

```bash
ctest --test-dir build -R camera_address --output-on-failure
```

此测试检查 RTSP 供应商模板、特殊字符 URL 编码、完整 URL 优先级和错误格式拒绝。实际网络连通性、GPU 多进程资源消耗仍需在本机实测。


## 摄像机栅格显示精简（2026-12-07）

摄像机画面卡片中移除了连接、断开、YOLOv8 开关三个按钮，以及视频下方的连接状态、接收帧率、分辨率和推理 FPS 文字。每个视频下方只显示一行实时检测数量：

`目标：0 | 人:0 自行车:0 汽车:0 摩托车:0 公交车:0 卡车:0`

卡片上方仍显示摄像机名称。每路摄像头仍自动连接 RTSP 并自动启动 YOLOv8，断流时自动重连；绿框及速度标注功能保持不变。故障提示不再占用视频下方空间，可将鼠标悬停在视频画面查看 Tooltip。

打开 Qt Creator 后拉取最新 main 分支并重新构建。此处代码已提交，真实 Ubuntu / 摄像机环境需本机验证。


## Helios 16 激光雷达（协议 V1.1）

已新增 `LiDARPerception/include/Helios16Protocol.h`、`LiDARPerception/src/Helios16Panel.cpp`，在 **设备管理 → 激光雷达** 页面查看实时点云（鼠标左键拖动旋转、滚轮缩放）。

协议依据：《20231106_Helios16_CN V1.1》§2.5.1、§2.5.3、§4.4、附录 C.15/C.16、E。

| 参数 | Helios 16 |
|---|---|
| 设备出厂 IP | 192.168.1.200 |
| 接收端出厂 IP | 192.168.1.102 |
| MSOP UDP | 6699 |
| DIFOP UDP | 7788 |
| UDP 载荷 | 1248 bytes |
| MSOP | 42B 头 + 12×100B Block + 6B 尾 |
| LiDAR Type / Model | 0x06 / 0x03 |
| Block | 0xffee + 0.01° 方位角 + 32×3B 通道 |
| 距离分辨率 | 0.0025 m |
| DIFOP 垂直角 | Offset 468，共 16×3B |
| DIFOP 水平偏角 | Offset 564，共 16×3B |
| 回波模式 | 0x00 双回波；0x04 最强；0x05 最后；0x06 最近 |

默认采用最强回波模式。收到 DIFOP 后根据实际回波模式分别解析两组16通道。单回波时插值第二组的水平角；双回波模式按两个回波解析。当前最后一组插值采用上一组方位角差外推，属于近似处理；准确逐点时间与运动畸变校正尚待后续开发。

支持从 DIFOP 校准角计算 XYZ；设备未发 DIFOP 时临时使用标称 +15°、+13°、...、-15° 作为**诊断预览**。按手册 §2.5.1 的坐标投影公式实现，但手册未给出光心偏移半径 R 数值，目前默认 R=0，不能视作最终出厂精度 XYZ；后续需结合厂商参数、真实 PCAP 和设备标定验证。

此阶段 Qt 点云窗口为 QPainter XYZ 交互式透视投影预览，不是 PCL/OpenGL 的高性能三维渲染器；最大显示约3.5万点以控制 UI 开销。尚未实现点云数据录制、基于逐点发射时间去畸变、车辆/行人3D检测、跟踪与 RSM。Fairy 48 协议解析仍保留在原文件，不与 Helios16 混用。

**网络连接前请注意：** Ubuntu 网卡必须与激光雷达同网段，并且必须确保雷达 DIFOP/MSOP 的目的 IP 与本机实际地址匹配；默认监听端口 6699/7788。不要同时启动其他占用相同 UDP 端口的雷达软件。

编译/测试：Qt Creator 打开 `CMakeLists.txt`，使用 Qt 6 GCC Kit 重新构建。测试目标名 `helios16_protocol`；GitHub Actions 会在 Ubuntu 22.04 自动编译并执行 CTest。


## 激光雷达设备管理：最多一台（Helios 16 / Fairy 48）

在 **设备管理 → 激光雷达** 页面点击「添加激光雷达」，填写设备名称、型号、设备 IPv4、MSOP/DIFOP UDP 端口及安装高度。支持：
- RoboSense Helios 16（16线）：真正的16通道 MSOP/DIFOP + XYZ 透视点云预览；
- RoboSense Fairy 48（48线）：现有 Fairy 协议接收 + 未经三维校准的二维极坐标预览。

该程序同一时间**最多添加1台激光雷达**：添加后按钮禁用；可到「设备管理 → 设备列表」修改或删除已有雷达，再新增。数据与摄像机共用本机用户目录 `devices.json`；不影响多路摄像机栅格。设备列表顶部「添加新设备」菜单提供摄像机 / 激光雷达两个入口。

未添加雷达时不会打开激光雷达 UDP 端口。只有选中型号的接收器启动并监听用户填写的端口，依据设备源 IP 过滤；删除或修改会先销毁旧的接收器、释放端口。**设备 IP 是 UDP 源地址过滤条件；不能替代在雷达本机设置目的主机 IP。**

Qt Creator：拉取最新 main、重新构建并运行。自动构建还包括 `lidar_inventory` 单元测试（一个雷达限制以及摄像机数量隔离）。

注意：当前 Fairy 48 尚无准确 XYZ 标定和完整三维显示；本次只实现可切换的设备入口，后续才会开发完整 Fairy 48 点云解码/三维渲染。


## 点云界面嵌入和左下角坐标系

- 激光雷达点云只在 **设备管理 → 激光雷达** 的内容区域显示，不再弹出独立的 QMainWindow。Fairy48 监视器已改为 QWidget，与 Helios16 统一嵌入设备页。
- 参考项目 `JYFFF96/LaserRadar` 的 `SimplePointCloudView::drawHudCoordinateAxes()`，在点云视口的**左下角**增加红色 X / 绿色 Y / 蓝色 Z 小坐标系，采用屏幕空间绘制，不会随点云平移到视图以外。
- Helios16 允许拖动旋转，小坐标系采用与场景一致的投影同步转动。
- Fairy48 现阶段仍是未校准的二维 XY 极坐标预览：X 朝右，Y 朝上；Z 以圆中点表示“朝向屏幕外”，以免误示为完成三维标定。
- 原有单台雷达限制、型号选择与设备列表设置不变。Qt Creator 打开工程根目录的 CMakeLists.txt，更新 main 后重新构建即可。


## MR76 毫米波雷达设备管理（第一阶段）

进入 **设备管理 → 毫米波雷达 → 添加毫米波雷达**，选择 MR76 并填写设备名称、Ubuntu SocketCAN 接口名称（`can0` 等）、CAN 通道、波特率、Sensor ID、固定安装高度/偏航/俯仰以及可选的 WGS84 经纬度。

MR76 协议依据：《MR76毫米波雷达通信协议 V1.2（2020-03-07）》：CAN ISO 11898-2、默认 500 kbps、Sensor ID 范围 0–7；设备配置和状态按 `基础报文ID + SensorID × 0x10` 计算。其他可选速率包括 250 kbps 和 1 Mbps（需与实际雷达及 CAN 接口配置一致）。

已实现：
- 设备管理一级/二级导航中的毫米波雷达页面；在页面和设备列表菜单可添加 MR76。
- 保存/修改/删除、重启恢复（与摄像机、激光雷达共用本机 `devices.json`）。
- 设备列表中显示 CAN 接口、通道、速率、Sensor ID 与安装参数，不显示伪造的连接状态。
- 摄像机栅格只处理摄像机，新增 MR76 不会创建黑屏摄像头。
- 设备参数默认值及分类隔离的单元测试 `mr76_device`。

**此阶段仅实现设备管理，尚未实现 SocketCAN 接收、0x60A/0x60B 目标解析、目标俯视图、碰撞区域配置或 RSM。** 添加 MR76 后显示“尚未连接”，不会打开设备、配置波特率或向 CAN 总线发送数据。后续接入硬件时需确认用户实际 CAN 适配器是否为 SocketCAN 兼容接口；USB-CAN 的厂商驱动与 SocketCAN 不能混为一谈。

日常仍使用 Qt Creator 构建、运行，不需要专门命令行编译。


## MR76 俯视监控界面（参考 JYFFF96/mmWaveRadar）

毫米波雷达设备页现已加入嵌入式目标俯视图（不弹出子窗口）。界面参考 `mmWaveRadar/mycustomplot.cpp` 的 X 横向 / Y 纵向网格、扇区边界、目标三角形和 ID / 速度标签，但使用轻量 QPainter 实现，**不依赖原工程的 QCustomPlot 或 Windows ControlCAN.dll**。

- 默认横向可视范围 ±50 m、纵向前方 100 m，角度参考扇区 120°；可在页面修改范围和角度，并通过鼠标滚轮缩放范围
- 目标 ID、速度显示开关即时生效；后续 CAN 驱动可通过 `MmWaveOverviewWidget::setTargets(...)` 注入真实目标
- 雷达未连接时保持空图并显示“未连接 CAN · 暂无真实目标数据”，**不伪造车辆或模拟测量值**
- 当前只是视图模块，尚未打开 CAN、解码 MR76 0x60A/0x60B 或配置实际探测角度；页面 FOV 值是显示参考线，而非向雷达下发的参数
- 保留既有添加/修改/删除 MR76 设备与固定安装姿态参数


### MR76 两台设备配置

固定路侧 MR76 设备最多添加 **2 台**。每台分别记录设备名称、SocketCAN 接口、通道、波特率、Sensor ID、安装高度、偏航和俯仰，以及可选的 WGS84 经纬度。添加到第二台后“添加毫米波雷达”按钮禁用，删除一台后恢复可用。设备列表分别支持修改和删除。

同一 `can_interface` 上的两台雷达应使用不同的 Sensor ID（MR76 的报文 ID 随 Sensor ID 偏移），避免 CAN 报文 ID 冲突；若位于不同 CAN 接口，则允许复用 Sensor ID。页面按设备分别显示两块独立的目标俯视图，不在尚未完成安装标定前混合两台设备的局部目标坐标。

**此阶段仍只配置设备与显示空白监控图，没有连接 CAN 总线或显示真实雷达目标。**


### MR76 俯视图精简（2026-12-08）

按界面要求移除了雷达俯视图顶部的「坐标范围」输入框和「扇形区域」角度控制，表格中不再绘制任何扇形边界、扫描弧线或探测扇区。保留原来的 XY 米制网格、雷达原点、目标 ID/速度显示开关和底部状态信息。默认采用固定显示视野：横向 ±50 m、前方 100 m；取消滚轮缩放，以保持无需手工配置的固定坐标范围。两台 MR76 的俯视图都采用同样的简化布局。目前 CAN 数据接收功能尚未接入。


### Fairy 48 点云视角与左下角 XYZ 坐标系（2026-12-08）

- Fairy48 监视器的 `PointOverview` 已改为交互式轨道视图：**鼠标左键拖动旋转角度、滚轮缩放、双击恢复默认视角**，不需要连接雷达即可验证视图交互。
- 参考 LaserRadar `SimplePointCloudView::drawHudCoordinateAxes()`，三根箭头从左下角**同一原点**发出，X 红、Y 绿、Z 蓝；根据主场景 yaw/tilt 的相同投影计算方向，坐标轴显示位置和大小不随点云缩放改变。视线几乎正对某个轴时用圆中点标识，而不是错误地显示固定箭头。
- 坐标系采用半透明底板、加粗线条和更清晰的标签；Helios 16 与 Fairy 48 共用相同坐标系组件。
- Fairy48 目前 MSOP 只按方位角、距离生成**未标定二维 XY 点**，旋转的是观察角度，所有样本的原始 Z 仍设为 0。要获得真正三维点云，仍需完整的 DIFOP 通道角标定和 XYZ 解码。这次不声称已经完成三维重建。


## 激光雷达统一三维坐标与显示组件

Helios 16 与 Fairy 48 已统一为同一个 `LiDARPerception/include/PointCloudView.h` + `src/PointCloudView.cpp` 渲染组件。两款设备的驱动不再分别维护一套 Qt 点云绘图或鼠标事件代码，统一采用 **X前、Y左、Z上（米）**，并共用左下角 XYZ 坐标轴、三维地面网格、左键旋转、滚轮缩放和双击复位。

- Helios 16 的解码器内部轴约定 x右/y前/z上，传入公共接口前转换为 `{X=y, Y=-x, Z=z}`。
- Fairy 48 的现有 MSOP 解析仅输出方位角和距离，因尚未补齐 DIFOP 每通道角度等完整校准，继续输出 `{X=distance*cos(azimuth), Y=distance*sin(azimuth), Z=0}` **作为未标定平面预览**。这不是厂家已验证的三维坐标，真实 X/Y 轴符号和设备安装姿态还须结合实际校准确认，不能用于真实测距定位或 RSM。
- `PointCloudView::setCloud(QVector<CloudPointXYZI>)` 为统一数据入口；`setCalibrated(bool)` 标记当前角度校准状态。它目前是 QPainter 投影查看器，不是基于硬件加速的 PCL/OpenGL 大规模点云显示器。
- 添加了 `point_cloud_view` 离屏绘制测试，分别用非零 XYZ 和 Z=0 预览数据检查共用视图。

后续完善 Fairy 48 的 DIFOP 垂直/水平角解析及逐通道 XYZ 解码后，只要给同一 `setCloud()` 接口提供完整 XYZ 数据，就能直接显示真实三维点云，无需第二套界面。


### 点云上下视角自由旋转（2026-12-08）

16线 Helios 与48线 Fairy 共用的 `PointCloudView` 已将左键上下拖动的俯仰角范围从 `10° ~ 85°` 扩展为 **`-85° ~ 85°`**，可经过水平观察视角并从下方观察点云；水平拖动仍调整偏航角，滚轮缩放，双击恢复默认视角。左下角 XYZ 坐标轴仍跟随同一视角变换。加入了离屏拖动/复位测试；该操作仅控制显示，不会改变设备测量值或传感器安装姿态。


### 摄像机双列栅格与双击单独查看（2026-12-09）

- **设备管理 → 摄像机** 的视频栅格现在最多两列：宽度足够时每行 2 路；页面变窄时自动改成每行 1 路，不再出现三列。
- **鼠标左键双击视频画面**，弹出当前摄像机的独立非模态实时预览窗口；窗口包括摄像机名称、实时视频、原有 YOLO 绿框/速度及目标统计。
- 弹出窗口直接复用原 `CameraWidget` 的 RTSP 接收帧和 YOLO 结果，**不会新增 RTSP 连接、CameraWorker 或 Python 推理进程**。主页面画面仍继续刷新；关闭独立窗口不停止视频，返回原栅格即可。
- 同一路摄像机重复双击会激活已有的独立窗口，而不是无限打开相同窗口。
- 无需修改设备管理数据、摄像机 RTSP 配置或其他硬件模块。Qt Creator 更新 main 并重新构建即可。


### 摄像机 WGS84 经纬度必填

新增与修改摄像机时，**WGS84 纬度和经度均必须填写**。纬度范围 -90～90，经度范围 -180～180，十进制度数、最多 8 位小数。输入时使用 Qt 双精度数字校验器，点击确认时再次检查：空值、非数字或超出范围均禁止保存。原有历史配置不会被静默改写或凭空填入经纬度；设备列表对经纬度缺失的摄像机显示“未设置（请修改设备补全经纬度）”，修改该设备时必须补全才能保存。

摄像机经纬度表示**固定设备安装位置**，是后续将目标局部坐标转换为地理坐标的必要基础；仅有设备经纬度还**不能直接推算目标运动方向和绝对位置**，仍需摄像机朝向/安装姿态、内外参标定以及目标时序位置或其他可靠测量。


## RSU 网页设备管理（2026-12-09）

「设备管理 → RSU」已加入多设备 Web 管理入口：添加弹窗填写设备名称、IP、Web 管理端口、网页登录用户名/密码、**必填**的 WGS84 纬度（-90～90）和经度（-180～180）。配置信息沿用设备列表本地 JSON，支持在设备列表中分别修改和删除；顶部按设备名称切换，下方加载对应 `http://IP:端口/` 的设备原生管理页面。不对网页内容进行硬编码、抓取替换或模拟设备状态。

- 如果使用 **Qt 官方安装器的 Qt 6.7.3 Kit**，请在 Qt MaintenanceTool 中为 **同一 Qt 6.7.3 版本**安装 Qt WebEngine 模块，然后在 Qt Creator 重新运行 CMake 配置并构建。不要混用 Ubuntu 仓库中的 Qt 6.2.4 WebEngine 和官方 Qt 6.7.3 Kit。若整个工程使用 Ubuntu 系统 Qt，则可运行 `sudo apt install qt6-webengine-dev qt6-webengine-dev-tools`。
- 该依赖为可选：未安装时程序仍能编译，RSU 页显示说明和「在浏览器中打开」按钮。
- 输入的登录账号密码**仅用于设备 Web 管理登录**：如果设备使用 HTTP Basic/Digest 认证，则仅向相同协议、主机及端口发送 HTTP 认证凭据；如果是网页表单登录，仍需按设备页面手动登录，不能假定所有型号有统一表单或直接自动登录。
- **安全提醒：** 目前设备凭据与摄像机配置类似，存在本机用户专属配置 JSON 文件中，不应提交到 Git 仓库、公开传播或用于不受信任的网络。设备管理采用 HTTP 时传输可能未加密，建议仅在可信内网访问并优先启用设备支持的 HTTPS。
- RSU 网页只用于设备管理、监视和配置；网页账号不等于 MEC-RSU MQTT 账号，Web 页面状态也不自动代表 PC5 数据链路状态。
