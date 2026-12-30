# SpacemiT VSLAM

本项目在 SpacemiT K3 上运行双目视觉惯性里程计、LAS2 深度、三维建图和 Go2 导航。
通过 Robot SDK 获取应用与算法源码，在 K3 上编译。模型和场地数据单独准备。

| 使用场景 | 需要准备 | 操作入口 |
| --- | --- | --- |
| 实时查看轨迹、深度和建图 | 双目相机、标定、LAS2 | 按下文第 1 至 4 节启动 |
| 在当前视野内局部避障 | 另需机身安装外参、底盘 | [局部导航](src/navigation_bridge/navigation_workflow.md#6-只运行局部导航) |
| 使用已有场地全局导航 | 视觉地图、PCT 层析图及配套参数、机身安装外参 | [Go2 实机启动](src/navigation_bridge/navigation_workflow.md#已有配套地图时快速启动-go2) |
| 建立新场地地图 | 标定、带 IMU 的双目 MP4 和建图模型 | [从录像生成导航地图](src/navigation_bridge/navigation_workflow.md#在-k3-上用一段录像生成整套导航地图) |
| 在电脑查看导航地图和视频 | 板端 EGL/GLES 驱动，WebRTC 另需网关 | [RTSP 和 WebRTC](src/rtsp_preview/README.md#叠加导航地图和双目深度) |

学习特征地图依赖支持 `DeformConv` 的 ALIKED 推理运行库。
使用此类地图前，请先确认能取得[配套运行库](src/navigation_bridge/README.md#配置-cosplace-和-aliked)。
仅运行位姿跟踪、实时稠密建图或局部导航时无需 ALIKED 运行库。

## 1. 准备板端环境

以下示例在 K3 的 Bash 终端执行，适用于 Bianbu 4.0 系列、ROS 2 Humble 和系统 OpenCV 4.10。
使用带有对应软件源、MPP 和图形驱动的开发镜像。确保当前账号能访问 UVC 相机、MPP、DMA-BUF
和 GPU。打开桌面窗口还需要 X11 或 Xwayland 会话。

### 获取 Robot SDK

在空目录初始化 [Robot SDK](https://github.com/spacemit-robotics/manifest)。
使用以下命令只同步本项目及其依赖。已有完整且版本匹配的 SDK 时，可直接进行第 2 节。

```bash
sudo apt update
sudo apt install git repo
mkdir -p "$HOME/spacemit_robot"
cd "$HOME/spacemit_robot"
repo init -u https://github.com/spacemit-robotics/manifest.git -b main -m default.xml --depth=1
repo sync -c -j4 --no-tags build scripts target \
    components/multimedia/mpp components/perception components/peripherals/imu \
    components/slam/spacemit_vslam components/slam/spacemit_mapping \
    middleware/ros2/peripherals middleware/ros2/slam/spacemit-vslam
```

MPP 使用 manifest 指定的版本。当前 SDK 安装 `libspacemit_mpp.so.1`，
应用也兼容使用 `libmpp.so.1` 的旧版 SDK。跨版本升级时请在干净的 SDK 工作区重新构建，
避免混用不同版本的头文件、库和插件。

| SDK 相对路径 | 提供的功能 |
| --- | --- |
| `components/slam/spacemit_vslam` | 双目定位、地图读写和重定位源码 |
| `components/slam/spacemit_mapping` | TSDF、ESDF 和渲染源码 |
| `components/perception/stereo_matching` | LAS2 双目深度和 K3 推理运行库 |
| `middleware/ros2/slam/spacemit-vslam` | 本项目，含相机、Go2 导航和 ROS 2 节点 |

### 安装构建和运行依赖

以下包名适用于已配置 Bianbu ROS 2 软件源的系统。若找不到 `ros-humble-ros-base`
或 `ros-dev-tools`，先核对镜像和软件源。SDK 构建入口需要可用的 ROS 2 和 colcon。

```bash
sudo apt install --no-install-recommends build-essential cmake pkg-config wget ca-certificates jq \
    python3-build python3-dev python3-numpy python3-scipy python3-decorator python3-yaml \
    pybind11-dev libboost-dev libeigen3-dev nlohmann-json3-dev libyaml-cpp-dev libopencv-dev \
    ocl-icd-opencl-dev libavformat-dev libavcodec-dev libavutil-dev \
    libegl-dev libgles-dev libgbm-dev libdrm-dev libx11-dev \
    ros-humble-ros-base ros-dev-tools ros-humble-visualization-msgs \
    ros-humble-message-filters ros-humble-rmw-fastrtps-cpp
source /opt/ros/humble/setup.bash
command -v colcon
cmake --version
pkg-config --modversion opencv4
python3 -c 'import rclpy, scipy, decorator, numpy, yaml'
```

## 2. 编译和安装

以下命令用于板端原生构建，需 CMake 3.22 或更高版本。先用 `--check` 核对源码目录，
再通过 SDK 的 `mm` 构建并安装。示例限制为两个并行任务，板端内存不足时可用 `-j1`。

```bash
cd "$HOME/spacemit_robot"
source build/envsetup.sh
cd middleware/ros2/slam/spacemit-vslam
python3 tools/build.py --check
mm --with-deps -j2
```

构建会从源码生成定位和建图动态库，编译相机、深度后端、导航规划器及 ROS 2 节点，
并将各组件安装到 SDK 的 `output/staging`。升级时请一起更新应用和两个算法仓库。
`vio` 需要 [VSLAM SDK 的轨迹导出接口](https://github.com/spacemit-robotics/spacemit_vslam/pull/3)。
如果 CMake 找不到 `trajectory_export` 组件或报告 `SDK header mismatch`，
请按第 1 节同步应用和 SDK 源码，再执行 `mm --with-deps -j2`，一起更新头文件和动态库。

每次打开新终端，请先加载运行环境。以下各节使用的 `app` 是应用源码目录。

```bash
cd "$HOME/spacemit_robot"
source build/envsetup.sh
sros2_setup
export MPP_PLUGIN_DIR="$PREFIX/lib"
app="$PWD/middleware/ros2/slam/spacemit-vslam"
cd "$app"
```

首次构建后检查 ROS 2 包和 PCT 原生扩展。各包前缀应指向当前 SDK 的 `output/staging`。

```bash
for package in camera_io vio las2 mapping navigation_bridge pct_global_planner \
    scan_planner bringup rtsp_preview; do
    ros2 pkg prefix "$package"
done
test -s "$PREFIX/lib/libspacemit_mpp.so.1" || test -s "$PREFIX/lib/libmpp.so.1"
python3 -c 'import pct_global_planner._native'
ros2 launch bringup navigation_launch.py --show-args
```

## 3. 准备 LAS2 深度模型

运行前用启动应用的账号从 SpacemiT 模型库下载 ONNX 文件。模型独立于源码和编译产物。
在本项目根目录（SDK 下的 `middleware/ros2/slam/spacemit-vslam`）执行
[模型下载脚本](tools/download_navigation_models.sh)，按使用场景选择一条命令。

```bash
# 仅实时稠密建图或局部导航时，只下载 LAS2
bash tools/download_navigation_models.sh --las2-only

# CosPlace + ALIKED 地图重定位和导航，下载完整的四份权重
bash tools/download_navigation_models.sh
```

脚本下载并校验 ONNX 文件。手动下载时按下表保存，路径相对于 `~/.cache/models/vision/`。
ROS 深度和重定位建库各用一份 LAS2。两个文件同名，输入类型和归一化方式不同。

| 模型库下载 | 保存路径 | 用途 |
| --- | --- | --- |
| [LAS2](https://archive.spacemit.com/spacemit-ai/model_zoo/vision/stereo_depth/LAS2_M_288x384.fp16.onnx) | `LAS2_M_288x384.fp16.onnx` | ROS 双目深度，ExternalStereo 输入 |
| [LAS2 张量版](https://raw.githubusercontent.com/spacemit-robotics/perception/5cfa1ace513a922cdec83bb426194b32926542f7/stereo_matching/model/LAS2_M_288x384.fp16.onnx) | `las2_tensor/LAS2_M_288x384.fp16.onnx` | 重定位建库时计算地标深度 |
| [CosPlace](https://archive.spacemit.com/spacemit-ai/model_zoo/vision/cosplace/cosplace_resnet50_512.q.onnx) | `cosplace/cosplace_resnet50_512.q.onnx` | 场景检索 |
| [ALIKED](https://archive.spacemit.com/spacemit-ai/model_zoo/vision/aliked/aliked-np_fp16.func.onnx) | `aliked/aliked-np_fp16.func.onnx` | 500 点局部特征 |

使用学习特征地图时，还需在板端[生成 CosPlace 配置和 ALIKED 清单](src/navigation_bridge/README.md#配置-cosplace-和-aliked)。
重定位使用 CosPlace 检索和 ALIKED 匹配。离线轨迹使用原生几何回环，无需推理模型。
模型放在其他位置时，启动桌面应用前将 `LAS2_MODEL_PATH` 设为模型文件的绝对路径。

## 4. 启动并检查画面

先核对[相机配置](src/camera_io/config/usb_stereo_4000x1200.json)和[标定文件](src/camera_io/config/0.yaml)。
示例使用 `/dev/video9`，采集 4000×1200 双目 MJPEG，物理左目在右半幅，
每目输出 640×400。桌面应用读取相机 JSON 中的帧率，随附配置为 60 FPS。
设备或目序不同请先[配置相机](src/camera_io/README.md)。

在已登录的板端桌面终端执行以下命令。每次新开终端都要先加载同一份 SDK 环境。

```bash
cd ~/spacemit_robot
source build/envsetup.sh
sros2_setup
export MPP_PLUGIN_DIR="$PREFIX/lib"
ros2 run bringup run_mapping_desktop.sh
```

应用打开后，先确认左右图像和深度画面连续更新。将相机朝向有纹理的场景，缓慢平移并转动。
惯性初始化完成后，跟踪状态应进入 `VIO`，轨迹随移动更新，地图随视角变化逐步扩展。
按 `Ctrl+C` 结束，等待程序退出后再重新打开相机。

使用自己的相机和标定时，将最后一条命令替换为以下命令。JSON 中的 `calibration.file`
也要指向同一份双目标定。IMU 标定单独保存时，另传 `imu_calibration_file`。

```bash
ros2 run bringup run_mapping_desktop.sh \
    camera_config_file:="$HOME/camera.json" \
    calibration_file:="$HOME/calibration.yaml"
```

### 定位默认配置

实时 VIO 和加载已有站点的导航沿用 SDK 的 FAST-9 网格检测、LK 跟踪和 192 点上限。
仅[离线建图](src/navigation_bridge/navigation_workflow.md#在-k3-上用一段录像生成整套导航地图)
在轨迹进程使用 GFTT 和 512 点上限。两种场景共用跟踪、关键帧和求解器实现。
不要在登录脚本或整个 ROS 环境中导出这两个前端参数。

默认启用快速旋转保帧和独立双目接收回调组。图像队列深度为 1，双目同步队列深度为 2。
IMU 尾差按采样率计算。默认同步初始化，实时关键帧可异步优化，离线逐帧回放等待关键帧处理完成。
两目均为等距鱼眼且未使用线特征时，按跟踪点去畸变。AP3P 和地标分批更新默认关闭。

默认关闭静止初始化、外部 IMU 位姿外推和视觉地图保存。
使用 Go2 时，可在[导航入口](src/navigation_bridge/README.md#接入规划器)开启专用绑核。

### 常用启动选项

| 参数 | 作用 |
| --- | --- |
| `left_eye_side:=left` 或 `right` | 选择物理左目在打包图像中的位置，默认按相机 JSON 裁剪 |
| `camera_fps:=30` | 设置采集帧率，请使用相机支持的值 |
| `enable_stationary_initialization:=true` | 允许在相机静止时进行惯性初始化 |
| `rotation_bridge_enabled:=false` | 关闭快速转动时的中间帧保留 |
| `separate_stereo_ingress:=false` | 保留转动保帧，使用原双目接收回调组 |
| `publish_features:=false` | 不发布特征点，依赖特征点的预览叠加也会停止 |
| `desktop_fullscreen:=true` | 全屏显示桌面窗口 |

无桌面时使用 `ros2 run bringup run_mapping_desktop.sh --backend-only`。
已有后端时，可在同一板卡的桌面终端用 `--viewer-only` 打开窗口。
两个终端使用相同账号和 `ROS_DOMAIN_ID`。
用 `ros2 launch bringup vio_las2_mapping_launch.py --show-args` 查看全部启动参数。

## 检查数据和排查问题

在第二个已加载环境的终端中运行以下命令。每条命令用 `Ctrl+C` 停止观察。

```bash
ros2 topic echo /vio/tracking_mode
ros2 topic hz /vio/pose/image
ros2 topic hz /las2/depth_desc
ros2 topic hz /esdf/render/frame_desc
```

| 现象 | 检查方法 |
| --- | --- |
| 找不到 `bringup` | 确认构建成功，在 SDK 根目录重新运行 `source build/envsetup.sh` 和 `sros2_setup`，用 `ros2 pkg prefix bringup` 核对安装位置 |
| 编译找不到 `stereo_pipeline.h` 或 MPP 接口 | 确认 SDK 的 `components/perception/stereo_matching` 提供该头文件，MPP 提供 `SYS_ConfigStreamDmaBufPool`，再重新编译 |
| 加载相机时找不到 `libspacemit_mpp.so.0` | 用 `ldd "$PREFIX/lib/libcamera_mpp_component.so"` 查看依赖。部分系统的 FFmpeg 还需要系统提供的 MPP 0 版运行库。请从系统软件源补齐对应依赖，切勿把 SDK 的 `.so.1` 链接成 `.so.0` |
| 相机无画面 | 检查设备节点、权限、采集格式及其他程序是否占用相机。查看 `/camera/left/frame_desc` 和 `/camera/right/frame_desc` 的频率 |
| 长时间停在 `VO - IMU INIT` 或 `LOST` | 检查 `/camera/imu/data_raw` 是否持续更新，核对标定和目序，在有纹理且照明稳定的区域缓慢移动 |
| 深度异常或没有地图 | 先确认模型可读，核对左右目、内参和基线。再检查位姿和深度话题是否同时更新 |

## 录制与回放

退出其他采集程序。录制目录和回放输出目录都要使用新路径。以下示例使用默认相机和标定。

```bash
ros2 launch bringup vio_record_launch.py \
    session_directory:="$HOME/recording" \
    model_path:="$HOME/.cache/models/vision/LAS2_M_288x384.fp16.onnx"
```

按 `Ctrl+C` 并等待录制结束。回放会使用会话中保存的相机配置和标定，结束后自动检查结果。
启动日志保存在输出目录的 `launch.log`。

```bash
ros2 run bringup run_vio_replay.sh "$HOME/recording" "$HOME/replay"
```

## 保存视觉定位地图

需要用独立重定位节点查询时，先按[重定位配置](src/navigation_bridge/README.md#配置-cosplace-和-aliked)
准备模型，保存后确认存在 `map.bin`。实时 SLAM 未指定模型且缓存不全时，保留 SDK 自己的
模型搜索路径。未配置学习模型的 SDK 可以保存和加载原生 ORB 快照 `map.yaml`。
完整导航站点仍使用[统一离线建图入口](src/navigation_bridge/navigation_workflow.md#在-k3-上用一段录像生成整套导航地图)。

以下命令启用全局 SLAM。保存路径的父目录必须存在，目标目录必须尚未创建。
完成一段有效跟踪后按 `Ctrl+C`，等待保存结束。检查目录中的 `slam_save_summary.json`
和 `slam_poses.csv`。视觉地图用于重定位，桌面显示的 TSDF/ESDF 属于独立的深度建图流程。

```bash
ros2 run bringup run_mapping_desktop.sh \
    slam_enabled:=true slam_map_save_directory:="$HOME/room_map"
```

在独立进程中查询已有地图，可保留桌面应用或后端运行，在第二个终端执行以下命令。
示例使用 CosPlace + ALIKED 地图和默认标定。换相机时，参数须与当前采集和建图时的标定、尺寸匹配。

```bash
models="$HOME/.cache/models/vision"
ros2 run vio relocalization_node --ros-args \
    -p cosplace_config_file:="$models/cosplace/cosplace.yaml" \
    -p cosplace_model_file:="$models/cosplace/cosplace_resnet50_512.q.onnx" \
    -p aliked_manifest_file:="$models/aliked/aliked_manifest.json" \
    -p map_directory:="$HOME/room_map" \
    -p calibration_file:="$(ros2 pkg prefix --share camera_io)/config/0.yaml" \
    -p image_width:=640 -p image_height:=400
```

查看 `/localization/status`。成功匹配后，`/localization/map_pose` 发布地图坐标系下的
左相机位姿，原有 `/vio/pose/image` 继续发布局部位姿。模型地图的参数见[重定位配置](src/navigation_bridge/README.md)。

## 导航与网络预览

- [导航桥](src/navigation_bridge/README.md)将位姿和深度转换为机身位姿、点云和 TF，可独立运行。
- [Go2 导航](modules/go2_navigation/README.md)提供 SCAN 局部规划和 PCT 全局规划。
- [RTSP 预览](src/rtsp_preview/README.md)支持相机、轨迹和导航面板，可直接订阅已有的相机节点。

使用 WebRTC 时，先安装 Go 1.26.3 或更高版本。在板端加载 SDK 环境后执行以下命令。
仅用桌面或 RTSP 时可以跳过这一步。

```bash
cd ~/spacemit_robot/middleware/ros2/slam/spacemit-vslam
gateway="$HOME/rtsp-preview-webrtc-gateway"
(cd src/rtsp_preview/webrtc_gateway && go build -mod=readonly -trimpath -o "$gateway" .)
mm --with-deps -j2 -DRTSP_PREVIEW_WEBRTC_GATEWAY_BINARY="$gateway"
```

## C++ 接入

| 功能 | 公开头文件 | CMake 目标 |
| --- | --- | --- |
| 双目 VO/VIO、回环和轨迹优化 | [spacemit_vslam.h](src/vio/include/spacemit_vslam.h) | `spacemit_vslam::spacemit_vslam` |
| 视觉地图读写和 CosPlace + ALIKED 重定位 | [spacemit_vslam.h](src/vio/include/spacemit_vslam.h) | `spacemit_vslam::place` |
| 建图和渲染 | [spacemit_mapping.h](src/mapping/include/spacemit_mapping.h) | `spacemit_mapping::spacemit_mapping` |

两种定位库导出相同的 C++ 接口，每个进程只链接其中一种。K3 默认使用 SDK 提供的
`libstereo_matching_runtime.so`。使用 ALIKED 时请核对[推理运行库兼容性](src/navigation_bridge/README.md#配置-cosplace-和-aliked)。
图像和深度保存在 DMA-BUF 中，ROS 2 消息传输缓冲区描述符和时间戳。

编译时，构建脚本会逐字节核对上表的 SDK 头文件与安装目录中的副本。升级算法组件时，
请同时更新本仓库并重新编译依赖。现有应用可继续调用兼容接口，新代码可从
`Session::Process()` 和 `Map::Integrate()` 开始接入。
相机模块的时间戳换算和部分访问器在头文件中内联定义。请让所有使用这些接口的
编译单元使用同一版头文件。

## 许可与再分发

本仓库的 ROS 2 应用代码和相机模块采用 [Apache-2.0](LICENSE)，第三方代码保留各自许可。
[Go2 导航的来源与许可](modules/go2_navigation/THIRD_PARTY_NOTICES.md)列出各包、源文件和程序的适用条款。

- SCAN 局部规划包含 EGO-Planner 实现。分发 `scan_planner_node` 和
  `closed_loop_controller` 时适用 GPLv3。请保留 SCAN 的 Apache-2.0 声明和
  Cubes、L-BFGS 的 MIT 署名与许可。
- PCT 全局规划采用 GPL-2.0-or-later。分发原生扩展时请保留适用的 pybind11 声明，
  并核对所用 Eigen 版本的源码获取要求。
- 发布规划器可执行文件时，请按相应 GPL 版本提供对应源码及构建、安装脚本。
  分发整套 SDK 或系统镜像时，还需核对实际使用的 MPP、FFmpeg 和其他依赖的版本及许可。
- VSLAM、Mapping、模型权重及厂商推理库单独提供。再分发时请核对各自的许可和署名。

源码的署名信息见 [NOTICE](NOTICE)。完整 SDK 构建在
`$PREFIX/share/licenses/spacemit-vslam/` 安装应用许可和 Go2 许可说明。
