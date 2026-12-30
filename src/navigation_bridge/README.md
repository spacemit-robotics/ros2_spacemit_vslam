# 使用双目导航桥

导航桥根据 VIO 位姿、重力和 LAS2 深度计算机身位姿、深度相机位姿及点云。
只检查传感器数据和 TF 时，启动导航桥即可，无需启动规划器或连接运动控制器。

## 准备相机安装外参

先按[项目说明](../../README.md)编译并加载 Robot SDK 环境。在板端复制[外参模板](config/stereo_navigation.yaml)，
用实测值替换 `base_from_left.translation` 和 `base_from_left.quaternion_xyzw`。
该变换将左相机光学坐标转换到机身坐标系。平移单位为米，机身坐标轴依次为前、左、上。

```bash
cp -n "$(ros2 pkg prefix --share navigation_bridge)/config/stereo_navigation.yaml" \
    "$HOME/stereo_navigation.yaml"
```

## 启动导航桥

以下两种方式任选一种。各终端使用相同的 SDK 环境和 `ROS_DOMAIN_ID`。

**相机尚未运行时**，同时启动双目采集、VIO、LAS2 和导航桥。

```bash
ros2 launch bringup vio_las2_navigation_bridge_launch.py \
    model_path:="$HOME/.cache/models/vision/LAS2_M_288x384.fp16.onnx" \
    bridge_config:="$HOME/stereo_navigation.yaml"
```

**桌面应用已经运行时**，在另一个终端复用它的位姿和深度。

```bash
ros2 launch navigation_bridge navigation_bridge_launch.py \
    bridge_config:="$HOME/stereo_navigation.yaml" sensor_tf_from_base:=true
```

等待重力稳定后，用 `ros2 run tf2_ros tf2_echo world base_link` 检查机身位姿。
默认共享内存名为 `/uav_navigation_input_v1`，其中机身位姿独立更新，深度相机位姿与点云成对更新。
没有点云时，先确认 `/vio/pose/image`、`/vio/gravity` 和 `/las2/depth_desc` 都在更新。
深度和位姿必须具有相同的图像时间戳。

## 使用已有视觉地图

按[独立重定位说明](../../README.md#保存视觉定位地图)启动传感器和重定位节点。
将上面的单独导航桥命令换成以下命令。示例中，视觉地图坐标系和目标地图坐标系重合。

```bash
ros2 launch navigation_bridge navigation_bridge_launch.py \
    bridge_config:="$HOME/stereo_navigation.yaml" sensor_tf_from_base:=true \
    enable_map_alignment:=true world_frame:=odom
```

坐标系不重合时，增加 `map_from_visual_map_file:=/path/to/transform.json`。
文件中的 `map_from_visual_map` 应为 4×4 二维数组，表示从视觉地图到目标地图的刚体变换。
同一时间只允许一个节点发布 `map → odom`。

| 话题 | 如何判断结果 |
| --- | --- |
| `/localization/map_pose` | 每次重定位通过几何验证后发布左相机在视觉地图中的位姿 |
| `/navigation/localization_state` | `LOCALIZED` 表示已对齐，`UNLOCALIZED` 或 `STALE` 时暂停使用地图位姿 |
| `/navigation/map_to_odom` | 对应当前对齐的坐标变换 |
| `/navigation/map_odom` | 机身在地图中的位姿，失效时可能收到非有限的位置值，应丢弃该消息 |

局部跟踪丢失或位姿跳变会使当前对齐失效。恢复跟踪后，导航桥需要新的重定位结果与同帧 VIO 位姿配对。
默认保持上次有效对齐。需要超时失效时设 `retain_map_alignment:=false`，并调整
`map_alignment_maximum_age_ms`。

### 配置 CosPlace 和 ALIKED

请确认 CosPlace 和 ALIKED 模型与建图时一致。仅局部导航时只需 LAS2。
下列步骤适用于 500 个关键点、128 维描述子的 ALIKED 模型。不能直接换用 TopK 512 模型。

**先确认运行库。** ALIKED 的 `DeformConv` 算子需要配套的 K3 推理运行库。
部分 SDK 内置的 LAS2 运行库缺少该算子。支持该算子的板端环境可以直接尝试下面的配置命令。
需要独立运行库的用户，请向板卡或算法供应方取得匹配的运行库包。
仅有相同的版本号无法保证算子兼容。SDK 源码及模型下载脚本均不含这份额外运行库。

用运行导航的账号[编译并加载 SDK 环境](../../README.md#2-编译和安装)，先单独下载模型，
再在相机、导航和其他推理程序停止时执行配置检查。配置工具只读本地模型，不访问网络。

```bash
cd "$HOME/spacemit_robot/middleware/ros2/slam/spacemit-vslam"
bash tools/download_navigation_models.sh
python3 tools/configure_navigation_models.py
```

如果出现 `DeformConv` 不支持或 `ALIKED initialization failed`，请使用独立运行库。
以下示例适用于已取得 `aliked_runtime_k3.tar.gz` 的用户。将压缩包放到家目录，在空目录下解压。
包内应有 `aliked_runtime_k3/lib/`、`licenses/` 和 `SHA256SUMS`。
如已取得厂商解压目录，可直接将 `--aliked-lib-dir` 指向其中的 `lib/`。

```bash
mkdir -p "$HOME/.local/share/spacemit"
tar -xzf "$HOME/aliked_runtime_k3.tar.gz" -C "$HOME/.local/share/spacemit"
runtime="$HOME/.local/share/spacemit/aliked_runtime_k3"
(cd "$runtime" && sha256sum -c SHA256SUMS) &&
    python3 tools/configure_navigation_models.py --aliked-lib-dir "$runtime/lib"
```

配置工具检查四个 ONNX 文件的 SHA-256，执行已安装的 `vio_aliked_las2`，
等待模型加载成功。检查期间不打开相机、不启动 ROS 节点、不发送目标。
成功后在 `~/.cache/models/vision/` 下生成以下文件。

| 文件 | 用途 |
| --- | --- |
| `cosplace/cosplace.yaml` | 选择 SpaceMIT 执行提供程序并指定 512 维检索模型 |
| `aliked/aliked_manifest.json` | 指定特征提取程序及模型的相对路径 |
| `aliked/run_aliked.sh` | 仅为特征提取进程加载匹配的 ONNX Runtime、EP 和 TCM，保留主进程原有运行库 |

如配置文件与待生成内容不同，工具默认停止。切换 SDK 或运行库目录后，
先备份原有配置，再为同一条配置命令追加 `--replace`。确认出现 `ALIKED initialized`。
此检查验证 ALIKED 的初始化。实际重定位还需验证相机标定、地图和实时特征。
检查 `aliked/aliked_manifest.json` 中的 `las2` 指向 `../las2_tensor/LAS2_M_288x384.fp16.onnx`。
它只用于建库，重定位查询只提取图像特征。实时深度由 LAS2 节点计算，加载模型根目录下的
ExternalStereo 权重。旧清单若指向根目录，备份后用 `--replace` 重新生成。

导航时，`vio_node` 只负责跟踪，启动脚本会隔离独立 SDK 的模型环境变量。
重定位节点按以下参数加载模型。直接用 `ros2 run` 启动节点时，请检查终端中已有的
`SPACEMIT_COSPLACE_CONFIG`、`SPACEMIT_COSPLACE_MODEL`、
`SPACEMIT_LEARNED_MANIFEST` 和 `SPACEMIT_VSLAM_MODEL_DIR`。

使用[已有地图导航](navigation_workflow.md#已有配套地图时快速启动-go2)时，
按该节传入配置。[独立重定位命令](../../README.md#保存视觉定位地图)使用以下三个参数。

```bash
-p cosplace_config_file:="$models/cosplace/cosplace.yaml" \
-p cosplace_model_file:="$models/cosplace/cosplace_resnet50_512.q.onnx" \
-p aliked_manifest_file:="$models/aliked/aliked_manifest.json"
```

## 调整点云

在外参 YAML 中调整采样。默认 `adaptive_edges` 在基础网格外保留深度突变处的近侧点。
`fixed` 只保留网格点，`skip_pixel` 控制采样步长。模板启用
`depth_flying_pixel_filter_enabled`，可抑制障碍物边缘的孤立点。
若障碍物边缘缺失，优先检查左右目、标定、有效深度范围和飞点过滤阈值。

## 接入规划器

导航桥不链接 SCAN 或 PCT 库。集成启动时，导航桥将机身位姿、传感器位姿和点云写入
POSIX 共享内存，SCAN 和控制器从中读取各自需要的数据。替换其中一端时，请核对
[写端](include/navigation_bridge/navigation_shm.h)和
[读端](../../modules/go2_navigation/src/local/scan_planner/plan_env/include/plan_env/navigation_shm.h)
的版本、时间戳单位、结构布局和同步规则。单独使用规划器时，可以
[从其他来源输入 ROS 2 消息](../../modules/go2_navigation/README.md#单独使用规划器)。

项目构建时会一并安装 `scan_planner` 和 `pct_global_planner`。
加载 Robot SDK 环境后，运行 `ros2 launch bringup navigation_launch.py --show-args` 查看规划参数。
此入口会启动控制器，默认向 `/navigation/cmd_vel` 发布速度指令。
使用订阅 `/cmd_vel` 的 Go2 底盘时，按[实机示例](navigation_workflow.md#5-启动已有地图导航)
传入 `cmd_vel_topic:=/cmd_vel`。首次检查时请断开底盘控制输出。

- `profile:=local` 使用 SCAN 局部规划，传入 `model_path` 和实测的 `bridge_config`。
- `profile:=saved_map` 还会启动 PCT 全局规划，需传入 `visual_map_directory` 和 `tomogram_file`。
  视觉地图和规划地图坐标系一致时使用 `visual_map_is_planning_map:=true`，否则指定
  `map_from_visual_map_file`。使用模型地图时，再传入上面的三个模型参数。
- 在 K3 Go2 实时配置下，可用 `go2_cpu_affinity:=true` 启用绑核。默认关闭，回放时不生效。
