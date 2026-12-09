# 运动视角下的篮筐三维追踪：技术方案与验收报告

仓库：<https://github.com/buyuhai/rt-hoop-tracking> · 分支：`main` · 日期：2026-12-09

本报告按“方案与实测、复现与输出、困难工况与结论”三部分说明系统的工程边界、测量依据和回放证据。所有数字均可由仓库内样本与 `tools/` 脚本复跑。

## 一、方案与实测

### 1.1 传感器与硬件选择

系统只使用彩色图像，不依赖深度、激光或外部定位。

| 数据段 | 传感器/素材 | 分辨率 | 用途 |
| --- | --- | --- | --- |
| near | OPPO Find X9 Pro 主摄 | 1920×1080 | 1.5 m 完整篮圈、手持横移 |
| far | OPPO Find X9 Pro 主摄 | 1920×1080 | 3.4 m 细环，验证分辨率边界 |
| clipped | 奥比中光 Astra Pro 彩色相机 | 640×480 | 1.5 m 篮圈被画面上沿裁切 |
| 标定 | 同一台 Astra Pro | 640×480 | `astra_calib_take2` 棋盘格内参标定 |

计算平台为普通 PC：ROS 2、Python、OpenCV、NumPy；回放节点为 `rclpy` 节点，不依赖 GPU。深度图在目标篮圈处没有可辨认的环面回波，因此仅作为选型实验记录，不进入运行链路。

### 1.2 前提假设

1. **目标静止、尺寸已知**：篮圈为同一实验室实物，外径 0.50 m、内径 0.45 m、环面离地 1.50 m。
2. **单目针孔模型**：手机与 Astra 彩色图分别使用标定后的内参；手机视频由 ISP 处理，径向畸变取零；Astra 使用一个径向系数。
3. **圆截面假设**：篮圈外沿为已知半径的空间圆，单视图可反投影出两个圆截面解，用重力方向和高度差选择。
4. **重力/机位可标定**：每段素材有固定的机位高度和重力方向；手机两段由静态种子联合标定，Astra 由棋盘格与实测高度确定。
5. **本体即相机**：本实验把手持相机外壳视为刚性运动载体，`base_link` 原点取彩色光心，随相机一起运动；没有机器人底盘、关节或轮速里程计。
6. **完整轮廓才发布位置**：`MEASURED` 要求篮圈外沿基本完整可观测；被画面裁切、过小或弧段支持不足时返回 `INVALID`。
7. **本提交不做预测**：只发布逐帧 `MEASURED` / `INVALID`，没有 `PREDICTED` 结果。

### 1.3 系统边界

- **输入**：离线采集后重采样的 12 Hz 彩色回放样本；不是实时相机驱动。
- **输出**：每一帧在 `base_link` 下的篮圈中心三维位置、原始采集时间戳和状态；不做全局建图、目标 ID 跟踪或跨段历史融合。
- **运动模型**：逐帧单目几何解算；只用 3D 匀速预测做跳变门限，不发布预测位置。
- **标定边界**：`base_link` 与真实机器人本体的外参未标定；装到机器人上需要替换该固定关系。
- **验证边界**：near 的片头静止段有卷尺水平距离作独立验距；横移段缺少逐帧三维真值，因此不宣称移动段绝对精度。
- **原始数据边界**：仓库自带三段回放样本；`raw_root` 只支持 Astra 640×480 的 `clipped` 原始 MCAP，手机 near/far 是对应手机视频的重采样样本。

### 1.4 方案取舍

| 取舍 | 选择 | 理由与代价 |
| --- | --- | --- |
| 深度 vs 彩色 | 彩色 | 深度在环面处缺测；彩色外沿梯度稳定。代价是必须依赖已知直径恢复米制尺度 |
| 内沿 vs 外沿 | 外沿 | 外沿与背景/篮网对比更稳定；用实测外径 0.50 m 作为半径先验。内沿只作为 1080p 的辅助一致性检查 |
| 单视图 vs 多视图 | 单视图圆截面 | 不需要相机基线或运动恢复结构；单帧即可输出。代价是存在两个几何解，需要重力/高度选解 |
| 米制尺度 | 已知外径 + 卷尺距离锚定 | 外径给出圆半径；手机路径用片头 1.5 m 卷尺距离锚定 `range scale`，避免焦距误差直接放大距离 |
| 状态策略 | 保守拒绝 | 宁可 `INVALID`，不用不可靠轮廓发布位置；远距细环和上沿裁切都被拒绝 |
| 回放素材 | 12 Hz 重采样、固定背景遮盖 | 降低体积、保证逐帧时间戳可复现；裁切段保留上沿裁切这一困难工况 |
| 合成复核 | near 缩放/裁切 | 用同一段真实数据区分“数据差异”和“几何门限”；合成结果在 README 和演示中明确标注，不作为实拍精度结论 |

手机没有棋盘格，标定采用 near/far 片头静止段的篮圈椭圆、卷尺水平距离和机位高度联合求解共享焦距对及每段重力方向。该标定只有两个静态种子，属于本工程的已知薄弱点：运行时用重力方向选圆截面，并用初始水平距离锚定尺度；移动段的三维精度仍待带逐帧真值的数据验证。

### 1.5 篮筐尺寸、测量方式与实测依据

| 量 | 读数 | 测量方式 | 在系统中的用途 |
| --- | ---: | --- | --- |
| 篮圈内径 | 45 cm | 在环面上过圆心量内沿到内沿 | 实物规格记录；1080p 内沿辅助检查 |
| 篮圈外径 | 50 cm | 在环面上过圆心量外沿到外沿 | 三维解算使用 0.25 m 半径，是米制尺度的独立来源 |
| 篮圈离地高度 | 150 cm | 地面到环面 | 与机位高度组成高度差，用于圆截面选解和高度门限 |
| Astra 裁切段镜头高度 | 61–63 cm，计算取 62 cm | 地面到镜头中心 | 筐心到镜头高度差取 0.88 m |
| 手机 near/far 标定高度 | 0.84 m / 0.47 m | 各段机位记录，写入 `assets/scenes.json` 的 `camera_height_m` | 对应高度差 0.66 m / 1.03 m |
| 两处拍摄标记 | 1.5 m、3.4 m | 沿地面从篮圈中心投影量到相机测点 | 片头静止段的独立卷尺验距数据 |

**实测依据**：

- 篮圈尺寸、离地高度和 1.5/3.4 m 标记均为同一实验室实物与同一拍摄场地的现场卷尺读数；外径 0.50 m 直接用于三维解算，内径 0.45 m 用于规格核对。
- Astra 彩色内参来自 `astra_calib_take2`：9×9 内角点、45 个姿态、横竖格距比 14.2:14.4；发布模型使用一个径向系数，拟合 RMS 0.35 px，时间分组留出帧中位误差 0.25 px。棋盘格绝对长度不参与米制尺度，尺度由独立实测的 50 cm 外径提供。
- 手机内参来自 near/far 片头静止段的篮圈椭圆、1.5/3.4 m 卷尺距离和机位高度联合标定；结果写入 `config/phone_find_x9_pro_calibrated.yaml`，每段重力方向写入 `assets/calibrated_poses.json`。手机标定残差和焦距对各向异性是本方案的已知风险，见 3.4 节。
- 原始录包名为 `rim_1p5m_take2`、`rim_3p4m`、`rim_1p5m`；near/far 回放样本由 OPPO Find X9 Pro 原始视频重采样，clipped 样本由 Astra MCAP 重采样。原始 MCAP 体积较大，不随仓库提交。

## 二、复现与输出

### 2.1 验证数据获取

仓库自带三段可直接回放的 12 Hz 彩色样本及逐帧时间戳：

| 文件 | 内容 |
| --- | --- |
| `assets/near.mp4` + `assets/near.csv` | 手机 1080p，1.5 m 完整篮圈，198 帧 |
| `assets/far.mp4` + `assets/far.csv` | 手机 1080p，3.4 m 细环，194 帧 |
| `assets/clipped.mp4` + `assets/clipped.csv` | Astra 640×480，上沿裁切，264 帧 |
| `assets/scenes.json` | 帧率、外径、高度、每段相机配置、种子、卷尺距离 |
| `assets/calibrated_poses.json` | 手机 near/far 的重力方向 |

数据来源与重建方式：

- 手机 near/far：OPPO Find X9 Pro 主摄 1920×1080 原视频重采样；仓库直接提供重采样结果。
- Astra clipped：`tools/prepare_samples.py` 可从 Astra MCAP 重建 640×480 裁切样本；该工具会跳过手机场景。
- 原始 MCAP 回放入口只支持 `case:=clipped`：`./replay.sh case:=clipped raw_root:=/path/to/astra_recordings`。对 near/far 使用 `raw_root` 会明确报错，避免把 640×480 MCAP 喂给手机 1080p 配置。

### 2.2 一键启动与回放

已验证 ROS 2 Lyrical；`replay.sh` 同时探测 `lyrical` 和 `jazzy`。本报告的回放数字在 ROS 2 Jazzy 上复跑一致。

```bash
git clone https://github.com/buyuhai/rt-hoop-tracking.git
cd rt-hoop-tracking
source /opt/ros/lyrical/setup.bash    # 或 jazzy
rosdep install --from-paths src --ignore-src -r -y
./replay.sh
```

`replay.sh` 构建 `hoop_interfaces` 与 `hoop_tracking`，然后连续回放 near、far、clipped 三段。常用参数：

```bash
./replay.sh case:=near headless:=false      # 打开同步画面
./replay.sh case:=clipped                   # 只回放裁切段
./replay.sh rate:=0.85 record:="$PWD/runs/demo.mp4"
```

另开终端查看结果：

```bash
source install/setup.bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /hoop/estimate
```

默认域为 86；两个终端导出相同的 `ROS_DOMAIN_ID`。

### 2.3 输出话题

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/hoop/estimate` | `hoop_interfaces/msg/HoopEstimate` | 每帧三维位置、状态、原因、原始采集时间戳、像素域诊断 |
| `/hoop/replay_image` | `sensor_msgs/msg/Image` | 带轮廓、坐标、状态和原始时间戳的同步画面，`frame_id=camera_color_optical_frame` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `base_link` 到 `camera_color_optical_frame` 的固定变换 |

`HoopEstimate` 的关键字段：

| 字段 | 含义 |
| --- | --- |
| `header.stamp` | 源图像采集时间，不是回放墙钟时间 |
| `header.frame_id` | 固定为 `base_link` |
| `scene` | `near` / `far` / `clipped` |
| `status` | `MEASURED` 或 `INVALID`；消息内定义同名常量 |
| `reason` | 状态原因码，如 `ARC_AND_SCALE_OK`、`RIM_AT_IMAGE_EDGE` |
| `position` | `geometry_msgs/Point`，单位 m；`INVALID` 时三个分量均为 NaN |
| `minor_axis_px` | 椭圆短轴像素长度 |
| `edge_rmse_px` | 边缘点到拟合轮廓的均方根误差 |
| `arc_sectors` | 96 个方向样点覆盖的 12 个角度区间中，有支持的区间数 |
| `horizontal_range_m` | 用高度差折算的水平距离诊断量；`INVALID` 时为 NaN |

### 2.4 三维位置、stamp 与 frame_id

- **三维位置**：`position` 为篮圈中心在 `base_link` 下的米制坐标。本体轴定义为 `x` 前向、`y` 左向、`z` 上向；彩色光学坐标 `(x右, y下, z前)` 通过 `[z, -x, -y]` 转为本体轴。`base_link` 原点取相机彩色光心，随机身一起运动。
- **stamp**：取源图像 `header.stamp` 的采集时间，逐帧写入结果；段与段之间保留各自原始时钟，因此绝对时间可以跳变。画面和结果使用同一帧时间戳，逐帧索引与 `assets/*.csv` 一致。
- **frame_id**：固定为 `base_link`；静态 TF 发布 `base_link → camera_color_optical_frame` 的固定旋转。装到真实机器人时，应使用实际外参替换“本体即相机”的假设。
- **无效帧**：仍然发布消息，但 `position` 三个分量和 `horizontal_range_m` 为 NaN；`status=INVALID` 与 `reason` 说明停用原因。

### 2.5 MEASURED / INVALID 约定

- `MEASURED`：轮廓通过画面边缘、短轴、弧段、残差、高度等门限，成功解出三维位置；`reason=ARC_AND_SCALE_OK`。手机 1080p 还通过形状不变量、内沿支持、右侧弧段和 3D 跳变检查。
- `INVALID`：该时刻没有可靠位置，`position` 与 `horizontal_range_m` 均为 NaN。原因码包括：
  - `RIM_AT_IMAGE_EDGE`：轮廓越过画面边缘，完整圆不可观测；
  - `RIM_TOO_SMALL`：短轴低于分辨率缩放门限；
  - `TRACK_LOST`、`ARC_FIT_FAILED`、`ARC_SUPPORT_LOW`：光流或弧段拟合不足；
  - `DUAL_EDGE_LOW`：1080p 内沿支持不足；
  - `HEIGHT_INCONSISTENT`：圆截面解与实测高度差相差过大；
  - `TRACK_INCONSISTENT`：形状不变量或 3D 匀速门限判定跟踪跳变。
- 本提交不发布 `PREDICTED`。若后续加入短时预测，应按同一消息约定标记 `PREDICTED`，并说明何时退回 `MEASURED`/`INVALID`。

复跑验收：

```bash
colcon build --packages-up-to hoop_tracking
source install/setup.bash
/usr/bin/python3 tools/verify_replay.py
/usr/bin/python3 tools/measure_interference.py
/usr/bin/python3 tools/synthesize_near_cases.py
/usr/bin/python3 tools/relabel_top_cut.py
```

`verify_replay.py` 使用独立订阅节点，逐帧核对源时间戳、`base_link`、静态 TF、可视化话题、有效帧有限值和无效帧 NaN；结果写到 `runs/verification/`。

## 三、困难工况与结论

### 3.1 自选困难工况

自选工况为**篮圈被画面上沿裁切**：相机上仰或目标靠近画面顶部时，篮圈上半环出画。该工况常见、会直接影响圆截面解算，且仍能看到部分下弧，适合检验系统是“继续硬算”还是“正确停用”。

### 3.2 状态判据

轮廓门限按图像宽度相对 640 px 缩放（`scale = width / 640`）：

| 门限 | 数值 | 作用 |
| --- | ---: | --- |
| 画面边缘 | 至少 7 px × scale | 完整轮廓不可出画 |
| 短轴 | 至少 40 px × scale | 远距细环不可靠 |
| 周长样点 | 96 个方向 | 弧段覆盖统计 |
| 边缘内点 | 至少 41 个 | 防止少量噪声点支撑椭圆 |
| 角度区间 | 12 个区间中至少 9 个有支持 | 全环可观测 |
| 拟合残差 | 不超过 2.15 px × scale | 防止错拟合背景/篮网 |
| 高度残差 | 与实测高度差相差不超过 0.28 m | 排除错误圆截面解 |

手机 1080p（`scale > 1.5`）额外检查：形状不变量 `q = a²/b` 偏差不超过 18%、长短轴比偏差不超过 10%、内沿 0.9 比例支持至少 25 点/6 扇区、右侧弧段加权，以及 3D 匀速预测跳变不超过 0.35 m；超限返回 `TRACK_INCONSISTENT` 或 `DUAL_EDGE_LOW`。

### 3.3 回放证据

仓库内样本的真实回放结果：

| 工况 | 帧数 | MEASURED | INVALID | 结果 |
| --- | ---: | ---: | ---: | --- |
| 1.5 m 完整、末段横移（手机 1080p） | 198 | 198 | 0 | 片头 5 s 水平距离中位 1.502 m |
| 3.4 m 篮圈细（手机 1080p） | 194 | 0 | 194 | 短轴 110 px，低于 1080p 的 120 px 门限，`RIM_TOO_SMALL` |
| 1.5 m 上沿裁切（Astra 640×480） | 264 | 0 | 264 | `RIM_AT_IMAGE_EDGE` |

上沿裁切的逐帧量化（`tools/measure_interference.py`，264 帧）：

| 量 | 统计 |
| --- | --- |
| 生产状态 | 264/264 `INVALID / RIM_AT_IMAGE_EDGE` |
| 椭圆样点在画面内的比例 | 54.2%–59.4%（中位 54.2%） |
| 顶部裁切量 | 34.8–43.3 px（中位 42.9 px） |
| 可见扇区 | 8/12（全部帧） |
| 可见弧段强边缘点 | 21–45 个（中位 40） |
| 忽略画面边缘门限后的内点/扇区 | 中位 22 点 / 5 扇区（门限 41 点 / 9 扇区） |
| 忽略画面边缘门限后满足全部弧段门限 | 0 帧 |
| 诊断性反投影水平距离 | 中位 1.73 m（仅诊断，不是精度结论） |

结论：裁切段不是跟踪突然丢失。光流仍沿可见下半弧移动，诊断拟合椭圆与 seed 的中心差中位 3.0 px；但上半环不可观测，可见扇区最多 8/12。即使放宽画面边缘门限，弧段和内点门限仍在 264 帧中全部不通过，因此 `INVALID / RIM_AT_IMAGE_EDGE` 是正确判定。

合成复核（以 near 为唯一输入，明确标注为合成，不是实拍）：

| 合成工况 | 帧数 | 结果 |
| --- | ---: | --- |
| `near_as_far` | 198 | 198 MEASURED；水平距离中位 3.412 m，短轴 124.6–128.8 px |
| `near_top_cut` | 198 | 198 `INVALID / RIM_AT_IMAGE_EDGE`；顶部裁切中位 34.5 px，可见比例 64.6% |
| `near_top_cut_relabelled` | 198 | 198 `INVALID / RIM_AT_IMAGE_EDGE`；15 s 标注中心 x 差 0.758 px，下弧差 0.338 px |

独立订阅者从干净构建逐帧收到 656 条结果（198+194+264），时间戳与样本索引逐一对应；`frame_id=base_link`，静态 TF 存在，有效帧位置有限，无效帧位置为 NaN。演示视频 `media/demo.mp4` 为 1 分 42 秒、1280×720、12 fps，按 near、真实 far、合成 far、真实裁切、重标裁切五段展示状态判定。

### 3.4 实验结论与局限

1. **完整篮圈才发布位置**：near 完整段 198/198 `MEASURED`，片头 5 s 水平距离中位 1.502 m，与卷尺 1.5 m 一致。
2. **裁切工况正确停用**：clipped 264/264 `INVALID / RIM_AT_IMAGE_EDGE`；量化表明上半环不可观测，放宽边缘门限也无法满足弧段门限。
3. **分辨率边界正确停用**：真实 far 194/194 `INVALID / RIM_TOO_SMALL`，短轴 110 px 低于 1080p 门限 120 px。
4. **合成复核区分了数据差异与门限**：near 缩放后可测（3.412 m），上沿裁切后仍全部停用；说明裁切判定来自几何可见性，而不是 near 数据本身的跟踪失败。
5. **移动段精度未定量验证**：near 横移段没有逐帧三维真值；片头静态距离和合成复核不能替代移动段精度结论。
6. **手机标定是主要技术风险**：当前 `config/phone_find_x9_pro_calibrated.yaml` 为 `fx=1656.0`、`fy=2220.3`，焦距比 1.34；在临时副本中用不同高度输入重跑 `tools/calibrate_phone.py` 会得到明显不同的焦距对（例如 0.62/0.62 m 时 `fx≈fy≈1656`，残差 41.3 px）。因此手机标定高度必须以实测值为准；若要进一步提高可信度，建议约束 `fx=fy` 或增加标定姿态后重新生成 YAML/重力方向，并重跑本报告全部证据。
7. **系统边界**：`base_link` 是相机本体，不是真实机器人底盘；装到机器人上需替换外参。当前没有深度融合、跨段目标跟踪和预测输出。

### 验收红线对照

| 要求 | 证据 |
| --- | --- |
| ROS 2 话题发布三维位置与状态 | `/hoop/estimate` 发布 `HoopEstimate`，含位置、状态、原因、诊断 |
| 标明时间戳与坐标系 | `header.stamp` 为源采集时间，`header.frame_id=base_link`，静态 TF 已发布 |
| 一键启动回放 | `./replay.sh` 构建并回放三段；`verify_replay.py` 独立订阅核对 |
| 有效/无效分清 | near 198/198 MEASURED；far 194/194 `RIM_TOO_SMALL`；clipped 264/264 `RIM_AT_IMAGE_EDGE` |
| 自选困难工况与回放证据 | 上沿裁切 264 帧量化，合成复核，`media/demo.mp4` 1 分 42 秒 |
| README 方案、测量、数据、结论 | 本报告与仓库根 `README.md` 对应章节 |
