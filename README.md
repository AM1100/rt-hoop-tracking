# 运动视角下的篮筐三维追踪

用实验室实拍的 OPPO Find X9 Pro 1080p 彩色帧（近、远）和 Astra Pro 640×480 彩色帧（上沿裁切）估计篮圈中心。ROS 2 逐帧发布 `base_link` 中的三维位置、原始采集时间戳及 `MEASURED` / `INVALID` 状态。三段回放包含一次横移观测、远距离细环和图像上沿裁切。 [大任务与验收要求](https://gcnhkq914dqv.feishu.cn/wiki/YOlDwiw0oi9Aa4k3jn6ccRXWn6H)

提交仓库：<https://github.com/AM1100/rt-hoop-tracking>

本版本同步了 [buyuhai 的协作版本](https://github.com/buyuhai/rt-hoop-tracking/tree/d6523226535376196a974d7a155aed92430e96b1)。双方贡献保留在 Git 提交历史中。

详细技术报告：[`docs/technical-report.md`](docs/technical-report.md)。

## 演示视频

[`media/demo.mp4`](media/demo.mp4)（1 分 42 秒，1280×720，12 fps）按 near、真实 far、合成 far、真实上沿裁切、重标裁切五段展示 `MEASURED` / `INVALID` 的判定。封面为 near 段首帧。

![演示视频封面](media/demo_poster.jpg)

| 时间 | 内容 | 结果 |
| ---: | --- | --- |
| 0:00 | 标题 | — |
| 0:02 | near，1.5 m 完整篮圈，手持横移 | 198/198 `MEASURED`，片头 5 s 水平距离中位 1.50 m |
| 0:20 | 真实 far，3.4 m 细环 | 194/194 `INVALID / RIM_TOO_SMALL`，短轴 110 px |
| 0:38 | near 合成 far，3.4 m | 198/198 `MEASURED`，水平距离中位 3.41 m；合成复核，不是实拍 |
| 0:57 | 真实上沿裁切（Astra 640×480） | 264/264 `INVALID / RIM_AT_IMAGE_EDGE` |
| 1:21 | 上沿裁切按 15 s 标注重标 | 198/198 `INVALID / RIM_AT_IMAGE_EDGE`；椭圆跟随可见篮圈 |
| 1:39 | 结论 | 完整篮圈才发布位置，否则 `INVALID` 加 NaN |

## 仓库结构

| 路径 | 内容 |
| --- | --- |
| `src/hoop_tracking/` | ROS 2 回放节点、检测/几何/标定、launch |
| `src/hoop_interfaces/` | `HoopEstimate` 消息 |
| `config/` | Astra 与手机相机内参 |
| `assets/` | 三段 12 Hz 回放样本、逐帧时间戳、`scenes.json`、标定位姿 |
| `tools/` | 样本准备、相机标定、回放核验、干扰量化、合成复核、演示视频生成 |
| `media/` | 提交用演示视频、封面、15 s 标注与对比图 |
| `docs/` | 技术方案与验收报告 |
| `runs/` | 本地生成结果（`.gitignore` 忽略） |

## 一键回放

已验证 Ubuntu 26.04、ROS 2 Lyrical、系统 Python、OpenCV 4.10。需要 ROS 2、colcon 与本仓库包的依赖。首次安装环境可加载 ROS 2 后运行 `rosdep install --from-paths src --ignore-src -r -y`。FFmpeg 用于生成演示视频或重建压缩样本。

在仓库根目录运行：

```bash
./replay.sh
```

脚本构建后连续回放三个仓库自带样本。终端打印状态切换和每段的测量数；有桌面时可用 `./replay.sh headless:=false` 打开同步画面。选单段用 `case:=near`、`case:=far` 或 `case:=clipped`。例如 `./replay.sh case:=near headless:=false`。

另一终端查看 ROS 2 消息：

```bash
source install/setup.bash
export ROS_DOMAIN_ID=86 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /hoop/estimate
```

默认域为 86。使用自定义域时，两个终端导出相同的 `ROS_DOMAIN_ID`。

| 话题 | 类型 | 内容 |
| --- | --- | --- |
| `/hoop/estimate` | `hoop_interfaces/msg/HoopEstimate` | 原始相机采集 `stamp`、`frame_id=base_link`、米制坐标、状态、原因和像素域诊断 |
| `/hoop/replay_image` | `sensor_msgs/msg/Image` | 带检测轮廓、坐标、状态和原始时间戳的同步画面 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | `base_link` 到 `camera_color_optical_frame` 的固定变换 |

`INVALID` 帧的三个坐标均为 `NaN`，表示该时刻没有可用位置。每个回放段保留自己的采集时间；段间重新初始化，历史片段的绝对时间可以跳转。画面和结果都取同一帧时间戳。

### 使用原始录包或导出演示

```bash
./replay.sh case:=clipped raw_root:="$HOME/astra_recordings"
./replay.sh rate:=0.85 record:="$PWD/runs/hoop_demo.mp4"
```

`raw_root` 只覆盖 Astra 640×480 的裁切段；near/far 是手机 1920×1080 视频样本，由仓库直接提供，不对应这些 MCAP。原始录包入口使用同样的采样与背景遮盖。视频是回放节点实际生成的同步界面，记录同一批发布的测量结果。

### 复现提交演示视频

```bash
source install/setup.bash
./replay.sh record:="$PWD/runs/phone_demo_annotated.mp4"
/usr/bin/python3 tools/synthesize_near_cases.py
/usr/bin/python3 tools/relabel_top_cut.py
/usr/bin/python3 tools/make_demo.py
```

`replay.sh` 先构建并回放 near/far/clipped 三段；`synthesize_near_cases.py` 生成 near 合成 far 和上沿裁切；`relabel_top_cut.py` 读取 `media/top_cut_15s_marked.png` 并生成重标裁切视频；`make_demo.py` 加入分段标题卡并合成 `media/demo.mp4`。`runs/` 不进仓库，但 `tools/` 和 `media/` 可复现提交内容。

## 实测记录

| 量 | 现场读数 | 测量方式与使用 |
| --- | --- | --- |
| 篮圈内径 | 45 cm | 在环面上过圆心量内沿到内沿，记录实物规格 |
| 篮圈外径 | 50 cm | 在环面上过圆心量外沿到外沿，外沿解算使用 0.25 m 半径 |
| 篮圈离地高度 | 150 cm | 地面到环面，标定高度差和验距 |
| Astra 裁切段镜头离地高度 | 61–63 cm | 地面到镜头中心，计算取 62 cm，筐心到镜头高度差取 0.88 m |
| 手机 near/far 标定高度 | 0.84 m / 0.47 m | 各段机位不同，作为 `assets/scenes.json` 的 `camera_height_m` 输入；对应高度差 0.66 m / 1.03 m |
| 两处拍摄标记 | 1.5 m、3.4 m | 沿地面从篮圈中心投影量到相机测点；作为片头静止段的独立验距数据 |

数据来自杨钊在实验室对同一实物采集的 `rim_1p5m_take2`、`rim_3p4m`、`rim_1p5m` 三个 MCAP 原包；手机近/远样本由 OPPO Find X9 Pro 主摄 1920×1080 原视频重采样。代码仓库提供三段 **12 Hz** 的彩色回放样本及逐帧时间戳表（近/远 1920×1080，裁切 640×480）。手机内参已用静态 near/far 种子与已知水平距离/高度标定，见 `config/phone_find_x9_pro_calibrated.yaml`；标定脚本为 `tools/calibrate_phone.py`，每段重力方向写入 `assets/calibrated_poses.json`。样本保留像素坐标，在各段固定范围之外遮盖与目标无关的背景。`tools/prepare_samples.py` 从 Astra 原包重建 640×480 裁切样本；手机 near/far 样本来自原视频，仓库直接提供。

同一相机的 `astra_calib_take2` 棋盘格录像用于彩色内参标定。识别 9×9 内角点，使用 45 个姿态，横竖格距使用实测比例 14.2:14.4。标定采用一个径向系数，拟合 RMS 0.35 px、时间分组留出帧的中位误差 0.25 px。棋盘格的绝对长度单位留待核实；篮圈三维尺度由独立实测的 50 cm 外径提供。参数见 `config/astra_pro_color_640x480.yaml`。

手机没有可用棋盘格，改用 near/far 片头静止段的篮圈椭圆、实测水平距离（1.5/3.4 m）和高度差联合求解共享焦距对及每段重力方向。`tools/calibrate_phone.py` 重新生成标定 YAML 和重力方向；该离线工具需要 scipy，运行时只读取已生成的 YAML/JSON。运行时用重力方向选择圆截面，并用初始水平距离锚定米制尺度。

## 方案取舍

- **输入与初始化**。以校准后的彩色图为输入。两段目标实拍的深度图中都缺少可辨认的环面，深度因此作为选型实验记录。每个片段只提供片头粗略二维椭圆区域。初始化针对这套实拍，片段播放后用前后向光流与 RANSAC 移动搜索区域，再逐帧重新找外沿。三维位置由每帧重新拟合的轮廓得到；手机路径先用静态篮圈完成焦距/重力方向标定，再进入逐帧跟踪。
- **三维解算**。对椭圆样点沿法向搜索外沿梯度，拟合椭圆，再把内参归一化后的椭圆反投影为二次锥。用实测外径计算圆截面的两个几何解，以实测高度差选择更一致的解。水平距离诊断由三维斜距和独立实测高度差换算；手机路径用标定重力方向选择圆截面，并用初始水平距离锚定 `range scale`。`base_link.x` 表示本体前向分量。 [圆形特征单目三维解算](https://homes.cs.washington.edu/~shapiro/mauro.pdf#page=22)
- **本体坐标**。本实验以手持相机外壳为刚性运动载体，取彩色光心为本体参考原点。按 ROS 轴向约定，光学坐标 `(x右,y下,z前)` 转为本体轴向 `(前, 左, 上)`，数值为 `[z, -x, -y]`。本体随相机倾斜，发布的 `z` 是本体坐标分量。装到真实机器人时需要用实际外参替换此固定关系。 [ROS REP 103](https://reps.openrobotics.org/rep-0103/)
- **状态判据**。预计轮廓须离画面边缘至少 7 px、短轴至少 40 px，两个门限都按图像宽度相对 640 px 缩放。光流定位有效后，96 个方向样点中要求至少 41 个边缘内点、12 个角度区间中至少 9 个有支持，点到轮廓的像素均方根误差不超过 2.15 px（同样按分辨率缩放）。解出的相对高度与现场值相差至多 0.28 m 才发布位置。1080p 手机路径额外检查形状不变量 `q = a²/b`（偏差超过 18%）、长短轴比（偏差超过 10%）、右侧弧段加权、内沿 0.9 比例支持，并用 3D 匀速预测门限过滤跳变；超限返回 `INVALID / TRACK_INCONSISTENT` 或 `INVALID / DUAL_EDGE_LOW`。椭圆拟合还加入标定尺寸的弱先验：轴长参考静态 seed，避免左下背板/篮网边缘把椭圆撑大。40 px 是根据这批素材选定的保守门限。远段的细环容易被篮网和灯光反射带偏，较小的拟合残差也可能对应错误区域。

## 验收与复跑

从干净检出的仓库构建并运行：

```bash
colcon build --packages-up-to hoop_tracking
source install/setup.bash
/usr/bin/python3 tools/verify_replay.py
/usr/bin/python3 tools/measure_interference.py
/usr/bin/python3 tools/synthesize_near_cases.py
/usr/bin/python3 tools/relabel_top_cut.py
```

核对脚本使用独立的 ROS 2 订阅节点，逐帧比对三段原始时间戳，检查 `base_link`、静态 TF、可视化话题、有效帧的有限值及无效帧的 NaN；另用已知三维圆验证截面解算。结果写到 `runs/verification/`。`measure_interference.py` 用同一 `RimTracker` 离屏重放裁切段，逐帧量化可见椭圆比例、顶部裁切量和可见弧段支持，结果写到 `runs/interference/`。

自选困难工况是**篮圈被画面上沿裁切**。第一段近距补拍的篮圈完整，系统可输出位置。裁切段无法提供完整轮廓，逐帧返回 `INVALID / RIM_AT_IMAGE_EDGE`。此外，3.4 米实拍用于验证分辨率边界，短轴不足时返回 `INVALID / RIM_TOO_SMALL`。以下结果来自仓库内样本的真实回放。

| 工况 | 帧数 | MEASURED | INVALID | 结果 |
| --- | ---: | ---: | ---: | --- |
| 1.5 m 完整、末段横移（手机 1080p） | 198 | 198 | 0 | 片头 5 秒估计水平距离中位数 1.502 m（静态标定 + range scale） |
| 3.4 m 篮圈细（手机 1080p） | 194 | 0 | 194 | 短轴低于按分辨率缩放的门限，`RIM_TOO_SMALL` |
| 1.5 m 上沿裁切（Astra 640×480） | 264 | 0 | 264 | `RIM_AT_IMAGE_EDGE` |

独立订阅者从干净检出逐帧收到了 656 条结果，时间戳与样本索引逐一对应。近段首尾的本体横向分量约从 +0.034 m 变到 -0.463 m。手机静态段水平距离已回到卷尺 1.5 m 附近；移动段的三维精度仍待带逐帧真值的数据验证。

### 上沿裁切干扰的量化

`tools/measure_interference.py` 用生产 `RimTracker` 离屏重放 `clipped`。每帧先按画面边界统计可见椭圆，再把画面外样点去掉后做一次“若忽略画面边缘门限”的诊断拟合；诊断量不会由回放节点发布。

| 量 | 264 帧统计 |
| --- | --- |
| 生产状态 | 264/264 `INVALID / RIM_AT_IMAGE_EDGE` |
| 椭圆采样点在画面内的比例 | 54.2%–59.4%（中位 54.2%） |
| 顶部裁切量 | 34.8–43.3 px（中位 42.9 px；短轴 2b≈100 px） |
| 可见扇区（12 个 30° 参数区间） | 8/12（全部帧） |
| 可见弧段强边缘点 | 21–45 个（中位 40） |
| 忽略边缘门限后的拟合内点 / 扇区 | 中位 22 点 / 5 扇区（门限 41 点 / 9 扇区） |
| 忽略边缘门限后的高度门限 | 212/264 帧可过 |
| 忽略边缘门限后满足全部弧段门限 | 0 帧 |
| 内部 seed 中心漂移 | x 318→151 px，y 7→14 px |
| seed 法向边缘残差 | 中位 2.6 px（门限 2.15 px） |

结论：裁切段不是跟踪突然丢失。光流仍沿可见下半弧移动，诊断拟合椭圆与 seed 的中心差中位 3.0 px；但上半环不可观测，可见扇区最多 8/12，达不到全椭圆所需的 9/12。即使放宽画面边缘门限，弧段和内点门限仍在 264 帧中全部不通过，所以 `INVALID / RIM_AT_IMAGE_EDGE` 是正确判定。诊断性地由可见弧段反投影的水平距离中位 1.73 m（1.70–1.96 m），没有独立逐帧真值，不能当作精度结论。

### 用 near 数据复核 far 与上沿裁切

`tools/synthesize_near_cases.py` 以 near 段为唯一输入，做两组受控变换后回放同一 `RimTracker`，用来区分数据差异和几何门限。视频为 `runs/near_as_far.mp4`、`runs/near_top_cut.mp4`，逐帧记录和汇总在 `runs/synthetic_near/`。

| 合成工况 | 变换 | 帧数 | 结果 |
| --- | --- | ---: | --- |
| `near_as_far` | 绕主点缩放 1.5/3.4，按 far 段相机高度 0.47 m 与重力方向选截面 | 198 | 198 MEASURED；水平距离中位 3.41 m，短轴 124.6–128.8 px |
| `near_top_cut` | 中心裁切 1440×1080 后缩放到 640×480，再上移 73 px 使篮圈跨出上沿 | 198 | 198 `INVALID / RIM_AT_IMAGE_EDGE`；顶部裁切中位 34.5 px，可见比例中位 64.6% |
| `near_top_cut_relabelled` | native near 的逐帧椭圆按同一裁切/缩放/平移映射 | 198 | 198 `INVALID / RIM_AT_IMAGE_EDGE`；15 s 标注中心 x 差 0.76 px，可见下弧差 0.34 px |

`near_as_far` 是合成复核，不是 3.4 m 实拍：缩放后短轴约 127 px，高于 1080p 的 120 px 门限，因此可测；真实 far 段的 110 px 仍按门限判为 `RIM_TOO_SMALL`。`near_top_cut` 同样让篮圈跨出上沿，验证了跨出画面边缘即停用的判定。

15 s 手工标注复核发现 640×480 裁剪跟踪会左漂：第 180 帧旧中心 x 为 497.3 px，标注中心为 515.0 px，而 native 1080p near 跟踪映射到同一裁剪坐标后为 515.8 px。`tools/relabel_top_cut.py` 因此不用裁剪图上的独立跟踪，而是把 native near 的逐帧椭圆按同一裁切/缩放/平移映射，重新生成 `runs/near_top_cut_relabelled.mp4`；标注可见下弧与映射椭圆底边只差 0.34 px。上沿仍出画，198 帧仍为 `RIM_AT_IMAGE_EDGE`，这次修正的是椭圆轨迹，不是边缘判定。

人工标注原图保存在 `media/top_cut_15s_marked.png`，对比图 `media/top_cut_15s_compare.jpg` 中红为人工标注、绿为 native 映射、橙为旧 640 跟踪：

![15 s 标注与 native 映射对比](media/top_cut_15s_compare.jpg)

用 near 11–16.5 s 的 12 帧红笔轮廓做弱参考（手绘非标准椭圆，拟合中位残差 5–6 px）。加入标定尺寸先验后，2D 中位中心误差由 45.0 px 降到 7.1 px，长轴误差由 74.8 px 降到 10.9 px，短轴误差由 61.5 px 降到 14.0 px，aspect 误差由 0.035 降到 0.021；near 仍为 198/198 MEASURED。
