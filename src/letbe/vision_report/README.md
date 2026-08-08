# 视觉实验报告素材采集

这个目录专门用于生成和保存视觉部分实验报告素材。

采集程序只跑视觉链路，不控制机械臂。它复用主程序的 `VisionPipeline`、`TargetDetector` 和 `config/app.yaml`，所以保存出来的图片就是当前工程真实使用的视觉结果。

## 1. 编译

修改或新增 C++ 节点后需要重新编译：

```bash
cd /home/lhy/xarm_ws
catkin_make
source devel/setup.bash
```

只改 `app.yaml` 或 launch 参数时，不需要重新编译，只需要重启 launch。

## 2. 启动前置条件

先启动相机，并保证 rectified 图像 topic 存在：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
ROS_NAMESPACE=/camera/color rosrun image_proc image_proc
```

另一个终端确认图像存在：

```bash
rostopic hz /camera/color/image_rect_color
```

## 3. 启动素材采集

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_report_capture.launch image_topic:=/camera/color/image_rect_color
```

程序会弹出一个窗口：`letbe_vision_report_capture`。

窗口操作：

- `Enter`：保存当前帧的一整套报告素材。
- `q`：退出程序。
- `Esc`：退出程序。

默认保存目录：

```text
/home/lhy/xarm_ws/src/letbe/vision_report/assets/session_YYYYMMDD_HHMMSS/shot_001/
```

如果想临时换保存位置：

```bash
roslaunch letbe vision_report_capture.launch \
  image_topic:=/camera/color/image_rect_color \
  output_root:=/tmp/letbe_vision_report
```

## 4. 每次保存会生成什么

每按一次 `Enter` 会保存一个 `shot_xxx` 文件夹。

核心图片：

```text
01_raw_rectified.png
02_working_image.png
03_kmeans_preprocessed.png
04_gray.png
05_otsu_binary.png
06_inverted_mask.png
07_final_mask.png
08_annotated_final.png
10_pipeline_overview.png
11_code_decode_overview.png
12_angle_overview.png
13_angle_targets_overview.png
```

表格和说明：

```text
targets.csv
code_decode_summary.csv
summary.md
angle_explanation.md
config_snapshot.yaml
```

目标规范图：

```text
normalized_targets/
code_mats/
angle_targets/
```

其中：

- `10_pipeline_overview.png`：把原图、KMeans、灰度、OTSU、mask、标注结果拼成一张图，适合直接放报告。
- `11_code_decode_overview.png`：把所有 2x3 内码方块的解码图拼成一张图，适合解释分类原理。
- `12_angle_overview.png`：在整幅图上只画每个目标的 yaw 箭头和角度数值，适合解释“角度从哪里来”。
- `13_angle_targets_overview.png`：把每个目标的角度解释卡片拼成总览图，适合放在附录或实验材料中。
- `targets.csv`：每个识别目标的类别、内码、yaw、抓点、旋转框、stable 抓点状态。
- `code_decode_summary.csv`：只列出真正进入 2x3 内码说明的目标，`coded_index` 连续编号，`target_index` 是全局目标编号。
- `summary.md`：自动生成的本帧文字说明，可以辅助写报告。
- `angle_explanation.md`：自动生成的视觉 yaw 文字说明，里面包含坐标约定、计算逻辑和每个目标的角度表。
- `config_snapshot.yaml`：保存本次采集使用的关键视觉参数，方便复现实验。

`08_topface_mask.png` 和 `09_annotated_final.png` 是条件输出：只有开启顶面精修并且本帧确实产生了非空顶面 mask 时才保存。默认配置里顶面精修关闭，所以最终标注图会保存为 `08_annotated_final.png`，编号不会断开。

`11_code_decode_overview.png` 只包含 `YELLOW/PURPLE/GREEN/BLUE/BROWN` 五类 2x3 内码块，标准完整场景应为 25 个。文件名里的 `target_index` 是全局目标编号，不一定连续；例如 `target_030_BROWN` 不代表有 30 个内码块，因为 `ORANGE` 和 `RED` 会被跳过。新生成的 `code_mats/` 文件名会带 `coded_001...coded_025` 连续编号。

## 5. 建议采集哪些素材

为了报告完整，建议至少保存下面 5 组。

1. 标准完整场景

识别 35 个块，用于展示整体视觉流程和识别统计。

2. L 型专题场景

摆放 `YELLOW` 和 `PURPLE`，用于说明两种镜像 L，以及 `39/57/60/15` 四种合法内码。

3. T/Z 类专题场景

摆放 `GREEN`、`BLUE`、`BROWN`，用于说明外接矩形相似时为什么要用 2x3 内码。

4. stable 抓点场景

摆放正方形、长条和 L，展示 `stable` 模式下红色抓点更接近重心或长边中间格。

5. 困难场景

刻意包含阴影、侧边、轻微靠近但不粘连的块，用于说明算法鲁棒性和局限。

## 6. 报告中怎么引用这些图

推荐对应关系：

| 报告小节 | 推荐图片 |
|---|---|
| 图像输入 | `01_raw_rectified.png` |
| 视觉预处理 | `10_pipeline_overview.png` |
| 二值分割 | `07_final_mask.png` |
| 轮廓与旋转框 | 默认 `08_annotated_final.png`；若有 topface，则用 `09_annotated_final.png` |
| 2x3 内码解码 | `11_code_decode_overview.png` |
| L 型镜像解释 | `code_mats/` 中 YELLOW/PURPLE 的图 |
| 角度 yaw 说明 | `12_angle_overview.png` 和 `angle_explanation.md` |
| 单个目标角度解释 | `angle_targets/` 中对应目标的图 |
| 抓点计算 | 默认 `08_annotated_final.png` 和 `targets.csv`；若有 topface，则用 `09_annotated_final.png` |
| 参数复现 | `config_snapshot.yaml` |

## 7. 视觉报告文字主线

可以按这个逻辑写：

```text
相机采集 rectified 彩色图
→ KMeans 预聚类
→ 灰度化
→ OTSU 自动阈值
→ 反相得到方块白色区域
→ 腐蚀降低噪声和轻微粘连
→ 轮廓提取
→ minAreaRect 估计旋转框和 yaw
→ 根据长宽比识别正方形和长条
→ 对中间五类方块仿射拉正为 300x200 的 2x3 内码图
→ 解码 status_code 得到类别和方向
→ 在规范坐标中计算抓点
→ 通过 code_to_src 反投影回原图像素坐标
```

## 8. 2x3 内码解释

规范图像大小为 `300x200`，被划分成 `3列 x 2行`。

bit 顺序：

```text
bit0 bit1 bit2
bit3 bit4 bit5
```

状态码计算：

```text
status_code = bit0*1 + bit1*2 + bit2*4 + bit3*8 + bit4*16 + bit5*32
```

当前工程合法码：

| 方块 | 合法 status_code |
|---|---|
| PURPLE | 39, 57 |
| YELLOW | 60, 15 |
| GREEN | 30 |
| BLUE | 51 |
| BROWN | 58, 23 |

`ORANGE` 正方形和 `RED` 长条不靠 2x3 内码识别，而是靠旋转外接矩形长宽比识别。

## 9. yaw 角度解释

视觉模块输出的 `yaw` 是图像坐标系里的目标姿态角，不是机械臂基座坐标系里的角度。

图像坐标约定：

```text
+u：图像横轴向右
+v：图像纵轴向下
yaw 箭头：center + (cos(yaw), sin(yaw))
```

因此，在保存的角度图中，正角度在视觉上表现为顺时针方向。这是因为图像坐标的 `v` 轴向下，而不是数学坐标里的 `y` 轴向上。

当前工程的 yaw 来自 `minAreaRect` 旋转外接矩形和仿射规范化方向：

```text
if rect.height < rect.width:
    yaw = -abs(rect.angle)
else:
    yaw = 90 - abs(rect.angle)

if coded_piece.updown:
    yaw += 180 deg
```

严谨理解：

- `minAreaRect` 给出目标的旋转外接矩形。
- 程序选择外接矩形的三个角点，把目标仿射拉正到规范图。
- `yaw` 表示规范图的 `+x` 方向映射回原图后的方向。
- 对 2x3 内码块，如果 `updown=true`，说明该块处在 180 度翻转状态，需要对 yaw 增加 180 度，使内码方向和后续策略姿态一致。
- `12_angle_overview.png` 用红色箭头显示每个目标的 yaw。
- `angle_targets/` 中每张图会同时显示局部原图、规范图、旋转框、抓点、yaw、rect angle 和 updown。

报告里可以这样写：

```text
系统使用旋转外接矩形估计目标的主方向，并通过仿射变换将目标统一到规范坐标系。视觉 yaw 表示规范坐标系 x 轴在原图中的方向。由于图像坐标系以右为 +u、以下为 +v，因此 yaw 箭头在图像中按照 (cos yaw, sin yaw) 绘制。对于带 2x3 内码的方块，程序还根据 updown 标志进行 180 度方向修正，以保证同一物理方块在翻转状态下仍能得到一致的姿态描述。
```

## 10. 注意事项

- 保存素材前先让窗口画面稳定，不要保存第一帧。
- 如果报告要对比参数，先复制当前 `app.yaml` 或保留 `config_snapshot.yaml`。
- 如果 `11_code_decode_overview.png` 为空，说明当前画面没有进入 2x3 内码解码的目标，或者相关目标没有识别成功。
- 标准 35 块场景下，`code_decode_summary.csv` 应该有 25 行数据；如果不是 25，先看 `targets.csv` 的颜色统计，通常说明正方形或长条被比例阈值误分到 coded 类，或者某个 coded 类漏识别。
- 如果 `targets.csv` 里的 `status_code_repaired=true` 很多，说明二值图或内码采样不够稳定，需要回看 `07_final_mask.png` 和 `code_mats/`。
- 如果角度看起来和直觉相反，先确认你是在图像坐标系理解 yaw：图像 `+v` 向下，所以正角度视觉上是顺时针。
- 默认没有 topface 时，最终标注图是 `08_annotated_final.png`；只有 `top_face_refine_green/blue/brown_enabled` 开启且精修成功时，才会额外生成 `08_topface_mask.png` 和 `09_annotated_final.png`。
- 这个程序不会控制机械臂，可以放心用于报告取图。
