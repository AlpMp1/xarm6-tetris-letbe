# letbe bd 标定说明

本目录用于生成 `config/app.yaml` 里的四组标定参数：

```text
calibration.pick_transform   相机像素 -> 取料区机器人 XY
calibration.place_transform  棋盘局部坐标 -> 放置区机器人 XY
move_service.pick_z_model    取料区机器人 XY -> 取料最终 Z
move_service.place_z_model   放置区机器人 XY -> 放置最终 Z
```

当前推荐的取料区高精度流程是：

```text
src/letbe/bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md
```

如果只是复制常用启动、编译、调试命令，优先看：

```text
src/letbe/COMMON_COMMANDS.md
```

如果要测试正方形、长条、L 的稳定抓放参考点模式，看：

```text
src/letbe/bd/STABLE_REFERENCE_POINTS.md
```

推荐每次标定都新建一个留存目录：

```text
src/letbe/bd/runtime/bd1/
  frames/
  pick_pairs.csv
  place_pairs.csv
```

`frames/` 只用于保存本次标定用的图片和截图，例如 `pick_frame.png`。程序不强制需要它，但强烈建议保留，方便以后回看当时的相机画面、点位和光照。

## 0. 重标前先固定相机输入

当前标定默认使用 rectified 彩色图：

```text
/camera/color/image_rect_color
```

先按下面文档启动相机、固定曝光/增益、启动 `image_proc`：

```text
src/letbe/bd/CAMERA_RECTIFIED_SETUP.md
```

至少确认这三个命令正常：

```bash
rostopic hz /camera/color/image_raw
rostopic hz /camera/color/image_rect_color
rqt_image_view /camera/color/image_rect_color
```

注意：

```text
1. capture_frame、vision_debug、camera_to_arm_test、full_system 现在默认都用 /camera/color/image_rect_color。
2. 如果 image_proc 没启动，这些节点会等不到图。
3. 一旦换了 raw/rectified、分辨率、mirror、flip、rotation、相机位置，pick_transform 必须重标。
4. 曝光/增益轻微变化通常不改变几何，但会影响视觉分割；标定和正式运行建议保持一致。
```

## 1. 新建标定目录

目录：`/home/lhy/xarm_ws`

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
mkdir -p src/letbe/bd/runtime/bd1/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd1/pick_pairs.csv
cp src/letbe/bd/templates/place_pairs_template.csv src/letbe/bd/runtime/bd1/place_pairs.csv
```

下一次重新标定时，把 `bd1` 换成 `bd2`，不要覆盖旧数据：

```bash
cd /home/lhy/xarm_ws
mkdir -p src/letbe/bd/runtime/bd2/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd2/pick_pairs.csv
cp src/letbe/bd/templates/place_pairs_template.csv src/letbe/bd/runtime/bd2/place_pairs.csv
```

## 2. CSV 字段

两份 CSV 表头相同：

```text
label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw
```

含义：

```text
pick_pairs.csv:
  pixel_x,pixel_y = 定格图上的像素坐标
  robot_x,robot_y = 同一个取料点对应的机器人 XY
  robot_z         = 取料最终接触高度

place_pairs.csv:
  pixel_x,pixel_y = 棋盘/托盘局部坐标，不是相机像素
  robot_x,robot_y = 同一个棋盘点对应的机器人 XY
  robot_z         = 放置最终接触高度
```

工具按 `label` 更新同一行。例如先用 `bd_pixel_picker --label p01` 写像素，再用 `bd_xarm_get_pose_ros --label p01` 写机器人位姿，最后会合并到同一行 `p01`。

## 3. 取料区 XY 标定：pick_transform

目标：

```text
相机像素 (u, v) -> 机器人取料 XY (x, y)
```

### 3.1 抓取料区定格图

先启动 Gemini335 ROS 驱动和 `image_proc`，确认 `/camera/color/image_rect_color` 有图。然后：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd1/frames/pick_frame.png
```

标定期间不要移动相机、取料板、棋盘，也不要改变分辨率、镜像、翻转、旋转或图像 topic。

### 3.2 自动提取正方形中心像素（推荐）

如果使用橙色正方形标定块，优先用自动中心工具。它复用正式视觉的二值化链路：

```text
kmeans -> gray -> OTSU -> invert -> erode -> TargetDetector ORANGE -> HSV 顶面精修 -> top-face center
```

这一步不会启动相机、不会控制机械臂，只读取已经保存好的图片。

详细调试流程：

```text
src/letbe/bd/TOP_FACE_CENTER_DEBUG.md
```

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame.png \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 9 \
  --debug-output src/letbe/bd/runtime/bd1/frames/square_centers_debug.png \
  --mask-output src/letbe/bd/runtime/bd1/frames/formal_mask.png \
  --top-mask-output src/letbe/bd/runtime/bd1/frames/topface_mask.png
```

检查标准：

```text
红色十字：写入 CSV 的正方形顶面中心
深绿色框：正式视觉识别到的 ORANGE 粗框，可能包含侧边
青色框：HSV 精修出的顶面框
紫色小圆：现有工程 ORANGE 原抓点，只用于对比，不写 CSV
formal_mask：应和 vision_debug 的 mask 逻辑一致
topface_mask：应只剩方块顶面，尽量不含侧边
```

如果只摆了 5 个方块，第一张：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame_01.png \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --center-mode top-face \
  --start-index 1 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd1/frames/debug_01.png \
  --mask-output src/letbe/bd/runtime/bd1/frames/formal_mask_01.png \
  --top-mask-output src/letbe/bd/runtime/bd1/frames/topface_mask_01.png
```

第二张从 `p06` 继续：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame_02.png \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --center-mode top-face \
  --start-label p06 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd1/frames/debug_02.png \
  --mask-output src/letbe/bd/runtime/bd1/frames/formal_mask_02.png \
  --top-mask-output src/letbe/bd/runtime/bd1/frames/topface_mask_02.png
```

如果 topface_mask 仍然含侧边，优先收紧 V 亮度：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame_01.png \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --top-v-percentile 50 \
  --top-v-offset 0 \
  --top-area-ratio-max 0.90 \
  --debug-output src/letbe/bd/runtime/bd1/frames/debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd1/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd1/frames/topface_mask_tuned.png
```

如果 formal_mask 漏检或多检，优先看 formal_mask，再调：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame_01.png \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --erode-size 1 \
  --min-area 1500 \
  --max-area 22000 \
  --ratio-min 0.65 \
  --ratio-max 1.35 \
  --debug-output src/letbe/bd/runtime/bd1/frames/debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd1/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd1/frames/topface_mask_tuned.png
```

### 3.2b 手动点击像素点（备用）

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_pixel_picker \
  --image src/letbe/bd/runtime/bd1/frames/pick_frame.png \
  --label p01 \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv
```

窗口里左键点击 `p01` 点。对 `p02`、`p03` ... 重复执行。

建议：

```text
最低：9 点，覆盖四角、边缘和中心
推荐：16 点或 25 点，尤其你之前已经发现边缘更差
点位：尽量覆盖真实取料区域，不要只放中间
```

### 3.3 记录同一点的机器人位姿

启动 xArm 驱动，把 TCP/吸盘中心移动到 `p01` 对应的真实取料点，然后执行：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd1/pick_pairs.csv
```

对所有点重复执行，`label` 必须和像素点一致。

### 3.4 检查并拟合 pick_transform

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd1/pick_pairs.csv
```

有效点确认后优先拟合 homography：

```bash
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --model homography \
  --transform-name pick_transform
```

也可以对比 affine：

```bash
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --model affine \
  --transform-name pick_transform
```

选择时不要只看训练误差；回填后必须用 `camera_to_arm_test.launch` 独立验证中心和边缘点。

把输出中 `yaml_snippet_begin` 和 `yaml_snippet_end` 之间的 `pick_transform` 片段回填到 `config/app.yaml`。

## 4. 放置区 XY 标定：place_transform

目标：

```text
棋盘局部坐标 (board_x, board_y) -> 机器人放置 XY (x, y)
```

`place_pairs.csv` 的 `pixel_x,pixel_y` 在这里不是像素，而是棋盘/托盘局部坐标。先手工编辑：

```bash
cd /home/lhy/xarm_ws
nano src/letbe/bd/runtime/bd1/place_pairs.csv
```

示例：

```text
label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw
p01,0,0,,,,,,
p02,5,0,,,,,,
p03,10,0,,,,,,
p04,0,5,,,,,,
p05,5,5,,,,,,
p06,10,5,,,,,,
p07,0,10,,,,,,
p08,5,10,,,,,,
p09,10,10,,,,,,
```

这里的局部坐标必须和策略输出的 `board_x,board_y` 是同一套坐标。

然后逐点移动 TCP/吸盘中心到实际棋盘点，记录位姿：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd1/place_pairs.csv
```

对所有点重复。检查并优先拟合 homography：

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd1/place_pairs.csv
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd1/place_pairs.csv \
  --model homography \
  --transform-name place_transform
```

如果托盘/棋盘本身规则且没有明显非线性，也可以对比 affine：

```bash
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd1/place_pairs.csv \
  --model affine \
  --transform-name place_transform
```

把输出的 `place_transform` 片段回填到 `config/app.yaml`。

## 5. Z 轴标定

Z 标定不是相机标定。它只拟合：

```text
robot_z = f(robot_x, robot_y)
```

两种模型：

```text
plane      z = a*x + b*y + c
quadratic  z = a*x*x + b*y*y + c*x*y + d*x + e*y + f
```

初期优先用 `plane`。`quadratic` 至少需要 6 个有效点，现场建议 12 点以上，否则容易过拟合。

`pick_z_model` 和 `place_z_model` 分开：

```text
pick_z_model  = 吸盘取料时刚接触方块/积木表面的最终 Z
place_z_model = 放置时刚到目标放置高度的最终 Z
```

如果你在采 XY 点时，`robot_z` 只是悬空高度，那么这份 CSV 只能拟合 XY，不能拟合 Z。要拟合 Z，必须让 TCP/吸盘中心低速下降到最终接触高度后再记录位姿。不要硬怼桌面或方块，要低速轻触、可重复。

### 5.1 拟合 pick_z_model

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --model-name pick_z_model \
  --fit-model plane
```

点数足够时对比二次模型：

```bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd1/pick_pairs.csv \
  --model-name pick_z_model \
  --fit-model quadratic
```

### 5.2 拟合 place_z_model

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd1/place_pairs.csv \
  --model-name place_z_model \
  --fit-model plane
```

点数足够时对比二次模型：

```bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd1/place_pairs.csv \
  --model-name place_z_model \
  --fit-model quadratic
```

选择模型时优先看：

```text
leave_one_out_rms_mm
training_max_mm
```

如果 `quadratic` 的训练误差更低，但 `leave_one_out_rms_mm` 更高，说明过拟合，先用 `plane`。

## 6. 验证

验证前确认：

```text
1. xArm ROS 驱动已启动，/xarm/move_line 可用
2. 相机验证时 /camera/color/image_rect_color 可用
3. config/app.yaml 里的 standby_pose、pick/place transform、Z model 已回填
```

### 6.1 相机像素 -> 机械臂验证

运行后流程：

```text
1. 机械臂先移动到 execution.standby_pose
2. 节点订阅相机并冻结一张图
3. 图片窗口弹出
4. 鼠标点击像素点
5. 节点用 pick_transform 计算机器人 XY
6. 节点用 pick_z_model 计算 Z
7. 机械臂移动到该点
```

默认会真实运动，速度可在命令中调：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  mvvelo:=120.0 \
  mvacc:=300.0
```

如果只想看坐标和图片，不动机械臂：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  move_enable:=false
```

如果只移动到目标点上方，不下降到 Z 模型给出的最终高度：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=120.0 \
  mvacc:=300.0
```

默认 Z 来自 `move_service.pick_z_model`。临时绕过 Z 模型可用固定 Z：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  fixed_z_mm:=72.0 \
  mvvelo:=120.0 \
  mvacc:=300.0
```

### 6.2 托盘/棋盘坐标 -> 机械臂验证

运行后流程：

```text
1. 机械臂先移动到 execution.standby_pose
2. 命令参数输入棋盘/托盘局部坐标 board_x, board_y
3. 节点用 place_transform 计算机器人 XY
4. 节点用 place_z_model 计算 Z
5. 机械臂移动到该点
```

默认会真实运动，速度可在命令中调：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 mvvelo:=120.0 mvacc:=300.0
```

如果只想打印计算结果，不动机械臂：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 move_enable:=false
```

如果只移动到目标点上方，不下降到 Z 模型给出的最终高度：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 descend:=false mvvelo:=120.0 mvacc:=300.0
```

默认 Z 来自 `move_service.place_z_model`。临时绕过 Z 模型可用固定 Z：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 fixed_z_mm:=82.0 mvvelo:=120.0 mvacc:=300.0
```
