# Raw 图标定精简流程

目标：先不用 `image_proc` 去畸变，直接用 `/camera/color/image_raw` 的像素做 `pick_transform`。你可以在奥比中光上位机里放大看像素坐标，然后手动填 CSV。

## 1. 必须统一的东西

raw 标定和 raw 运行必须全程一致：

```text
图像 topic: /camera/color/image_raw
分辨率: 1280x720
mirror/flip/rotation: 和正式运行完全一致
相机位置: 不动
取料区域: 不动
像素原点: 左上角，u 向右，v 向下
```

不要把 raw 像素填到 rectified 标定里，也不要用 rectified 的 `pick_transform` 去跑 raw 图。raw 和 rectified 是两套不同像素坐标系。

## 2. 相机启动

如果用 ROS 取 raw 图，启动相机即可，不需要启动 `image_proc`：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch orbbec_camera gemini_330_series.launch \
  color_width:=1280 \
  color_height:=720 \
  color_fps:=30 \
  color_mirror:=false \
  color_flip:=false \
  color_powerline_freq:=50hz \
  enable_color_auto_exposure:=false \
  color_exposure:=20 \
  color_gain:=20 \
  enable_color_auto_white_balance:=true
```

检查 raw 图：

```bash
rostopic hz /camera/color/image_raw
rqt_image_view /camera/color/image_raw
```

如果奥比中光上位机独占相机，不能和 ROS 相机驱动同时打开，就先用上位机记录像素，关掉上位机后再启动 ROS 记录机械臂位姿。期间不要移动相机、方块或标定点。

## 3. 建 raw 标定文件

```bash
cd /home/lhy/xarm_ws
mkdir -p src/letbe/bd/runtime/bd_raw/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd_raw/pick_pairs.csv
```

可选：用 ROS 保存一张 raw 图留档：

```bash
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_raw \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_raw/frames/pick_raw.png
```

## 4. 手动填像素

在奥比中光上位机里放大查看 raw 彩色图，记录每个标定点的原始像素坐标：

```text
pixel_x = u
pixel_y = v
```

然后编辑 CSV：

```bash
nano src/letbe/bd/runtime/bd_raw/pick_pairs.csv
```

示例：

```csv
label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw
p01,512,338,,,,,,
p02,740,335,,,,,,
```

注意：上位机如果显示的是缩放后的显示坐标，不是原始 1280x720 像素坐标，就不能直接填。必须填原始图像坐标。

## 5. 记录机械臂点

启动 xArm 驱动，把吸盘中心移动到同一个物理标定点，记录位姿：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd_raw/pick_pairs.csv
```

对 `p02`、`p03` ... 重复。每个 label 的像素点和机器人点必须是同一个物理点。

## 6. 拟合 raw 的变换

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_raw/pick_pairs.csv
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_raw/pick_pairs.csv \
  --model homography \
  --transform-name pick_transform
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd_raw/pick_pairs.csv \
  --fit-model plane \
  --model-name pick_z_model
```

把输出的 `pick_transform` 和 `pick_z_model` 回填到 `config/app.yaml`。这是 raw 专用结果。

## 7. raw 验证和运行

验证 XY 时强制使用 raw：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_raw \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

视觉调试也强制 raw：

```bash
roslaunch letbe vision_debug.launch \
  image_topic:=/camera/color/image_raw \
  show_window:=true \
  save_every_n_frames:=1
```

正式运行如果继续用 raw，也必须覆盖 topic：

```bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_raw
```

如果以后切回 `/camera/color/image_rect_color`，必须重新使用 rectified 图对应的 `pick_transform`。
