# 重标前相机与 rectified 图像准备

目标：在重新标定前固定相机输入，统一使用 `/camera/color/image_rect_color`，避免后面标定图和运行图不一致。

当前约定：

```text
图像 topic: /camera/color/image_rect_color
color_width: 1280
color_height: 720
color_fps: 30
color_mirror: false
color_flip: false
enable_color_auto_exposure: false
color_exposure: 20
color_gain: 20
enable_color_auto_white_balance: true
```

只要改了分辨率、mirror、flip、rotation、图像 topic，相机到机械臂的 XY 标定就要重做。

## 1. 终端 1：启动相机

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

这个终端保持运行，不要关。

检查原始彩色图是否有数据：

```bash
rostopic hz /camera/color/image_raw
```

看原始图：

```bash
rqt_image_view /camera/color/image_raw
```

## 2. 终端 2：启动 rectified 图像

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
ROS_NAMESPACE=/camera/color rosrun image_proc image_proc
```

这个终端正常情况下可能没有持续输出，只要不报错就保持运行。

检查 rectified topic：

```bash
rostopic list | grep /camera/color/image_rect
```

应该看到至少一个：

```text
/camera/color/image_rect
/camera/color/image_rect_color
```

检查 rectified 图像频率：

```bash
rostopic hz /camera/color/image_rect_color
```

看 rectified 图：

```bash
rqt_image_view /camera/color/image_rect_color
```

如果 `image_rect_color` 没图，再看：

```bash
rqt_image_view /camera/color/image_rect
```

## 3. 终端 3：确认 letbe 使用 rectified 图

如果 `config/app.yaml` 已经写成：

```yaml
camera:
  color_image_topic: "/camera/color/image_rect_color"
```

直接运行：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_debug.launch show_window:=true save_every_n_frames:=15
```

如果不确定配置文件是否正确，显式指定 topic：

```bash
roslaunch letbe vision_debug.launch \
  image_topic:=/camera/color/image_rect_color \
  show_window:=true \
  save_every_n_frames:=15
```

调试图默认保存到：

```text
/tmp/letbe_debug
```

确认内容：

```text
1. 窗口里是 rectified 图，不是 raw 图。
2. 画面方向正确，没有左右镜像错误。
3. 方块边缘清楚，没有明显过曝。
4. 边缘区域没有明显弯曲。
5. 识别白点落在合理抓点附近。
```

## 4. 正式重标时也必须用 rectified 图

拍取料区标定图：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
mkdir -p src/letbe/bd/runtime/bd_new/frames
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_new/frames/pick_frame.png
```

后续 `bd_pixel_picker` 必须点击这张 rectified 图：

```bash
rosrun letbe bd_pixel_picker \
  --image src/letbe/bd/runtime/bd_new/frames/pick_frame.png \
  --label p01 \
  --append src/letbe/bd/runtime/bd_new/pick_pairs.csv
```

验证取料 XY 时也用 rectified 图：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

## 5. 常见问题

### image_proc 终端空白

正常。另开终端检查：

```bash
rostopic list | grep /camera/color/image_rect
```

### 没有 rectified topic

先确认相机有这两个 topic：

```bash
rostopic list | grep /camera/color
```

必须至少有：

```text
/camera/color/image_raw
/camera/color/camera_info
```

如果没有 `/camera/color/camera_info`，`image_proc` 不能生成 rectified 图。

### 画面太暗或太亮

只改相机启动命令里的：

```text
color_exposure
color_gain
```

改完后需要重启相机、重启 `image_proc`，并且后续标定要使用新的相机参数。

### 改了 topic 或相机几何参数

以下任意一项改变后，必须重新做 `pick_transform`：

```text
image_raw -> image_rect_color
分辨率
mirror
flip
rotation
相机位置
取料区位置
```

曝光和增益轻微变化通常不改变几何标定，但会影响视觉分割；为了稳定，标定和比赛运行最好保持一致。
