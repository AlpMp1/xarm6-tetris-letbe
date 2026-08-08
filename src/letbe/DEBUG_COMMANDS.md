# letbe 调试命令速查

目标：从零启动相机、xArm、letbe 调试节点，验证取料 XY、放置 XY、Z 和视觉识别。

## 0. 每个新终端先执行

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
```

如果刚改过 C++ 代码，先编译：

```bash
catkin_make
source devel/setup.bash
```

## 1. 需要常驻的终端

### 终端 1：启动 Gemini 335 相机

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

验证原始图像 topic：

```bash
rostopic hz /camera/color/image_raw
```

看原始图：

```bash
rqt_image_view /camera/color/image_raw
```

### 终端 2：启动 rectified 图像

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
ROS_NAMESPACE=/camera/color rosrun image_proc image_proc
```

检查 rectified 图：

```bash
rostopic hz /camera/color/image_rect_color
rqt_image_view /camera/color/image_rect_color
```

当前 letbe 默认图像 topic 是：

```text
/camera/color/image_rect_color
```

### 终端 3：启动 xArm6 service server

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch xarm_bringup xarm6_server.launch robot_ip:=${ROBOT_IP} report_type:=normal
```

验证机械臂状态：

```bash
rostopic echo -n 1 /xarm/xarm_states
```

验证 xArm service：

```bash
rosservice list | grep /xarm/move
```

## 2. 只看视觉，不动机械臂

### 手动保存视觉报告图

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_debug.launch
```

调试图默认在：

```text
/home/lhy/xarm_ws/src/letbe/vision_report_images
```

默认只弹一个 annotated 窗口，不连续保存。窗口获得焦点后按一次 `Enter`，会保存：
`00_raw`、`01_working`、`02_preprocessed_kmeans`、`03_gray`、`04_otsu_binary`、`05_inverted`、`06_final_mask`、`07_topface`、`08_annotated`。

如果临时确实想连续保存：

```bash
roslaunch letbe vision_debug.launch save_every_n_frames:=15
```

### 跑完整视觉规划，但不执行

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_only.launch
```

用途：看是否识别到 35 个块、策略是否生成 34 步、日志里的 `pick_mm/place_mm/yaw` 是否明显异常。

## 3. 验证取料区：像素点 -> 机器人 XY

先不动机械臂，只看点击像素后算出的机器人坐标：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe camera_to_arm_test.launch move_enable:=false
```

安全验证：机械臂只到目标点上方，不下降接触：

```bash
roslaunch letbe camera_to_arm_test.launch descend:=false mvvelo:=80.0 mvacc:=200.0
```

确认上方点没问题后，再低速下降到 Z 模型给出的最终高度：

```bash
roslaunch letbe camera_to_arm_test.launch descend:=true mvvelo:=60.0 mvacc:=150.0
```

如果要临时绕过 Z 模型，用固定 Z：

```bash
roslaunch letbe camera_to_arm_test.launch fixed_z_mm:=72.0 descend:=true mvvelo:=60.0 mvacc:=150.0
```

记录重点：

```text
中心点准不准
四角/边缘偏多少
偏差方向是否有规律
是否某些颜色/形状的视觉白点本身就不理想
```

## 4. 验证放置区：棋盘坐标 -> 机器人 XY

先只打印坐标，不动机械臂：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 move_enable:=false
```

安全验证：只到目标点上方，不下降：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 descend:=false mvvelo:=80.0 mvacc:=200.0
```

确认上方点没问题后，再低速下降：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 descend:=true mvvelo:=60.0 mvacc:=150.0
```

换点时只改 `board_x/board_y`，例如：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=5 board_y:=5 descend:=false mvvelo:=80.0 mvacc:=200.0
```

记录重点：

```text
棋盘中心准不准
四角/边缘偏多少
偏差是否随 board_x/board_y 有规律
空载准但带块不准时，优先查抓取、Z、释放和 yaw
```

## 5. 验证 Z

查看当前 TCP 位姿：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
rosrun letbe bd_xarm_get_pose_ros
```

建议取料区和放置区都测 9 点：

```text
中心
四角
四边中点
```

每个点低速下降到“刚好接触”，记录 `pose[2]`。如果边缘和中心差几毫米，必须重新拟合 `pick_z_model/place_z_model`。

## 6. 运行完整抓放

只有在视觉、取料 XY、放置 XY、Z 都单独确认后再运行：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color
```

默认会先移动到 `execution.standby_pose` 拍照位，再弹出 `letbe_execution_confirm` 彩色视觉确认窗口；关闭窗口，或在窗口里按 `空格` / `Enter` / `q` 后才继续执行抓放。若需要跳过：

```bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color wait_for_vision_window_confirm:=false
```

完整运行前检查：

```text
app.yaml 已写入本次标定参数
相机 topic 正确
xArm 状态无 error/warn
吸盘 IO 编号正确
工作区无障碍物
```

## 7. 常用排错命令

查看 topic：

```bash
rostopic list
```

查看 service：

```bash
rosservice list
```

查看 xArm 当前 TCP 和 offset：

```bash
rostopic echo -n 1 /xarm/xarm_states
```

手动 go home：

```bash
rosservice call /xarm/go_home "mvvelo: 0.35
mvacc: 1000.0
mvtime: 0.0
mvradii: 0.0
pose: []"
```

## 8. 调试顺序

```text
1. 相机有图
2. xArm 有状态
3. vision_debug 看识别和白点
4. camera_to_arm_test 测取料 XY，默认使用 /camera/color/image_rect_color
5. tray_to_arm_test 测放置 XY
6. 手动测 Z
7. 单块抓起后暂停观察是否吸偏
8. 最后 full_system
```

不要一上来直接跑完整 34 步。完整系统出错时，很难判断是视觉、XY、Z、吸盘、yaw 还是释放造成的。
