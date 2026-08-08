# letbe

`letbe` 是基于 `src/Game` 三版工程重构出的 ROS1 Noetic 工程，目标环境是 Ubuntu 20.04、Gemini 335 彩色相机、xArm6。

核心约束：

- 图片来源只保留 ROS 相机 topic，不再保留离线图片入口。
- 视觉必须识别到 35 个块才允许进入策略。
- 策略沿用旧语义，只输出 34 个放置步骤。
- 完整执行时先移动到 `execution.standby_pose` 拍照确认，确认后直接抓取，不再回零点。
- 不做 Re5 的 34 步逐步补偿，补偿只保留成配置项，默认关闭。
- 配置集中在 `config/app.yaml`，现场调试优先改配置，不改代码。

## 目录结构

- `config/app.yaml`：相机、视觉、标定、执行、xArm service 名称和速度参数。
- `launch/vision_debug.launch`：只跑视觉链路，持续出 raw/mask/annotated 图。
- `launch/capture_frame.launch`：抓取一张 Gemini 335 当前画面。
- `launch/vision_only.launch`：视觉、策略、坐标变换干跑，识别满 35 才输出 34 步计划。
- `launch/full_system.launch`：完整执行链路，包含 `/letbe/move_once`。
- `launch/camera_to_arm_test.launch`：点击图像像素，验证相机到机械臂抓取平面。
- `launch/vision_pick_verify.launch`：跑现有视觉逻辑，批量验证每个真实吸点。
- `launch/tray_to_arm_test.launch`：输入托盘/棋盘局部坐标，验证放置平面。
- `bd/`：CSV 检查、二维标定拟合、Z 平面拟合工具。
- `COMMON_COMMANDS.md`：常用启动、编译、标定、验证命令速查。
- `bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md`：rectified 图 + 正方形中心自动提取 + 小尖尖对点的高精度取料区标定流程。

## 依赖

当前仓库里已经有 `src/xarm_ros`，本包编译依赖其中的 `xarm_msgs`。

Gemini 335 相机本包不直接编译依赖 Orbbec SDK。当前标定和运行统一使用 `image_proc` 输出的 rectified 彩色图，默认是：

```text
/camera/color/image_rect_color
```

相机驱动本身仍发布 `/camera/color/image_raw` 和 `/camera/color/camera_info`。启动相机后还要启动：

```bash
ROS_NAMESPACE=/camera/color rosrun image_proc image_proc
```

## 编译

目录：`/home/lhy/xarm_ws`

```bash
catkin_make
```

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

## 相机启动后的确认

先启动 Gemini 335 的 ROS wrapper。你安装好 Orbbec ROS1 wrapper 后，通常会有一个相机 launch；相机 launch 名称以你安装的 wrapper 为准。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
rostopic list | grep image
```

目录：`/home/lhy/xarm_ws`

```bash
rostopic hz /camera/color/image_raw
rostopic hz /camera/color/image_rect_color
```

目录：`/home/lhy/xarm_ws`

```bash
rqt_image_view /camera/color/image_rect_color
```

如果这里没有 rectified 图，先不要跑 `letbe`，先解决相机驱动、`/camera/color/camera_info` 和 `image_proc`。

## 视觉链路调试

这个节点不要求识别满 35 个，也会出图。调相机、光照、阈值时优先跑它。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe vision_debug.launch
```

调试图默认输出目录：

```text
/home/lhy/xarm_ws/src/letbe/vision_report_images
```

默认只弹一个 annotated 窗口，不连续保存。窗口获得焦点后按一次 `Enter`，会保存 `00_raw` 到 `08_annotated` 的完整视觉流程阶段。

如果你临时想每帧都保存：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe vision_debug.launch save_every_n_frames:=1
```

如果你只想订阅视觉但不弹窗：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe vision_debug.launch show_window:=false
```

## 抓取一张标定图

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe capture_frame.launch output:=/tmp/letbe_debug/calibration_frame.png
```

## 只跑计划，不动机械臂

这个入口会执行完整视觉和策略链，但强制 `dry_run=true`。只有识别满 35 个时，才会输出 34 步计划。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe vision_only.launch
```

## xArm6 驱动启动

xArm ROS 包的 launch 名称取决于你当前 `src/xarm_ros` 版本。先找 xarm6 server launch：

目录：`/home/lhy/xarm_ws`

```bash
find src/xarm_ros -name '*xarm6*server*.launch' -o -name '*xarm6*.launch'
```

启动时把 IP 改成你的机械臂 IP。常见形式类似：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch xarm_bringup xarm6_server.launch robot_ip:=${ROBOT_IP} report_type:=normal
```

确认 xArm 状态 topic：

目录：`/home/lhy/xarm_ws`

```bash
rostopic echo -n 1 /xarm/xarm_states
```

确认直线移动 service 存在：

目录：`/home/lhy/xarm_ws`

```bash
rosservice list | grep /xarm/move_line
```

## 完整执行

确认下面三件事后再跑：

- `vision_debug.launch` 出图正常。
- `vision_only.launch` 能稳定识别到 35 个并输出 34 步。
- `config/app.yaml` 里的 `calibration` 和 Z 模型已经按现场标定回填。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color
```

默认流程会先把机械臂移动到 `execution.standby_pose`，再订阅图像并弹出 `letbe_execution_confirm` 彩色视觉确认窗口。这个窗口只显示 annotated 结果，不显示二值图；关闭窗口，或在窗口里按 `空格` / `Enter` / `q` 后，`planner_node` 才会允许进入 35 块门槛、策略和抓放执行。

如果要直接进入进阶任务，在 `src/letbe/config/app.yaml` 里改：

```yaml
execution:
  task_entry_mode: "advanced"
```

`required` 是默认必选任务入口；必选结束后仍会询问是否进入进阶。`advanced` 会跳过必选，启动后直接输入进阶块数和颜色顺序，然后回零、到拍照位、弹出视觉确认窗口。

如果要跳过人工确认：

```bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color wait_for_vision_window_confirm:=false
```

执行顺序是：

1. `planner_node` 调用 `/xarm/move_line` 先移动到 `execution.standby_pose`。
2. 订阅相机 topic，并显示彩色视觉确认窗口。
3. 关闭窗口后继续使用后续相机帧。
4. 识别到 35 个块。
5. 生成 34 个放置步骤。
6. 保存调试图。
7. 逐步调用 `/letbe/move_once` 抓放。
8. 执行结束后停在最后一次放置后的抬起位，不调用 `/xarm/go_home`。

## 相机到机械臂验证

这个节点默认会先移动到 `execution.standby_pose`，再从相机 topic 抓一帧并冻结。窗口弹出后点击像素点，节点会用 `pick_transform` 计算机器人 XY，用 `pick_z_model` 计算 Z，然后移动机械臂。窗口中按 `r` 会重新抓取并冻结一张新图。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe camera_to_arm_test.launch mvvelo:=120.0 mvacc:=300.0
```

只看坐标和图片，不动机械臂：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe camera_to_arm_test.launch move_enable:=false
```

只移动到目标点上方，不下降到目标 Z：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe camera_to_arm_test.launch descend:=false mvvelo:=120.0 mvacc:=300.0
```

如果你想先绕过 Z 模型，用固定 Z：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe camera_to_arm_test.launch fixed_z_mm:=72.0 mvvelo:=120.0 mvacc:=300.0
```

## 托盘放置坐标验证

这个节点默认会先移动到 `execution.standby_pose`，再根据命令中的 `board_x,board_y`，用 `place_transform` 计算机器人 XY，用 `place_z_model` 计算 Z，然后移动机械臂。

目录：`/home/lhy/xarm_ws`

```bash
source devel/setup.bash
```

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 mvvelo:=120.0 mvacc:=300.0
```

只打印计算结果，不动机械臂：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 move_enable:=false
```

只移动到目标点上方，不下降到目标 Z：

目录：`/home/lhy/xarm_ws`

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=0 board_y:=0 descend:=false mvvelo:=120.0 mvacc:=300.0
```

## 标定建议

推荐标定顺序是：

1. 机械臂运动到标定拍照位姿。
2. 用 `capture_frame.launch` 拍一张固定照片。
3. 在这张照片上用 `bd_pixel_picker` 取像素点。
4. 用 `bd_xarm_get_pose_ros` 读取同一点对应的机械臂位姿。
5. 用 `bd_planar_fit` 拟合 XY。
6. 用 `bd_height_fit` 拟合 Z。
7. 用 `camera_to_arm_test.launch` 在同一张定格照片思路下验证。

`calibration/pick_transform` 负责：

```text
图像像素 (u, v) -> 机械臂抓取平面 (x, y)
```

`calibration/place_transform` 负责：

```text
托盘局部坐标 (x, y) -> 机械臂放置平面 (x, y)
```

`move_service/pick_z_model` 和 `move_service/place_z_model` 负责：

```text
plane: z = a*x + b*y + c
quadratic: z = a*x*x + b*y*y + c*x*y + d*x + e*y + f
```

先做 XY，再做 Z。不要用 Z 去补 XY 问题。

详细命令和 CSV 说明统一维护在：

```text
src/letbe/bd/README.md
```

这份 `bd` 文档使用 `runtime/bd1`、`runtime/bd2` 这样的留存目录组织数据，并说明 `frames/`、`pick_pairs.csv`、`place_pairs.csv`、XY 拟合和 Z 拟合的区别。
