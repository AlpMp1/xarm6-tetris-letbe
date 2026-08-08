# 常用命令速查

所有命令默认在 Ubuntu 20.04 + ROS Noetic + `/home/lhy/xarm_ws` 下执行。

## 0. 每个新终端先执行

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
```

## 1. 编译

改了这些文件需要重新编译：

```text
*.cpp
*.h
CMakeLists.txt
srv/*.srv
```

只编译 letbe：

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
source devel/setup.bash
```

只改这些通常不用编译，重启对应节点即可：

```text
config/*.yaml
launch/*.launch
bd/*.csv
*.md
```

## 1.1 启动标定调试界面

```bash
cd /home/lhy/xarm_ws
catkin_make --pkg letbe
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

默认本机地址：

```text
http://localhost:8088
```

界面内可直接完成相机曝光/增益启动、rectified 启动、xArm IP 启动、
回到拍照姿态、取料/放置独立目录创建、放置区默认九点生成、自动拟合和写入矩阵。
下面的分步命令仍保留作排障或单独验证使用。

## 1.2 启动正式运行前端

运行前端和标定前端由同一个 `calibration_ui.launch` 提供：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

打开：

```text
http://localhost:8088/run.html
```

这里可以启动相机、启动 `/camera/color/image_rect_color` 去畸变图、按界面 IP 启动 xArm、
回到拍照位姿、修改 `config/app.yaml` 里的运行参数，然后分别启动必选任务或进阶任务。
点击运行后仍然会弹出原来的 `letbe_execution_confirm` 视觉确认窗口；前端不替代这个确认窗口。

`http://localhost:8088/run.html` 可以编辑并保存曝光、增益和 `vision.top_face_refine`
下全部嵌套 HSV 顶面参数。保存后的相机曝光/增益需要重启相机才会生效。
现场逐轮摆放方块时保持这个页面打开，通过实时图像检查每一块是否都完整、无遮挡地进入画面。

## 2. 启动相机

固定分辨率、曝光、增益：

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
  color_exposure:=15 \
  color_gain:=15 \
  enable_color_auto_white_balance:=true
```

检查 raw 图：

```bash
rostopic hz /camera/color/image_raw
rqt_image_view /camera/color/image_raw
```

## 3. 启动 rectified 图

另开终端：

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

`image_proc` 终端没有输出是正常的，只要不退出、不报错即可。

## 4. 启动 xArm

另开终端：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch xarm_bringup xarm6_server.launch robot_ip:=${ROBOT_IP} report_type:=normal
```

检查状态：

```bash
rostopic echo -n 1 /xarm/xarm_states
rosservice list | grep /xarm/move_line
```

## 5. 高精度取料区标定

推荐流程详见：

```text
src/letbe/bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md
```

创建目录：

```bash
cd /home/lhy/xarm_ws
mkdir -p src/letbe/bd/runtime/bd_rect/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd_rect/pick_pairs.csv
```

拍 rectified 图：

```bash
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/pick_rect.png
```

自动提取橙色正方形中心：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 16 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/square_centers_debug.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask.png
```

这个工具复用正式视觉二值化，并默认用 `top-face` HSV 精修去掉侧边。详细调试见：

```text
src/letbe/bd/TOP_FACE_CENTER_DEBUG.md
```

如果只拍了 5 个点：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --start-index 1 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/debug_01.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

第二张继续从 `p06` 写：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_02.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --start-label p06 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/debug_02.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_02.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_02.png
```

如果顶面 mask 仍然把侧边选进去，先收紧 V 亮度：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --top-v-percentile 50 \
  --top-v-offset 0 \
  --top-area-ratio-max 0.90 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

如果 formal mask 漏检/多检，优先调面积、腐蚀和比例：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --erode-size 1 \
  --min-area 1500 \
  --max-area 22000 \
  --ratio-min 0.65 \
  --ratio-max 1.35 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

记录机械臂位姿：

```bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv
```

拟合 XY：

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --model homography \
  --transform-name pick_transform
```

## 6. 验证取料 XY

点击图验证：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

直接验证指定像素：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  pixel_u:=303 \
  pixel_v:=85 \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

低速接触验证：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=true \
  mvvelo:=40.0 \
  mvacc:=100.0
```

## 7. 视觉调试

只弹一个 annotated 窗口，不连续保存。窗口获得焦点后按一次 `Enter`，保存当前帧完整视觉报告图：

```bash
roslaunch letbe vision_debug.launch \
  image_topic:=/camera/color/image_rect_color
```

保存图位置：

```text
/tmp/letbe_debug/<时间戳目录>/
```

保存阶段：

```text
00_raw.png, 01_working.png, 02_preprocessed_kmeans.png, 03_gray.png,
04_otsu_binary.png, 05_inverted.png, 06_final_mask.png, 07_topface.png, 08_annotated.png
```

`07_topface.png` 是七种受管颜色的 HSV 顶面精修 mask。正式粗二值识别和用户内码参数仍是独立入口；顶面参数统一位于 `src/letbe/config/app.yaml` 的嵌套配置：

```yaml
vision:
  top_face_refine:
    enabled: true
    required: true
    # 其余 HSV、形态学和验收阈值见 app.yaml；也可在 run.html 中编辑保存。
```

`08_annotated.png` 和实时标注图的含义：粗识别框为橙色，精修成功框为青色，最终抓点为红色；精修失败框为红色，并显示 `TF_FAIL:<failure-code>`。常见失败码按阶段分为：

```text
输入/ROI：INVALID_INPUT、ROI_CLIPPED
候选/HSV：CANDIDATE_TOO_SMALL、HSV_PEAK_TOO_SMALL、HSV_MASK_EMPTY
连通域/几何：MULTIPLE_COMPONENTS、AREA_RATIO_INVALID、SHAPE_RATIO_INVALID、CENTER_SHIFT_INVALID
内码复核：CODE_DECODE_FAILED、CODE_MISMATCH
状态：NOT_ATTEMPTED、DISABLED
```

任一方块精修失败或帧不完整时，`execution_ready=false`，系统清空执行命令并阻止机械臂执行；即使目标计数已经达到 35，也不会用粗框静默继续。应根据 `TF_FAIL:<failure-code>` 调整摆放、光照或嵌套参数，然后重新采帧确认。

Task 8 规划的历史数据回放命令：

```bash
source devel/setup.bash
roslaunch letbe vision_top_face_replay.launch \
  input_root:=/home/lhy/xarm_ws/src/letbe/vision_report/assets \
  output_root:=/tmp/letbe_top_face_replay
```

在 dry-run 验收通过前，严禁禁用正式安全门禁：不要把 `top_face_refine.enabled` 或 `top_face_refine.required` 设为 `false`，也不要绕过 `execution_ready` 检查。

## 8. 批量验证现有视觉吸点

这会跑当前工程真实视觉逻辑，提取每个 `target.pick_point`，再转换成机器人点。默认只悬停到吸点上方，不开吸盘、不放置。

```bash
roslaunch letbe vision_pick_verify.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=120.0 \
  mvacc:=300.0
```

限制只验证前 5 个：

```bash
roslaunch letbe vision_pick_verify.launch \
  image_topic:=/camera/color/image_rect_color \
  max_targets:=5 \
  descend:=false
```

低速逐个下探接触：

```bash
roslaunch letbe vision_pick_verify.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=true \
  mvvelo:=200.0 \
  mvacc:=500.0 \
  pause_between_points_sec:=0.8
```

debug 图：

```text
/tmp/letbe_debug/vision_pick_verify.png
```

## 9. 只跑视觉计划

不执行机械臂，只看识别、策略和坐标输出：

```bash
roslaunch letbe vision_only.launch image_topic:=/camera/color/image_rect_color
```

## 10. 托盘九点标定

详细流程见：

```text
src/letbe/bd/HIGH_PRECISION_RECTIFIED_CALIBRATION.md
```

新建托盘标定 CSV：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
cp src/letbe/bd/templates/place_pairs_template.csv src/letbe/bd/runtime/bd_rect/place_pairs.csv
nano src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

填入九个托盘局部坐标：

```csv
label,pixel_x,pixel_y,robot_x,robot_y,robot_z,robot_roll,robot_pitch,robot_yaw
p01,0,0,,,,,,
p02,0,4,,,,,,
p03,0,9,,,,,,
p04,7,0,,,,,,
p05,7,4,,,,,,
p06,7,9,,,,,,
p07,13,0,,,,,,
p08,13,4,,,,,,
p09,13,9,,,,,,
```

逐点用小尖尖对准后记录：

```bash
rosrun letbe bd_xarm_get_pose_ros --label p01 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

拟合并对比：

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_planar_fit --input src/letbe/bd/runtime/bd_rect/place_pairs.csv --model affine --transform-name place_transform
rosrun letbe bd_planar_fit --input src/letbe/bd/runtime/bd_rect/place_pairs.csv --model homography --transform-name place_transform
```

验证托盘点：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=7 board_y:=4 descend:=false mvvelo:=80.0 mvacc:=200.0
```

## 11. 正式运行

确认配置、标定、Z 和视觉都稳定后，优先用正式运行前端：

```text
http://localhost:8088/run.html
```

前端会把界面里的参数先写入 `src/letbe/config/app.yaml`，再启动必选任务或进阶任务。
点击运行后仍然弹出 `letbe_execution_confirm` 彩色视觉确认窗口。

命令行保底方式：

```bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color
```

默认会先移动到 `execution.standby_pose` 拍照位，再弹出 `letbe_execution_confirm` 彩色视觉确认窗口，不显示二值图。等窗口里识别稳定后，关闭这个窗口，或在窗口里按 `空格` / `Enter` / `q`，程序才会继续进入抓取执行。

命令行进阶入口仍可通过配置文件或 launch 参数指定：

```yaml
execution:
  task_entry_mode: "advanced"
  advanced_expected_total: 8
  advanced_color_order: ["RED", "BROWN", "YELLOW", "PURPLE", "GREEN", "BLUE", "ORANGE"]
```

颜色顺序是颜色优先级，建议覆盖现场可能出现的颜色；数量由 `advanced_expected_total` 控制。

必选任务某一步放偏时，在 `src/letbe/config/app.yaml` 里改：

```yaml
execution:
  required_step_place_compensation:
    - {step: 1, x_mm: 0.0, y_mm: 0.0, yaw_deg: 0.0}
```

对应关系：日志 `step=1` 改配置 `step: 1`，日志 `step=34` 改配置 `step: 34`。`x_mm/y_mm` 是机械臂坐标系毫米补偿；`yaw_deg` 是放置角度补偿，逆时针为正。

如果临时不想弹确认窗口：

```bash
roslaunch letbe full_system.launch \
  image_topic:=/camera/color/image_rect_color \
  wait_for_vision_window_confirm:=false
```

## 12. raw 图临时流程

如果暂时不用去畸变，按这个文档走：

```text
src/letbe/bd/RAW_IMAGE_CALIBRATION.md
```

raw 验证命令：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_raw \
  descend:=false
```
