# 高精度取料区标定流程

目标：把取料区 `pixel -> robot XY` 的误差源拆开处理。

```text
rectified 图像              减少边缘几何畸变和 raw/rectified 混用风险
自动提取橙色正方形中心像素   减少人工点像素误差
小尖尖/中心针对准对角线交点  减少圆形吸盘机械端对点误差
吸盘 Z 单独测               避免把小尖尖高度当成吸盘抓取高度
```

## 0. 重要原则

全程统一使用：

```text
/camera/color/image_rect_color
```

以下任意一项改变后，必须重新标定 `pick_transform`：

```text
相机位置
分辨率
mirror / flip / rotation
raw 和 rectified 的选择
取料区域物理位置
标定用小尖尖和正式吸盘的 XY 中心不同轴
```

小尖尖标定出来的 Z 不能直接当吸盘抓取 Z。小尖尖主要用于更准地记录 `robot_x, robot_y`。

## 1. 启动相机

终端 1：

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

## 2. 启动 rectified 图

终端 2：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
ROS_NAMESPACE=/camera/color rosrun image_proc image_proc
```

检查：

```bash
rostopic hz /camera/color/image_raw
rostopic hz /camera/color/image_rect_color
rqt_image_view /camera/color/image_rect_color
```

## 3. 建标定目录

终端 3：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
mkdir -p src/letbe/bd/runtime/bd_rect/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd_rect/pick_pairs.csv
```

## 4. 拍 rectified 标定图

摆好橙色正方形标定块，尽量覆盖真实取料区域。可以一次摆满，也可以多次拍照补点；多次拍照时相机、桌面、取料区域不能动。

```bash
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png
```

## 5. 自动提取正方形中心像素

工具视觉逻辑：

```text
1. 读取已保存的 rectified PNG，不订阅 ROS，不控制机械臂
2. 调用现有工程同源的 VisionPipeline::BuildBinaryMask
3. 也就是：kmeans -> gray -> OTSU -> invert -> erode
4. 调用现有 TargetDetector，从正式 mask 中识别 ORANGE 正方形
5. 对每个 ORANGE 候选 ROI 做 HSV 顶面精修，剔除更亮的侧边
6. 不使用 ORANGE 原来的小格抓点，而是写入顶面精修后的正中心
7. 顶面精修失败时默认不写这个点，避免坏点污染标定
8. 按从上到下、从左到右排序，连续写入 label
```

详细调试流程见：

```text
src/letbe/bd/TOP_FACE_CENTER_DEBUG.md
```

这个工具现在是“两阶段”：

```text
第一阶段：和 vision_debug 使用同源二值化，稳定找到正方形候选
第二阶段：在候选 ROI 内用 HSV/V 亮度分出顶面，避免侧边拉偏中心
```

限制：

```text
1. 标定图里最好只放用于标定的正方形方块，避免其他近似正方形轮廓被当成 ORANGE。
2. 深绿色框是正式视觉识别到的正方形粗框，可能包含侧边。
3. 青色框是 HSV 精修出的顶面框。
4. 红色十字是写入 CSV 的顶面正中心。
5. 紫色小圆是现有工程 ORANGE 原抓点；它只用于对比，不写 CSV。
6. 如果 topface_mask 仍然把侧边选进去，中心仍然会偏，必须调顶面参数。
```

一次图里有 16 个点：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 16 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/square_centers_debug_01.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

如果你只有 5 个方块，第一张写 `p01-p05`：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --start-index 1 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/square_centers_debug_01.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

第二张继续写 `p06-p10`：

```bash
roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/pick_rect_02.png

rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_02.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --start-label p06 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/square_centers_debug_02.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_02.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_02.png
```

检查 debug 图：

```bash
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/square_centers_debug_01.png
```

判定标准：

```text
红色十字必须落在橙色正方形顶面对角线交点
青色四边形必须贴住顶面边缘，不要把侧边/阴影包进去
深绿色四边形可以包含侧边，它只是正式视觉粗框
label 顺序按从上到下、从左到右
紫色小圆可能在小格中心，正常；它不是本次标定写入的点
命令输出 refined 必须为 1；fallback 最好为 0
```

如果检测数量或中心不对，先看 formal mask 和 top-face mask：

```bash
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

常用参数调整：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --use-kmeans 1 \
  --kmeans-clusters 3 \
  --kmeans-attempts 3 \
  --erode-size 2 \
  --min-area 2000 \
  --max-area 20000 \
  --ratio-min 0.70 \
  --ratio-max 1.30 \
  --top-v-percentile 65 \
  --top-v-offset 5 \
  --top-s-min 20 \
  --top-close-size 7 \
  --top-open-size 3 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

调参方向：

```text
mask 里方块被腐蚀得太瘦/断开：先把 --erode-size 从 2 改 1，必要时改 0
噪点或小碎块被识别出来：适当提高 --min-area
方块漏检：适当降低 --min-area，或把 --ratio-min/--ratio-max 放宽
topface_mask 仍含侧边：降低 --top-v-percentile 或 --top-v-offset
topface_mask 顶面太小/漏检：提高 --top-v-percentile 或 --top-v-offset
铅笔线把顶面切断：增大 --top-close-size，减小 --top-open-size
mask 整体很烂：先跑 vision_debug 看正式视觉是否也烂；若也烂，优先调光照、曝光、kmeans、erode
```

工具只读取已经保存好的图片文件，不会启动相机、不会移动机械臂、不会自动回初始位姿。

## 6. 用小尖尖记录机器人 XY

启动 xArm，安装同轴小尖尖或中心针。尖尖必须代表吸盘中心线；如果尖尖偏心，标定会把偏心写进 `pick_transform`。

终端 4：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch xarm_bringup xarm6_server.launch robot_ip:=${ROBOT_IP} report_type:=normal
```

逐点移动尖尖到同一个物理交点，记录位姿：

```bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv
```

对 `p02`、`p03` ... 重复。必须按照 debug 图里的 label 对应物理点记录。

## 7. 检查并拟合 XY

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv

rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --model homography \
  --transform-name pick_transform
```

把输出中 `yaml_snippet_begin` 和 `yaml_snippet_end` 之间的 `calibration.pick_transform` 片段写入：

```text
src/letbe/config/app.yaml
```

选择标准：

```text
training_rms_mm      只代表训练点拟合误差
leave_one_out_rms_mm 更接近泛化稳定性
最终仍以 camera_to_arm_test 独立验证为准
```

## 8. 验证 XY，先不下降

重启使用 `app.yaml` 的节点后验证：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

也可以直接验证某个自动中心像素：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  pixel_u:=303 \
  pixel_v:=85 \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

如果悬停还偏 `3-4 mm`，优先检查：

```text
label 对应是否错
小尖尖是否同轴
尖尖是否真的对准交点
debug 图中心点是否偏
是否混用了 raw/rectified
```

## 9. 吸盘 Z 单独处理

换回正式吸盘后，不要直接使用小尖尖标定时的 Z。

建议先用 `descend:=false` 确认 XY，再低速接触：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=true \
  mvvelo:=40.0 \
  mvacc:=100.0
```

如果需要重新拟合 `pick_z_model`，用正式吸盘在多个点低速接触后记录 Z，再运行：

```bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --fit-model plane \
  --model-name pick_z_model
```

如果你用的是小尖尖记录的 CSV，请先确认里面的 `robot_z` 已经被正式吸盘接触高度替换；否则不要把它用于 `pick_z_model`。

## 10. 判断问题是否已经不是标定

如果高精度标定后：

```text
camera_to_arm_test descend=false 准
正式抓取仍偏
```

优先查：

```text
vision_debug 里 target.pick_point 是否偏
mask 是否把侧边/阴影包进去了
吸盘中心是否随 yaw/舵机角度变化
Z 是否压得太低导致方块滑动
正式抓取路径是否有碰撞/拖拽
```

可以用批量吸点验证节点直接检查当前工程真实吸点：

```bash
roslaunch letbe vision_pick_verify.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=120.0 \
  mvacc:=300.0
```

低速逐个接触：

```bash
roslaunch letbe vision_pick_verify.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=true \
  mvvelo:=40.0 \
  mvacc:=100.0
```

## 11. 托盘九点标定：place_transform

目标：标定放置区/托盘坐标到机械臂坐标的映射。

```text
托盘局部坐标 (board_x, board_y) -> 机器人放置 XY (robot_x, robot_y)
```

这一步和相机图像没有直接关系，但为了和当前 rectified 流程数据放在一起，继续使用：

```text
src/letbe/bd/runtime/bd_rect
```

你继续用小尖尖对托盘点，记录机器人位姿。

### 11.1 九个托盘点

本次用这 9 个托盘局部坐标：

```text
p01: 0,0
p02: 0,4
p03: 0,9
p04: 7,0
p05: 7,4
p06: 7,9
p07: 13,0
p08: 13,4
p09: 13,9
```

注意：这里的 `0,0`、`0,4` 不是像素，是策略使用的托盘/棋盘局部坐标，必须和程序里的 `board_x, board_y` 同一套坐标。

### 11.2 建立 place_pairs.csv

如果 `bd_rect` 目录已经存在，不需要重建目录。只需要新建或覆盖托盘标定 CSV：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
mkdir -p src/letbe/bd/runtime/bd_rect
cp src/letbe/bd/templates/place_pairs_template.csv src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

然后编辑：

```bash
nano src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

把前 9 行填成：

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

如果模板里后面还有 `p10-p15` 空行，可以留着；拟合工具只会用有完整数据的行。

### 11.3 用小尖尖记录机器人位姿

启动 xArm 后，把小尖尖移动到 `p01` 对应的托盘物理点。建议对准托盘格点的小凸起中心或你定义的格点中心，所有点必须用同一套物理定义。

记录 `p01`：

```bash
rosrun letbe bd_xarm_get_pose_ros \
  --label p01 \
  --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

然后移动到下一个托盘点，依次记录：

```bash
rosrun letbe bd_xarm_get_pose_ros --label p02 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p03 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p04 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p05 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p06 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p07 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p08 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
rosrun letbe bd_xarm_get_pose_ros --label p09 --append src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

严谨要求：

```text
1. label 顺序必须和上面的九个托盘坐标一致。
2. 小尖尖 XY 中心要代表正式吸盘中心线；如果尖尖偏心，place_transform 会写入偏差。
3. 小尖尖记录的 Z 不要直接当正式吸盘放置 Z，Z 后面单独处理。
4. 托盘、机械臂基座和标定点定义期间不能移动。
```

### 11.4 检查并拟合 place_transform

先检查 CSV：

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_rect/place_pairs.csv
```

优先拟合 `affine`：

```bash
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_rect/place_pairs.csv \
  --model affine \
  --transform-name place_transform
```

再对比 `homography`：

```bash
rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_rect/place_pairs.csv \
  --model homography \
  --transform-name place_transform
```

选择原则：

```text
1. 托盘本身是规则平面，通常 affine 更稳、更不容易过拟合。
2. 如果 homography 的 leave_one_out_rms_mm 明显更低，并且验证点也更准，可以用 homography。
3. 不要只看 training_rms_mm；9 点时 leave_one_out_rms_mm 更重要。
```

把输出中 `yaml_snippet_begin` 和 `yaml_snippet_end` 之间的 `calibration.place_transform` 片段写入：

```text
src/letbe/config/app.yaml
```

### 11.5 验证托盘 XY

先只悬停，不下降：

```bash
roslaunch letbe tray_to_arm_test.launch \
  board_x:=0 \
  board_y:=0 \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

换几个点验证：

```bash
roslaunch letbe tray_to_arm_test.launch board_x:=7 board_y:=4 descend:=false mvvelo:=80.0 mvacc:=200.0
roslaunch letbe tray_to_arm_test.launch board_x:=13 board_y:=9 descend:=false mvvelo:=80.0 mvacc:=200.0
```

悬停准了，再低速接触验证：

```bash
roslaunch letbe tray_to_arm_test.launch \
  board_x:=7 \
  board_y:=4 \
  descend:=true \
  mvvelo:=40.0 \
  mvacc:=100.0
```

### 11.6 place_z_model 注意事项

`place_transform` 只解决放置 XY。放置 Z 是另一套模型：

```text
move_service.place_z_model
```

如果你用小尖尖记录 `place_pairs.csv`，里面的 `robot_z` 是小尖尖接触高度，不一定等于正式吸盘释放高度。不要未经确认就直接把它拟合成 `place_z_model`。

如果要重新拟合托盘 Z，建议换回正式吸盘，用低速接触/释放高度重新记录 Z，然后：

```bash
rosrun letbe bd_height_fit \
  --input src/letbe/bd/runtime/bd_rect/place_pairs.csv \
  --fit-model plane \
  --model-name place_z_model
```

如果只是先验证 XY，可以暂时用 `tray_to_arm_test.launch descend:=false`，不要让 Z 干扰判断。
