# 正方形顶面中心提取调试流程

目标：用于取料区 XY 标定时，从橙色正方形标定块中提取“顶面正中心像素”，尽量避免相机看到侧边后把侧边也框进去。

当前推荐路径：

```text
rectified 图
-> 正式视觉同源二值化
-> TargetDetector 找 ORANGE 候选框
-> 每个候选 ROI 内做 HSV 顶面精修
-> 写入顶面中心像素到 pick_pairs.csv
```

这个工具只读图片文件，不启动相机，不移动机械臂。

## 1. 适用场景

适合：

```text
1. 正式视觉 mask 能稳定识别出正方形候选。
2. 由于相机角度，候选框偶尔包含方块侧边。
3. 打光后顶面和侧边在 HSV 里有差异，尤其 V 通道亮度有差异。
4. 你只想用于标定点中心，不想改变正式抓取视觉逻辑。
```

不适合：

```text
1. 正式视觉 mask 本身大量漏块或粘连。
2. 顶面和侧边亮度、颜色几乎完全一样。
3. 标定图里有其他近似正方形轮廓混在一起。
4. 方块顶面被严重遮挡、反光或阴影切碎。
```

## 2. 先拍 rectified 图

确保相机、`image_proc` 已经启动，并且 `/camera/color/image_rect_color` 有图。

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
mkdir -p src/letbe/bd/runtime/bd_rect/frames
cp src/letbe/bd/templates/pick_pairs_template.csv src/letbe/bd/runtime/bd_rect/pick_pairs.csv

roslaunch letbe capture_frame.launch \
  image_topic:=/camera/color/image_rect_color \
  output:=/home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png
```

## 3. 默认顶面中心提取

第一张 5 个方块，写 `p01-p05`：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --start-index 1 \
  --expected-count 5 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_01.png \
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
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_02.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_02.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_02.png
```

一次拍满 16 个：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 16 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_01.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

## 4. 输出图怎么看

打开调试图：

```bash
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/topface_debug_01.png
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/formal_mask_01.png
xdg-open /home/lhy/xarm_ws/src/letbe/bd/runtime/bd_rect/frames/topface_mask_01.png
```

判定：

```text
formal_mask_xx.png:
  正式视觉同源二值图。它负责先找到 ORANGE 候选。

topface_mask_xx.png:
  HSV 顶面精修后的 mask。理想情况是只剩每个方块顶面，不含侧边。

topface_debug_xx.png:
  深绿色框：正式视觉粗框，可能包含侧边。
  青色框：HSV 精修后的顶面框。
  红色十字：最终写入 CSV 的中心。
  紫色小圆：现有 ORANGE 原抓点，只用于对比。
  RECT_FALLBACK：说明顶面精修失败后用了粗框中心；默认不会出现，因为默认不回退。
```

合格标准：

```text
1. 红色十字在顶面对角线交点附近。
2. 青色框只贴顶面，不贴侧边。
3. topface_mask 中侧边基本被剔除。
4. 命令输出 refined=1。
5. detected 数量等于 expected-count。
```

## 5. 命令输出字段

工具会打印：

```text
label,pixel_x,pixel_y,coarse_area,top_area,top_area_ratio,ratio,top_v_threshold,refined,fallback,formal_pick_x,formal_pick_y
```

含义：

```text
pixel_x/pixel_y:
  最终写入 CSV 的顶面中心。

coarse_area:
  正式视觉粗框面积。粗框包含侧边时会偏大。

top_area:
  HSV 精修后的顶面轮廓面积。

top_area_ratio:
  top_area / coarse_area。正常通常在 0.5-1.0 之间。

ratio:
  正式视觉粗框长宽比。正方形通常接近 1。

top_v_threshold:
  relative 模式自动算出的 V 通道阈值。

refined:
  1 表示用了顶面精修中心；0 表示没有成功精修。

fallback:
  1 表示用了粗框中心回退。标定时不推荐。

formal_pick_x/formal_pick_y:
  当前工程 ORANGE 原抓点，通常是小格中心，只作对比。
```

## 6. 参数总览

粗检测参数，和正式视觉同源：

```text
--use-kmeans 1
  是否使用 kmeans 预聚类。默认 1。

--kmeans-clusters 3
  kmeans 聚类数量。通常 3。

--kmeans-attempts 3
  kmeans 尝试次数。通常不需要改。

--erode-size 2
  正式 mask 腐蚀核。方块被腐蚀断开时改 1 或 0；噪点多时可维持 2。

--min-area 2000
--max-area 20000
  ORANGE 候选面积范围。漏检就放宽，多检就收紧。

--ratio-min 0.70
--ratio-max 1.30
  ORANGE 粗框长宽比。侧边导致框变长时可适当放宽到 0.65/1.40。
```

顶面精修参数：

```text
--center-mode top-face
  默认推荐。使用 HSV 顶面精修中心。

--center-mode rect
  关闭顶面精修，直接使用正式视觉粗框中心。用于对比或应急。

--fallback-to-rect 0
  顶面精修失败时默认不写这个点，避免坏点污染标定。
  如果只是临时看效果，可以改 1。

--top-method relative
  默认推荐。在每个候选 ROI 内自动算 V 阈值，适应光照变化。

--top-method absolute
  使用固定 V 范围，适合光照非常稳定时。

--roi-expand 10
  候选框外扩像素。顶面被裁掉就增大；旁边干扰太多就减小。

--top-v-percentile 65
  relative 模式核心参数。保留候选 ROI 内较暗的一部分。
  顶面更暗、侧边更亮时，数值越小越严格，数值越大保留越多。

--top-v-offset 5
  在自动 V 阈值上加的余量。顶面被切少就增大；侧边混进来就减小。

--top-v-min 0
--top-v-max 170
  absolute 模式使用。只保留 V 在这个范围内的像素。

--top-s-min 20
--top-s-max 255
  饱和度过滤。黑色铅笔线或白色反光干扰多时可提高 top-s-min。
  顶面变暗导致漏检时可降低 top-s-min。

--top-h-min -1
--top-h-max -1
  色相过滤，-1/-1 表示关闭。
  如果只想保留橙色，可试 3/35；如果橙色跨 0 度，可用 h-min > h-max 的环绕区间。

--top-open-size 3
  去掉小噪点。顶面被开运算吃掉就减小到 1 或 0。

--top-close-size 7
  填补顶面裂缝、铅笔线切割。顶面被线切断就增大到 9 或 11。

--top-area-ratio-min 0.35
--top-area-ratio-max 1.05
  顶面面积相对粗框面积的合理范围。
  精修后 top_area_ratio 太小就降低 min；侧边混入导致太大就降低 max。

--top-ratio-min 0.60
--top-ratio-max 1.60
  精修顶面框的长宽比范围。相机透视明显时可放宽。
```

## 7. 调参顺序

不要一上来乱调 HSV。按这个顺序：

```text
1. 先看 formal_mask。
2. formal_mask 能稳定框住方块，再看 topface_mask。
3. topface_mask 只剩顶面，再看 debug 红十字。
4. 红十字准，再写 CSV。
5. CSV 写完，再录机械臂点。
```

## 8. 典型问题和调法

### 8.1 侧边仍然进入 topface_mask

现象：

```text
青色框还是包住侧边
红十字向侧边偏
top_area_ratio 接近 1
```

调法：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --top-v-percentile 50 \
  --top-v-offset 0 \
  --top-area-ratio-max 0.90 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

逻辑：

```text
降低 top-v-percentile/offset = 只保留更暗的顶面，排除亮侧边。
降低 top-area-ratio-max = 防止顶面 mask 大到包含侧边。
```

### 8.2 顶面只剩一小块或漏检

现象：

```text
topface_mask 只剩很小区域
detected 少于 expected-count
top_area_ratio 很小
```

调法：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --top-v-percentile 75 \
  --top-v-offset 10 \
  --top-area-ratio-min 0.20 \
  --top-close-size 9 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

逻辑：

```text
提高 top-v-percentile/offset = 保留更多顶面像素。
降低 top-area-ratio-min = 允许较小的顶面区域先通过。
增大 top-close-size = 补顶面裂缝。
```

### 8.3 铅笔线把顶面切断

现象：

```text
topface_mask 中顶面被对角线分成几块
只取到其中一块
```

调法：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --top-close-size 11 \
  --top-open-size 1 \
  --top-s-min 10 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

逻辑：

```text
close 变大 = 把线造成的断裂补回去。
open 变小 = 不要把细连接又腐蚀掉。
top-s-min 变小 = 避免暗线附近导致顶面被过度剔除。
```

### 8.4 粗框就漏检

现象：

```text
formal_mask 没有方块或 ORANGE 数量不对
topface_mask 也自然没有
```

调法：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --append src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --center-mode top-face \
  --expected-count 5 \
  --erode-size 1 \
  --min-area 1500 \
  --max-area 25000 \
  --ratio-min 0.65 \
  --ratio-max 1.40 \
  --debug-output src/letbe/bd/runtime/bd_rect/frames/topface_debug_tuned.png \
  --mask-output src/letbe/bd/runtime/bd_rect/frames/formal_mask_tuned.png \
  --top-mask-output src/letbe/bd/runtime/bd_rect/frames/topface_mask_tuned.png
```

逻辑：

```text
这是第一阶段正式视觉候选问题，先别调 top 参数。
```

### 8.5 想确认顶面精修到底有没有帮助

先跑默认顶面模式：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --center-mode top-face \
  --expected-count 5 \
  --debug-output /tmp/letbe_debug/topface_debug.png \
  --mask-output /tmp/letbe_debug/formal_mask.png \
  --top-mask-output /tmp/letbe_debug/topface_mask.png
```

再跑粗框模式：

```bash
rosrun letbe bd_square_center_extract \
  --image src/letbe/bd/runtime/bd_rect/frames/pick_rect_01.png \
  --center-mode rect \
  --expected-count 5 \
  --debug-output /tmp/letbe_debug/rect_debug.png \
  --mask-output /tmp/letbe_debug/rect_formal_mask.png
```

对比两个 debug 图里的红十字。若粗框红十字被侧边拉偏，而顶面红十字回到对角线交点附近，就说明顶面精修有效。

## 9. 标定安全原则

```text
1. 默认 fallback-to-rect=0，顶面精修失败就不写点。
2. 不要为了凑 expected-count 强行 fallback，坏点会污染 pick_transform。
3. 调到每个点 refined=1 后，再记录机械臂坐标。
4. 每次改相机角度、曝光、分辨率、raw/rectified、mirror/flip，都要重新标定。
5. 顶面像素中心只解决 XY 标定点，Z 仍然要用正式吸盘单独测。
```

## 10. 后续拟合与验证

```bash
rosrun letbe bd_csv_inspect --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv

rosrun letbe bd_planar_fit \
  --input src/letbe/bd/runtime/bd_rect/pick_pairs.csv \
  --model homography \
  --transform-name pick_transform
```

回填 `pick_transform` 后，先不下降验证：

```bash
roslaunch letbe camera_to_arm_test.launch \
  image_topic:=/camera/color/image_rect_color \
  descend:=false \
  mvvelo:=80.0 \
  mvacc:=200.0
```

如果 `camera_to_arm_test descend:=false` 准，而正式抓取偏，再查正式视觉吸点、Z、吸盘同轴和放置逻辑。
