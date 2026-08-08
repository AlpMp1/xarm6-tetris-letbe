# 稳定抓放参考点模式

这个模式只改变问题块的抓放参考点，不改变标定矩阵、不改变 Z 模型、不改变控制执行节点。

## 配置

文件：

```text
/home/lhy/xarm_ws/src/letbe/config/app.yaml
```

默认保持旧逻辑：

```yaml
strategy:
  reference_point_mode: "legacy"
```

要测试稳定抓放参考点，改成：

```yaml
strategy:
  reference_point_mode: "stable"
  stable_orange_enabled: true
  stable_red_enabled: true
  stable_yellow_enabled: true
  stable_purple_enabled: true
  stable_green_enabled: true
  stable_blue_enabled: true
  stable_brown_enabled: true
```

颜色开关只在 `reference_point_mode: "stable"` 时生效。可以单独关某一类做 A/B 对比。

## 四类块的规则

```text
ORANGE 正方形：
  pick = 正方形整体中心
  place = 最终 2x2 四格平均中心
  yaw = 按 90 度等价压到最小修正角，保留小角度转正能力

RED 长条：
  pick = 长条整体中心
  place = 最终 1x4 四格平均中心
  yaw = 按 180 度等价压到最小旋转

YELLOW L：
  pick = 当前 L 长边中间小格中心
  place = 最终姿态下长边中间小格中心

PURPLE L：
  pick = 当前 L 长边中间小格中心
  place = 最终姿态下长边中间小格中心

GREEN Z/S：
  pick = 整个 Z/S 归一化 300x200 外接矩形中心，也就是 [150, 100]
  place = 最终姿态下四格平均中心

BLUE Z/S：
  pick = 整个 Z/S 归一化 300x200 外接矩形中心，也就是 [150, 100]
  place = 最终姿态下四格平均中心

BROWN T：
  pick = 整个 T 型归一化 300x200 外接矩形中心，也就是 [150, 100]
  place = 最终姿态下四格平均中心
  yaw = 不做 180 度等价，仍按 T 型方向敏感处理
```

只想让 Z/S 回到旧抓放点时，不需要退出整个 stable 模式：

```yaml
strategy:
  stable_green_enabled: false
  stable_blue_enabled: false
```

只想让 T 型回到旧抓放点时：

```yaml
strategy:
  stable_brown_enabled: false
```

## 可视化判断

运行：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe vision_debug.launch show_window:=true
```

或者运行主程序：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe full_system.launch image_topic:=/camera/color/image_rect_color
```

annotated 图里：

```text
颜色名:L = legacy 抓点
颜色名:S = stable 抓点
红点 = 当前最终采用的 stable 抓点
白点 = 当前最终采用的 legacy 抓点
蓝色小圈 = stable 模式下的旧 legacy 抓点，仅用于对比
红色小圈 = legacy 模式下可用但未采用的 stable 抓点，仅用于对比
```

主程序日志里每一步会显示：

```text
pick_ref=stable/legacy
place_ref=stable/legacy
board=(...)
```

`board=(...)` 在 stable 模式下可能出现 `.50`，这是正常的，表示四格平均中心。

## 生效方式

改 C++ 后需要：

```bash
cd /home/lhy/xarm_ws
catkin_make
source devel/setup.bash
```

只改 `app.yaml` 的模式和颜色开关不需要重新编译，但必须重启对应 `roslaunch`。
