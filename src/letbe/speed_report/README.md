# 速度优化实验报告工具

这个目录用于给实验报告提供速度优化依据。它分两类实验：

1. 静态角度实验：不动机械臂，只比较同一帧图像下 34 步命令的规划转角。
2. 真实路径耗时实验：机械臂真实运动，但关闭吸盘和吸盘等待，用来比较路径优化权重的实际耗时。

## 1. 已删除的模式

`path_optimization/mode: "beam_search"` 已删除。

原因：它允许重排最终 34 个放置目标的执行顺序。比赛和报告中应保持策略拼接顺序不变，所以只保留：

```text
legacy
assignment_only
```

其中：

- `legacy`：完全旧顺序。
- `assignment_only`：策略放置顺序不变，只在每一步从同颜色剩余实物块里选择代价最低的那个。

## 2. 编译

```bash
cd /home/lhy/xarm_ws
catkin_make
source devel/setup.bash
```

## 3. 静态角度优化对比

用途：

- 单独开等价角度，比较总转角减少多少。
- 单独开连续化角度，比较总转角减少多少。
- 两个一起开，比较总转角减少多少。
- 不控制机械臂，不受吸盘、等待、速度参数影响。

运行：

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe speed_angle_static_compare.launch image_topic:=/camera/color/image_rect_color
```

识别满 35 个后会自动保存并退出。

输出目录：

```text
/home/lhy/xarm_ws/src/letbe/speed_report/assets/angle_static_<timestamp>/
```

核心文件：

```text
angle_static_report.csv
angle_static_report.md
angle_static_summary.csv
angle_static_step_compare.csv
baseline_no_equiv_no_continuity_commands.csv
equivalence_only_commands.csv
continuity_only_commands.csv
equivalence_plus_continuity_commands.csv
README_RESULT.md
```

建议报告优先看：

```text
angle_static_report.csv
```

这是精简总表，只有“方案、等价角、连续化、总转角、减少量、降幅、平均每步转角、最大单步转角、结论”。数字使用固定小数，不用科学计数法。

`angle_static_summary.csv` 的四组配置：

| scenario | 等价角 | 连续化 |
|---|---|---|
| baseline_no_equiv_no_continuity | 关 | 关 |
| equivalence_only | 开 | 关 |
| continuity_only | 关 | 开 |
| equivalence_plus_continuity | 开 | 开 |

报告里建议引用：

```text
总转角减少百分比 = (baseline_total_rotation - scenario_total_rotation) / baseline_total_rotation * 100%
```

注意：这里的“快了多少”是静态角度指标，不等于真实秒数。它用于证明理论上减少了末端姿态旋转负担。

## 4. 真实路径耗时实验

用途：

- 比较 `legacy` 和 `assignment_only` 的真实机械臂耗时。
- 比较不同 `translation_weight / rotation_weight` 对实际耗时的影响。
- 真实运动，但不吸方块。

安全前提：

- 机械臂工作区清空或保证不会碰撞。
- 不需要吸盘吸起方块。
- 该 launch 会设置 `move_service/suction_enabled=false`。
- 仍然会按真实抓放路径运动，所以必须有人看着急停。

### 4.1 baseline：旧路径

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe speed_path_time_required.launch \
  image_topic:=/camera/color/image_rect_color \
  path_enabled:=false \
  path_mode:=legacy \
  timing_report_label:=baseline
```

记录：

- 自动输出 `path_time_steps.csv`，每一步一行。
- 自动输出 `path_time_summary.csv`，总耗时一行。
- 终端仍会显示 `path timing csv enabled: ...`，直接复制这个路径即可。

ROS 原始日志位置：

```text
~/.ros/log/latest/planner_node-*.log
~/.ros/log/latest/move_service_node-*.log
```

但写报告优先用 CSV，不建议从 ROS log 里手工抄。

### 4.2 assignment_only：按当前权重优化

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
roslaunch letbe speed_path_time_required.launch \
  image_topic:=/camera/color/image_rect_color \
  path_enabled:=true \
  path_mode:=assignment_only \
  translation_weight:=0.2 \
  rotation_weight:=0.8 \
  timing_report_label:=weight_0_2_0_8
```

### 4.3 多组权重建议

建议至少测三组：

```text
translation_weight=0.5 rotation_weight=0.5
translation_weight=0.2 rotation_weight=0.8
translation_weight=0.1 rotation_weight=0.9
```

如果大角度明显拖慢，就提高 `rotation_weight`。

如果机械臂绕远导致耗时增加，就提高 `translation_weight`。

### 4.4 输出表格

每次运行会生成一个目录：

```text
/home/lhy/xarm_ws/src/letbe/speed_report/assets/path_time_required_<label>_<timestamp>/
```

其中：

```text
path_time_steps.csv
path_time_summary.csv
```

`path_time_steps.csv` 每步一行，字段保持精简：

```text
step,color,success,move_once_sec,path_translation_mm,path_rotation_deg,pick_yaw_deg,place_yaw_deg,pick_x_mm,pick_y_mm,place_x_mm,place_y_mm
```

`path_time_summary.csv` 用于对比不同权重：

| 组别 | path_enabled | mode | translation_weight | rotation_weight | 总耗时/s | 成功步数 | 备注 |
|---|---|---|---:|---:|---:|---:|---|
| baseline | false | legacy | - | - | | | |
| weight_0.5_0.5 | true | assignment_only | 0.5 | 0.5 | | | |
| weight_0.2_0.8 | true | assignment_only | 0.2 | 0.8 | | | |
| weight_0.1_0.9 | true | assignment_only | 0.1 | 0.9 | | | |

## 5. 报告写法

静态角度部分可以写：

```text
为了量化末端姿态优化效果，本文在同一帧识别结果和同一套拼接策略下，分别统计关闭优化、仅开启等价角、仅开启连续化角度、同时开启二者四种情况下的 34 步累计 TCP yaw 转角。由于该实验不执行机械臂，结果不受吸盘 IO、等待时间和控制器状态影响，主要反映姿态规划本身对旋转负担的降低。
```

路径权重部分可以写：

```text
在真实耗时实验中，系统保持拼接顺序不变，仅在每一步同颜色候选实物块中选择综合代价最低的目标。综合代价由平移距离和旋转角度归一化加权得到。实验时关闭吸盘控制和吸盘等待，仅保留机械臂真实轨迹运动，以减少 IO 和吸附过程对路径耗时评估的干扰。
```

## 6. 注意事项

- 静态角度对比只说明“转角减少”，不能直接等同于真实秒数。
- 真实路径耗时实验必须在同样摆放、同样视觉确认方式、同样速度参数下比较。
- `assignment_only` 不改变最终拼接顺序，符合比赛报告口径。
- `beam_search` 已删除，不再作为实验或比赛方案。
