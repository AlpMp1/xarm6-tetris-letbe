# 开发与诊断工具

这些入口用于定位单一层问题。带“实机”的工具会移动机械臂，使用前遵循
[安全说明](09-safety.md)。

## 1. 视觉

| 入口 | 是否运动 | 用途 |
| --- | --- | --- |
| `vision_debug.launch` | 否 | 实时显示 annotated；Enter 保存完整阶段图 |
| `capture_frame.launch` | 否 | 保存一张 rectified 图 |
| `vision_report_capture.launch` | 否 | 保存报告素材、CSV 和配置快照 |
| `vision_top_face_replay.launch` | 否 | 对已采集素材离线重放当前顶面算法 |
| `tools/analyze_live_hsv_session.py` | 否 | 分析三轮×五帧的身份、抓点抖动和边缘余量 |

常用命令：

```bash
roslaunch letbe vision_debug.launch
roslaunch letbe capture_frame.launch output:=/tmp/letbe_capture.png
roslaunch letbe vision_report_capture.launch output_root:=/tmp/letbe_vision_report
roslaunch letbe vision_top_face_replay.launch \
  input_root:=/tmp/letbe_vision_report \
  output_root:=/tmp/letbe_top_face_replay
```

Python 分析器的参数以脚本帮助为准：

```bash
python3 src/letbe/tools/analyze_live_hsv_session.py --help
```

## 2. 标定

| 程序/launch | 是否运动 | 用途 |
| --- | --- | --- |
| `bd_pixel_picker` | 否 | 手动图像取点 |
| `bd_square_center_extract` | 否 | 正方形顶面中心自动提取 |
| `bd_csv_inspect` | 否 | 标定 CSV 完整性检查 |
| `bd_planar_fit` | 否 | affine/homography 拟合 |
| `bd_height_fit` | 否 | plane/quadratic Z 拟合 |
| `bd_xarm_get_pose_ros` | 读取实机 | 记录当前 TCP 到 CSV |
| `camera_to_arm_test.launch` | 可运动 | pick 像素到机器人 XY/Z 验证 |
| `tray_to_arm_test.launch` | 可运动 | 静态棋盘到机器人 XY/Z 验证 |
| `vision_pick_verify.launch` | 可运动 | 批量验证正式视觉吸点 |
| `circle_center_mvp_node` | 否 | 圆心提取算法实验 |
| `tray_grid_mvp_node` | 否 | 10×14 托盘网格检测实验 |

工具的输入格式和安全边界见 [`src/letbe/bd/README.md`](../src/letbe/bd/README.md)。先用
`move_enable:=false`、`descend:=false` 或只读模式，再逐级允许运动。

## 3. 计划与运动

```bash
roslaunch letbe vision_only.launch
```

验证视觉、策略、坐标和命令摘要，不动机械臂。

`speed_angle_static_compare.launch` 只统计同一帧下不同连续角/等价角配置的理论转角；
`speed_path_time_required.launch` 会真实移动机械臂但关闭吸盘，用于路径计时，仍有碰撞风险。
详情见 [`src/letbe/speed_report/README.md`](../src/letbe/speed_report/README.md)。

## 4. 输出目录

普通调试和运行计时默认优先写 `/tmp/letbe_*`。报告专用 launch 可显式指定仓库内被忽略的
`assets/`，但公开提交前应检查其中是否有现场数据。ROS 原始日志位于
`~/.ros/log/latest/`。

生成物不是程序启动依赖。应提交可复现算法所需的最小 fixture 和确认后的配置，不提交
大批原始现场图片、个人路径或设备网络信息。
