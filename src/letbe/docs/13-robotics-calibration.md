# 机器人学校准实验模块

这是一个**隔离的实验模块**，用于后续替代/对比当前固定拍照位姿下的二维
`pick_transform` / `place_transform` 方案。它**默认关闭**，不接入正式比赛流程。

## 1. 与现有二维标定方案的区别

| | 现有方案 | 机器人学方案（本模块） |
| --- | --- | --- |
| 模型 | 固定拍照位姿下「图像点 → 机械臂平面点」直接拟合 | 完整手眼 + TCP + 工作平面链 |
| 相机外参 | 隐含在 pick_transform 里 | 显式 `F_T_C`（相机↔法兰）|
| 平面 | pick/place 各自一个平面 | 统一工作平面 |
| 重标条件 | 拍照位姿一变就失效 | 相机外参不变则可复用 |
| 成熟度 | 已在比赛验证 | 实验，仅离线 |

## 2. 为什么完整方案需要这些

- **圆点间距 `spacing_mm`**：`solvePnP` 需要真实尺度，否则只能得到方向、
  得不到正确的平移尺度，手眼结果就无意义。
- **多姿态手眼数据**：手眼方程 `AX = XB` 需要至少 2 组（建议 15–25 组）不同
  姿态的 `B_T_F` 与 `C_T_G` 对，姿态旋转变化越大解越稳。
- **TCP 标定**：吸盘中心相对法兰的偏移 `F_p_T` 若不准，机械臂运动学误差会
  直接污染手眼与投影结果。
- **工作平面标定**：像素射线必须与一个已知平面求交，否则无法得到唯一 3D 点。

## 3. 最小测试流程

```bash
cd /home/lhy/xarm_ws
source devel/setup.bash
```

1. **只测圆点检测**（不需 spacing、不动机械臂）：
   ```bash
   roslaunch letbe robotics_circle_grid_detect.launch
   ```
   输出 `/tmp/letbe_robotics_calib/grid_debug.png`（编号圆心）、`centers.csv`、`result.json`。

2. **采集 15～25 个手眼样本**：把圆点板放平，机械臂带动相机在板子上方多个
   位置/角度拍照，每帧用检测 node 得到 `C_T_G`，并记录该姿态 `B_T_F`，写成
   `hand_eye_dataset.json`（见 `HandEyeSample` 结构）。

3. **采集 4～8 个 TCP 样本**：吸盘中心对准同一固定点，记录多组法兰位姿。

4. **采集 5～9 个平面触点**：TCP 触碰工作平面多个点，记录 base 坐标。

5. **生成报告**：
   ```bash
   roslaunch letbe robotics_calibration_report.launch
   ```
   输出 `report.json` + `report.md`。

## 4. 当前默认不接入正式比赛流程

`robotics_calibration.enabled` 默认 `false`；`planner_node`、`move_service_node`
不会读取或依赖这些配置；`app.yaml` 里的 `calibration/pick_transform` 与
`calibration/place_transform` 原样保留。

## 5. 结果可用性判据

| 指标 | 建议阈值 |
| --- | --- |
| 圆点检测 | 28 / 28 |
| solvePnP 重投影误差 | < 0.5 px |
| TCP 残差 | < 1 mm |
| 工作平面残差 | < 0.5 mm |
| pixel_to_base 验证误差 | < 1–2 mm |

## 6. 测试

```bash
catkin_make \
  run_tests_letbe_gtest_test_asymmetric_circle_grid \
  run_tests_letbe_gtest_test_hand_eye_dataset \
  run_tests_letbe_gtest_test_hand_eye_solver \
  run_tests_letbe_gtest_test_tcp_calibration \
  run_tests_letbe_gtest_test_workplane_calibration \
  run_tests_letbe_gtest_test_pixel_to_base_projector
```
