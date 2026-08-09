# 标定工具目录

这里存放 `letbe` 的取点、采样、拟合和检查工具。完整方法、模型选择与验收顺序见
仓库文档 [`docs/04-calibration.md`](../../../docs/04-calibration.md)。

四个目标配置是：

```text
calibration.pick_transform    rectified 像素 → 机器人 XY（取料和视觉托盘放置共用）
calibration.place_transform   棋盘局部坐标 → 放置机器人 XY（静态放置模式）
move_service.pick_z_model     取料机器人 XY → 接触 Z
move_service.place_z_model    放置机器人 XY → 接触 Z
```

推荐从浏览器控制页创建独立标定会话。`bd/runtime/` 中的图片、CSV 和报告属于现场数据，
默认不提交；`bd/templates/` 只提供 CSV 格式模板。

主要命令行工具：

| 程序 | 用途 |
| --- | --- |
| `bd_pixel_picker` | 在保存的 rectified 图上手动记录像素点 |
| `bd_square_center_extract` | 用正式粗视觉和顶面精修提取正方形顶面中心 |
| `bd_xarm_get_pose_ros` | 读取 xArm 当前 TCP 并按 label 更新 CSV |
| `bd_csv_inspect` | 检查字段、重复 label 和缺失样本 |
| `bd_planar_fit` | 拟合 affine/homography XY 模型并报告残差 |
| `bd_height_fit` | 拟合 plane/quadratic Z 模型并报告残差 |
| `camera_to_arm_test_node` | 验证像素到取料机器人坐标 |
| `tray_to_arm_test_node` | 验证棋盘局部坐标到放置机器人坐标 |
| `vision_pick_verify_node` | 批量验证正式视觉输出的吸点 |

所有会移动机械臂的工具都应先使用 `move_enable:=false` 或 `descend:=false` 检查输出，再在
急停可触达、低速和空旷工作区中逐级验证。不要直接把仓库示例系数写进另一套设备。
