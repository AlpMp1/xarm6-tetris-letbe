# 速度实验工具

本目录用于保存 `speed_path_time_required.launch` 的实机计时结果。该入口关闭吸盘，
但会真实执行抓放轨迹，可比较 `legacy`、`assignment_only`、不同路径权重以及是否开启
高位关节转运时的耗时。

`assignment_only` 不改变策略放置次序，只在同色剩余实物块中分配抓取对象。静态转角降低
不等于真实秒数降低；joint_ik 的效果应查看 `transfer_mode`、`transfer_motion_sec` 和整轮
报告。

真实计时入口会移动机械臂，即使吸盘关闭也必须清空工作区并有人监控急停：

```bash
roslaunch letbe speed_path_time_required.launch \
  path_enabled:=true \
  path_mode:=assignment_only \
  timing_report_label:=experiment \
  timing_report_output_dir:=/tmp/letbe_speed_report
```

比较实验必须保持实物摆放、相机、视觉确认、速度和等待参数一致。输出 CSV 是实验数据，
默认不纳入版本控制。
