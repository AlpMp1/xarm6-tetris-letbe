# 视觉报告素材

`vision_report_capture.launch` 复用正式 `VisionPipeline`、`TargetDetector` 和 `app.yaml`，
只采集图像、阶段结果、目标 CSV、顶面诊断和配置快照，不控制机械臂。

```bash
roslaunch letbe vision_report_capture.launch \
  image_topic:=/camera/color/image_rect_color \
  output_root:=/tmp/letbe_vision_report
```

让预览窗口获得焦点：Enter 保存一组，`q`/Esc 退出。输出通常包含 raw、working、kmeans、
gray、Otsu、final mask、top-face mask、annotated、规范化目标、2×3 code、yaw 图和 CSV。
具体文件以该次 `summary.md` 为准。

离线重放当前顶面算法：

```bash
roslaunch letbe vision_top_face_replay.launch \
  input_root:=/tmp/letbe_vision_report \
  output_root:=/tmp/letbe_top_face_replay
```

报告图片和原始现场数据默认不提交。算法解释与调参顺序见
[`docs/05-vision.md`](../../../docs/05-vision.md)。
