# 方块顶面数据采集

这是一套完全独立于正式控制前端的数据采集工具。它只启动 Gemini 335、`image_proc`
和采集网页，不连接机械臂、不启动规划器，也不控制吸盘。保存对象始终是正式视觉流程
使用的 `/camera/color/image_rect_color` 去畸变彩色原图。

## 1. 启动

确认正式前端和其他相机程序已经关闭，然后在工作空间根目录逐行执行：

```bash
cd /home/lhy/xarm_ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe block_dataset_capture.launch
```

浏览器打开 <http://127.0.0.1:8090>。这就是完整启动命令，不需要先启动正式前端。
若 `/camera` 已经被其他流程占用，启动保护会明确报错并退出，不会抢占相机。应关闭原
相机流程后重新执行命令，而不是同时运行两套驱动。

## 2. 每张图片的采集方式

1. 在页面实时观察画面，调整现场光照、方块位置和方向。
2. 按需打开“识别效果”或“左右对照”，专门寻找当前算法漏检、误检或抓点不好的情况。
3. 修改曝光、增益、自动曝光、自动白平衡或手动白平衡后，点击“应用并回读实际值”。
4. 等状态变成“可以保存”。程序会等待至少 10 个新帧且至少 0.8 秒，避免把参数切换
   过程中的过渡画面收入数据集。
5. 可写一句备注，然后点击“保存当前干净原图”。只有 PNG 写入、重新读取校验、JSON
   元数据和 `manifest.csv` 都成功后，页面才显示绿色“已保存”提示。

没有“组”和“目标张数”的概念。每次遇到有价值的画面就保存一张；退出后再次启动会
扫描原目录并继续编号。

## 3. 显示和保存的边界

- “干净原图”是保存源；保存直接从 ROS 图像内存克隆，不从浏览器 JPEG 截图。
- “识别效果”只供人观察，默认最多约 3 FPS；它不会写入 PNG、JSON 或 CSV，也不会
  因识别失败而阻止保存。
- 左右对照只是同时显示两路预览，保存按钮仍然只保存左侧干净原图。
- 页面预览是有损 JPEG，落盘图片是无损 PNG。

## 4. 文件结构

默认目录是 `~/letbe_datasets/block_top`，页面可切换为其他绝对路径或 `~/...` 路径：

```text
block_top/
├── images/
│   └── blocktop_000001_20260812_210315.png
├── metadata/
│   └── blocktop_000001_20260812_210315.json
├── manifest.csv
├── .trash/
│   ├── images/
│   └── metadata/
└── .recovery/
```

JSON 记录采集时间、正式 topic、图像尺寸、设备回读后的相机参数、人工备注和像素校验
值，不记录识别数量或识别结论。最近图片中的“移入回收目录”会成对移动 PNG/JSON 到
`.trash`，不是永久删除；该编号以后也不会复用。

## 5. 可调启动参数

例如切换端口、保存根目录和最低磁盘余量：

```bash
roslaunch letbe block_dataset_capture.launch \
  http_port:=8091 \
  output_root:=/data/letbe_block_top \
  minimum_free_bytes:=2147483648
```

稳定门可用 `settle_frames`、`settle_sec` 和 `max_frame_age_sec` 调整。默认值分别为 10、
0.8 秒和 1.0 秒；在没有实测依据时不要降低。`vision_preview_fps`只影响识别预览负载，
不影响原图订阅和保存。

## 6. 常见问题

- 页面一直“尚未收到相机图像”：检查驱动日志、USB 连接和
  `/camera/color/image_rect_color`；不要另起一套相机驱动。
- 参数显示“未回读”：查看 `/camera/set_*`、`/camera/get_*` 服务是否就绪。页面不会把
  仅发送成功当成设备设置成功。
- 保存按钮短暂不可用：刚调过参数、图像超过 1 秒或上一张仍在写盘，这些都是预期门禁。
- 识别预览慢：它运行的是现有完整 `VisionPipeline`，只用于挑困难样本；切回干净原图
  即停止这部分计算。
- 磁盘不足：默认剩余空间低于 1 GiB 时拒绝保存，切换目录或清理磁盘后再试。

## 7. 验证命令

```bash
node --check src/letbe/web/block_dataset_capture/app.js
bash src/letbe/test/test_block_dataset_camera_guard.sh \
  src/letbe/scripts/block_dataset_camera_guard.sh
roslaunch --nodes letbe block_dataset_capture.launch
```

最后一条只解析 launch 并列出节点，不启动相机。预期包含
`/block_dataset_camera_stack_guard` 和 `/block_dataset_capture_node`。
