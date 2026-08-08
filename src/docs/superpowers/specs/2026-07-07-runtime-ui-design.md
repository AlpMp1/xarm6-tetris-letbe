# 正式运行前端设计

日期：2026-07-07

## 目标

为 letbe 正式抓取流程新增一个独立运行工作台页面 `/run.html`。页面用于启动相机、启动 rectified 图、启动 xArm、调整正式运行相关配置、启动必选任务、启动进阶任务、执行视觉预检。

运行页不替代原来的 OpenCV 视觉确认窗口。点击运行后，`planner_node` 仍按现有逻辑弹出 `letbe_execution_confirm` 窗口，由操作者关闭窗口或按 SPACE / ENTER / q 后才允许进入抓取执行。

## 非目标

- 不把视觉确认窗口嵌入网页。
- 不在运行页编辑 XY 标定矩阵。
- 不在运行页编辑完整 Z 模型，只允许修改每个 Z 模型最后一个系数。
- 不在运行页编辑 ROS service / topic 名称。
- 不在运行页编辑必选任务 34 步逐步放置补偿。
- 不新建完全独立的 HTTP 后端节点；复用现有 `calibration_ui_node` 的本地 HTTP 服务能力。

## 架构

复用 `calibration_ui_node` 作为本地工作台后端：

- `/index.html` 继续作为标定工作台。
- 新增 `/run.html` 作为正式运行工作台。
- 共享相机、rectified、xArm 启停接口。
- 新增运行配置读取、运行配置写入、运行进程启动/停止、运行状态查询接口。

后端新增一个独立运行进程槽 `runtime_`，用于管理 `full_system.launch` 或视觉预检 launch。相机、rectified、xArm 驱动进程仍分别独立管理。

## 页面结构

### 运行准备区

运行准备区包含：

- 相机：`color_exposure`、`color_gain`、启动相机、停止相机。
- rectified：启动 rectified、停止 rectified。
- xArm：IP 输入、启动 xArm、停止 xArm、回到拍照位姿。

相机参数只放在相机启动区域，不在运行参数区重复出现。

### 运行控制区

运行控制区分成两个独立主流程：

- 运行必选任务：点击后启动必选任务正式执行。
- 运行进阶任务：点击后启动进阶任务正式执行。

两者互相独立，点哪个就运行哪个。运行过程中禁止再次启动另一个运行流程。

### 进阶任务输入

进阶任务区域包含：

- 目标数量输入，范围 1 到 35。
- 七个中文颜色按钮：红、棕、黄、紫、绿、蓝、橙。
- 点击颜色按钮会把对应内部 token 追加到颜色顺序列表。
- 顺序列表同时显示中文颜色和内部 token，便于核对日志。
- 提供“删除最后一个”和“清空顺序”。

内部 token 必须使用当前工程逻辑支持的颜色名：

- RED
- BROWN
- YELLOW
- PURPLE
- GREEN
- BLUE
- ORANGE

### 高级/调试区

高级/调试区折叠显示，包含视觉预检按钮。视觉预检使用当前页面同一套配置启动 dry-run 流程，不执行机械臂，但仍弹出原 OpenCV 视觉确认窗口，方便调视觉参数。

## 参数分组

所有参数标签使用中文，括号中显示配置文件路径，例如：

`腐蚀核大小（vision/erode_kernel_size）`

每个参数提供简短中文说明，说明它影响什么、往哪个方向调会怎样。说明应短，不把配置文件大段注释搬进页面。

### 视觉基础

- 软件镜像（`vision/mirror_image`）：一般关闭；只有画面方向确实反了才打开。
- 启用 kmeans（`vision/use_kmeans`）：用于预聚类；现场可开关对比边缘效果。
- kmeans 聚类数（`vision/kmeans_clusters`）：通常保持 3。
- kmeans 尝试次数（`vision/kmeans_attempts`）：越大越稳但更慢。
- 腐蚀核大小（`vision/erode_kernel_size`）：越大轮廓越瘦；O/I 漏识别时先减小。
- 轮廓最小面积（`vision/contour_min_area`）：太大容易过滤小块。
- 轮廓最大面积（`vision/contour_max_area`）：太小容易过滤大块或粘连块。
- 方块长宽比范围（`vision/square_ratio_min/max`）：影响 ORANGE 正方块识别。
- 编码块长宽比范围（`vision/coded_ratio_min/max`）：影响 YELLOW/PURPLE/GREEN/BLUE/BROWN。
- 长条长宽比范围（`vision/line_ratio_min/max`）：影响 RED 长条。
- 期望识别总数（`vision/expected_total_targets`）：必选任务当前应为 35。
- 保存调试图（`vision/save_debug_images`）：打开后保存 annotated/mask 便于排查。

### 内码识别

- 内码采样边距（`vision/code_sample_margin_px`）：越大越只看格子中心；框偏时可能漏。
- 内码点亮比例阈值（`vision/code_sample_min_on_ratio`）：越大越严格。
- 启用内码修复（`vision/code_decode_repair_enabled`）：允许小范围纠错。
- 最大汉明距离（`vision/code_decode_max_hamming_distance`）：越大越宽松，过大可能误认。

### HSV 顶面精修

- GREEN 顶面精修（`vision/top_face_refine_green_enabled`）
- BLUE 顶面精修（`vision/top_face_refine_blue_enabled`）
- BROWN 顶面精修（`vision/top_face_refine_brown_enabled`）
- ROI 外扩（`vision/top_face_refine_roi_expand_px`）：顶面被截断就增大，混入旁边块就减小。
- V 百分位（`vision/top_face_refine_v_percentile`）：侧边混入时降低，顶面断裂时提高。
- V 偏移（`vision/top_face_refine_v_offset`）：侧边混入时降低，顶面断裂时提高。
- S 最小/最大（`vision/top_face_refine_s_min/max`）：用于排除低饱和背景或阴影。
- H 最小/最大（`vision/top_face_refine_h_min/max`）：-1 表示不按色相过滤。
- open/close 核（`vision/top_face_refine_open_kernel_size`、`vision/top_face_refine_close_kernel_size`）：open 去噪，close 补断裂。
- 面积比例范围（`vision/top_face_refine_area_ratio_min/max`）：校验顶面框相对粗框是否合理。
- 长宽比范围（`vision/top_face_refine_ratio_min/max`）：校验顶面形状是否合理。

### 运动执行

- 拍照位姿（`execution/standby_pose`）：回到拍照位姿按钮使用这一组值。
- 准备移动速度/加速度/时间/半径（`execution/prepare_mvvelo/mvacc/mvtime/mvradii`）：用于去拍照位姿。
- 抬高高度（`move_service/up_height_mm`）：抓取后和放置后抬起高度。
- 接近高度差（`move_service/approach_height_delta_mm`）：接近位比抬高高度再高多少。
- 运动速度/加速度/时间/半径（`move_service/move_mvvelo/mvacc/mvtime/mvradii`）：正式抓放路径使用。
- 吸盘启用（`move_service/suction_enabled`）：关闭时机械臂仍走轨迹但不控制吸盘。
- 吸附/释放延时（`move_service/suction_on_delay_sec`、`move_service/suction_settle_sec`、`move_service/suction_off_delay_sec`、`move_service/release_settle_sec`）：用于调吸稳和脱离。
- 悬停释放（`move_service/place_release_above_enabled`）：打开后在放置 Z 上方释放。
- 悬停释放高度和等待（`move_service/place_release_above_delta_mm`、`move_service/place_release_above_dwell_sec`）

### Z 模型偏移

页面显示当前完整模型，但只允许编辑最后一个系数：

- 抓取 Z 模型最后系数（`move_service/pick_z_model/coefficients[last]`）
  - 当前类型是 `quadratic` 时，最后一项是常数项 `f`。
  - 调大表示整体抓取 Z 上移；调小表示整体抓取 Z 下移。
- 放置 Z 模型最后系数（`move_service/place_z_model/coefficients[last]`）
  - 当前类型是 `plane` 时，最后一项是常数项 `c`。
  - 调大表示整体放置 Z 上移；调小表示整体放置 Z 下移。

页面不允许修改 Z 模型类型，也不允许修改非最后系数。

### 策略与路径

- 路径优化启用（`path_optimization/enabled`）
- 路径模式（`path_optimization/mode`）：当前正式模式是 `assignment_only`。
- 平移权重（`path_optimization/translation_weight`）
- 旋转权重（`path_optimization/rotation_weight`）
- 平移归一化（`path_optimization/translation_norm_mm`）
- 旋转归一化（`path_optimization/rotation_norm_rad`）
- yaw 连续化启用（`yaw_continuity/enabled`）
- J6 保护启用（`yaw_continuity/j6_guard_enabled`）
- J6 反馈要求和阈值（`yaw_continuity/j6_feedback_required`、`yaw_continuity/j6_reset_threshold_rad`、`yaw_continuity/j6_abort_threshold_rad`）
- 按颜色抓取 X 偏移（`execution/pick_x_offset_mm/*`）：用于某一颜色存在稳定吸点偏差时微调。

### 进阶搜索

- 进阶策略模式（`advanced_strategy/mode`）
- beam 宽度（`advanced_strategy/beam_width`）：越大越充分但更慢。
- 每状态最大扩展数（`advanced_strategy/max_expand_per_state`）
- 最大搜索节点数（`advanced_strategy/max_search_nodes`）
- 最大搜索时间（`advanced_strategy/max_search_time_sec`）
- 搜索失败回退旧逻辑（`advanced_strategy/fallback_to_support_first`）

## 配置写入

页面加载时读取 `config/app.yaml` 并渲染当前值。

保存参数时：

1. 后端校验字段类型、范围、枚举值和数组长度。
2. 先备份 `config/app.yaml` 为 `app.yaml.bak.<YYYYMMDD_HHMMSS>`。
3. 原子写回 `config/app.yaml`。
4. 返回备份路径，并在页面显示“保存成功”反馈。

启动运行按钮的行为：

1. 先保存当前页面参数。
2. 保存成功后启动对应运行进程。
3. 如果保存失败，不启动运行。

这样避免页面值和真实运行值不一致。

## 运行启动

### 必选任务

点击“运行必选任务”：

- 后端检查运行进程是否已存在。
- 若已存在，拒绝启动并提示先停止。
- 保存参数。
- 启动 `full_system.launch`，设置：
  - `execution/dry_run=false`
  - `execution/task_entry_mode=required`
  - `execution/wait_for_vision_window_confirm=true`

### 进阶任务

点击“运行进阶任务”：

- 后端检查运行进程是否已存在。
- 校验进阶目标数量范围 1 到 35。
- 校验颜色顺序非空，并且 token 属于当前工程支持的七种颜色。
- 保存参数。
- 启动进阶流程，设置：
  - `execution/dry_run=false`
  - `execution/task_entry_mode=advanced`
  - `execution/wait_for_vision_window_confirm=true`
  - `execution/advanced_expected_total=<前端输入>`
  - `execution/advanced_color_order=<前端颜色顺序>`

需要修改 `planner_node`：当 advanced 参数存在且有效时，跳过 `/dev/tty` 输入；否则保留当前终端交互逻辑，兼容旧用法。

需要扩展运行配置结构：

- `execution/advanced_expected_total`
- `execution/advanced_color_order`

`advanced_expected_total` 为 1 到 35 的整数。`advanced_color_order` 为字符串数组，元素必须是七种内部颜色 token 之一。前端启动进阶任务时写入这两个字段，并把 `execution/task_entry_mode` 写为 `advanced`。

`full_system.launch` 需要增加 launch 参数，让运行页可以显式覆盖：

- `task_entry_mode`
- `advanced_expected_total`
- `advanced_color_order`
- `wait_for_vision_window_confirm`

这些覆盖只传给 `planner_node`；`move_service_node` 仍读取同一份 `app.yaml` 里的运动参数。

### 视觉预检

点击“视觉预检”：

- 后端检查运行进程是否已存在。
- 保存参数。
- 启动 dry-run 视觉流程，设置：
  - `execution/dry_run=true`
  - `execution/wait_for_vision_window_confirm=true`

视觉预检不调用机械臂执行，但仍显示原 OpenCV 视觉确认窗口。

## 安全策略

- 有运行进程时，拒绝再次启动必选、进阶或视觉预检。
- “停止运行”只停止运行进程，不停止相机、rectified 或 xArm 驱动。
- xArm IP 从页面输入传入启动命令，不写死。
- 回到拍照位姿使用当前配置里的 `execution/standby_pose`。
- 运行中页面可以显示日志和状态，但不自动修改运行中的 ROS 参数。
- 参数保存失败、运行启动失败、进程已存在都要在页面给出明确中文反馈。

## 后端接口

- `GET /run.html`：运行页。
- `GET /run.js`：运行页脚本。
- `GET /run.css`：运行页样式，可复用现有基础样式。
- `GET /api/run/config`：读取运行页配置和中文元数据。
- `POST /api/run/config/save`：保存运行页参数到 `app.yaml`。
- `POST /api/run/required/start`：保存参数并启动必选任务。
- `POST /api/run/advanced/start`：保存参数并启动进阶任务。
- `POST /api/run/vision-check/start`：保存参数并启动视觉预检。
- `POST /api/run/stop`：停止运行进程。
- `GET /api/run/status`：返回运行进程状态、最近命令、最近日志。
- `POST /api/robot/move-standby`：复用已存在的回到拍照位姿接口。

## 测试策略

- 单元测试配置写入：修改普通标量、布尔值、数组、Z 模型最后系数，确认备份和 YAML 结构正确。
- 单元测试 advanced 参数解析：有效颜色顺序跳过终端输入，无效顺序回退或报错。
- 后端冒烟测试：
  - 读取配置。
  - 保存配置到临时 app.yaml。
  - 启动运行时已有进程时拒绝二次启动。
  - 视觉预检使用 dry-run。
- 前端语法检查：`node --check run.js`。
- ROS 编译：`catkin_make --pkg letbe`。

## 开放风险

- 当前配置写入工具只支持标定矩阵块，运行页需要新增更通用但受白名单约束的 YAML 写入工具。
- ROS launch 参数能覆盖 planner 和 move_service 的一部分参数，但为了让下次打开仍保留，最终仍要写回 `app.yaml`。
- `advanced` 当前依赖 `/dev/tty`，需要谨慎新增非交互参数入口，保持旧终端用法兼容。
