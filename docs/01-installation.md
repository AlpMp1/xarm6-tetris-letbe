# 安装与编译

## 1. 环境

目标环境是 Ubuntu 20.04 和 ROS Noetic。建议在能正常运行 ROS 图形程序的本机环境中
部署；浏览器页面本身可远程访问，但视觉确认窗口由 ROS 进程在运行主机上创建。

先安装 ROS Noetic、catkin、`image_proc`、OpenCV 与常用构建工具。若已安装完整桌面版
Noetic，通常只需补齐仓库依赖：

```bash
sudo apt update
sudo apt install git build-essential cmake python3-rosdep ros-noetic-image-proc
```

不要把这一行理解为完整的 ROS 安装命令；ROS Noetic 的软件源和基础环境应事先可用。

## 2. 递归克隆

仓库通过 submodule 固定 xArm 与 Orbbec 驱动版本：

```bash
git clone --recurse-submodules https://github.com/AlpMp1/xarm6-tetris-letbe.git
cd xarm6-tetris-letbe
```

普通克隆后补齐 submodule：

```bash
git submodule update --init --recursive
```

确认没有以 `-` 开头的未初始化项：

```bash
git submodule status --recursive
```

## 3. 安装 ROS 依赖

首次使用 `rosdep` 时初始化一次：

```bash
sudo rosdep init
rosdep update
```

在仓库根目录安装可解析依赖：

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

部分相机 SDK 或厂商二进制依赖可能仍需按固定 submodule 的说明安装。遇到驱动编译错误
时先区分是 `letbe`、xArm 驱动还是 Orbbec 驱动，不要通过删除包来绕过依赖。

## 4. 编译

```bash
source /opt/ros/noetic/setup.bash
catkin_make -j2
source devel/setup.bash
```

内存充足时可提高并行度。每个新终端都必须重新 source ROS 和当前工作空间：

```bash
source /opt/ros/noetic/setup.bash
source <workspace>/devel/setup.bash
```

验证 ROS 找到的是当前仓库：

```bash
rospack find letbe
roslaunch --nodes letbe calibration_ui.launch
```

第一条应输出当前仓库下的 `src/letbe`；第二条应列出 `/calibration_ui_node`，不会启动
任何进程。

## 5. 启动控制页面

在仓库根目录逐行执行：

```bash
cd <workspace>
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch letbe calibration_ui.launch
```

浏览器打开 <http://localhost:8088/run.html>。如果端口被占用，可使用：

```bash
roslaunch letbe calibration_ui.launch http_port:=8090
```

然后打开 `http://localhost:8090/run.html`。

控制页启动不等于设备已就绪，更不等于允许实机执行。设备连接、标定、干跑和正式运行
顺序见[操作流程](08-operation.md)。

## 6. 更新代码

```bash
git pull --ff-only
git submodule update --init --recursive
catkin_make -j2
```

若切换了包含消息或 CMake 变更的版本，应关闭旧 ROS 进程后重新编译、重新 source。

## 7. 常见安装检查

```bash
rospack find letbe
rospack find xarm_msgs
rospack find orbbec_camera
roscd letbe
```

- 找不到 `letbe`：当前终端未 source `devel/setup.bash`，或 source 了另一工作空间。
- 找不到驱动包：submodule 未初始化、驱动依赖缺失或编译未完成。
- 构建目录来自旧路径：清理前先确认没有用户数据；最稳妥的方法是在新克隆中重新构建。

完整自动测试见[测试说明](11-testing.md)。
