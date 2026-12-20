# 破晓队｜ROBOMINI 2027 中期工程

**电控组**：[PS2 遥控麦轮小车与机械臂](electronics/ps2-mecanum-arm/)（STM32F103C8，Keil µVision）。这是独立工程，不参与视觉组的 CMake 构建。

## 视觉组

华南理工大学 · 刘元祯 · C++17 / OpenCV 4。仅用于机甲杯乒乓球项目的画面分析与仿真，不含实物控制接口。

## 四项考核的复现入口

| 任务 | 源文件 | 查看方式 |
| --- | --- | --- |
| 灯效标注、实时预览 | `src/usb.cpp`、`src/vision.cpp` | Windows 编译后运行 `USB.cmd`。先预览，不保存；按 Q 退出。 |
| 位姿与枪管转角 | `src/vision.cpp`、`src/tracker.cpp` | `field.cmd` 下方分别显示偏航、俯仰的当前角、直瞄增量和补偿后的绝对角。`run.cmd test` 包含 60 组几何转角测试。 |
| 四阶段本地闭环 | `src/field.cpp`、`field/match.py` | 运行 `field.cmd`，输出阶段命中、发球事件和逐帧遥测。 |
| 指定环境接入 | `src/sim_node.cpp` | 见下方 Gazebo 联调。随附示例数据均非 Gazebo 验收记录。 |

`telemetry.csv` 中 `camera_x_m, camera_y_m, depth_m` 是相机系平移，`rvec_x/y/z` 是 Rodrigues 旋转向量。四灯对称使靶面内朝向存在 90° 等价解。`turn_yaw_deg, turn_pitch_deg` 是瞄准当前靶心的增量（左、上为正），`actual_*_rad` 是仿真云台反馈，`goal_*_rad` 是计入预测与重力后的绝对指令。`valid=0` 时转角列留空，不能用指令列替代有效解。`ready=1` 还需经过本地裁判的发球间隔检查。无实物云台时，USB 拍屏只显示相机视线角，不作为枪管转角验证。

## 外接 USB 摄像头拍屏

Windows 版 `USB.cmd` 按 DirectShow 设备名选择相机，输入编号回车才打开预览。`Rotor.cmd` 只全屏播放无标注转盘，不访问摄像头。完整流程见 `拍摄说明.txt`。旧的 `camera.cmd` 仍会直接录制默认相机，请不要与新入口混用。

`src/rotor.cpp` 生成 36 秒拍屏素材。每种颜色静止 6 秒、匀速转动 12 秒，灯效每 3 秒按脚本切换。此处设计为便于拍摄的慢速练习序列，非仿真计分。图像位姿优先用 IPPE；无法通过有效性检查时尝试迭代 PnP，深度和重投影门限保持不变。`src/usb.cpp` 将相机和转盘分开，识别输入仅来自相机，录像前不写入画面。屏幕图案的物理尺寸和相机内参未经标定，画面中的距离只用于调试。

`src/vision.cpp` 在每帧分别统计红、蓝通道差的分布，自适应切分灯条。允许过曝灯芯偏青或偏黄，用轮廓颜色和灯芯亮度复核。由轮廓矩估计中心、主轴和长宽。拖影造成的近方形亮块只能和另一组方向可靠的灯条组成同心十字，不能单独报为已激活。黄色 `PENDING` 表示四灯，绿色 `ACTIVE` 表示两灯；同时出现多个四灯目标时显示 `pose skipped`，不输出位姿。检测不读取转盘时序，不沿用上一帧结果。

拍屏时，先用 3×3 开运算断开拖影产生的细连接，再用 `RETR_CCOMP` 保留同色屏幕边框内独立的亮块，跳过孔洞轮廓。针对单个转盘，各靶的对向灯距相同（模型为 95 mm）。以四灯十字两组对向灯距的像素均值为参照，只保留灯距在任一参照的 0.65 至 1.50 倍之间的两灯目标，过滤尺寸明显不符的反光。没有四灯目标时不做这一步筛选。未限定转盘位置或裁剪画面。

`run.cmd test` 另测红蓝偏色、低亮度、拖影粘连、同色闭合边框、孔洞及小反光。对同一个 `raw.avi` 使用 `run.cmd usb-replay` 可逐帧对比不同版本。`frames.csv` 中 `pending` 和 `active` 是目标个数，`pose=1` 表示唯一待激活目标通过位姿检查，`reprojection_px` 为四个灯心的重投影均方根误差。出位姿的帧占比不等于分类准确率。实时检测在写入 MJPEG 录像前执行，回放时再次解码的结果可能略有差别。

`run.cmd rotor test` 检查转盘图像；`run.cmd rotor check Dawn_Rotor.mp4` 检查压缩后视频的每一帧。`run.cmd usb-replay 路径.mp4` 不开相机，使用视频检查录制链路，输出有 REPLAY 标记。`run.cmd rotor export rotor.avi` 导出无标注视频。

## Windows 本地场地

使用 Windows 运行包时，先将整个文件夹解压到可写目录，双击 `field.cmd`。它会启动内置裁判和 C++ 画面，不打开真实摄像头。请勿单独双击 `build/dawn_field.exe`，它等待裁判输入。源码版请先运行 `build.cmd`，并安装 Python 3.10 以上或将 `DAWN_PYTHON` 设为解释器完整路径；不需要额外的 Python 包。

默认从蓝方开始，连续执行固定靶、随机固定靶、小能量机关和大能量机关。每阶段依次激活 5 个不同的靶。黄色标注待激活，绿色标注已激活。界面下方显示角度反馈、所需转角、相机深度和估计角速度。每次结束的 `runs/时间_阵营_编号/` 内有 `telemetry.csv` 和 `result.json`；手动重开之前的局另存为 `runN.json`。

| 按键 | 功能 |
| --- | --- |
| `0`，`1` 到 `4` | 全程联调，或单独练习相应阶段 |
| `C`，`R` | 换边重新开始，或原边重开。每次重开随机种子加一 |
| `F` | 切换仅跟随和自动模拟击打；已在空中的球继续飞行 |
| 空格，`Q` 或 `Esc` | 暂停或继续，退出 |

在该目录的 PowerShell 中可以直接复现实验：

```powershell
.\field.cmd --headless --side blue --seed 2027 --video --limit 30
.\field.cmd --headless --side red --seed 2027 --limit 30
.\field.cmd --headless --side red --practice 2 --hold --limit 8
```

`--video` 会额外保存 `local.avi`、第 50 帧及完成截图。`--limit` 按仿真秒计算，仅用于无窗口运行。自动模式未按时完成则退出码为 2。源码中的规则回归用 `python -B field/test_match.py -v`，视觉回归用 `run.cmd test`。

`field/match.py` 调用公开版 `robomini_sim` 的状态机和几何常量（详见 `field/robomini_rules/SOURCE.md`）。本地宿主维护 30 Hz 时钟、云台转速限制和乒乓球飞行。`src/field.cpp` 渲染虚拟相机，`src/dashboard.cpp` 绘制控制台。仿真进程需要真值绘图，检测及跟踪函数只使用图像、阵营、相机内参、时刻和云台反馈，不读目标编号或计分。每次判定以越过靶板中心平面时的球心为准，取靶板半径 97.5 mm 与球半径 20 mm 之和；未建模空气阻力、反弹和完整三维碰撞。非固定阶段有多个可选靶时才执行 3 秒超时换靶。完赛后停止，不重复进入小机关。

本地版未运行 Gazebo 或 ROS 2。局内分、合成画面和模拟命中均不能当成指定平台的通关证明。控制器和渲染器共用几何假设，结果不代表真实相机精度。

## Windows 上先看效果

1. 编译环境：本机 Visual Studio Community 18 的 C++ 桌面工具、CMake、Ninja 和 OpenCV 4.14。`build.cmd` 默认使用 `C:\opencv\opencv\build\x64\vc16\lib`。换电脑后请修正路径，或使用下方 CMake 命令。解压后再运行，不要在压缩包里双击。
2. 双击 `camera.cmd` 会打开默认摄像头并**在本机录像**。先移开个人物品，把手机横屏显示 `Dawn_Target.png` 对准镜头，五个盘占画面宽度约一半，避免反光。预期黄色 PENDING 一处、绿色 ACTIVE 三处。移动手机展示画面实时变化。按 Q 或 Esc 退出，项目目录出现 `camera_时间戳.avi`。录完检查后再交，不要把无关的私人画面交上去。该演示是相机拍摄合成靶图，不是实场命中。只预览不录制可用 `run.cmd camera 0 both`；换相机改成 1。
3. `run.cmd test` 运行回归测试；`run.cmd demo` 生成 `bench.avi`、`bench.csv` 和四对 raw/result 图片。测试视频换灯由脚本安排，不是官方成绩。`run.cmd video 路径.mp4 both` 回放，`run.cmd image raw0.png blue` 检查单图。参数含空格请加双引号。文件名优先使用英文。
4. 默认相机内参按水平视场 60° 估计。真实摄像头须使用自己的标定文件 `run.cmd camera 0 both --calib=my.yml --record`，OpenCV FileStorage 格式，键 `width, height, K, D`，K 为 3×3 矩阵，D 为畸变向量。实体灯距若不是 95 mm，需修改 `src/vision.cpp` 中的 s。拍摄手机图时尺寸不等于模型尺寸，不用屏摄结果证明真实距离精度。

通用编译（无 ROS 环境）：`cmake -S . -B build -DCMAKE_BUILD_TYPE=Release`，`cmake --build build --config Release`，`ctest --test-dir build -C Release --output-on-failure`。Windows 运行时 PATH 中要有 OpenCV bin。

## Gazebo 联调（待实测）

按 https://github.com/tianze-dev/robomini_sim 提交 `7cb6561` 适配；请与赛事群核对版本。需要 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、ros_gz、colcon、libopencv-dev 和模拟器编译依赖。使用已有完整环境，不要直接在 Windows PowerShell 里运行以下命令。没有访问裁判真值，没有修改仿真评分。解压使 `robomini_sim` 和 `dawn_vision` 成为同级目录；已有赛方环境时优先用赛方版本。

```bash
# 从两个目录的共同上级执行，首次编译
source /opt/ros/jazzy/setup.bash
cp -r dawn_vision robomini_sim/ros2_ws/src/
cd robomini_sim
bash scripts/build.sh --cmake-args -DDAWN_ROS=ON -DCMAKE_BUILD_TYPE=Release
source ros2_ws/install/setup.bash
ros2 launch robomini_sim sim.launch.py gui:=true side:=blue auto_advance:=true
```

另开终端，进入 `robomini_sim` 目录：

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
ros2 topic hz /camera/image_raw  # 确认有流后 Ctrl+C
ros2 topic echo /gimbal_to_vision --once
ros2 run dawn_vision sim_node --ros-args -p use_sim_time:=true -p show:=true
```

默认只跟随。在上述节点确认黄圈、姿态正常后 Ctrl+C 停掉该节点。仅在相互隔离的 Gazebo 仿真中开启模拟击打，不要同时启动两个控制节点：

```bash
ros2 run dawn_vision sim_node --ros-args -p use_sim_time:=true -p show:=true -p simulate_hits:=true -p side:=blue
```

无桌面时改为 `-p show:=false`，可订阅 `/dawn/annotated`。红方应同时更改 launch 和节点 side。第三个终端同样 source 后执行 `ros2 topic echo /score`，录下标注画面、阶段变化和 `mode_hits`。用 `ros2 topic echo /rune/state --once` 核验阶段。不要把仿真比赛分数当作中期分，不要手工跳关代替通关。到达目标后 Ctrl+C 结束。若启动失败，请保留**首个报错**和 `ros2 topic list`；若锁定不稳定，保存原始画面和标定信息：

```bash
ros2 bag record /clock /camera/image_raw /camera/camera_info /gimbal_to_vision /vision_to_gimbal /score
```

原始图像占用很大，建议只录 3 到 5 秒后 Ctrl+C。没有 `/clock`、反馈过旧或图像不同步时节点不会发布控制。若模型内参或坐标不同，核查 `tracker.cpp` 里的平面距离、中心高度和相机偏移。预测延迟参数 `delay` 默认 0.035 秒，需根据实测调整。

## 文件及验证范围

- `src/main.cpp` 相机、视频、单图、录制；`vision.cpp` 灯条配对与 IPPE；`tracker.cpp` 仿真坐标转换、角速度拟合与角度计算；`bench.cpp` 合成数据和断言；`sim_node.cpp` ROS 2 接口。
- 另有两组独立的 `bench.cpp` 测试：四组各 180 帧，固定视点，以预设顺序切灯；以及相机随动的小型数值测试，75 mm 为自定义偏差门限。这两组不使用场地裁判，与上方 `field.cmd` 的实验分开统计。
- 使用 `python -B field/check_run.py 运行目录` 核验一次本地全程模拟。目录中须同时有 `telemetry.csv` 和 `result.json`。指定的 ROS 2 仿真应另行保存平台实际计分和通关录像。
