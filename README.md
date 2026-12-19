# 破晓队｜ROBOMINI 2027 视觉中期工程

华南理工大学 · 刘元祯 · C++17 / OpenCV 4。仅用于机甲杯乒乓球项目的画面分析与 Gazebo 仿真，不含实物控制接口。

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
- 本地测试：四组各 180 帧，固定视点，以预设顺序切灯；另有相机随动的小型数值测试，75 mm 为自定义偏差门限。未复现官方裁判、真实遮挡、随机切换时限、通信和物理引擎。不能替代组委会环境。
- 提交前：录制真实相机画面、保存指定仿真通关证据、补充报告、将本地 Git 仓库推送到队伍授权的空仓库并附评委可访问地址。不要提交密码、私钥、令牌、build 目录或第三方仿真工程。
