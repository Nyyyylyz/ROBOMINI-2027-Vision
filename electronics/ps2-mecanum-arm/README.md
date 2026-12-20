# 电控组：PS2 遥控麦轮小车与机械臂

本目录来自破晓队电控组提供的 `26-1 PS2遥控控制麦轮小车+机械臂.zip`，与仓库根目录的视觉工程独立。

用 Keil µVision 打开 [project.uvprojx](project.uvprojx)。原工程指定 STM32F103C8 和 ARM Compiler 5.06 update 6 (build 750)。调试器需按本机硬件选择，未附原电脑的调试探针序列号和窗口设置。

- [User/main.c](User/main.c)：主程序入口。
- [Hardware](Hardware/)：PS2 手柄、电机、舵机和传感器驱动。
- [System](System/)：延时和定时器等支持代码。
- [Start](Start/) 与 [Library](Library/)：芯片启动文件和标准外设库。

保留原始文件编码和换行。未包含编译产物及清理脚本。本次归档核对了工程引用，未进行编译或上车测试。
