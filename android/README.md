## C1 蓝牙遥控 6.0 停止修正版

[下载停止修正版](downloads/c1-joystick-6.0-stopfix.apk)。它使用新的签名，已安装原版 6.0 时，先卸载原版再安装。包名为 `cn.hit.c1.joystick`，需 Android 8.0 或以上并支持经典蓝牙串口（SPP）。在系统蓝牙设置中配对车载模块，然后在 App 里点「连接设备」选中它。Android 12 及以上首次连接时允许「附近的设备」。

- **摇杆**控制前后和横移，松手归零。两轴范围均为 −100 至 +100 mm/s，手动转向字段固定为 `0`。点「停止」会发出 `S\n` 并取消正在按住的摇杆手势。松开并重新触摸才能继续移动。
- **机械臂**按住按钮点动，松开保持。固件启用机械臂并完成脉宽标定后才会响应。
- **循迹 A**发送 `A\n`。固件启用循迹后才会运行。到线或丢线停车后，先按「停止」，再点「循迹 A」重新启动。
- **播放 P / 暂停 Q**分别发送 `P\n` 和 `Q\n`，可与运动控制同时使用。停止底盘不会暂停音频，App 显示的蓝牙连接状态也不代表音频已开始播放。
- App 使用 RFCOMM 发送以换行结尾的 ASCII 帧，约每 50 ms 重发当前运动指令。联调时先架空车轮，再检查前后、横移、松手归零和断联停车。

### 仓库内的安卓开发工程

本目录还保留了包名为 `cn.hit.c1` 的安卓开发工程。使用 Android SDK 35 和 JDK 17 或兼容版本执行 `gradlew.bat assembleDebug`，可在 `app/build/outputs/apk/debug/app-debug.apk` 获得该开发工程的构建产物。

6.0 停止修正版使用 [原始安装包](downloads/c1-joystick-6.0.apk) 的 `classes.dex`。用 Android SDK 命令行工具提供的 dexlib2 3.0.9 构建并运行 [停止补丁](patches/ResetJoystickPointer.java)，将生成的 DEX 写回安装包，再用 `zipalign` 对齐并使用 `apksigner` 签名。
