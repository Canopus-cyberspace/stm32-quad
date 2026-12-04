# STM32 Quad

STM32F401RE 四轴飞控固件及浏览器调试台。FreeRTOS 拆分控制与串口遥测。支持 MPU6050、HMC5883L、MS5611、R8EF 四路输入捕获、三轴 PID、X 型混控和 HC-05 在线调参。

## 固件和调试台

- 安装 Arm GNU Toolchain 后运行 `powershell -ExecutionPolicy Bypass -File firmware/build.ps1 -Quadcopter2`，生成台架固件。添加 `-SystemView` 启用时序采集。
- 调试台依赖从固件算法生成的 WebAssembly。安装 WASI SDK 后运行 `python tools/build_wasm.py --clang <clang> --sysroot <wasi-sysroot>`，按工具链需要传入 `--builtins`。生成的 `core-binary.js` 位于仓库根目录。
- 用 `powershell -ExecutionPolicy Bypass -File serve.ps1` 启动本地调试台。Chrome 或 Edge 打开 `http://localhost:8765`。USB 串口和经典蓝牙使用 115200 8N1。

台架配置依据 [UESTC-QuadcopterGroup7/Quadcopter_2](https://github.com/UESTC-QuadcopterGroup7/Quadcopter_2/tree/887672e64b1e4819cd50eced21295f76da06a298) 的接线适配。FreeRTOS 源码许可见 `firmware/FreeRTOS-Kernel-11.1.0/LICENSE.md`。台架版默认禁用电调输出。
