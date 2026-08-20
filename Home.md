# Android_ORB-SLAM2s Wiki

欢迎来到 **Android_ORB-SLAM2s**（MenthaAR）的官方技术文档与 Wiki 站点。

本项目是一个面向 Android 移动平台的高性能、轻量化同步定位与地图构建（SLAM）系统，深度整合了增强现实（AR）渲染引擎与双进程隔离架构。

**关键特性**: 单目 6DoF 跟踪 | 进程隔离双许可证 | Ashmem 零拷贝 IPC | Filament 3D 渲染 | 稀疏地图持久化 | 异步全局重定位 | 多地图管理 | 3DoF 降级跟踪

---

## 📚 文档目录

### [1. 项目介绍 (Introduction)](./Introduction)
项目概述、核心能力、双进程隔离设计理念、技术规格与发展愿景。

### [2. 系统架构与操作 (System & Operation)](./System_Operation)
跨进程 IPC 架构图解、Ashmem 数据交互管道、Java/C++ 模块职责表、状态机流转、多地图系统、AR 交互与操作指南。

### [3. 核心算法原理 (Core Algorithms)](./Algorithm_Theory)
针孔相机模型与李代数位姿优化、EPnP 与单目初始化、局部建图与 BA、Sim3 闭环优化、SVD 平面拟合、异步全局重定位。

### [4. 性能优化报告 (Optimization)](./Performance_Optimization)
半分辨率下采样、NEON SIMD 指令集加速、三角函数 LUT、自适应四叉树 ORB 提取、Ashmem 双缓冲无锁背压、汇编嵌入二进制资源 (`.incbin`)、MenthaProfiler。

### [5. 致谢与引用 (Acknowledgements)](./Acknowledgements)
致谢原 ORB-SLAM2 团队与 Android 移植先驱、学术引用格式 (BibTeX)、开源许可证（Apache 2.0 + GPLv3）隔离架构说明。

---

## 🌟 项目核心亮点

本项目在经典 ORB-SLAM2 框架基础上进行了移动端工程落地改造与深度算法重构：

- **开源许可证隔离 (Dual-Process Architecture)**:
  采用 Android 独立进程机制将 UI/渲染层（Apache 2.0 协议，位于 `app` 模块）与 SLAM 核心算法引擎（GPL-3.0 协议，位于 `MenthaAR` 模块 `:slam_engine` 进程）隔离，通过 AIDL 与 Ashmem 共享内存无缝通信。
- **Ashmem 零拷贝帧传输 (Zero-Copy IPC)**:
  相机采集到的图像通过 Linux `ashmem`/`memfd` 共享内存直接共享给 SLAM 进程，配合原子背压控制 (`uiWriteSeq` vs `slamDoneSeq`) 与 `oneway` 异步 AIDL 投递，实现毫秒级帧传输。
- ** Filament 3D 原生 AR 渲染 (Google Filament)**:
  整合 Google Filament 3D 渲染引擎，支持加载 `.glb` / `.gltf` 高质量 3D 模型，提供手势捏合缩放、平移拖拽与虚拟摇杆旋转操控。
- **纯单目 6DoF 方案**:
  仅依赖移动设备普通摄像头，半分辨率（长宽减半，面积 1/4）高帧率运行，无需 LiDAR 或深度摄像头。
- **地图持久化与 AR 场景恢复**:
  提供自定义二进制地图格式 (`.bin`)、AR 场景文件 (`.arinfo`) 与 JSON 元数据 (`.json`)，支持一键保存与重定位加载。
- **异步全局重定位 (Async Global Relocalization)**:
  后台独立 `GlobalReloc` 线程持续进行 BoW 倒排索引与 EPnP 求解，配合平滑移动平均 (EMA) 变换，实现当前 SLAM 坐标系与载入地图的无感对齐。
- **3DoF 独立降级模式**:
  在 SLAM 丢失或低功耗场景下，可随时切至方向传感器（Accelerometer + Magnetometer / Rotation Vector）控制的 3DoF 立方体跟踪模式。

---

## 📁 项目结构

```
Android_ORB-SLAM2s/
├── app/                                    # 应用层模块 (Apache-2.0)
│   └── src/main/java/com/orb/slam2s/
│       ├── ui/                             # Activity 与控制界面 (MainActivity, VirtualJoystickView)
│       ├── camera/                         # CameraX 图像采集 (CameraPreviewView)
│       ├── graphics/                       # 渲染管线 (FilamentModelRenderer, ThreeDofCubeRenderer)
│       ├── device/                         # 设备兼容层 (DeviceCompat)
│       └── util/                           # 工具类 (MapManager, FpsCalculator, TouchGestureHelper)
├── MenthaAR/                               # SLAM 核心引擎模块 (GPL-3.0)
│   └── src/main/
│       ├── aidl/com/orb/slam2s/ipc/        # IPC 接口定义 (ISlamService.aidl)
│       ├── java/com/orb/slam2s/
│       │   ├── ipc/                        # 跨进程通信 (SlamService, SlamIPCClient, SharedMemoryBuffer)
│       │   ├── slamar/                     # Native 接口封装 (NativeHelper)
│       │   └── sensors/                    # 方向传感器 (OrientationSensor)
│       └── cpp/                            # C++ 核心算法
│           ├── native-lib.cpp              # JNI 接口层与 Ashmem 渲染数据导出
│           ├── include/ & src/             # SLAM 核心代码 (Tracking, LocalMapping, LoopClosing, Map)
│           ├── Thirdparty/                 # 第三方依赖库 (DBoW2, g2o, Eigen, opencv, srrg_hbst)
│           ├── Plane.cpp / Matrix.cpp      # 平面拟合与矩阵运算
│           └── profiler/                   # 性能分析工具 (MenthaProfiler)
```
