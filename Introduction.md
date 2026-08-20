# 项目介绍与技术规格 (Introduction & Specifications)

## 1. 项目概述 (Overview)

**Android_ORB-SLAM2s**（项目代号：**MenthaAR**）是一个专为 Android 移动平台设计的高性能、轻量化空间计算与增强现实（AR）框架。

本项目在经典的 ORB-SLAM2 视觉 SLAM 算法的基础上进行了深度工程重构与算法优化。旨在利用移动设备标准的**单目摄像头**，在有限的 CPU 与内存资源限制下，实现稳定可靠的 6DoF 轨迹跟踪、稀疏环境点云重建、平面检测拟合、地图持久化存储以及多地图异步融合。

此外，项目创新性地引入了**双进程开源许可证隔离架构**，通过 Android IPC（Binder + Ashmem 共享内存）机制，使 upper-level UI 与 3D AR 渲染引擎能够以商业友好的 **Apache-2.0** 许可证开发，同时严格保护 SLAM 算法核心的 **GPL-3.0** 开源协议边界。

---

## 2. 核心能力 (Key Capabilities)

- **6DoF 高精度跟踪**:
  基于李代数 $\mathfrak{se}(3)$ 的位姿优化与局部光束法平差（Local BA），提供亚像素级重投影精度的位姿估计。
- **进程隔离与双许可证管理**:
  应用层（`app`）与 SLAM 引擎（`MenthaAR`）分布在独立的 Android OS 进程中，利用 Binder AIDL 配合 Ashmem/memfd 共享内存实现零拷贝数据传输。
- **Ashmem 零拷贝图像与渲染管线**:
  UI 进程将图像数据写入共享内存双缓冲区，SLAM 进程异步消费；SLAM 输出的矩阵、点云与状态标志直接写入 SharedMemory Header，UI 渲染线程无 Binder 开销直接读取。
- **Google Filament 原生 3D AR 渲染**:
  集成 Google Filament 1.74 渲染管线，支持加载标准 `.glb` / `.gltf` 3D 模型，支持物理光照、手势缩放、拖拽移动以及虚拟摇杆旋转。
- **环境平面检测与 AR 结合**:
  基于 RANSAC 算法与 SVD 矩阵分解求解最佳拟合平面，自动将 AR 坐标系对齐至现实水平面。
- **场景地图持久化与加载恢复**:
  支持将 SLAM 关键帧与地图点打包保存为二进制 `.bin` 文件，配合保存平面与 AR 模型状态的 `.arinfo` 文件以及描述性元数据 `.json` 文件，实现一次建图、多次加载。
- **异步后台重定位 (Async Global Relocalization)**:
  独立的 `GlobalReloc` 后台线程持续进行 BoW 倒排索引检索与 EPnP 姿态解算，配合指数移动平均（EMA）平滑对齐算法，载入地图后无需手动干预即可自动完成坐标系融合。
- **暗帧/质量异常过滤**:
  内置曝光与图像质量检测，在环境过暗或画面严重模糊时自动跳过 SLAM 处理，防止跟踪线程异常阻塞或离群。
- **3DoF 独立降级模式**:
  在 SLAM 丢失或关闭时，自动支持降级至基于设备方向传感器（Rotation Vector / Accelerometer + Magnetometer）的 3DoF 方向跟踪模式。

---

## 3. 技术规格 (Technical Specifications)

### 3.1 平台与构建环境

| 配置项 | 规格 / 版本 | 说明 |
| :--- | :--- | :--- |
| **支持平台** | Android 7.0 (API Level 24) 及以上 | 推荐 Android 10+ (API Level 29+) |
| **CPU 架构** | `arm64-v8a`, `armeabi-v7a` | 强制开启 ARM NEON SIMD 指令加速 |
| **compileSdk** | 36 (Android 15) | 最新的 Android SDK 编译目标 |
| **targetSdk** | 37 (Android 16) | 适配最新 Android 系统行为 |
| **minSdk** | 23 (`app`) / 21 (`MenthaAR`) | 兼顾低版本设备兼容性 |
| **Android NDK** | NDK r27 (`27.0.12077973`) | 支持 C++17 / C++11 特性 |
| **Build Tools** | AGP 9.3.1, CMake 3.22.1 | Gradle 高效自动化构建 |

### 3.2 技术栈组成

```
┌─────────────────────────────────────────────────────────────────────────┐
│                           应用与渲染层 (app)                            │
│   Java 8+ | AndroidX | CameraX | Google Filament 1.74 | OpenGL ES 2.0    │
└────────────────────────────────────┬────────────────────────────────────┘
                                     │  Binder AIDL (ISlamService)
                                     │  Ashmem / memfd Shared Memory
┌────────────────────────────────────▼────────────────────────────────────┐
│                         SLAM 引擎与算法层 (MenthaAR)                     │
│   C++11/17 | Native JNI | OpenCV 4.x | Eigen3 | g2o | DBoW2 | srrg_hbst  │
└─────────────────────────────────────────────────────────────────────────┘
```

---

## 4. 软件许可证架构 (License Architecture)

为解决传统 GPLv3 协议开源 SLAM 框架在商业应用集成中的兼容性难题，本项目采用了基于 Android OS 进程隔离的通信架构：

```
+---------------------------------------------------+
|               [ Process A: UI Process ]           |
|  - Module: app                                    |
|  - License: Apache License 2.0                     |
|  - Components: UI Activity, CameraX Preview,      |
|                Filament 3D Renderer, MapManager   |
+-------------------------+-------------------------+
                          |
              IPC (Binder AIDL + Ashmem)
                          |
+-------------------------v-------------------------+
|             [ Process B: :slam_engine ]           |
|  - Module: MenthaAR                               |
|  - License: GNU General Public License v3.0       |
|  - Components: SlamService, NativeHelper, JNI,    |
|                ORB-SLAM2 Engine (C++), g2o, DBoW2 |
+---------------------------------------------------+
```

- **隔离原则**: 两个模块编译生成独立的 APK/Service 实体，运行于操作系统完全独立的进程上下文（`:slam_engine` 独立进程）。
- **通信通道**: 进程间仅通过 Android 系统标准的 Binder 接口 (`ISlamService.aidl`) 交换控制命令，并通过共享内存句柄 (`ParcelFileDescriptor`) 共享内存块，符合开源法律对独立程序的判定标准。

---

## 5. 开发路线图与完成状态 (Roadmap & Status)

### 已实现核心功能
- [x] 纯单目 6DoF 稀疏点云 SLAM 跟踪与建图
- [x] 基于双进程 IPC (AIDL + Ashmem) 的许可证隔离架构
- [x] 地图与 AR 场景数据持久化（`.bin` + `.arinfo` + `.json`）
- [x] 后台异步全局重定位与平滑坐标系对齐
- [x] 基于 Google Filament 1.74 的高质量 3D 模型（`.glb` / `.gltf`）渲染与手势交互
- [x] 基于 SVD 的环境平面检测与姿态校准
- [x] 3DoF 独立传感器跟踪模式
- [x] 多地图管理与追加加载
- [x] 暗帧/低质量帧自动过滤与超长丢帧重置保护
- [x] 汇编指令级内嵌二进制资源（ORB 词汇表与 LUT 零 IO 加载）
- [x] Chrome Trace 格式性能分析器 (`MenthaProfiler`)

### 未来发展规划
- [ ] 密集/半密集点云重建扩展
- [ ] IMU 惯性导航紧耦合 (VIO) 支持
- [ ] SLAM 降采样与自适应噪声控制机制
- [ ] Unity3D 引擎插件适配与桥接
