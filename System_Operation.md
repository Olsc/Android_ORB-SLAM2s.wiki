# 系统架构与操作流程 (System Architecture & Operation Flow)

本文档详细描述了 Android_ORB-SLAM2s 的系统架构、数据流处理管道、核心状态机及操作逻辑。

## 1. 系统架构分层 (System Architecture Layers)

系统采用典型的三层架构，确保计算密集型的 SLAM 算法与 UI 渲染解耦。

### 1.1 Java 层 (UI & Camera)
*   **职责**:
    *   **Camera2 API**: 负责采集高分辨率图像流 (1280x720 或 1920x1080)。
    *   **OpenGL ES**: 负责渲染背景视频流、增强现实 (AR) 虚拟物体、以及调试用的点云/相机轨迹。
    *   **传感器**: 采集 IMU 数据（如需）辅助 3DoF 模式。

### 1.2 JNI 层 (Native Interface / `native-lib.cpp`)
*   **职责**: "胶水"层，连接 Java 与核心算法。
    *   **预处理**: 图像缩放、亮度检测。
    *   **AR 状态管理**: 维护平面 (Plane) 和虚拟物体 (ArObjects) 的状态，这些数据**独立于** SLAM 核心地图存储。
    *   **多地图切换**: 监听 SLAM 系统的地图 ID 变化，自动切换对应的 AR 场景信息。

### 1.3 C++ 核心层 (ORB-SLAM2 Core)
*   **Tracking (主线程)**: 实时位姿估计，帧率目标 30fps。内部维护一个**独立异步线程 (GlobalRelocThread)** 用于处理重定位与地图对齐。
*   **LocalMapping (后台)**: 关键帧处理、局部 BA 优化。
*   **LoopClosing (后台)**: 闭环检测、Sim3 优化、全局位姿图优化。

## 2. 数据处理管道 (Data Processing Pipeline)

图像数据从相机采集到位姿输出的完整流程：

1.  **采集**: Java 层获取 YUV/RGBA 图像帧。
2.  **JNI 预处理**:
    *   **半分辨率下采样 (Half-Resolution)**: 使用 `cv::resize` 将图像长宽减半（面积 1/4）。这是在移动端维持 30fps 的关键优化。
    *   **黑暗检测 (Dark Check)**: 计算图像平均亮度 (0-255)。若亮度 < 8.0，直接丢弃该帧（返回状态 0），保护 SLAM 系统不被噪声数据破坏。
3.  **核心跟踪 (Core Tracking)**:
    *   调用 `System::TrackMonocular`。
    *   特征提取 -> 初始位姿预测 -> 局部地图跟踪 -> 关键帧决策。
4.  **状态同步**:
    *   将最新的相机位姿 $T_{cw}$、当前帧跟踪到的关键点、以及用于 UI 展示的 Top-K 地图点同步回 JNI 层。
5.  **渲染**: Java 层利用 $T_{cw}$ 更新 AR 虚拟物体的模型视图矩阵 (ModelView Matrix)。

## 3. 核心状态机 (Core State Machine)

系统运行时的状态流转逻辑：

### 3.1 状态定义
*   **SYSTEM_NOT_READY**: 系统未启动或资源未加载。
*   **NO_IMAGES_YET**: 系统已就绪，等待图像输入。
*   **NOT_INITIALIZED**: 图像已输入，但尚未完成单目初始化。
*   **OK**: 跟踪正常，位姿有效。
*   **LOST**: 跟踪丢失，位姿无效。

### 3.2 状态流转
```mermaid
graph TD
    A[SYSTEM_NOT_READY] -->|"Load Vocabulary"| B[NO_IMAGES_YET]
    B -->|"First Image"| C[NOT_INITIALIZED]
    C -->|"Parallel Init (H/F)"| D[OK]
    D -->|"Feature Loss"| E[LOST]
    E -->|"Relocalization Success"| D
    E -->|"Timeout (3s)"| F[Reset/NewMap]
    F --> C
```

*   **并行初始化 (Parallel Init)**: 在 `NOT_INITIALIZED` 阶段，系统同时计算单应性矩阵 (H) 和基础矩阵 (F) 模型，并行竞争，自动选择最适合当前场景（平面/非平面）的模型进行初始化。
*   **丢失重置 (Lost Reset)**: 若进入 `LOST` 状态持续超过 3 秒（`LOST_RESET_TIMEOUT`），JNI 层会自动触发系统重置，重新进入初始化模式，防止用户长时间等待。

## 4. AR 与地图操作流程 (AR & Map Operations)

### 4.1 AR 工作流
AR 不仅仅依赖 SLAM 的位姿，还需要场景理解（平面检测）：
1.  **平面检测**: 
    *   SLAM 初始化完成后，JNI 层并不是立即检测平面，而是等待新建地图点数量超过阈值（`MIN_NEW_POINTS_BEFORE_AR = 50`）。
    *   此**稳定性检查**确保了用于拟合的点云足够丰富且分布稳定，防止在初始化初期因点太少而拟合出错误的平面。
2.  **物体放置**: 用户点击屏幕，系统根据平面方程计算 3D 坐标，创建 AR 对象。
3.  **渲染**:
    *   若 SLAM 跟踪正常 (OK): 使用 SLAM 位姿渲染 AR 物体，物体紧贴真实环境。
    *   若 SLAM 丢失 (LOST): 自动降级为 IMU 3DoF 模式（仅旋转），物体会随手机移动而漂移，但保持可见。

### 4.2 地图持久化 (Map Persistence)
系统使用双文件策略保存完整的场景信息：

1.  **SLAM 地图文件 (`.map`)**:
    *   **Magic**: `0x4D415031` ("MAP1")。
    *   内容: 关键帧 (Pose, KeyPoints, Descriptors)、地图点 (Pos, Descriptor, Normal)。
    *   用途: 重定位、闭环、构建共视流形。
2.  **AR 信息文件 (`.arinfo`)**:
    *   **Magic**: `0x4152494E` ("ARIN")。
    *   内容: 检测到的平面方程 (Normal, Center)、所有虚拟物体 (ID, ModelMatrix, Scale)。
    *   用途: **场景恢复**。当加载地图并成功重定位后，系统读取此文件，将之前的虚拟物体原封不动地“放回”到现实世界中。

### 4.3 异步重定位与地图切换
*   **加载**: 加载离线地图时，系统**不会**立即恢复所有关键帧的图结构，而是将离线地图作为“参考点云库”加载到内存。
*   **匹配**: `Tracking` 模块启动内部的 `GlobalReloc` 线程，在后台持续将当前图像与离线点云库进行匹配 (BoW + EPnP)。
*   **切换**:
    *   一旦匹配成功，主线程将当前坐标系对齐到离线地图坐标系。
    *   `Top-K` 机制筛选最新的地图点用于显示。
    *   JNI 层检测到 Map ID 变更，自动加载对应的 `.arinfo`，恢复 AR 场景。

## 5. 操作建议 (Operational Best Practices)

1.  **初始化**:
    *   避免纯旋转。请进行**轻微的左右平移**（10-20cm），这对于单目 SLAM 产生视差至关重要。
    *   选择纹理丰富的区域（如键盘、地毯、海报）进行初始化，避免白墙。

2.  **AR 体验**:
    *   在放置物体前，多角度（上下左右）观察目标平面，这有助于 SLAM 系统收敛平面的法向量，使物体放置更水平、更稳定。

3.  **地图保存**:
    *   完成建图后，尽量回到原点（闭环）再保存。
    *   在光照稳定、移动缓慢时保存，确保关键帧不模糊。

4.  **环境要求**:
    *   避免过暗环境（亮度 < 8.0 会触发保护机制停止 SLAM）。
    *   避免剧烈运动，这会导致图像模糊，引起跟踪丢失。
