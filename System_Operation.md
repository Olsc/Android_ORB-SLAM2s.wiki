# 系统架构与操作指南 (System Architecture & Operation)

本文档详细描述了 **Android_ORB-SLAM2s** 的进程隔离架构分层、共享内存数据流管道、核心状态机、多地图管理、AR 工作流以及详细操作指南。

---

## 1. 系统架构分层 (System Architecture)

系统采用**跨进程解耦架构**设计，将计算密集型的 SLAM 核心算法与高频 UI / 3D 渲染彻底分离在不同的 OS 进程中：

```
┌─────────────────────────────────────────────────────────────────────────┐
│                      UI 进程: com.orb.slam2s (Apache-2.0)               │
│                                                                         │
│  ┌────────────────────────┐  ┌───────────────────────────────────────┐  │
│  │ MainActivity           │  │ FilamentModelRenderer                 │  │
│  │ 相机控制 (CameraX)     │  │ Google Filament 1.74 3D 模型渲染      │  │
│  │ 交互控制与面板         │  │ 手势处理 (TouchGestureHelper)         │  │
│  └───────────┬────────────┘  └───────────────────▲───────────────────┘  │
│              │                                   │                      │
│  ┌───────────▼────────────┐                      │ 零 Binder 开销       │
│  │ SlamIPCClient          │                      │ 直接读取             │
│  │ 异步帧投递与状态读取   ├──────────────────────┼────────┐             │
│  └───────────┬────────────┘                      │        │             │
└──────────────┼───────────────────────────────────┼────────┼─────────────┘
               │ Binder AIDL (ISlamService)        │        │
               │ (oneway 异步投递)                 │        │
┌──────────────┼───────────────────────────────────┼────────┼─────────────┘
│              ▼                                   │        │             │
│  ┌────────────────────────┐                      │        ▼             │
│  │ SlamService            │            ┌─────────┴───────────────┐      │
│  │ 专用 SLAM 高优先级线程  │            │ SharedMemoryBuffer      │      │
│  └───────────┬────────────┘            │ (Ashmem / memfd)        │      │
│              │ JNI 调用                │ 双帧缓冲区 + Header 状态│      │
│  ┌───────────▼────────────┐            └─────────▲───────────────┘      │
│  │ NativeHelper           │                      │                      │
│  │ C++ 桥接与数据导出     ├──────────────────────┘                      │
│  └───────────┬────────────┘                      Native 写入            │
│              │                                                          │
│  ┌───────────▼───────────────────────────────────────────────────────┐  │
│  │ C++ 核心 SLAM 引擎 (MenthaAR 模块, GPL-3.0)                       │  │
│  │ ┌──────────────────────┐  ┌────────────────────────────────────┐ │  │
│  │ │ Tracking (主线程)    │  │ GlobalReloc (后台线程)             │ │  │
│  │ │ 位姿估计 / 特征提取  │  │ BoW + EPnP 异步重定位              │ │  │
│  │ └──────────────────────┘  └────────────────────────────────────┘ │  │
│  │ ┌──────────────────────┐  ┌────────────────────────────────────┐ │  │
│  │ │ LocalMapping (后台)  │  │ LoopClosing (后台线程)             │ │  │
│  │ │ 局部地图 BA 优化     │  │ 闭环检测 / Sim3 优化 / 位姿图优化   │ │  │
│  │ └──────────────────────┘  └────────────────────────────────────┘ │  │
│  └───────────────────────────────────────────────────────────────────┘  │
│                                                                         │
│                  SLAM 进程: :slam_engine (GPL-3.0)                       │
└─────────────────────────────────────────────────────────────────────────┘
```

### 1.1 UI 进程模块 (`app` 模块)

**职责**: 相机帧采集、UI 用户交互、Filament 3D 模型渲染、3DoF 降级渲染。

| 包路径 | 类名 | 核心职责 |
| :--- | :--- | :--- |
| `com.orb.slam2s.ui` | `MainActivity` | 主 Activity，调度相机、界面控制面板、对话框、传感器生命周期 |
| `com.orb.slam2s.ui` | `VirtualJoystickView` | AR 物体旋转自定义虚拟摇杆组件 |
| `com.orb.slam2s.app` | `PrivacyConsentActivity` | 隐私政策合规同意界面 |
| `com.orb.slam2s.camera` | `CameraPreviewView` | 基于 CameraX 的相机预览与 YUV/Y 帧回调管理 |
| `com.orb.slam2s.graphics` | `FilamentModelRenderer` | 基于 Google Filament 1.74 的 3D 模型 (.glb) 渲染与平面的结合 |
| `com.orb.slam2s.graphics` | `ThreeDofCubeRenderer` | 3DoF 模式下的 OpenGL 姿态响应立方体渲染器 |
| `com.orb.slam2s.graphics` | `GLPointCloudRenderer` | 地图点云与当前跟踪特征点的 OpenGL 绘制器 |
| `com.orb.slam2s.graphics` | `AspectSurfaceView` | 自动维持宽高比的 SurfaceView 容器 |
| `com.orb.slam2s.util` | `MapManager` | 地图文件 (`.bin`, `.arinfo`, `.json`) 的保存、解包与列表管理 |
| `com.orb.slam2s.util` | `TouchGestureHelper` | 拖拽平移与双指 Pinch 缩放手势处理器 |
| `com.orb.slam2s.device` | `DeviceCompat` | 特定硬件设备（如 Rokid AR 眼镜）兼容性适配 |

### 1.2 SLAM 进程模块 (`MenthaAR` 模块: `:slam_engine`)

**职责**: 接收共享内存图像，运行 C++ SLAM 算法，导出 MVP 矩阵与点云至共享内存。

| 包路径 / 文件 | 组件名 | 核心职责 |
| :--- | :--- | :--- |
| `com.orb.slam2s.ipc` | `SlamService` | Android 后台服务，运行在 `:slam_engine` 进程，维护专用高优先级 SLAM 线程 |
| `com.orb.slam2s.ipc` | `SharedMemoryBuffer` | 基于 `android.os.SharedMemory` 的双缓冲无锁管道 |
| `com.orb.slam2s.ipc` | `ISlamService.aidl` | 定义跨进程 Binder 通信接口（均为 `oneway` 异步调用） |
| `com.orb.slam2s.slamar` | `NativeHelper` | Java Native 方法声明与 `.so` 库加载 (`libMenthaAR.so`) |
| `com.orb.slam2s.sensors` | `OrientationSensor` | Android 旋转向量 SensorEventListener 监听封装 |
| `native-lib.cpp` | JNI 桥接层 | 映射共享内存指针，执行图像下采样，驱动 SLAM 系统 |
| C++ 核心源码 | SLAM Engine | `Tracking`, `LocalMapping`, `LoopClosing`, `System`, `Plane` |

---

## 2. Ashmem 零拷贝数据管道 (Data Processing Pipeline)

系统设计了极其高效的共享内存（Ashmem / memfd）管道，彻底避免了 30fps 图像传输导致的 Binder 性能瓶颈与大数组内存拷贝：

```
CameraPreviewView (UI 进程)
       │
       ▼  onCameraFrame(byte[] yBuffer, w, h)
SlamIPCClient
       │  1. 检查背压: uiWriteSeq 前要求 slamDoneSeq >= seq - 2
       │  2. 将单通道 Y 字节数据写入 SharedMemory 双缓冲区之一 (bufIndex)
       │
       ▼  3. 调用 oneway AIDL: processFrame(seq, bufIndex, width, height)
ISlamService (Binder 跨进程)
       │
       ▼  4. 立即返回 Binder 线程，入队到 SlamService 专用处理线程
SlamService (SLAM 进程)
       │
       ▼  nativeProcessFrameInSharedMemory(...)
native-lib.cpp (JNI Layer)
       │  5. 映射共享内存指针，预处理下采样至 640x360
       │  6. 调用 currentSlamSys->TrackMonocular(imgSmall, timestamp)
       │  7. 将 Tracking 状态 (OK/LOST)、MVP 矩阵、平面变换矩阵、
       │     地图点云坐标直接写入 SharedMemory Header
       │  8. 原子更新 slamDoneSeq = seq
       │
       └─────────────────────────────┐
                                     │ 共享内存Header更新完毕
                                     ▼
FilamentModelRenderer / GLPointCloudRenderer (UI 渲染线程)
       │  9. 直接从 SharedMemory 读取 MVP 矩阵与点云坐标（零 Binder，零拷贝）
       └─► 10. 驱动 Filament 渲染 AR 模型与 OpenGL 渲染点云
```

### 背压控制机制 (Backpressure Control)

为了防止 UI 进程采集速度过快挤爆 SLAM 线程，`SlamIPCClient` 维护了严格的背压序列号机制：
- 每次写帧前，要求 `slamDoneSeq >= lastSeq - 1`。若 SLAM 引擎处理跟不上，主动丢弃当前相机帧，确保共享内存双缓冲区绝不发生覆写冲突。

---

## 3. 动态分辨率与内参适配 (Dynamic Resolution)

系统在 JNI 内部统一采用 **640x360** 作为 SLAM 算法的基准处理分辨率。当输入图像尺寸变更时，JNI 层自动按比例缩放相机内参：

```cpp
void updateScaledIntrinsics(int cameraWidth, int cameraHeight) {
    int slamWidth = cameraWidth / 2;   // 面积缩小为 1/4
    int slamHeight = cameraHeight / 2;

    float scaleX = (float)slamWidth / BASE_SLAM_WIDTH;   // BASE_SLAM_WIDTH = 640
    float scaleY = (float)slamHeight / BASE_SLAM_HEIGHT;  // BASE_SLAM_HEIGHT = 360

    gScaledFx = gBaseFx * scaleX;
    gScaledFy = gBaseFy * scaleY;
    gScaledCx = gBaseCx * scaleX;
    gScaledCy = gBaseCy * scaleY;
}
```

---

## 4. 核心状态机 (Core State Machine)

SLAM 系统底层维护了 5 种标准的跟踪状态流转：

```
                    ┌─────────────────────────┐
                    │    SYSTEM_NOT_READY     │ (-1)
                    └────────────┬────────────┘
                                 │ 词汇表/资源加载完成
                                 ▼
                    ┌─────────────────────────┐
                    │      NO_IMAGES_YET      │ (0)
                    └────────────┬────────────┘
                                 │ 第一帧图像到达
                                 ▼
                    ┌─────────────────────────┐
                    │     NOT_INITIALIZED     │ (1)
                    └────────────┬────────────┘
                                 │ H / F 双模型并行初始化成功
                                 ▼
┌────────────────┐  跟踪成功 ┌─────────────────┐
│      LOST      │◄─────────┤       OK        │ (2)
└───────┬────────┘  跟踪丢失 └─────────────────┘
        │
        ├─────────────────► 重定位 (Relocalization) 成功 ──► 回到 OK 状态
        │
        └─────────────────► 持续丢失 > 3秒 ──► 触发 Reset(true) ──► 回到 NOT_INITIALIZED
```

- **并行双模型初始化**: 在 `NOT_INITIALIZED` 阶段，系统并行计算 Homography（平面模型）与 Fundamental（基础矩阵模型）矩阵，根据评分比值 $S_H / (S_H + S_F) > 0.40$ 自动选择最佳模型完成 3D 空间结构建图。
- **超时自动轻量重置**: 当跟踪丢失 (`LOST`) 超过 3 秒时，系统自动执行 `Reset(true)`，仅重置当前的跟踪状态与帧历史，**保留已加载或已构建的地图点**，避免地图丢失。

---

## 5. 地图持久化与多地图系统 (Map Persistence & Multi-Map)

### 5.1 三文件持久化格式

保存地图时，系统会在本地存储生成同名但后缀不同的三个文件：

1. **`.bin` (SLAM 算法二进制地图)**:
   - 存储关键帧（位姿、描述子、ORB 特征点）与地图点（3D 坐标、观测法向量、深度范围）。
2. **`.arinfo` (AR 结构与模型场景)**:
   - 存储识别出的平面方程矩阵与用户放置的所有 AR 3D 物体模型变换矩阵与 ID。
3. **`.json` (地图描述元数据)**:
   - 由 `MapManager` 生成，存储地图名称、创建时间戳、关键帧总数、地图点总数、文件大小等，用于在界面列表中快速展现。

### 5.2 多地图管理

系统支持建立多个独立的子地图（Submaps）。当跟踪丢失且无法重定位时，可自动创建新地图，或在加载模式下支持追加（Append）已有地图，极大扩展了单目 SLAM 在多房间/大场景下的适用范围。

---

## 6. 异步全局重定位 (Async Global Relocalization)

当载入已有地图后，系统依靠独立的 `GlobalReloc` 后台线程在无感状态下进行空间对齐：

1. **倒排索引快照**: `Tracking` 线程抓取当前帧特征描述子生成快照。
2. **BoW 快速检索**: 匹配历史地图中的候选关键帧。
3. **EPnP 求解与 RANSAC 验证**: 计算当前位姿到历史地图坐标系的变换矩阵 $\mathbf{T}_{map\_from\_slam}$。
4. **EMA 移动平均平滑**:
   为了防止对齐瞬间 AR 画面发生剧烈跳变，系统使用指数移动平均（EMA）在连续 3 帧内平滑过渡变换矩阵：
   $$\mathbf{T}_{smooth} = (1 - \alpha) \cdot \mathbf{T}_{smooth} + \alpha \cdot \mathbf{T}_{new}$$

---

## 7. 界面控制与操作指南 (User Operation Guide)

### 7.1 初始化操作技巧
1. **平移视差**: 打开应用后，请保持手机平缓地向左/向右平移（10-20 cm），切勿仅原地旋转手机，单目 SLAM 需要平移视差来恢复深度。
2. **纹理丰富**: 优先面向纹理丰富的桌面、海报或地面，避免面对纯色白墙或剧烈反光物体。

### 7.2 控件功能说明表

| 界面控件 | 功能说明 |
| :--- | :--- |
| **创建 AR 物体** | 在检测到的平面上放置 3D glTF/GLB 模型，支持单指拖拽、双指缩放 |
| **保存地图** | 将当前 SLAM 场景点云与放置的 AR 物体持久化保存至本地 |
| **加载地图** | 弹出地图列表对话框，选择历史地图载入并启动后台异步重定位 |
| **地图列表 / 管理** | 查看已保存地图的关键帧数、地图点数、文件大小，支持一键删除 |
| **点云显示切换** | 循环切换显示全地图点云（绿色）、当前跟踪点云（蓝色）或关闭点云显示 |
| **3DoF 立方体** | 切换至方向传感器控制的 3DoF 立方体演示模式 |
| **虚拟摇杆** | 界面右下角/左下角浮动摇杆，用于精确旋转选中的 3D AR 模型 |
