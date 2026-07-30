# 系统架构与操作 (System Architecture & Operation)

本文档详细描述了 Android_ORB-SLAM2s 的系统架构分层、数据处理管道、核心状态机、多地图管理、AR 工作流以及操作指南。

---

## 1. 系统架构分层 (System Architecture)

系统采用三层架构设计，确保计算密集型的 SLAM 算法与 UI 渲染高效解耦。

```
┌─────────────────────────────────────────────────────┐
│  Java 层 (app 模块)                                 │
│  ┌───────────────────┐  ┌────────────────────────┐  │
│  │ ArCamUIActivity    │  │ GLRootView             │  │
│  │ 相机控制 (CameraX) │  │ OpenGL ES 2.0 渲染     │  │
│  │ 触摸事件处理       │  │ AR 物体渲染            │  │
│  │ UI 控制面板        │  │ 点云/轨迹可视化        │  │
│  └────────┬──────────┘  └────────────────────────┘  │
│           │                                         │
│  ┌────────▼──────────┐  ┌────────────────────────┐  │
│  │ NativeHelper      │  │ WebServer              │  │
│  │ JNI 声明 + 回调    │  │ 内置 HTTPS 服务器      │  │
│  │ MapManager        │  │ 浏览器远程 SLAM        │  │
│  └────────┬──────────┘  └────────────────────────┘  │
├───────────┼─────────────────────────────────────────┤
│  JNI 层 (MenthaAR 模块)                             │
│  ┌────────▼──────────┐                              │
│  │ native-lib.cpp    │                              │
│  │ 图像预处理/下采样  │                              │
│  │ 全局状态管理       │                              │
│  │ 平面检测调度       │                              │
│  │ 地图切换逻辑       │                              │
│  │ AR 对象管理        │                              │
│  └────────┬──────────┘                              │
├───────────┼─────────────────────────────────────────┤
│  C++ 核心层 (MenthaAR 模块)                         │
│  ┌──────────────────────────────────────────────┐   │
│  │  Tracking (主线程)                            │   │
│  │   实时位姿估计 | 特征提取 | 局部地图跟踪       │   │
│  │   ┌──────────────────────────────────┐       │   │
│  │   │ GlobalReloc (后台线程)           │       │   │
│  │   │ BoW + EPnP + 平滑对齐            │       │   │
│  │   └──────────────────────────────────┘       │   │
│  ├──────────────────────────────────────────────┤   │
│  │  LocalMapping (后台线程)                     │   │
│  │   关键帧处理 | 局部 BA | 地图点剔除           │   │
│  ├──────────────────────────────────────────────┤   │
│  │  LoopClosing (后台线程)                      │   │
│  │   闭环检测 | Sim3 优化 | 位姿图优化            │   │
│  └──────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────┘
```

### 1.1 Java 层 (app 模块: `com.orb.slam2s`)

**职责**: UI 呈现、相机控制、触摸交互、AR 渲染。

| 包 | 类 | 职责 |
|----|----|------|
| `ui` | `ArCamUIActivity` | 主 Activity，相机初始化、UI 控制面板、Web 服务器管理 |
| `ui` | `CameraGLView` | CameraX 预览视图 |
| `ui` | `CameraGLViewBase` | 相机视图基类与帧回调接口 |
| `ui` | `ModelActivity` | 独立的 3D 模型查看 Activity |
| `ui` | `PrivacyConsentActivity` | 隐私协议同意页面 |
| `ui` | `JoystickView` | AR 物体旋转摇杆控制 |
| `rendering/gles` | `GLRootView` | OpenGL ES 根渲染视图 |
| `rendering/gles` | `FilamentAspectSurfaceView` | Google Filament 3D 渲染表面 |
| `rendering/gles` | `OrthoFilter` | 正交投影滤镜（相机画面渲染） |
| `rendering/gles` | `BitmapTexture` | 位图纹理加载与缓存 |
| `rendering/gles` | `GLAbsProgram` | OpenGL 着色器程序抽象 |
| `rendering/render` | `ModelRendererWrapper` | GLB/glTF 3D 模型渲染器（Filament） |
| `rendering/render` | `ThreeDofCubeRenderer` | 3DoF 模式立方体渲染 |
| `rendering/geometry` | `Plain` | 平面几何体渲染 |
| `server` | `WebServer` | 内置 HTTPS Web 服务器 |
| `sensors` | `OrientationSensor` | 3DoF 方向传感器管理 |
| `utils` | `TouchHelper` | 触摸手势（拖动、缩放）处理 |
| `compat` | `DeviceCompat_RokidGlass3` | Rokid Glass 3 设备兼容适配 |

### 1.2 JNI 桥接层 (MenthaAR 模块: `native-lib.cpp`)

**职责**: Java 与 C++ 核心的桥梁，统一管理全局状态。

核心功能：
- **图像预处理**: 半分辨率下采样（`cv::resize`，面积缩小为 1/4），消除图像畸变
- **全局状态管理**: SLAM 系统指针、相机内参、平面对象、AR 对象列表、多地图数据
- **线程安全**: 三把互斥锁 (`gSlamPtrLock`, `gMapDataMutex`, `gMapPointsMutex`) 保护并发访问
- **地图切换**: 检测 SLAM 系统的地图 ID 变化，自动切换对应的 AR 场景信息
- **SLAM 丢失恢复**: 自动检测 LOST 状态，超时（3 秒）后执行轻量级重置

### 1.3 C++ 核心层 (MenthaAR 模块)

**SLAM 主线程**:
- `Tracking`: 实时位姿估计，处理每一帧图像，目标 30fps。
- `GlobalReloc` (独立异步线程): 后台持续运行全局重定位，实现当前 SLAM 与加载地图的对齐。

**后台线程**:
- `LocalMapping`: 关键帧处理、局部 BA 优化、地图点/关键帧冗余剔除。
- `LoopClosing`: 闭环检测、Sim3 优化、全局位姿图优化。

## 2. 数据处理管道 (Data Processing Pipeline)

### 2.1 主处理流程

图像数据从相机采集到位姿输出的完整流程：

```
CameraX (Java)
   │
   ▼
onCameraFrame() ──→ mGray + mRgba (OpenCV Mat)
   │
   ├── initFinished && slamInitialized?
   │       YES: 继续处理
   │       NO:  返回原始帧（仅渲染预览）
   │
   ▼
nativeProcessFrameMat() ──→ JNI 桥接
   │
   ▼
processImage() (native-lib.cpp)
   │
   ├── gEnableSLAM == false ?
   │       YES: 清空跟踪数据，返回状态 0
   │       NO:  继续
   │
   ├── cv::resize(image, imgSmall, 1/DOWNSCALE_FACTOR)
   │   将 1280x720 → 640x360 (面积 1/4)
   │
   ├── gSlamPtrLock.lock() — 仅拷贝指针（极短临界区）
   ├── currentSlamSys = slamSys
   ├── gSlamPtrLock.unlock()
   │
   ├── currentSlamSys->TrackMonocular(imgSmall, timestamp)
   │    ├── ORB 特征提取 (8 层金字塔)
   │    ├── 位姿预测 (恒速模型 / 参考帧)
   │    ├── 局部地图跟踪
   │    └── 关键帧决策
   │    └── return Tcw (4x4 位姿矩阵)
   │
   ├── vMPs = slamSys->GetTrackedMapPoints()
   │
   ├── 地图切换检测 (Map ID 变更)
   │   └── 自动切换 AR 上下文
   │
   ├── AR 对象绘制条件判断
   │   ├── status == 2 (OK)
   │   ├── pPlane != nullptr
   │   └── alignmentOK (地图加载时检查)
   │
   ├── SLAM 丢失检测
   │   └── LOST > 3s → slamSys->Reset(true)
   │
   ├── 地图点云绘制（绿色：全地图点云）
   │   └── slamSys->GetAllMapPoints() + drawAllMapPoints()
   │
   └── 跟踪特征点绘制（蓝色：当前帧跟踪点）
       └── drawTrackedPoints()
```

### 2.2 动态分辨率适配

系统支持**任意相机分辨率**，核心内参在 640x360（SLAM 工作基准分辨率）下标定，运行时可动态缩放：

```cpp
void updateScaledIntrinsics(int cameraWidth, int cameraHeight) {
    int slamWidth = cameraWidth / 2;   // 内部分辨率 = 相机分辨率的一半
    int slamHeight = cameraHeight / 2;
    
    float scaleX = (float)slamWidth / BASE_SLAM_WIDTH;   // 640
    float scaleY = (float)slamHeight / BASE_SLAM_HEIGHT;  // 360
    
    gScaledFx = gBaseFx * scaleX;
    gScaledFy = gBaseFy * scaleY;
    gScaledCx = gBaseCx * scaleX;
    gScaledCy = gBaseCy * scaleY;
}
```

当设备旋转或相机参数变更时，Java 层通过 `nativeUpdateResolution()` 同步更新：
- 缩放内参
- 重新计算 OpenGL 投影矩阵
- 同步更新 SLAM 核心模块的校准参数

## 3. 核心状态机 (Core State Machine)

### 3.1 跟踪状态定义

| 状态枚举 | 值 | 含义 |
|----------|----|------|
| `SYSTEM_NOT_READY` | -1 | 系统未启动或资源未加载 |
| `NO_IMAGES_YET` | 0 | 系统已就绪，等待图像输入 |
| `NOT_INITIALIZED` | 1 | 图像已输入，但尚未完成初始化 |
| `OK` | 2 | 跟踪正常，位姿有效 |
| `LOST` | 3 | 跟踪丢失，位姿无效 |

### 3.2 状态流转

```
SYSTEM_NOT_READY
    │  Load Vocabulary 成功
    ▼
NO_IMAGES_YET
    │  第一帧图像到达
    ▼
NOT_INITIALIZED
    │  并行初始化 (H + F 双模型)
    │  ┌── Homography (假设平面场景) ──┐
    │  ├── Fundamental (假设非平面)   ──┤
    │  └── 自动选择评分高者           ──┘
    ▼
  ┌─────┐
  │ OK  │ ←── 正常跟踪状态
  └──┬──┘
     │  特征不足 / 快速运动
     ▼
  ┌──────┐
  │ LOST │ ←── 跟踪丢失
  └──┬───┘
     │  Relocalization 成功 → 回到 OK
     │  LOST 持续 3 秒 → Reset(true)
     │  （保留加载的地图，仅清除跟踪状态）
     ▼
  NOT_INITIALIZED (重新初始化)
```

### 3.3 核心操作

**并行初始化** (Parallel Initialization):
在 `NOT_INITIALIZED` 阶段，系统同时启动两个线程分别计算：
- **单应性矩阵 (Homography)**: 假设场景是平面的
- **基础矩阵 (Fundamental)**: 假设场景是非平面的

并行执行 RANSAC 迭代后，根据评分比率 $S_H / (S_H + S_F)$ 自动选择最优模型。若比率 > 0.40 则使用 Homography，否则使用 Fundamental。

**丢失自动重置** (Auto Reset):
进入 `LOST` 状态后，JNI 层会持续计时。若 LOST 持续超过 3 秒（`LOST_RESET_TIMEOUT`），系统自动执行 `Reset(true)`（保留地图），重新进入初始化模式，防止用户长时间等待。

**SLAM 运行时开关**:
用户可以在运行中通过 Java 层调用 `setEnableSLAM(false)` 完全关闭 SLAM 处理。关闭后：
- 不再调用 `TrackMonocular()`
- 清空跟踪缓存
- 不渲染任何 AR 对象
适用于需要暂时释放计算资源（如后台下载、高帧率游戏）的场景。

## 4. 多地图管理 (Multi-Map System)

### 4.1 子地图机制

项目在多地图支持方面对原始 ORB-SLAM2 进行了重大扩展：

```cpp
// System.h
std::vector<Map*> mvpMaps;       // 多地图容器
void CreateNewMap();              // 跟踪丢失时创建子地图
void SwitchToMap(Map* pMap);      // 切换到指定地图
void LoadMap(filename, mapId, append); // 加载地图 (ID + 追加模式)
```

**子地图创建条件**:
- 跟踪连续丢失 30 帧（约 1 秒 @ 30fps）
- 创建后有 150 帧冷却期，防止高频触发
- 子地图最大数量限制 10 个，超出时删除最旧的

### 4.2 地图加载与切换

地图加载支持三种模式：

| 模式 | 说明 |
|------|------|
| `LoadMap(path, 0, false)` | 默认模式，ID=0，覆盖当前地图 |
| `LoadMap(path, id, false)` | 指定 ID 加载，覆盖同 ID 地图 |
| `LoadMap(path, id, true)` | 追加模式，保留现有地图，增量添加 |

**地图切换流程**:
1. JNI 层调用 `slamSys->LoadMap()` 加载地图
2. SLAM 核心异步建立参考缓存（倒排索引 + 空间网格）
3. 后台 `GlobalReloc` 线程持续运行，尝试与加载地图对齐
4. 对齐成功后，`GetCurrentMapId()` 返回值变化
5. JNI 层检测到 Map ID 变更，经过 `MAP_SWITCH_THRESHOLD`（3 帧）确认后切换 AR 上下文
6. AR 平面和对象自动恢复到新地图的坐标系

### 4.3 地图持久化格式

系统使用双文件策略保存完整的场景信息：

**SLAM 地图文件 (`.bin`)**:
- 魔数: `0x4D415031` ("MAP1")
- 版本: 1
- 内容: 关键帧（位姿、关键点、描述子）、地图点（坐标、描述子、法向量、深度范围）
- 用途: 重定位、闭环、构建共视流形

**AR 信息文件 (`.arinfo`)**:
- 魔数: `0x4152494E` ("ARIN")
- 版本: 1
- 内容: 检测到的平面（法向量、原点）、所有虚拟物体（模型矩阵、ID）
- 用途: 加载地图并成功重定位后，自动恢复 AR 场景

**元数据文件 (`.json`)**:
- 由 Java 层的 `MapManager` 管理
- 内容: 地图名称、关键帧数、地图点数、创建时间、文件大小、是否包含平面
- 用途: 在地图列表中显示详细信息，支持按时间排序

## 5. 异步重定位 (Async Relocalization)

### 5.1 架构设计

异步重定位是项目的核心创新之一。它通过独立的 `GlobalReloc` 后台线程持续运行，实现当前 SLAM 系统与加载地图的无缝对齐。

```
主跟踪线程 (Tracking)              后台重定位线程 (GlobalReloc)
       │                                   │
       │  生产快照 (描述子+关键点+位姿)      │
       │  ───────────────────────────────►  │
       │                                   │
       │                                   │  1. BoW 倒排索引检索候选
       │                                   │  2. 空间网格搜索候选
       │                                   │  3. KNN + Ratio Test 匹配
       │                                   │  4. EPnP + RANSAC 求解
       │                                   │
       │  ◄─────────────────────────────── │
       │  消费对齐结果 (T_map_from_slam)    │
       │                                   │
       │  将加载地图点投影到当前帧绑定       │
       │  (BindLoadedMapPoints)            │
       │                                   │
       │  更新相机位姿 (对齐后)             │
```

### 5.2 快照机制

- **快照生成**: 主线程将当前帧的描述子、关键点及临时位姿打包成快照，放入无锁队列（原子版本号机制 `mSnapSeqProduced`/`mSnapSeqConsumed`）
- **智能调度**: 跟踪稳定时降低后台线程频率（80ms 睡眠间隔）；跟踪不稳定或未对齐时全速运行
- **快照绑定**: 对齐成功后，主线程将加载地图中的点投影到当前帧，实现当前序列与历史地图的融合（每帧最多绑定 50 个点）

### 5.3 平滑对齐

使用指数移动平均 (EMA) 减少对齐变换的帧间抖动：

$$T_{smooth} = (1-\alpha) \cdot T_{smooth} + \alpha \cdot T_{new}$$

- **动态权重**: $\alpha$ 根据匹配内点数和置信度动态调整
- **跳帧更新**: 每 3 帧才更新一次平滑对齐，降低噪声影响
- **正交化修正**: 每次更新后对旋转矩阵进行 SVD 重构，强制保持正交性

### 5.4 重定位结果发布/消费

使用生产者-消费者模式，后台线程产生对齐结果后通过原子序列号机制发布：

```cpp
struct RelocAlignResult {
    cv::Mat T_map_from_slam;  // 4x4 对齐变换
    int inliers;              // 内点数
    float confidence;         // 置信度
    double ts;                // 时间戳
    int mapId;                // 目标地图 ID
};
```

## 6. AR 工作流 (AR Workflow)

### 6.1 平面检测

1. SLAM 初始化完成后，JNI 层可随时发起平面检测请求
2. `detectPlane()` 收集当前帧可见的地图点
3. 使用 RANSAC（50 次迭代）+ SVD 分解拟合最优平面
4. 构建平面坐标系变换矩阵 $\mathbf{T}_{pw}$
5. 更新 AR 模型矩阵，使虚拟物体渲染在检测到的平面上

### 6.2 AR 对象管理

C++ 端统一管理 AR 对象状态：

```cpp
struct ArObjectInfo {
    float modelMatrix[16];  // 模型矩阵
    std::string objectId;   // 对象标识符
    bool isValid;           // 有效标记
    float scale;           // 缩放系数
};
```

- AR 对象支持多个同时存在
- 支持缩放（捏合手势），缩放范围限制在 0.03~无穷
- 对象列表随地图切换自动切换

### 6.3 AR 绘制条件

AR 对象的绘制由以下条件共同决定（`gShouldDrawArObject`）：

```
should_draw = (status == OK)
           && (pPlane != nullptr)
           && (
                (!planeLoadedFromMap) ||              // 手动检测的平面：直接显示
                (HasMapAlignment())                    // 从地图加载的平面：必须对齐
              )
```

### 6.4 3DoF 独立模式

当 SLAM 不可用时，系统可降级为 3DoF 模式（仅旋转跟踪）：
- 使用 `OrientationSensor`（Android 传感器框架）获取设备朝向
- 独立的 `libMentha_3DOF.so` 库处理姿态解算
- 在视角前方固定距离（默认为 5 米）放置 3DoF 立方体
- 与 SLAM 模式可随时切换，互不干扰

## 7. 内置 Web 服务器 (Web Server)

系统集成了轻量级 HTTPS Web 服务器，支持浏览器远程使用 SLAM：

**功能**:
- 浏览器实时显示 SLAM 预览画面
- 浏览器相机替代本地相机进行 SLAM 处理
- 自动生成二维码，手机扫码即可连接
- 浮动 QR 窗口可拖动（适用于 AR 眼镜投屏场景）

**技术实现**:
- 基于 Java `ServerSocket`，端口 8080
- HTTPS 自签名证书
- 浏览器图像通过 JPEG 编码后传输
- 服务端解码后送入 SLAM 管道处理

## 8. 操作指南 (Operation Guide)

### 初始化最佳实践
1. **避免纯旋转**: 请进行轻微的左右平移（10-20cm），这对单目 SLAM 产生视差至关重要
2. **选择纹理丰富区域**: 如键盘、地毯、海报，避免白墙
3. **保持适当光照**: 避免过暗或过亮环境

### 使用技巧
1. **平面检测**: 多角度（上下左右）观察目标平面，有助于收敛平面法向量
2. **地图保存**: 建图完成后尽量回到原点再保存；在光照稳定、移动缓慢时确保关键帧不模糊
3. **地图加载**: 加载地图后缓慢移动，给后台重定位线程留出对齐时间
4. **点云显示**: 绿色点云 = 全地图点云（显示 SLAM 认知的完整环境），蓝色点云 = 当前帧跟踪到的点

### 界面控制
| 控制组 | 功能 |
|--------|------|
| AR 控制 | 创建 AR 物体、3DoF 立方体 |
| 地图控制 | 保存地图、加载地图、地图列表、地图管理（删除/详情） |
| SLAM 控制 | 重置 SLAM、SLAM 开关 |
| 显示控制 | 点云显示开关、Web 服务器 |
| 其他 | 帧率显示、地图统计信息 |

### Web 远程访问
1. 点击 "开启 Web 服务" 按钮
2. 使用手机/电脑浏览器扫码二维码
3. 浏览器的相机画面将作为 SLAM 输入
4. 支持 HTTPS 加密传输
