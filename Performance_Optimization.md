# 性能优化 (Performance Optimization)

针对移动端（Android/ARM）有限的计算资源，本项目在代码、算法和编译层面实施了深度优化。以下是完整的优化方案。

---

## 1. 特征提取优化 (Feature Extraction)

### 1.1 三角函数查找表 (Trigonometric LUT)

**问题**: 描述子计算中需要对每个关键点进行旋转变换，频繁调用 `sin()` 和 `cos()` 成为性能瓶颈。

**方案**: 预计算 `sineTable[361]` 和 `cosineTable[361]`，将角度量化为整数索引（精度 1°）。量化误差 $\epsilon < 0.5°$，对描述子鲁棒性影响可忽略。

```cpp
int angleIdx = (int)(kpt.angle + 0.5f);
if(angleIdx < 0) angleIdx += 360;
if(angleIdx >= 360) angleIdx -= 360;
float a = cosineTable[angleIdx];
float b = sineTable[angleIdx];
```

**效果**: 消除了描述子计算中的所有超越函数调用。

### 1.2 灰度质心法加速 (IC_Angle Optimization)

利用圆形的几何对称性减少计算量：

- **对称性利用**: $m_{10}$ 的计算利用 $u$ 和 $-u$ 的对称关系 `u * (val_plus - val_minus)`，减少一半乘法
- **行指针预计算**: `ptr_plus` 和 `ptr_minus` 在循环外计算，避免循环内重复的 `y * step` 乘法
- **边界预计算**: `umax` 向量预先计算每一行的最大横坐标，避免每次判断边界时的 `sqrt` 运算
- **四点同时处理**: 每个 $(u,v)$ 位置同时处理四个对称点 $(u,v), (-u,v), (u,-v), (-u,-v)$

### 1.3 描述子计算向量化

使用位操作和循环展开加速二进制测试，将 8 对比较操作打包为单个字节：

```cpp
for (int i = 0; i < 32; ++i, pattern += 16) {
    int t0, t1, val;
    t0 = GET_VALUE(0); t1 = GET_VALUE(1);  val = t0 < t1;
    t0 = GET_VALUE(2); t1 = GET_VALUE(3);  val |= (t0 < t1) << 1;
    // ... 8对比较展开
    desc[i] = (uchar)val;
}
```

### 1.4 自适应四叉树分布 (OctTree Distribution)

将图像分割为网格，若某节点内特征点过多则分裂为 4 个子节点，当节点数达到目标特征数时停止分裂。强制特征点在纹理弱区域也能提取，防止特征点堆积在纹理丰富区域。

### 1.5 双阈值 FAST 检测

每个网格先尝试高阈值（`iniThFAST = 20`），若未检测到足够角点（≤ 3）则回退至低阈值（`minThFAST = 7`），确保在弱纹理区域也能提取到特征点。

## 2. 空间索引与匹配优化 (Spatial Indexing & Matching)

### 2.1 空间网格哈希 (Grid Hash)

`Frame` 类中维护固定大小的网格 `mvGrid[FRAME_GRID_COLS=64][FRAME_GRID_ROWS=48]`，构建时将所有关键点按坐标分配到对应网格单元。查询时仅检查以目标点为中心的 $3\times3$ 网格单元，将邻域搜索从 $O(N)$ 降至 $O(1)$。

### 2.2 词袋加速匹配 (BoW Matching)

利用 DBoW2 的词汇树结构，仅对属于**同一词汇叶节点**的特征点进行暴力匹配，使用 `lower_bound` 快速跳过非重叠的 Word ID。将 $O(N^2)$ 降级为 $O(N \times \bar{k})$。

### 2.3 旋转一致性检测 (Orientation Consistency)

构建 30 个 bin 的直方图统计所有匹配对的方向差 $\Delta \theta = \theta_{curr} - \theta_{ref}$，仅保留票数最高的前 3 个主方向 bin 中的匹配。在不进行 RANSAC 的情况下即可滤除绝大部分误匹配。

### 2.4 整数乘法优化

在旋转直方图筛选中，使用整数乘法替代浮点运算：
```cpp
// 原始: if(max2 < 0.1f * max1)
// 优化: 使用整数乘法避免浮点
if(max2 * 10 < max1) { ind2=-1; ind3=-1; }
```

### 2.5 延迟平方根计算

在投影匹配的距离检查中使用平方距离比较，仅在通过筛选后计算实际距离：

```cpp
const float distSq = dx*dx + dy*dy + dz*dz;
if(distSq < minDistSq || distSq > maxDistSq) continue;
const float dist = sqrt(distSq);  // 仅在必要时计算
```

## 3. 内存与数学运算优化 (Memory & Math)

### 3.1 内存预分配

- `std::vector` 使用 `reserve()` 预分配，避免扩容重分配与拷贝
- 旋转直方图每个 bin `reserve(500)`
- 特征点容器 `reserve(nfeatures * 10)`
- 网格单元根据平均密度预分配

### 3.2 图像金字塔边界填充

预分配带边界的完整图像，通过 `Rect` 操作选取 ROI，避免每层金字塔的边界判断和条件分支：

```cpp
Size wholeSize(sz.width + EDGE_THRESHOLD*2, sz.height + EDGE_THRESHOLD*2);
Mat temp(wholeSize, image.type());
mvImagePyramid[level] = temp(Rect(EDGE_THRESHOLD, EDGE_THRESHOLD, sz.width, sz.height));
```

### 3.3 逆内参缓存

`Frame` 对象维护 `invfx`, `invfy`，将投影运算中的除法转换为乘法。

### 3.4 SIMD 汉明距离

描述子匹配自动调用 OpenCV 优化的 `NORM_HAMMING`，在 ARM 上利用 NEON 指令集（`vcnt`）并行计算汉明距离。

### 3.5 中值描述子加速

`ComputeDistinctiveDescriptors` 使用 `std::nth_element`（$O(N)$）而非全排序（$O(N \log N)$）来寻找距离中值最小的代表性描述子。

## 4. 编译期与平台优化 (Compile-time & Platform)

### 4.1 常量折叠与编译时计算

```cpp
const float factorPI = (float)(CV_PI/180.f);  // 编译时计算
```

### 4.2 循环不变量外提

将循环内的不变计算移到循环外，避免每次迭代重复计算。

### 4.3 编译器优化标志

```cmake
-O2 -g -fno-omit-frame-pointer -fno-strict-aliasing -fno-lto
-DANDROID_ARM_NEON=TRUE   # 强制启用 NEON
```

### 4.4 嵌入式资源 (Embedded Resources)

ORB 词汇表和描述子 LUT 通过 CMake 的 `.incbin` 汇编指令直接嵌入 `.so` 文件，无需运行时从文件系统加载：

```cmake
embed_resource(ORBvoc.txt.arm.bin ORBvoc_txt_arm_bin ${EMBEDDED_DIR}/ORBvoc.o)
embed_resource(ORB_LUT.bin ORB_LUT_bin ${EMBEDDED_DIR}/ORB_LUT.o)
```

## 5. 系统架构级优化 (Architecture-level)

### 5.1 半分辨率处理

核心优化。在 JNI 层接收相机图像后立即使用 `cv::resize` 将图像长宽各缩小一半（面积 1/4）。对于特征点法 SLAM，这极大地减少了像素级操作的计算量，是确保移动端达到 30fps 的关键。

### 5.2 轻量级投影函数

实现内联函数 `ProjectPwWithRTK` 手动展开矩阵乘法，避免在热点循环中创建 `cv::Mat` 对象。

### 5.3 原子版本号快照机制

后台重定位线程与主线程之间使用**无锁原子变量**（`std::atomic<unsigned long long>`）协调快照的生产与消费，避免使用 `std::mutex` 的锁争用：

```cpp
std::atomic<unsigned long long> mSnapSeqProduced{0ULL};
std::atomic<unsigned long long> mSnapSeqConsumed{0ULL};
```

### 5.4 Top-K 地图点 UI 同步

使用 `std::partial_sort` 仅筛选 ID 最大的前 50-100 个地图点（最新的），最小化 JNI 数据传输和 OpenGL 渲染开销：

```cpp
std::partial_sort(v.begin(), v.begin() + maxPoints, v.end(), [](auto a, auto b){
    return a->mnId > b->mnId;  // ID 大的在前
});
```

### 5.5 后台线程智能调度

`GlobalReloc` 后台线程根据跟踪质量动态调整运行频率：
- 跟踪稳定 → 低频运行（减少 CPU 占用）
- 跟踪不稳定/未对齐 → 全速运行
- 基于 `std::try_to_lock` 的 UI 线程优化，避免阻塞渲染

### 5.6 SLAM 全开关控制

`setEnableSLAM(false)` 时完全跳过整个 SLAM 管道，包括特征提取、跟踪等所有计算，功耗降至最低。

### 5.7 线程安全的分层锁设计

使用三把互斥锁保护不同粒度的数据：

| 互斥锁 | 保护数据 | 使用策略 |
|--------|---------|---------|
| `gSlamPtrLock` | SLAM 系统指针（极短临界区） | **不可阻塞**：跟踪线程必须快速获取锁，否则跳过 |
| `gMapDataMutex` | 平面、AR 对象、多地图 | 短暂锁定，细粒度更新 |
| `gMapPointsMutex` | 地图点/关键点缓存拷贝 | 无锁读（`try_lock`） |

## 6. 数据库与查询优化 (Database & Query)

### 6.1 倒排索引 (Inverted Index)

`KeyFrameDatabase` 使用 `WordId → List<KeyFrame*>` 的倒排索引结构，仅检索包含特定单词的关键帧，而非遍历整个数据库。

### 6.2 多级剪枝 (Multi-level Pruning)

- **共享词检查**: 忽略共享词汇少于阈值的关键帧
- **Top-K 候选**: 显式截断候选列表（最多 20 个）
- **共视一致性**: 对候选帧进行分组评分而非单独评分

### 6.3 后台匹配分块处理

将大规模匹配分为多个批次（`matchChunk = 2000`），避免单次匹配阻塞后台线程。

## 7. 优化效果总结表

| 优化模块 | 优化手段 | 核心算法 | 影响 |
|---------|---------|---------|------|
| 特征提取 | 三角函数 LUT | 预计算查找表 | 大幅减少 CPU 计算 |
| 特征提取 | IC_Angle 对称性 | 圆形对称优化 | 减少 50% 乘法 |
| 特征提取 | 四叉树分布 | 泊松盘近似 | 特征均匀分布 |
| 空间索引 | 网格哈希 | $O(1)$ 空间查询 | 核心加速 |
| 特征匹配 | 词袋加速 | 倒排索引 + 剪枝 | 极速匹配 |
| 特征匹配 | 旋转一致性 | 直方图统计 | 高效外点剔除 |
| 跟踪 | 轻量级投影 | 矩阵手动展开 | 减少内存分配 |
| 位姿求解 | 安全 PnP | EPnP + RANSAC | 数值鲁棒性 |
| UI 同步 | Top-K 偏序 | `partial_sort` | 最小化传输 |
| 后台重定位 | 原子版本号 | 无锁快照 | 零阻塞 |
| 图像处理 | 半分辨率 | 面积 1/4 降采样 | 移动端关键优化 |
| 资源加载 | `.incbin` 嵌入 | 汇编指令嵌入 | 零文件 IO |

## 8. Mentha 性能分析器 (Profiler)

项目包含可选的性能分析工具 `MenthaProfiler`，由 CMake 变量 `MENTHA_DEVELOP_MODE` 控制开关（默认关闭）。

**功能**:
- 基于 RAII 的自动计时（`VT_PROFILE_FUNCTION()` 宏）
- 高精度时间戳（`std::chrono::high_resolution_clock`，纳秒级）
- Chrome Trace Event 格式输出，可直接在 `chrome://tracing` 中可视化
- 输出到 `.bin` 文件（如 `mentha_profile.bin`）

**使用方式**:
```cmake
set(MENTHA_DEVELOP_MODE ON)  # 在 CMakeLists.txt 中开启
```

```cpp
VT_PROFILE_INITIALIZE(path + "/mentha_profile.bin");
// ... SLAM 运行中 ...
VT_PROFILE_SHUTDOWN();
```

分析器在发布版本中完全关闭（所有宏展开为空），零运行时开销。
