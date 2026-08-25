# 核心算法原理 (Core Algorithm Theory)

本文档深入阐述 **Android_ORB-SLAM2s** 系统的数学基础、推导过程与核心算法流程。内容涵盖视觉里程计位姿优化、单目初始化、局部建图 BA、Sim3 闭环求解、SVD 平面检测以及后台异步全局重定位。

---

## 1. 符号约定

| 符号 | 含义 |
| :--- | :--- |
| $\mathcal{F}_w$ | 世界坐标系 (World Frame) |
| $\mathcal{F}_c$ | 相机坐标系 (Camera Frame) |
| $\mathbf{K} \in \mathbb{R}^{3 \times 3}$ | 相机内参矩阵 |
| $\mathbf{T}_{cw} \in SE(3)$ | 从世界坐标系到相机坐标系的变换矩阵 |
| $\mathbf{R} \in SO(3)$ | 3x3 旋转矩阵 |
| $\mathbf{t} \in \mathbb{R}^3$ | 3x1 平移向量 |
| $\mathbf{X}_w \in \mathbb{R}^3$ | 世界坐标系下的 3D 点坐标 $[X_w, Y_w, Z_w]^T$ |
| $\boldsymbol{\xi} \in \mathfrak{se}(3)$ | 位姿的李代数表示 |

---

## 2. 视觉里程计与位姿跟踪 (Visual Odometry & Tracking)

### 2.1 针孔相机投影模型

相机内参矩阵 $\mathbf{K}$ 定义为：

$$\mathbf{K} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix}$$

对于世界坐标系中的 3D 点 $\mathbf{P}_w = [X_w, Y_w, Z_w]^T$，其在当前相机坐标系下的坐标 $\mathbf{P}_c = [X_c, Y_c, Z_c]^T$ 为：

$$\mathbf{P}_c = \mathbf{R}_{cw} \mathbf{P}_w + \mathbf{t}_{cw}$$

将 $\mathbf{P}_c$ 投影到像素平面，得到像素平面坐标 $\mathbf{u} = [u, v]^T$：

$$\mathbf{u} = \pi(\mathbf{P}_c) = \begin{bmatrix} f_x \frac{X_c}{Z_c} + c_x \\ f_y \frac{Y_c}{Z_c} + c_y \end{bmatrix}$$

### 2.2 基于李代数 $\mathfrak{se}(3)$ 的位姿优化

位姿跟踪的核心是最小化观测特征点与投影点之间的**重投影误差（Reprojection Error）**：

$$\mathbf{e} = \mathbf{u}_{obs} - \pi(\mathbf{T}_{cw} \mathbf{P}_w)$$

使用左乘扰动模型对李代数 $\boldsymbol{\xi} \in \mathfrak{se}(3)$ 线性化。设扰动量为 $\delta \boldsymbol{\xi} = [\delta \mathbf{\rho}, \delta \boldsymbol{\phi}]^T$，一阶泰勒展开式为：

$$\mathbf{e}(\boldsymbol{\xi} \oplus \delta \boldsymbol{\xi}) \approx \mathbf{e}(\boldsymbol{\xi}) + \mathbf{J} \delta \boldsymbol{\xi}$$

其中雅可比矩阵 $\mathbf{J} = \frac{\partial \mathbf{e}}{\partial \delta \boldsymbol{\xi}} \in \mathbb{R}^{2 \times 6}$ 为：

$$\mathbf{J} = -\begin{bmatrix}
\frac{f_x}{Z_c} & 0 & -\frac{f_x X_c}{Z_c^2} & -\frac{f_x X_c Y_c}{Z_c^2} & f_x \left(1 + \frac{X_c^2}{Z_c^2}\right) & -\frac{f_x Y_c}{Z_c} \\
0 & \frac{f_y}{Z_c} & -\frac{f_y Y_c}{Z_c^2} & -f_y \left(1 + \frac{Y_c^2}{Z_c^2}\right) & \frac{f_y X_c Y_c}{Z_c^2} & \frac{f_y X_c}{Z_c}
\end{bmatrix}$$

系统采用 **Levenberg-Marquardt (LM)** 算法求解高斯-牛顿增量方程：

$$(\mathbf{H} + \lambda \mathbf{I}) \delta \boldsymbol{\xi} = -\mathbf{b}$$

其中 Hessian 矩阵 $\mathbf{H}$ 与残差向量 $\mathbf{b}$ 的计算公式为：

$$\mathbf{H} = \sum \mathbf{J}^T \boldsymbol{\Sigma}^{-1} \mathbf{J}, \quad \mathbf{b} = \sum \mathbf{J}^T \boldsymbol{\Sigma}^{-1} \mathbf{e}$$

---

### 2.3 恒速运动模型 (Constant Velocity Motion Model)

在帧间连续运动假设下，上一帧的相机速度 $\mathbf{V}_{k-1}$ 保持恒定：

$$\tilde{\mathbf{T}}_{cw, k} = \mathbf{V}_{k-1} \mathbf{T}_{cw, k-1}, \quad \text{其中 } \mathbf{V}_{k-1} = \mathbf{T}_{cw, k-1} \mathbf{T}_{cw, k-2}^{-1}$$

优化成功后更新速度 $\mathbf{V}_k$；若恒速模型匹配内点数不足，系统回退至**参考关键帧跟踪**模式。

---

### 2.4 EPnP 算法与单目初始化

#### EPnP 求解
EPnP (Efficient PnP) 将 $n$ 个 3D 地图点表达为 4 个虚拟控制点 $\mathbf{C}_j^w$ ($j=1..4$) 的加权线性组合：

$$\mathbf{P}_i^w = \sum_{j=1}^4 \alpha_{ij} \mathbf{C}_j^w, \quad \text{满足 } \sum_{j=1}^4 \alpha_{ij} = 1$$

在相机坐标系下仍保持该系数不变。构建约束矩阵 $\mathbf{M} \mathbf{x} = \mathbf{0}$ 后通过 SVD 闭式解求得控制点相机坐标，进而恢复出位姿 $\mathbf{R}, \mathbf{t}$。

#### 单目初始化 (Monocular Initialization)
单目初始化阶段并行求解**单应性矩阵 $\mathbf{H}_{21}$**（假设场景为平面）与**基础矩阵 $\mathbf{F}_{21}$**（假设场景非平面）：

$$S_H = \sum_i \rho\left(d^2(\mathbf{x}_{2i}, \mathbf{H}_{21} \mathbf{x}_{1i})\right) + \rho\left(d^2(\mathbf{x}_{1i}, \mathbf{H}_{21}^{-1} \mathbf{x}_{2i})\right)$$

根据结构评分比率 $R_H = \frac{S_H}{S_H + S_F}$：若 $R_H > 0.40$，选择 Homography 恢复 $\mathbf{R}, \mathbf{t}$；否则选择 Fundamental 矩阵。通过三角化（Triangulation）恢复出初始地图点。

---

## 3. 局部建图与 BA (Local Mapping)

### 3.1 共视关系图 (Covisibility Graph)

为了保证移动端计算复杂度不随地图扩大而无限增长，系统的局部优化严格限定在共视关系图（Covisibility Graph）局部邻域内：
- **节点**: 关键帧 KeyFrame
- **边**: 两个关键帧若共同观测到超过 15 个相同地图点，则建立一条边，权重等于共享地图点数量。

### 3.2 局部光束法平差 (Local Bundle Adjustment)

局部 BA 优化局部关键帧集合 $\mathcal{K}_L$ 的位姿以及被它们观测到的局部地图点集合 $\mathcal{P}_L$：

$$\min_{\mathbf{T}_i, \mathbf{X}_j} \sum_{i \in \mathcal{K}_L} \sum_{j \in \mathcal{P}_L} \rho \left( \left\| \mathbf{x}_{ij} - \pi(\mathbf{T}_i \mathbf{X}_j) \right\|_{\boldsymbol{\Sigma}_{ij}}^2 \right)$$

使用 Huber 鲁棒核函数 $\rho(\cdot)$ 抑制误匹配离群点的影响。

---

## 4. 回环检测与 Sim3 优化 (Loop Closing)

### 4.1 Sim3 相似变换求解

单目 SLAM 存在不可避免的尺度漂移（Scale Drift），闭环时需要求解 7 自由度的 $Sim(3)$ 变换：

$$\mathbf{S} = \begin{bmatrix} s\mathbf{R} & \mathbf{t} \\ \mathbf{0} & 1 \end{bmatrix} \in Sim(3)$$

闭环线程利用 **Horn 闭式算法**求解四元数与尺度 $s$：
1. 计算两组 3D 匹配点集的质心 $\boldsymbol{\mu}_1, \boldsymbol{\mu}_2$
2. 去质心化得到 $\mathbf{P}'_i, \mathbf{Q}'_i$
3. 构造 4x4 协方差对称矩阵 $\mathbf{N}$，其最大特征值对应的特征向量即为最优旋转四元数 $q$
4. 闭式解计算尺度因子 $s = \sqrt{\frac{\sum \|\mathbf{Q}'_i\|^2}{\sum \|\mathbf{P}'_i\|^2}}$

### 4.2 本质图优化 (Essential Graph Optimization)

闭环确定后，将 $Sim(3)$ 误差沿着本质图（包含生成树、共视边权重 > 100 及闭环边）传播，仅优化关键帧位姿，极快地修正全局轨迹与尺度。

---

## 5. 基于 SVD 的环境平面检测 (Plane Detection)

为了将 3D AR 虚拟模型稳定放置在桌面或地面上，系统内置了高效的平面拟合与对齐算法：

1. **RANSAC 采样拟合平面**：
   从地图点云集合 $\{ \mathbf{P}_i \}$ 中随机采样 3 个点，迭代 50 次拟合平面方程：
   $$a X + b Y + c Z + d = 0$$
   选取内点数量最多的结果，得到最优化内点集 $\{ \mathbf{P}_{\text{inlier}} \}$。

2. **构建协方差矩阵与 SVD 分解**：
   利用内点构建矩阵 $\mathbf{A} \in \mathbb{R}^{N \times 4}$，进行奇异值分解 (SVD)：
   $$\mathbf{A} = \mathbf{U} \boldsymbol{\Sigma} \mathbf{V}^T$$
   矩阵 $\mathbf{V}$ 中最小奇异值对应的列向量即为精确平面法向量 $\mathbf{n} = [a, b, c, d]^T$。

3. **Rodrigues 公式计算旋转矩阵**：
   使用 Rodrigues 公式计算将平面法向量 $\mathbf{n}$ 旋转至坐标轴 $Y$ 轴单位向量 $\mathbf{u}_y = [0, 1, 0]^T$ 的旋转矩阵 $\mathbf{R}_{pw}$：
   $$\mathbf{R}_{pw} = \mathbf{I} + \sin\theta [\mathbf{k}]_{\times} + (1 - \cos\theta) [\mathbf{k}]_{\times}^2$$
   其中旋转轴 $\mathbf{k}$ 与旋转角 $\theta$ 的计算公式为：
   $$\mathbf{k} = \frac{\mathbf{n} \times \mathbf{u}_y}{\|\mathbf{n} \times \mathbf{u}_y\|}, \quad \theta = \arccos(\mathbf{n} \cdot \mathbf{u}_y)$$

4. **构建变换矩阵 $\mathbf{T}_{pw}$**：
   结合旋转矩阵与平面质心平移量，构建从世界坐标系到平面坐标系的变换矩阵 $\mathbf{T}_{pw}$。

---

## 6. 异步全局重定位算法 (Async Global Relocalization)

当在移动端加载已有 `.bin` 地图后，系统启动 `GlobalReloc` 后台线程：

1. **倒排索引快照 (Inverted Index Snapshot)**:
   根据 DBoW2 字典树建立 `WordID -> List<MapPoint*>` 倒排索引，使得全局搜索复杂度从 $O(N)$ 降至 $O(1)$。
2. **安全 PnP 校验 (`SolvePnPSafe`)**:
   强制要求 3D-2D 匹配点数 $N \ge 6$ 才启动 EPnP + RANSAC；计算过程使用 `double` 精度的矩阵解算，防止移动端单精度浮点溢出导致的 NaN 异常。
3. **快照投影绑定 (`BindLoadedMapPointsUsingSnapshots`)**:
   重定位成功后，主线程将载入地图中的地图点按投影关系绑定到当前帧，每帧控制最多绑定 50 个点，平滑实现地图融合。
