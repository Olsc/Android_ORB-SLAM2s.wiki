# 核心算法原理 (Core Algorithms)

本文档详细阐述了系统的数学原理与核心算法实现。

## 1. 符号约定

*   **世界坐标系**: $\mathcal{F}_w$
*   **相机坐标系**: $\mathcal{F}_c$
*   **变换矩阵**: $\mathbf{T}_{cw} \in SE(3)$ 表示从世界系到相机系的变换。
*   **投影模型**: 针孔相机模型 $\pi(\cdot)$。

## 2. 视觉里程计 (Visual Odometry)

### 2.1 基于李代数的位姿优化
系统通过最小化重投影误差来优化位姿。误差函数定义为：
$$
\mathbf{e} = \mathbf{u}_{obs} - \pi(\mathbf{T}_{cw} \mathbf{P}_w)
$$
通过对李代数 $\mathfrak{se}(3)$ 进行线性化，构建高斯-牛顿方程 $(\mathbf{H} + \lambda \mathbf{I}) \delta \boldsymbol{\xi} = -\mathbf{b}$ 迭代求解最优位姿。

### 2.2 运动模型
引入恒速模型 (Constant Velocity Model) 预测下一帧位姿，加速跟踪收敛：
$$
\tilde{\mathbf{T}}_{cw, k+1} = \mathbf{V}_k \mathbf{T}_{cw, k}
$$

### 2.3 单目初始化
并行计算**单应性矩阵 (Homography)** 与 **基础矩阵 (Fundamental)**，通过对称转移误差评分 ($S_H, S_F$) 自动选择最优模型，完成尺度初始化。

## 3. 局部建图 (Local Mapping)

### 3.1 局部光束法平差 (Local BA)
维护局部关键帧与地图点集合，联合优化位姿与点坐标：
$$
E = \sum_{i \in \mathcal{K}_L} \sum_{j \in \mathcal{P}_L} \rho( E_{ij}^T \Omega_{ij} E_{ij} )
$$
使用 Huber 核函数增强对误匹配的鲁棒性。

## 4. 回环检测 (Loop Closing)

### 4.1 Sim3 优化与尺度校正
单目系统存在尺度漂移。检测到回环时，通过求解 **Sim(3)** 变换（旋转、平移、尺度）闭合回路：
$$
\mathbf{S} = \begin{bmatrix} s\mathbf{R} & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
$$
采用 Horn 方法求解初始值，进而进行非线性 Sim3 优化。

## 5. 平面检测算法 (Plane Detection)

为支持 AR 应用，系统实现了环境平面检测：

1.  **SVD 拟合**: 对地图点集构建矩阵 $\mathbf{A}$ 并进行 SVD 分解，最小奇异值对应的特征向量即为平面法向量 $\vec{n}$。
2.  **坐标系对齐**: 利用罗德里格斯公式计算旋转矩阵 $\mathbf{R}_{pw}$，将平面法向量对齐至 Y 轴（Up轴），构建局部平面坐标系 $\mathbf{T}_{pw}$。

## 6. 改进的 ORB 特征提取

系统采用了优化的 ORB 算法：
*   **图像金字塔**: 这种多尺度架构确保了特征的尺度不变性。
*   **双阈值 FAST**: 结合网格搜索，先尝试高阈值，失败则回退至低阈值，保证特征点数量。
*   **四叉树分布**: 使用四叉树算法均匀化特征点分布，极大化信息熵。
*   **Steered BRIEF**:计算具有旋转不变性的二进制描述子。
