# 核心算法原理 (Core Algorithm Theory)

本文档深入阐述了 Android_ORB-SLAM2s 系统的数学基础与核心算法流程。

## 1. 预处理与特征提取 (Preprocessing & Feature Extraction)

### 1.1 ORB (Oriented FAST and Rotated BRIEF)
系统使用 ORB 特征点，具有旋转不变性与尺度不变性，且计算极其高效。

1.  **尺度空间 (Scale Space)**: 构建 8 层图像金字塔，通过缩放因子 $s=1.2$ 进行降采样。
    *   $I_{l} = I \downarrow s^{l}$ (第 $l$ 层图像)
2.  **特征检测 (FAST)**:
    *   使用 FAST-12 角点检测器。
    *   **自适应阈值**: 对每个网格先尝试高阈值 ($T_{high}$)，若点数不足则回退至低阈值 ($T_{low}$)。
    *   **四叉树分布 (QuadTree Distribution)**: 将图像划分为网格，基于四叉树分裂算法，确保特征点在纹理区域均匀分布，极大化信息熵。
3.  **方向计算 (Orientation)**:
    *   计算特征点邻域圆形的灰度质心 $C$:

    $$ m_{pq} = \sum_{x,y} x^{p} y^{q} I(x,y) $$
    
    $$ C = \left( \frac{m_{10}}{m_{00}}, \frac{m_{01}}{m_{00}} \right) $$

    *   特征主方向: $\theta = \arctan2(m_{01}, m_{10})$。
4.  **描述子 (Steered BRIEF)**:
    *   将预定义的 BRIEF 采样模式 $S$ 根据主方向 $\theta$ 进行旋转 $S_{\theta} = \mathbf{R}_{\theta} S$。
    *   构建 256 位二进制描述子，并通过查找表 (LUT) 加速坐标旋转计算。

## 2. 视觉里程计 (Visual Odometry / Tracking)

跟踪模块负责实时计算每一帧的相机位姿 $\mathbf{T}_{cw} \in SE(3)$。

### 2.1 运动模型跟踪 (Track with Motion Model)
假设短时间内相机速度恒定，利用上一帧的速度 $\mathbf{V}_{k-1}$ 预测当前帧位姿：

$$ \tilde{\mathbf{T}}_{cw, k} = \mathbf{V}_{k-1} \mathbf{T}_{cw, k-1} $$

随后，将上一帧观测到的地图点投影到当前帧，进行引导匹配，并优化位姿。

### 2.2 参考关键帧跟踪 (Track Reference KeyFrame)
若恒速模型失效（如运动骤变或跟丢后重找回），改为与最近的关键帧进行 BoW 加速匹配，通过 PnP 求解位姿。

### 2.3 重定位 (Relocalization)
当跟踪丢失（Lost）时，系统进入重定位模式：
1.  **候选检索**: 利用 DBoW2 词袋库检索与当前帧相似的历史关键帧。
2.  **EPnP + RANSAC**: 对每个候选关键帧，使用 Efficient PnP 算法结合 RANSAC 求解位姿。
3.  **位姿优化**: 对内点进行非线性优化，若内点数足够（>50），则重定位成功。

### 2.4 仅定位模式 (Localization Only)
在此模式下，不插入新关键帧，也不进行局部建图。系统仅利用现有地图进行位姿估计，适用于地图已构建完成的 AR 导航场景。

## 3. 局部建图 (Local Mapping)

局部建图线程负责处理新插入的关键帧，维护局部地图的一致性。

### 3.1 概率图模型与共视关系 (Covisibility Graph)
*   **节点**: 关键帧 (KeyFrame)。
*   **边**: 两个关键帧若观测到超过 15 个相同的地图点，则存在一条边，权重为共享点数。
*   系统的所有局部操作（如搜索匹配、融合）均限制在共视关系最强的邻域内进行，保证了算法复杂度与地图总规模无关 ($O(1)$)。

### 3.2 局部光束法平差 (Local Bundle Adjustment)
优化目标：包含当前关键帧及其共视帧（固定帧除外）的所有地图点重投影误差。

$$ E = \sum_{i \in \mathcal{K}_{L}} \sum_{j \in \mathcal{P}_{L}} \rho \left( \| \mathbf{x}_{ij} - \pi(\mathbf{T}_{cw,i} \mathbf{X}_{w,j}) \|_{\Sigma_{ij}}^{2} \right) $$

*   $\mathcal{K}_{L}$: 局部关键帧集合。
*   $\mathcal{P}_{L}$: 局部地图点集合。
*   $\rho(\cdot)$: Huber 鲁棒核函数，抑制外点影响。

### 3.3 地图点剔除策略 (Map Point Culling)
为保持地图稀疏且高质量，严格剔除冗余点：
1.  **坏点**: 不再被两个以上关键帧观测到。
2.  **预测失败**: 投影在图像内但未被匹配到的比例过高 (>25%)。
3.  **冗余**: 被其他更精细尺度（Scale Level 更低）的关键帧观测次数过多。

## 4. 闭环检测与全局优化 (Loop Closing)

闭环线程负责消除累积漂移 (Drift)，维护全局一致性。

### 4.1 闭环检测
1.  **BoW 检索**: 查询数据库，寻找与当前关键帧相似度高的候选关键帧。
2.  **一致性验证**: 验证候选帧及其共视组的时间连续性和几何一致性。

### 4.2 Sim3 求解 (Sim3 Optimization)
单目 SLAM 存在尺度漂移。即使发生了闭环，几何误差也无法仅用 $SE(3)$ 消除。
*   **7 DoF 变换**: 计算当前帧与闭环帧之间的相似变换 $\mathbf{S}_{loop} \in Sim(3)$，包含旋转 $\mathbf{R}$、平移 $\mathbf{t}$ 和尺度因子 $s$。

$$ 
\mathbf{S} = \begin{bmatrix} s\mathbf{R} & \mathbf{t} \\ \mathbf{0} & 1 \end{bmatrix} 
$$

*   **求解**: 使用 Horn 方法（四元数闭式解）进行 RANSAC 初始估计，随后进行 g2o 非线性优化。

### 4.3 全局位姿图优化 (Essential Graph Optimization)
闭环成功后，为了将误差分摊到整个轨迹，进行全局优化。
*   **本质图 (Essential Graph)**: 包含生成树 (Spanning Tree)、强共视边 (权重>100) 和闭环边。
*   **优化**: 仅优化关键帧的位姿（不优化地图点），保持 Sim3 约束，快速修正整个地图的尺度与轨迹。

## 5. 平面检测 (Plane Detection for AR)

专为 AR 虚拟物体放置设计的算法。

### 5.1 算法流程
1.  **点云筛选**: 获取当前帧可见的地图点。
2.  **RANSAC 拟合**: 随机采样 3 点确定平面，统计内点数，迭代寻找最优平面模型 $ax+by+cz+d=0$。
3.  **主元分析 (PCA)**: 对内点集进行 PCA/SVD 分解，进一步精炼平面法向量 $\vec{n}$ 和中心点 $\mathbf{C}$。
4.  **坐标系构建**:
    *   $Z_{ar} = \vec{n}$ (平面法向)
    *   $X_{ar} = \vec{n} \times \vec{g}$ (假设重力方向或随机主轴)
    *   $Y_{ar} = Z_{ar} \times X_{ar}$
    *   构建变换矩阵 $\mathbf{T}_{plane\_world}$，用于将虚拟物体渲染在检测到的平面上。


<p align="center">
  <img src="https://raw.githubusercontent.com/Olsc/Android_ORB-SLAM2s/refs/heads/main/docs/aesthetic_visual_causal_flow_zh.svg" alt="visual_causal_flow">
</p>
