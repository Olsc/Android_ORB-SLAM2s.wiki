# Android_ORB-SLAM2s

欢迎来到 **Android_ORB-SLAM2s** 官方文档。本项目是一个基于 Android 平台的高性能、轻量化同步定位与地图构建（SLAM）系统。

## 📚 文档目录 (Table of Contents)

### 1. [项目介绍 (Introduction)](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/Introduction)
*   项目概述与核心功能
*   本地方案与云端 VPS 的协同愿景
*   开源与学术合作

### 2. [系统架构与操作 (System & Operation)](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/System_Operation)
*   多线程系统架构详解
*   系统初始化与状态机
*   **地图持久化**：如何保存与加载地图
*   **异步重定位**：无缝地图融合机制
*   操作指南与技巧

### 3. [核心算法原理 (Core Algorithms)](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/Algorithm_Theory)
*   基于李代数的位姿跟踪
*   局部光束法平差 (Local BA)
*   EPnP 与单目初始化算法
*   **平面检测**：基于 SVD 的平面拟合与坐标系对齐
*   Sim3 回环检测

### 4. [性能优化报告 (Optimization)](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/Performance_Optimization)
*   ORB 特征提取的深度优化（查找表、对称性利用）
*   SIMD 硬件加速与内存优化
*   算法复杂度的降低策略

### 5. [致谢与引用 (Acknowledgements)](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/Acknowledgements)
*   对前人工作的致敬 (Original Authors)
*   学术引用规范 (BibTeX)
*   开源许可证说明


---

## 快速开始

请查阅 [系统架构与操作](https://github.com/Olsc/Android_ORB-SLAM2s/wiki/System_Operation) 页面了解如何启动与初始化系统。

## 关于项目

本项目旨在探索移动端空间计算的极限，提供从算法理论到工程落地的完整参考。我们欢迎开发者与研究人员参与贡献。


<div align="center">
  <img src="https://raw.githubusercontent.com/Olsc/Olsc/refs/heads/main/img/orb-slam2s-girl.jpg" width="100%" alt="ORB-SLAM2s Girl Image" />
</div>