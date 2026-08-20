# 致谢与学术引用 (Acknowledgements & Citations)

本项目站在开源社区与计算机视觉学术界巨人的肩膀上，在此对以下开源项目、研究团队及学者表示最诚挚的感谢。

---

## 1. 致谢 (Acknowledgements)

### 原始 ORB-SLAM2 核心团队

向 **Raul Mur-Artal**, **Juan D. Tardós**, **J. M. M. Montiel** 和 **Dorian Gálvez-López**（DBoW2 作者）致以最高的敬意。他们的开创性工作定义了现代视觉 SLAM 系统的标准。

- ORB-SLAM2 官方仓库: [https://github.com/raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2)

### Android 移植先驱

特别感谢 **Martin20150405** (Ads) 及其开创性项目，为将 ORB-SLAM2 移植并运行于 Android 移动设备奠定了坚实的基础：

- 参考项目: [https://github.com/Martin20150405/SLAM_AR_Android.git](https://github.com/Martin20150405/SLAM_AR_Android.git)

### 核心开源依赖库

| 依赖项目 | 许可证类型 | 在本项目中的用途 |
| :--- | :--- | :--- |
| **[OpenCV](https://opencv.org/)** | Apache 2.0 | 图像预处理、矩阵运算、特征点绘制与基础图像几何变换 |
| **[Google Filament](https://github.com/google/filament)** | Apache 2.0 | 高性能 3D 渲染引擎，用于 AR 模型 (.glb / .gltf) 的加载与光照渲染 |
| **[Eigen3](https://eigen.tuxfamily.org/)** | MPL 2.0 | 高性能 C++ 线性代数与矩阵运算库 |
| **[g2o](https://github.com/RainerKuemmerle/g2o)** | BSD 3-Clause | 通用图优化框架，用于 Bundle Adjustment (BA) 与位姿图优化 |
| **[DBoW2](https://github.com/dorian3d/DBoW2)** | BSD | 视觉词袋模型库，用于闭环检测与重定位关键帧检索 |
| **[srrg_hbst](https://gitlab.com/srrg-software/srrg_hbst)** | BSD 3-Clause | 基于二叉树的可扩展图像快速匹配库 |

---

## 2. 学术引用 (Citations)

如果在学术论文或研究工作中使用了本项目的核心算法或源码，请引用以下原始开创性论文：

### ORB-SLAM (单目视觉 SLAM)

```bibtex
@article{murTRO2015,
  title={{ORB-SLAM}: a Versatile and Accurate Monocular {SLAM} System},
  author={Mur-Artal, Ra\'ul, Montiel, J. M. M. and Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={31},
  number={5},
  pages={1147--1163},
  doi = {10.1109/TRO.2015.2463671},
  year={2015}
}
```

### ORB-SLAM2 (双目与 RGB-D SLAM)

```bibtex
@article{murORB2,
  title={{ORB-SLAM2}: an Open-Source {SLAM} System for Monocular, Stereo and {RGB-D} Cameras},
  author={Mur-Artal, Ra\'ul and Tard\'os, Juan D.},
  journal={IEEE Transactions on Robotics},
  volume={33},
  number={5},
  pages={1255--1262},
  doi = {10.1109/TRO.2017.2705103},
  year={2017}
}
```

### DBoW2 (视觉词袋与位置识别)

```bibtex
@article{galvezTRO2012,
  title={Bags of Binary Words for Fast Place Recognition in Image Sequences},
  author={G{\'a}lvez-L{\'o}pez, Dorian and Tard{\'o}s, Juan D},
  journal={IEEE Transactions on Robotics},
  volume={28},
  number={5},
  pages={1188--1197},
  year={2012}
}
```

### 本 Android 适配与重构工程 (Android_ORB-SLAM2s)

如果您在工程或学术致谢中引用本项目，请注明项目仓库地址：

```
https://github.com/Olsc/Android_ORB-SLAM2s
```

---

## 3. 开源许可证架构说明 (License Architecture)

本项目采用了符合开源合规标准的双协议进程隔离设计：

1. **`app/` 模块**:
   基于 **[Apache License 2.0](https://www.apache.org/licenses/LICENSE-2.0)** 协议开源。包含 UI 界面、相机预览、Filament 3D 渲染器、触摸手势与地图文件管理逻辑。
2. **`MenthaAR/` 引擎模块**:
   基于 **[GNU General Public License v3.0](https://www.gnu.org/licenses/gpl-3.0.html)** 协议开源。包含原生 C++ ORB-SLAM2 核心算法、g2o 优化器与 JNI 接口。
3. **进程隔离边界**:
   应用层与 SLAM 引擎分别运行于 Android 独立的 OS 进程（`:slam_engine`），双方严格通过 Binder AIDL 与 SharedMemory 句柄通信，维持了清晰的开源许可证边界。

---

*文档维护者: Olsc (<OlscStudio@outlook.com>)*
