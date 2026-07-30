# 致谢与学术引用 (Acknowledgements & Citations)

本项目站在巨人的肩膀上，对以下开源项目、研究团队及学者表示最诚挚的感谢。

---

## 1. 致谢

### 原始 ORB-SLAM2 作者

向 **Raul Mur-Artal**, **Juan D. Tardos**, **J. M. M. Montiel** 和 **Dorian Galvez-Lopez**（DBoW2 作者）致以最高的敬意。他们的开创性工作定义了现代视觉 SLAM 的标准。

- ORB-SLAM2: [https://github.com/raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2)

### Android 移植先驱

感谢 **Martin20150405** (Ads) 及其项目，为将 ORB-SLAM2 移植到 Android 平台奠定了坚实的基础。本项目的 JNI 桥接架构、OpenGL 渲染、相机控制等大量代码均继承自该先驱工作。

- 参考项目: [https://github.com/Martin20150405/SLAM_AR_Android.git](https://github.com/Martin20150405/SLAM_AR_Android.git)

### 开源依赖库

| 库 | 用途 |
|----|------|
| [OpenCV](https://opencv.org/) | 图像处理、特征提取、矩阵运算 |
| [Eigen](https://eigen.tuxfamily.org/) | 线性代数（g2o 底层依赖） |
| [g2o](https://github.com/RainerKuemmerle/g2o) | 图优化（BA、位姿图优化） |
| [DBoW2](https://github.com/dorian3d/DBoW2) | 视觉词袋模型（回环检测、重定位） |

### 其他参考工作

学术界有名为 **ORB-SLAM2S**（大写 S）的研究工作，虽然本项目命名含意不同（小写 s 代表 Smart/Small/Speed）且未直接使用其代码，但在性能优化的理念上有共鸣之处，特此致谢：

> Y. Diao, R. Cen, F. Xue and X. Su, "ORB-SLAM2S: A Fast ORB-SLAM2 System with Sparse Optical Flow Tracking," 2021.

---

## 2. 学术引用 (Citations)

如果您在学术工作中使用了本项目的核心算法，请引用以下原始论文：

### ORB-SLAM (单目)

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

### ORB-SLAM2 (立体 & RGB-D)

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

### DBoW2 (词袋模型)

```bibtex
@article{galvezTRO2012,
  title={Bags of Binary Words for Fast Place Recognition in Image Sequences},
  author={G{\'a}lvez-L{\'o}pez, Dorian and Tard{\'o}s, Juan D},
  journal={IEEE Transactions on Robotics},
  volume={28},
  number={5},
  pages={1188--1197},
  year={2012},
  publisher={IEEE}
}
```

### 本 Android 适配版 (ORB-SLAM2s)

如您使用了本 Android 适配版本，请在致谢中引用以下仓库地址：

```
https://github.com/Olsc/Android_ORB-SLAM2s
```

---

## 3. 开源许可证 (License)

| 组件 | 许可证 |
|------|--------|
| ORB-SLAM2 核心代码 | GPLv3 |
| Android_ORB-SLAM2s 本项目 | GPL-3.0 |
| OpenCV | Apache 2.0 |
| Eigen | MPL 2.0 |
| g2o | BSD 3-Clause |
| DBoW2 | BSD |

**注意**: 如需商业化闭源使用 ORB-SLAM2 核心算法，请联系原作者团队 (raulmur@unizar.es)。本项目不提供。

---

*文档维护者: Olsc*
