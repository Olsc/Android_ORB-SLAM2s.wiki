# 致谢与学术引用 (Acknowledgements & Academic Citations)

本项目站在巨人的肩膀上，对以下开源项目、研究团队及学者表示最诚挚的感谢。同时，如果您在学术研究中使用了本项目或相关的核心算法，请遵循以下的引用规范。

## 1. 核心致谢 (Special Thanks)

### 原始 ORB-SLAM2 团队
我们要向 **Raul Mur-Artal**, **Juan D. Tardos**, **J. M. M. Montiel** 和 **Dorian Galvez-Lopez** (DBoW2 作者) 致以最高的敬意。他们的开创性工作定义了现代视觉 SLAM 的标准。
*   **核心库**: [https://github.com/raulmur/ORB_SLAM2](https://github.com/raulmur/ORB_SLAM2)

### Android 移植先驱
感谢 **Martin20150405** 及其项目，为将 ORB-SLAM2 移植到 Android 平台奠定了坚实的基础。
*   **参考项目**: [https://github.com/Martin20150405/SLAM_AR_Android.git](https://github.com/Martin20150405/SLAM_AR_Android.git)

### 学术同路人 (ORB-SLAM2S)
我们注意到学术界也有名为 **ORB-SLAM2S** (大写S) 的研究工作：
> *Y. Diao, R. Cen, F. Xue and X. Su, "ORB-SLAM2S: A Fast ORB-SLAM2 System with Sparse Optical Flow Tracking," 2021.*

虽然本项目的命名（小写s，代表 Smart/Small/Speed）与该论文重名且并未直接使用其代码，但我们在性能优化的理念上不谋而合。该论文为我们未来的优化方向提供了极佳的参考，衷心感谢学者们的付出与共享。

## 2. 学术引用 (Citations)

如果您在学术工作中使用了本项目所依赖的核心算法，请引用以下论文：

### 单目 SLAM (Monocular)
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

### 立体/RGB-D SLAM (Stereo & RGB-D)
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

### DBoW2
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

### Android 适配版引用
如果您在学术工作或演示中使用了本 Android 适配版本 (**ORB-SLAM2s**)，请适当引用本项目的 GitHub 仓库地址。

## 3. 开源许可证 (License)

*   **ORB-SLAM2 核心**: 遵循 **GPLv3** 许可证。
*   **Android_ORB-SLAM2s**: 本项目代码同样遵循 **GPL-3.0** 许可证。
*   **依赖库**: 引用的第三方库（OpenCV, Eigen, g2o, DBoW2）均遵循其各自的开源协议。

*如需商业化闭源使用 ORB-SLAM2 核心算法，请直接联系原作者团队。本项目不提供。*
