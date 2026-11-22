# <div align = "center"><img src="assets/car.png" width="5%" height="5%" /> G3Reg: </div>

## <div align = "center">Pyramid Graph-based Global Registration using Gaussian Ellipsoid Model</div>

<div align="center">
<a href="https://ieeexplore.ieee.org/document/10518010"><img src="https://img.shields.io/badge/Paper-IEEE TASE-004088.svg"/></a>
<a href="https://arxiv.org/abs/2308.11573"><img src="https://img.shields.io/badge/ArXiv-2308.11573-004088.svg"/></a>
<a href="https://youtu.be/4OeZ9bVsxcY?si=180BzZ-lxak1iq69">
<img alt="Youtube" src="https://img.shields.io/badge/Video-Youtube-red"/>
</a>
<a ><img alt="PRs-Welcome" src="https://img.shields.io/badge/PRs-Welcome-red" /></a>
<a href="https://github.com/HKUST-Aerial-Robotics/G3Reg/stargazers">
<img alt="stars" src="https://img.shields.io/github/stars/HKUST-Aerial-Robotics/G3Reg" />
</a>
<a href="https://github.com/HKUST-Aerial-Robotics/G3Reg/network/members">
<img alt="FORK" src="https://img.shields.io/github/forks/HKUST-Aerial-Robotics/G3Reg?color=FF8000" />
</a>
<a href="https://github.com/HKUST-Aerial-Robotics/G3Reg/issues">
<img alt="Issues" src="https://img.shields.io/github/issues/HKUST-Aerial-Robotics/G3Reg?color=0088ff"/>
</a>
</div>

> [Zhijian Qiao](https://qiaozhijian.github.io/), Zehuan Yu, Binqian Jiang, [Huan Yin](https://huanyin94.github.io/), and [Shaojie Shen](https://uav.hkust.edu.hk/group/)
>
> IEEE Transactions on Automation Science and Engineering

### News
* **`22 Nov 2026`** Optimized PAGOR graph construction reduced average registration time by 25–28% across KITTI-10m, KITTI-LC, and KITTI-360 compared with the previous native build. Recall changed by less than 0.07 percentage points across those runs. On the full KITTI-360 benchmark with four threads, a follow-up optimization cut multi-layer graph construction time by 24.0%, maximum-clique solving time by 13.0%, and overall registration time by a further 8.3% compared with that build. Recall was 81.00% versus 81.03%. Native point-cloud processing and Gaussian GNC-TLS/LM replace PCL and GTSAM. The default build also drops Boost and TBB and requires only Eigen, yaml-cpp, glog, and OpenMP. The optional 3DMAC backend still uses igraph. [Installation guide](docs/install.md)
* **`03 Apr 2024`:** Accepted by [IEEE TASE](https://ieeexplore.ieee.org/xpl/RecentIssue.jsp?punumber=8856)! 
* **`19 Dec 2023`:** Conditionally Accept.
* **`22 Aug 2023`:** We released our paper on Arxiv and submit it to [IEEE TASE](https://ieeexplore.ieee.org/xpl/RecentIssue.jsp?punumber=8856).


## Abstract
<div align="center"><h4>G3Reg is a fast and robust global registration framework for point clouds.</h4></div>

<div align = "center"><img src="assets/pipeline.png" width="95%" /> </div>

**Features**:
+ **Fast matching**: We utilize segments, including planes, clusters, and lines, parameterized as Gaussian Ellipsoid Models (GEM) to facilitate registration.
+ **Robustness**: We introduce a distrust-and-verify scheme, termed Pyramid Compatibility Graph for Global Registration (PAGOR), designed to enhance the robustness of the registration process.
+ **Framework Integration**: Both GEM and PAGOR can be integrated into existing registration frameworks to boost their performance. 

**Note to Practitioners**:
+ **Application Scope**: The method outlined in this paper focuses on global registration of outdoor LiDAR point clouds. However, the fundamental principles of G3Reg, including segment-based matching and PAGOR, are applicable to any point-based registration tasks, including indoor environments.
+ **Segmentation Check**: If the registration does not perform as expected on your point cloud, it is advisable to review the segmentation results closely, referring to [Segmentation Demo](docs/demo.md).
+ **Alternative Matching Approaches**: For practitioners preferring not to use GEM-based matching, point-based matching is a viable alternative. For implementation details, please refer to the configuration file at [fpfh_pagor](configs/kitti_lc_bm/fpfh_pagor.yaml).
+ **Limitations**: Segment-based matching may be less effective in environments with sparse geometric information, such as areas with dense vegetation. In such scenarios, enhancing segment descriptions through hand-crafted or deep learning-based descriptors is recommended to improve matching accuracy.

## Getting Started

The default pipeline uses GEM + PAGOR with a native Gaussian GNC-TLS/LM solver
(`tf_solver: gmm_tls`). The C++17 build needs Eigen, yaml-cpp, glog, and OpenMP.
Point-cloud processing and pose optimization are implemented in the repository.
3DMAC is an optional benchmark backend with a separate igraph dependency.

After [installing the build dependencies](docs/install.md), build and register
the bundled Velodyne example.

```sh
cmake -S . -B build
cmake --build build -j 4
./bin/demo_reg configs/apollo_lc_bm/gem_pagor.yaml examples/data/velodyne/source.pcd examples/data/velodyne/target.pcd
```

Open `Log/demo/preview.html` to inspect the alignment. See the
[demo guide](docs/demo.md) and [benchmark instructions](docs/benchmarks.md).

## Qualitative results on datasets
### KITTI-08
https://github.com/HKUST-Aerial-Robotics/G3Reg/assets/21232185/8f4091b5-5305-4236-afb6-00ea5799ecd7
### Apollo-Highway
https://github.com/HKUST-Aerial-Robotics/G3Reg/assets/21232185/f1d4c9ad-04e9-4cf4-890a-12714f74eb59
### Apollo-Sunnyvale
https://github.com/HKUST-Aerial-Robotics/G3Reg/assets/21232185/60c7bf50-cd1c-447d-964d-1902e4db0489
### Livox-HIT-1
https://github.com/HKUST-Aerial-Robotics/G3Reg/assets/21232185/ee1d9dd1-d460-4970-b060-ada25bc8e004
### Livox-HIT-3
https://github.com/HKUST-Aerial-Robotics/G3Reg/assets/21232185/ef453f89-c92b-4d26-b232-3db2e3bac3f3
## Application to Multi-session Map Merging
<div align="center">
    <img src="docs/map_merging.png" alt="map_merging">
</div>

## Acknowledgements
We would like to show our greatest respect to authors of the following repos for making their works public:
* [Teaser](https://github.com/MIT-SPARK/TEASER-plusplus)
* [Segregator](https://github.com/Pamphlett/Segregator)
* [Quatro](https://github.com/url-kaist/Quatro)
* [3D-Registration-with-Maximal-Cliques](https://github.com/zhangxy0517/3D-Registration-with-Maximal-Cliques)

## Citation
If you find G3Reg is useful in your research or applications, please consider giving us a star 🌟 and citing it by the following BibTeX entry.
```bibtex
@ARTICLE{qiao2024g3reg,
  author={Qiao, Zhijian and Yu, Zehuan and Jiang, Binqian and Yin, Huan and Shen, Shaojie},
  journal={IEEE Transactions on Automation Science and Engineering}, 
  title={G3Reg: Pyramid Graph-Based Global Registration Using Gaussian Ellipsoid Model}, 
  year={2024},
  volume={},
  number={},
  pages={1-17},
  keywords={Point cloud compression;Three-dimensional displays;Laser radar;Ellipsoids;Robustness;Upper bound;Uncertainty;Global registration;point cloud;LiDAR;graph theory;robust estimation},
  doi={10.1109/TASE.2024.3394519}}
```
```bibtex
@inproceedings{qiao2023pyramid,
  title={Pyramid Semantic Graph-based Global Point Cloud Registration with Low Overlap},
  author={Qiao, Zhijian and Yu, Zehuan and Yin, Huan and Shen, Shaojie},
  booktitle={2023 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={11202--11209},
  year={2023},
  organization={IEEE}
}
```
