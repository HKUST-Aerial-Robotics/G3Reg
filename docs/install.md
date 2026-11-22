# Installation

G3Reg requires a C++17 compiler with OpenMP, CMake 3.15 or later, Eigen 3,
yaml-cpp, and glog. The nearest-neighbor index uses the bundled nanoflann
headers. The default registration pipeline uses GEM, PAGOR, and the native
Gaussian GNC-TLS solver with Levenberg–Marquardt.

## Native build on Ubuntu 22.04

```sh
sudo apt-get install build-essential cmake ninja-build libeigen3-dev libgoogle-glog-dev libyaml-cpp-dev
cmake -S . -B build -G Ninja
cmake --build build -j 4
```

The executables are in `bin/`. The demos write PCDs and an interactive HTML
preview. See [Demo](demo.md) and [Benchmarks](benchmarks.md).

## Docker

From the repository root, build the development image and compile G3Reg.

```sh
docker build -t g3reg - < Dockerfile
docker run --rm -v "$PWD:/G3Reg" g3reg sh -c 'cmake -S . -B build-docker -G Ninja && cmake --build build-docker -j 4'
```

Run the Linux executables in the same environment used to build them. The
examples resolve configuration paths relative to the source directory used at
configure time.

## Optional 3DMAC comparison

The 3DMAC benchmark backend requires igraph 0.9.9. Install that version and
configure with `-DG3REG_WITH_3DMAC=ON`. Set `CMAKE_PREFIX_PATH` if igraph is
installed outside the default search paths.

## C++ API

Link to `G3REG::g3reg` when adding G3Reg as a CMake subdirectory. Pass
`g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr` into the registration API.
The pointer alias uses `std::shared_ptr`. The standalone pose solvers are
declared in `utils/opt_utils.h`.
