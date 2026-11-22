#pragma once

#include "cloud/point_cloud.h"

namespace g3reg::cloud {
    PointCloud<Normal> estimateNormals(const PointCloud<PointXYZ>::ConstPtr &cloud, float radius);
    PointCloud<FPFHSignature33> computeFPFH(const PointCloud<PointXYZ>::ConstPtr &cloud,
                                            const PointCloud<Normal> &normals, float radius,
                                            const std::vector<int> *indices = nullptr);
    std::vector<int> issKeypoints(const PointCloud<PointXYZ>::ConstPtr &cloud, float resolution);
}
