#pragma once

#include "cloud/point_cloud.h"

namespace g3reg::cloud::io {
    int loadPCDFile(const std::string &filename, PointCloud<PointXYZ> &cloud);
    int savePCDFileASCII(const std::string &filename, const PointCloud<PointXYZ> &cloud);
    int savePCDFileASCII(const std::string &filename, const PointCloud<PointXYZRGB> &cloud);
}
