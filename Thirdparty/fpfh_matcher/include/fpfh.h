/**
 * Copyright 2020, Massachusetts Institute of Technology,
 * Cambridge, MA 02139
 * All Rights Reserved
 * Authors: Jingnan Shi, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 */

#pragma once

#include "cloud/features.h"

namespace teaser {
    using FPFHCloud = g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>;
    using FPFHCloudPtr = FPFHCloud::Ptr;

    class FPFHEstimation {
    public:
        FPFHCloudPtr computeFPFHFeatures(const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &cloud,
                                         double normal_radius = 1.0, double feature_radius = 2.5) {
            const auto normals = g3reg::cloud::estimateNormals(cloud, normal_radius);
            return std::make_shared<FPFHCloud>(g3reg::cloud::computeFPFH(cloud, normals, feature_radius));
        }
    };
}
