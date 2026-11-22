/**
 * Copyright 2020, Massachusetts Institute of Technology,
 * Cambridge, MA 02139
 * All Rights Reserved
 * Authors: Jingnan Shi, et al. (see THANKS for the full author list)
 * See LICENSE for the license information
 */

#pragma once

#include "cloud/kdtree.h"
#include "fpfh.h"

namespace teaser {

    class Matcher {
    public:
        using KDTree = g3reg::cloud::KdTree<g3reg::cloud::FPFHSignature33>;

        // New methods
        // Public methods:
        // 1. calculateCorrespondences
        //    input: source point cloud, target point cloud
        //    output: correspondences
        Matcher() = default;

        /**
         * Calculate correspondences based on given features and point clouds.
         * @param source_points
         * @param target_points
         * @param use_absolute_scale
         * @param use_crosscheck
         * @param use_tuple_test
         * @return
         */

        std::vector<std::pair<int, int>>
        calculateCorrespondences(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &source_points,
                                 g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &target_points,
                                 teaser::FPFHCloud &source_features, teaser::FPFHCloud &target_features,
                                 bool use_absolute_scale, bool use_crosscheck,
                                 bool use_tuple_test, float tuple_scale) {

            if (source_features.empty() || target_features.empty()) return {};
            pointcloud_ = {*source_points, *target_points};
            features_ = {source_features.makeShared(), target_features.makeShared()};
            normalizePoints(use_absolute_scale);

            advancedMatching(use_crosscheck, use_tuple_test, tuple_scale);

            return corres_;
        }

    private:

        void advancedMatching(bool use_crosscheck, bool use_tuple_test, float tuple_scale);

        void normalizePoints(bool use_absolute_scale);

        std::vector<std::pair<int, int>> corres_;
        std::vector<g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>> pointcloud_;
        std::vector<FPFHCloud::ConstPtr> features_;
        std::vector<Eigen::Vector3f, Eigen::aligned_allocator<Eigen::Vector3f> > means_; // for normalization
        float global_scale_;
    };
} // namespace teaser