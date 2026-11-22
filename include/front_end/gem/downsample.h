/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
#pragma once

#include "cloud/point_cloud.h"
#include "cloud/filters.h"
#include "tgs.hpp"
#include "utils/config.h"

namespace g3reg::cloud {

    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>::Ptr toXYZI(const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZL>::Ptr &cloud);

    template<typename T>
    void voxelize(
            const std::shared_ptr<g3reg::cloud::PointCloud<T>> srcPtr, std::shared_ptr<g3reg::cloud::PointCloud<T>> dstPtr,
            double voxelSize) {
        voxelGrid(*srcPtr, *dstPtr, static_cast<float>(voxelSize));
    }

    template<typename PointT>
    Eigen::MatrixXf PointCloud2Matrix(const g3reg::cloud::PointCloud<PointT> &cloud) {
        Eigen::MatrixXf mat(cloud.size(), 3);
        for (int i = 0; i < cloud.size(); ++i) {
            mat(i, 0) = cloud.points[i].x;
            mat(i, 1) = cloud.points[i].y;
            mat(i, 2) = cloud.points[i].z;
        }
        return mat;
    }

    template<typename PointT>
    Eigen::MatrixXd PointCloud2Matrixd(const g3reg::cloud::PointCloud<PointT> &cloud) {
        Eigen::MatrixXd mat(cloud.size(), 3);
        for (int i = 0; i < cloud.size(); ++i) {
            mat(i, 0) = cloud.points[i].x;
            mat(i, 1) = cloud.points[i].y;
            mat(i, 2) = cloud.points[i].z;
        }
        return mat;
    }

    template<typename PointT>
    void Matrix2PointCloud(const Eigen::MatrixXf &mat, g3reg::cloud::PointCloud<PointT> &cloud) {
        cloud.clear();
        for (int i = 0; i < mat.rows(); ++i) {
            PointT point;
            point.x = mat(i, 0);
            point.y = mat(i, 1);
            point.z = mat(i, 2);
            cloud.push_back(point);
        }
    }

    template<typename PointT>
    void BoxFilter(g3reg::cloud::PointCloud<PointT> &cloud,
                   g3reg::cloud::PointCloud<PointT> &cloud_filtered, double max_range) {
        PointCloud<PointT> filtered;
        filtered.header = cloud.header;
        for (const auto &p : cloud) {
            if (p.getVector3fMap().cwiseAbs().maxCoeff() <= max_range) filtered.push_back(p);
        }
        cloud_filtered = std::move(filtered);
    }
}

namespace travel {
    template<typename PointT>
    void estimateGround(g3reg::cloud::PointCloud<PointT> &cloud,
                        g3reg::cloud::PointCloud<PointT> &ground,
                        g3reg::cloud::PointCloud<PointT> &nonground,
                        double &time_taken) {
        travel::TravelGroundSeg<PointT> travel_ground_seg;
        travel_ground_seg.setParams(g3reg::config.max_range, g3reg::config.min_range);
        travel_ground_seg.estimateGround(cloud, ground, nonground, time_taken);
    }
}