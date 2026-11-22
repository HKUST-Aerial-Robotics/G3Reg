/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
//
#include "front_end/gem/downsample.h"

namespace g3reg::cloud {

    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>::Ptr toXYZI(const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &cloud) {
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>::Ptr cloud_i(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>);
        g3reg::cloud::copyPointCloud(*cloud, *cloud_i);
        return cloud_i;
    }

    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>::Ptr toXYZI(const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZL>::Ptr &cloud) {
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>::Ptr cloud_i(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZI>);
        cloud_i->resize(cloud->size());
        for (int i = 0; i < cloud->size(); ++i) {
            cloud_i->points[i].x = cloud->points[i].x;
            cloud_i->points[i].y = cloud->points[i].y;
            cloud_i->points[i].z = cloud->points[i].z;
            cloud_i->points[i].intensity = cloud->points[i].label;
        }
        return cloud_i;
    }

    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr toXYZ(const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZL>::Ptr &cloud) {
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr cloud_i(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        g3reg::cloud::copyPointCloud(*cloud, *cloud_i);
        return cloud_i;
    }
}