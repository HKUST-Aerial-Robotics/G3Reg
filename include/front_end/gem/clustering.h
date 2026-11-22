/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/

#ifndef SRC_CLUSTERING_H
#define SRC_CLUSTERING_H

#include "utils/config.h"
#include "aos.hpp"
#include "dcvc_cluster.hpp"
#include "downsample.h"
#include "gemodel.h"

namespace DCVC {
    template<typename PointT>
    void Cluster(std::shared_ptr<g3reg::cloud::PointCloud<PointT>> cloud,
                 std::vector<g3reg::ClusterFeature::Ptr> &clusters,
                 bool remove_ground = true) {
        double tSrc;
        g3reg::cloud::PointCloud<PointT> srcGround;
        std::shared_ptr<g3reg::cloud::PointCloud<PointT>> ptrSrcNonground(new g3reg::cloud::PointCloud<PointT>);
        if (remove_ground) {
            travel::estimateGround(*cloud, srcGround, *ptrSrcNonground, tSrc);
        } else
            ptrSrcNonground = cloud;
        DCVCCluster<PointT> dcvc(g3reg::config.dcvc_file);
        std::vector<std::shared_ptr<g3reg::cloud::PointCloud<PointT>>> cluster_clouds;
        dcvc.segmentPointCloud(ptrSrcNonground, cluster_clouds);
        clusters.clear();
        for (auto &cluster_cloud: cluster_clouds) {
            g3reg::ClusterFeature::Ptr cluster_feature(new g3reg::ClusterFeature(cluster_cloud));
            clusters.push_back(cluster_feature);
        }
    }
}

namespace travel {
    template<typename PointT>
    void
    Cluster(std::shared_ptr<g3reg::cloud::PointCloud<PointT>> cloud_ptr, std::vector<g3reg::ClusterFeature::Ptr> &clusters,
            bool remove_ground = true) {
        double tSrc;
        g3reg::cloud::PointCloud<PointT> srcGround;
        std::shared_ptr<g3reg::cloud::PointCloud<PointT>> ptrSrcNonground(new g3reg::cloud::PointCloud<PointT>);
        if (remove_ground) {
            travel::estimateGround(*cloud_ptr, srcGround, *ptrSrcNonground, tSrc);
        } else {
            ptrSrcNonground = cloud_ptr;
        }
        travel::ObjectCluster<PointT> travel_object_seg(g3reg::config.travel_file);
        std::vector<std::shared_ptr<g3reg::cloud::PointCloud<PointT>>> cluster_clouds;
        travel_object_seg.segmentObjects(ptrSrcNonground, cluster_clouds);
        clusters.clear();
        for (auto &cluster_cloud: cluster_clouds) {
            g3reg::ClusterFeature::Ptr cluster_feature(new g3reg::ClusterFeature(cluster_cloud));
            clusters.push_back(cluster_feature);
        }
    }
}

namespace g3reg::cloud {
    template<typename PointT>
    void Cluster(std::shared_ptr<g3reg::cloud::PointCloud<PointT>> cloud,
                 std::vector<g3reg::ClusterFeature::Ptr> &clusters,
                 bool remove_ground = true) {

        const auto cluster_res = euclideanClusters<PointT>(cloud, 1.0f, g3reg::config.min_cluster_size);

        clusters.clear();
        for (int i = 0; i < cluster_res.size(); ++i) {
            std::shared_ptr<g3reg::cloud::PointCloud<PointT>> plane_ins(new g3reg::cloud::PointCloud<PointT>());
            for (auto &idx: cluster_res[i].indices) {
                plane_ins->push_back(cloud->points[idx]);
            }
            g3reg::ClusterFeature::Ptr feature(new g3reg::ClusterFeature(plane_ins));
            clusters.push_back(feature);
        }
    }
}

#endif //SRC_CLUSTERING_H
