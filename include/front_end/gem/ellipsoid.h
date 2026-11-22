/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/

#ifndef SRC_ELLIPSOID_H
#define SRC_ELLIPSOID_H

#include "front_end/graph_vertex.h"
#include "cloud/point_cloud.h"
#include "utils/config.h"
#include "front_end/gem/lineplane_extractor.h"
#include "utils/evaluation.h"

namespace g3reg {

//    template<typename PointT>
    class EllipsoidMatcher {

    public:
//        typedef std::shared_ptr<g3reg::cloud::PointCloud<PointT>> PointCloudPtr;
        EllipsoidMatcher() {
            src_ellipsoids_.clear();
            tgt_ellipsoids_.clear();
            src_ellipsoids_vec_.clear();
            tgt_ellipsoids_vec_.clear();
        }

        EllipsoidMatcher(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr srcPc,
                         g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgtPc) {
            srcPc_ = srcPc;
            tgtPc_ = tgtPc;
            EllipsoidMatcher();
        }

        void extractFeatures(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud,
                             g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud);

        void associateAdvanced();

        clique_solver::Association matching(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud,
                                            g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud,
                                            std::vector<clique_solver::GraphVertex::Ptr> &src_nodes,
                                            std::vector<clique_solver::GraphVertex::Ptr> &tgt_nodes);

        clique_solver::Association getAssociation() {
            return A_;
        }

        std::vector<g3reg::QuadricFeature::Ptr> getSrcEllipsoids() {
            return src_ellipsoids_;
        }

        std::vector<g3reg::QuadricFeature::Ptr> getTgtEllipsoids() {
            return tgt_ellipsoids_;
        }

        const VoxelMap &getSrcVoxels() const {
            return plc_src_.getVoxels();
        }

        const VoxelMap &getTgtVoxels() const {
            return plc_tgt_.getVoxels();
        }

        const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &getSrcPc() const {
            return srcPc_;
        }

        const g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr &getTgtPc() const {
            return tgtPc_;
        }

    private:
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr srcPc_, tgtPc_;
        g3reg::PLCExtractor plc_src_, plc_tgt_;
        FeatureSet src_features_, tgt_features_;
        std::vector<std::vector<g3reg::QuadricFeature::Ptr>> src_ellipsoids_vec_, tgt_ellipsoids_vec_;
        std::vector<g3reg::QuadricFeature::Ptr> src_ellipsoids_, tgt_ellipsoids_;
        clique_solver::Association A_;
    };

    std::vector<g3reg::QuadricFeature::Ptr>
    transformQuadric(const std::vector<g3reg::QuadricFeature::Ptr> &quadric_vec, const Eigen::Matrix4d &T);
}
#endif //SRC_ELLIPSOID_H
