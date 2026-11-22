/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
//
#include "front_end/fpfh_utils.h"
#include "cloud/features.h"
#include "cloud/kdtree.h"
#include <dataset/kitti_utils.h>
#include "front_end/gem/downsample.h"
#include "cloud/point_cloud.h"

using namespace g3reg;

namespace fpfh {

    void Match(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud, g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud,
               std::vector<std::pair<int, int>> &corres) {
        // KITTI parameters for FPFH while voxel downsampling resolution is 0.3
        double normal_radius = config.normal_radius;
        double fpfh_radius = config.fpfh_radius;

        // Compute FPFH
        teaser::FPFHEstimation fpfh;
        teaser::FPFHCloudPtr obj_descriptors = fpfh.computeFPFHFeatures(src_cloud, normal_radius, fpfh_radius);
        teaser::FPFHCloudPtr scene_descriptors = fpfh.computeFPFHFeatures(tgt_cloud, normal_radius, fpfh_radius);
        teaser::Matcher matcher;
        corres = matcher.calculateCorrespondences(
                src_cloud, tgt_cloud, *obj_descriptors, *scene_descriptors, true, true, false, 0.95);
    }

    clique_solver::Association
    matching(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud, g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud,
             std::vector<clique_solver::GraphVertex::Ptr> &src_nodes,
             std::vector<clique_solver::GraphVertex::Ptr> &tgt_nodes) {
        double tSrc, tTgt;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ> srcGround;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ> tgtGround;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr ptrSrcNonground(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr ptrTgtNonground(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        travel::estimateGround(*(src_cloud), srcGround, *ptrSrcNonground, tSrc);
        travel::estimateGround(*(tgt_cloud), tgtGround, *ptrTgtNonground, tTgt);

        // voxelize
        const double voxel_size = 0.5;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_ds(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_ds(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        voxelize(ptrSrcNonground, src_ds, voxel_size);
        voxelize(ptrTgtNonground, tgt_ds, voxel_size);

        std::vector<std::pair<int, int>> corres;
        Match(src_ds, tgt_ds, corres);
        clique_solver::Association assoc = clique_solver::Association::Zero(corres.size(), 2);
        for (int i = 0; i < corres.size(); i++) {
            assoc(i, 0) = corres[i].first;
            assoc(i, 1) = corres[i].second;
        }

        // construct the matching node pairs
        src_nodes.clear();
        tgt_nodes.clear();
        src_nodes.reserve(src_ds->size());
        tgt_nodes.reserve(tgt_ds->size());

        for (int i = 0; i < src_ds->size(); i++) {
            const Eigen::Vector3d &center = src_ds->at(i).getVector3fMap().cast<double>();
            src_nodes.push_back(clique_solver::create_vertex(center, config.vertex_info));
        }

        for (int i = 0; i < tgt_ds->size(); i++) {
            const Eigen::Vector3d &center = tgt_ds->at(i).getVector3fMap().cast<double>();
            tgt_nodes.push_back(clique_solver::create_vertex(center, config.vertex_info));
        }
        return assoc;
    }
}

namespace iss_fpfh {

    void fpfhComputation(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr cloud, double resolution, g3reg::cloud::PointIndicesPtr iss_Idx,
                         g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>::Ptr fpfh_out) {
        const auto normals = g3reg::cloud::estimateNormals(cloud, 3 * resolution);
        *fpfh_out = g3reg::cloud::computeFPFH(cloud, normals, 8 * resolution, &iss_Idx->indices);
    }

    void correspondenceSearching(g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>::Ptr fpfhs,
                                 g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>::Ptr fpfht, g3reg::cloud::Correspondences &corr,
                                 int max_corr, std::vector<int> &corr_NOs, std::vector<int> &corr_NOt) {
        int n = std::min(max_corr,
                         (int) fpfht->size()); //maximum number of correspondences to find for each source point
        corr.clear();
        corr_NOs.assign(fpfhs->size(), 0);
        corr_NOt.assign(fpfht->size(), 0);
        // Use a KdTree to search for the nearest matches in feature space
        g3reg::cloud::KdTree<g3reg::cloud::FPFHSignature33> treeS;
        treeS.setInputCloud(fpfhs);
        g3reg::cloud::KdTree<g3reg::cloud::FPFHSignature33> treeT;
        treeT.setInputCloud(fpfht);
        for (size_t i = 0; i < fpfhs->size(); i++) {
            std::vector<int> corrIdxTmp(n);
            std::vector<float> corrDisTmp(n);
            //find the best n matches in target fpfh
            treeT.nearestKSearch(*fpfhs, i, n, corrIdxTmp, corrDisTmp);
            for (size_t j = 0; j < corrIdxTmp.size(); j++) {
                bool removeFlag = true;
                int searchIdx = corrIdxTmp[j];
                std::vector<int> corrIdxTmpT(n);
                std::vector<float> corrDisTmpT(n);
                treeS.nearestKSearch(*fpfht, searchIdx, n, corrIdxTmpT, corrDisTmpT);
                for (size_t k = 0; k < corrIdxTmpT.size(); k++) {
                    if (corrIdxTmpT.data()[k] == i) {
                        removeFlag = false;
                        break;
                    }
                }
                if (removeFlag == false) {
                    g3reg::cloud::Correspondence corrTabTmp;
                    corrTabTmp.index_query = i;
                    corrTabTmp.index_match = corrIdxTmp[j];
                    corrTabTmp.distance = corrDisTmp[j];
                    corr.push_back(corrTabTmp);
                    corr_NOs[i]++;
                    corr_NOt[corrIdxTmp[j]]++;
                }
            }
        }
    }

    void Match(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud, g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud,
               std::vector<std::pair<int, int>> &corres) {

        // ISS detector parameters
        g3reg::cloud::PointIndicesPtr iss_IdxS(new g3reg::cloud::PointIndices);
        g3reg::cloud::PointIndicesPtr iss_IdxT(new g3reg::cloud::PointIndices);
        iss_IdxS->indices = g3reg::cloud::issKeypoints(src_cloud, config.ds_resolution);
        iss_IdxT->indices = g3reg::cloud::issKeypoints(tgt_cloud, config.ds_resolution);

        // FPFH descriptor parameters
        g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>::Ptr fpfhS(new g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>());
        g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>::Ptr fpfhT(new g3reg::cloud::PointCloud<g3reg::cloud::FPFHSignature33>());
        fpfhComputation(src_cloud, config.ds_resolution, iss_IdxS, fpfhS);
        fpfhComputation(tgt_cloud, config.ds_resolution, iss_IdxT, fpfhT);

        // Find correspondences
        std::vector<int> corr_NOS, corr_NOT;
        g3reg::cloud::CorrespondencesPtr corr(new g3reg::cloud::Correspondences());
        int max_corr = 5;
        correspondenceSearching(fpfhS, fpfhT, *corr, max_corr, corr_NOS, corr_NOT);

        // Descriptor indices refer to the ISS subset. PAGOR indexes the full
        // downsampled clouds when constructing its correspondence graph.
        corres.reserve(corr->size());
        for (size_t i = 0; i < corr->size(); i++) {
            const auto &match = corr->at(i);
            corres.emplace_back(iss_IdxS->indices[match.index_query],
                                iss_IdxT->indices[match.index_match]);
        }
    }

    clique_solver::Association
    matching(g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_cloud, g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_cloud,
             std::vector<clique_solver::GraphVertex::Ptr> &src_nodes,
             std::vector<clique_solver::GraphVertex::Ptr> &tgt_nodes) {
        double tSrc, tTgt;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ> srcGround;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ> tgtGround;
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr ptrSrcNonground(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr ptrTgtNonground(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        travel::estimateGround(*(src_cloud), srcGround, *ptrSrcNonground, tSrc);
        travel::estimateGround(*(tgt_cloud), tgtGround, *ptrTgtNonground, tTgt);

        // voxelize
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_ds(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr tgt_ds(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
        voxelize(ptrSrcNonground, src_ds, config.ds_resolution);
        voxelize(ptrTgtNonground, tgt_ds, config.ds_resolution);

        std::vector<std::pair<int, int>> corres;
        Match(src_ds, tgt_ds, corres);
        clique_solver::Association assoc = clique_solver::Association::Zero(corres.size(), 2);
        for (int i = 0; i < corres.size(); i++) {
            assoc(i, 0) = corres[i].first;
            assoc(i, 1) = corres[i].second;
        }

        // construct the matching node pairs
        src_nodes.clear();
        tgt_nodes.clear();
        src_nodes.reserve(src_ds->size());
        tgt_nodes.reserve(tgt_ds->size());

        for (int i = 0; i < src_ds->size(); i++) {
            const Eigen::Vector3d &center = src_ds->at(i).getVector3fMap().cast<double>();
            src_nodes.push_back(clique_solver::create_vertex(center, config.vertex_info));
        }

        for (int i = 0; i < tgt_ds->size(); i++) {
            const Eigen::Vector3d &center = tgt_ds->at(i).getVector3fMap().cast<double>();
            tgt_nodes.push_back(clique_solver::create_vertex(center, config.vertex_info));
        }
        return assoc;
    }
}
