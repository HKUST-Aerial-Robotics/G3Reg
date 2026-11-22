/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
#pragma once

#include "front_end/gem/gemodel.h"

namespace g3reg {
    Eigen::Matrix4d gncQuadricsSE3(const std::vector<QuadricFeature::Ptr> &src,
                                   const std::vector<QuadricFeature::Ptr> &tgt,
                                   clique_solver::Association &assoc,
                                   Eigen::Matrix4d init = Eigen::Matrix4d::Identity());

    Eigen::Matrix4d gncSE3(const Eigen::Matrix3Xd &src, const Eigen::Matrix3Xd &tgt,
                           Eigen::Matrix4d init = Eigen::Matrix4d::Identity());

    Eigen::Matrix4d svdSE3(const Eigen::Matrix3Xd &src, const Eigen::Matrix3Xd &tgt);

    Eigen::Matrix2d
    svdRot2d(const Eigen::Matrix<double, 2, Eigen::Dynamic> &X, const Eigen::Matrix<double, 2, Eigen::Dynamic> &Y,
             const Eigen::Matrix<double, 1, Eigen::Dynamic> &W);

    Eigen::Matrix3d svdRot(const Eigen::Matrix<double, 3, Eigen::Dynamic> &X,
                           const Eigen::Matrix<double, 3, Eigen::Dynamic> &Y,
                           const Eigen::Matrix<double, 1, Eigen::Dynamic> &W);
}

