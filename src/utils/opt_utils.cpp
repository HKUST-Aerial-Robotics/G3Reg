/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
#include "utils/opt_utils.h"
#include "robot_utils/lie_utils.h"

#include <Eigen/Cholesky>
#include <Eigen/SVD>
#include <cmath>
#include <limits>

namespace g3reg {

    /**
     * Helper function to use svd to estimate rotation.
     * Method described here: http://igl.ethz.ch/projects/ARAP/svd_rot.pdf
     * @param X
     * @param Y
     * @return a rotation matrix R
     */
    Eigen::Matrix3d svdRot(const Eigen::Matrix<double, 3, Eigen::Dynamic> &X,
                           const Eigen::Matrix<double, 3, Eigen::Dynamic> &Y,
                           const Eigen::Matrix<double, 1, Eigen::Dynamic> &W) {
        // Assemble the correlation matrix H = X * Y'
        Eigen::Matrix3d H = X * W.asDiagonal() * Y.transpose();

        Eigen::JacobiSVD<Eigen::Matrix3d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix3d U = svd.matrixU();
        Eigen::Matrix3d V = svd.matrixV();

        if (U.determinant() * V.determinant() < 0) {
            V.col(2) *= -1;
        }

        return V * U.transpose();
    }

    Eigen::Matrix4d svdSE3(const Eigen::Matrix3Xd &src, const Eigen::Matrix3Xd &tgt) {
        Eigen::Vector3d src_mean = src.rowwise().mean();
        Eigen::Vector3d tgt_mean = tgt.rowwise().mean();
        const Eigen::Matrix3Xd &src_centered = src - src_mean.replicate(1, src.cols());
        const Eigen::Matrix3Xd &tgt_centered = tgt - tgt_mean.replicate(1, tgt.cols());
        Eigen::MatrixXd H = src_centered * tgt_centered.transpose();
        Eigen::JacobiSVD<Eigen::MatrixXd> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::MatrixXd R_ = svd.matrixV() * svd.matrixU().transpose();
        if (R_.determinant() < 0) {
            Eigen::MatrixXd V = svd.matrixV();
            V.col(2) *= -1;
            R_ = V * svd.matrixU().transpose();
        }
        Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
        T.block(0, 0, 3, 3) = R_;
        T.block(0, 3, 3, 1) = tgt_mean - R_ * src_mean;
        return T;
    }

    Eigen::Matrix2d svdRot2d(const Eigen::Matrix<double, 2, Eigen::Dynamic> &X,
                             const Eigen::Matrix<double, 2, Eigen::Dynamic> &Y,
                             const Eigen::Matrix<double, 1, Eigen::Dynamic> &W) {
        // Assemble the correlation matrix H = X * Y'
        Eigen::Matrix2d H = X * W.asDiagonal() * Y.transpose();

        Eigen::JacobiSVD<Eigen::Matrix2d> svd(H, Eigen::ComputeFullU | Eigen::ComputeFullV);
        Eigen::Matrix2d U = svd.matrixU();
        Eigen::Matrix2d V = svd.matrixV();

        if (U.determinant() * V.determinant() < 0) {
            V.col(1) *= -1;
        }

        return V * U.transpose();
    }

    namespace {
        Eigen::Matrix3d planeCovariance(const Eigen::Matrix3d &covariance) {
            const Eigen::JacobiSVD<Eigen::Matrix3d> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
            return svd.matrixU() * Eigen::Vector3d(1, 1, 1e-3).asDiagonal() * svd.matrixV().transpose();
        }

        using Vector6 = Eigen::Matrix<double, 6, 1>;
        using Matrix6 = Eigen::Matrix<double, 6, 6>;

        struct PoseMatch {
            Eigen::Vector3d source;
            Eigen::Vector3d target;
            Eigen::Matrix3d source_covariance;
            Eigen::Matrix3d target_covariance;
        };

        Eigen::Isometry3d retract(const Eigen::Isometry3d &pose, const Vector6 &step) {
            const Eigen::Vector3d omega = step.head<3>();
            const Eigen::Vector3d velocity = step.tail<3>();
            const double angle = omega.norm();
            Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
            if (angle > 0) delta.linear() = Eigen::AngleAxisd(angle, omega / angle).toRotationMatrix();
            if (angle > 1e-8) {
                const Eigen::Vector3d perpendicular = omega.cross(velocity);
                delta.translation() = (perpendicular - delta.linear() * perpendicular +
                                       omega * omega.dot(velocity)) / (angle * angle);
            } else {
                delta.translation() = velocity + 0.5 * omega.cross(velocity);
            }
            return pose * delta;
        }

        Eigen::Matrix3d covariance(const PoseMatch &match, const Eigen::Matrix3d &rotation) {
            return rotation * match.source_covariance * rotation.transpose() + match.target_covariance;
        }

        double factorCost(const PoseMatch &match, const Eigen::Isometry3d &pose, bool gaussian) {
            const Eigen::Vector3d residual = pose * match.source - match.target;
            if (!gaussian) return 0.5 * residual.squaredNorm();
            const Eigen::LLT<Eigen::Matrix3d> factor(covariance(match, pose.linear()));
            if (factor.info() != Eigen::Success) return std::numeric_limits<double>::infinity();
            return 0.5 * residual.dot(factor.solve(residual));
        }

        double weightedPoseCost(const std::vector<PoseMatch> &matches, const Eigen::VectorXd &weights,
                                const Eigen::Isometry3d &pose, bool gaussian) {
            double cost = 0;
            for (std::size_t i = 0; i < matches.size(); ++i)
                if (weights[i] != 0) cost += weights[i] * factorCost(matches[i], pose, gaussian);
            return cost;
        }

        Eigen::Isometry3d solveLM(const std::vector<PoseMatch> &matches, const Eigen::VectorXd &weights,
                                 Eigen::Isometry3d pose, bool gaussian) {
            constexpr double tolerance = 1e-5;
            double lambda = 1e-5;
            double cost = weightedPoseCost(matches, weights, pose, gaussian);
            for (int iter = 0; iter < 100 && cost > 0 && std::isfinite(cost); ++iter) {
                Matrix6 hessian = Matrix6::Zero();
                Vector6 gradient = Vector6::Zero();
                for (std::size_t i = 0; i < matches.size(); ++i) {
                    if (weights[i] == 0) continue;
                    const auto &match = matches[i];
                    const Eigen::Vector3d residual = pose * match.source - match.target;
                    Eigen::Matrix<double, 3, 6> jacobian;
                    jacobian.leftCols<3>() = -pose.linear() * robot_utils::skewSymmetric(match.source);
                    jacobian.rightCols<3>() = pose.linear();
                    if (gaussian) {
                        // Match the original linearization. The covariance is
                        // held fixed in the Jacobian and recomputed at each trial pose.
                        const Eigen::LLT<Eigen::Matrix3d> factor(covariance(match, pose.linear()));
                        if (factor.info() != Eigen::Success) return pose;
                        hessian.noalias() += weights[i] * jacobian.transpose() * factor.solve(jacobian);
                        gradient.noalias() += weights[i] * jacobian.transpose() * factor.solve(residual);
                    } else {
                        hessian.noalias() += weights[i] * jacobian.transpose() * jacobian;
                        gradient.noalias() += weights[i] * jacobian.transpose() * residual;
                    }
                }

                bool accepted = false;
                do {
                    Matrix6 damped = hessian;
                    damped.diagonal().array() += lambda;
                    const Vector6 step = damped.llt().solve(-gradient);
                    const double predicted = -gradient.dot(step) - 0.5 * step.dot(hessian * step);
                    if (step.allFinite() && predicted >= 0) {
                        const auto trial = retract(pose, step);
                        const double next_cost = weightedPoseCost(matches, weights, trial, gaussian);
                        const double change = cost - next_cost;
                        if (predicted > std::numeric_limits<double>::epsilon() * cost &&
                            change / predicted > 1e-3) {
                            pose = trial;
                            if (change < tolerance || change < tolerance * cost) return pose;
                            cost = next_cost;
                            lambda /= 10;
                            accepted = true;
                        } else if (std::abs(change) < tolerance * cost) return pose;
                    }
                    if (!accepted) lambda *= 10;
                } while (!accepted && lambda < 1e5);
                if (!accepted) break;
            }
            return pose;
        }

        Eigen::Matrix4d solveGncTls(const std::vector<PoseMatch> &matches, const Eigen::Matrix4d &initial,
                                   bool gaussian) {
            // Half of the 99th percentile of chi-squared with 3 degrees of freedom.
            constexpr double threshold = 5.672433365072186;
            const Eigen::Isometry3d start(initial);
            Eigen::VectorXd weights = Eigen::VectorXd::Ones(matches.size());
            auto pose = solveLM(matches, weights, start, gaussian);
            double mu = std::numeric_limits<double>::infinity();
            for (const auto &match : matches) {
                const double excess = 2 * factorCost(match, start, gaussian) - threshold;
                if (excess > 0) mu = std::min(mu, threshold / excess);
            }
            if (!std::isfinite(mu) || mu <= 0) return pose.matrix();

            double cost = weightedPoseCost(matches, weights, pose, gaussian);
            for (int iter = 0; iter < 100; ++iter) {
                const double lower = threshold * mu / (mu + 1);
                const double upper = threshold * (mu + 1) / mu;
                bool binary = true;
                for (std::size_t i = 0; i < matches.size(); ++i) {
                    const double err = factorCost(matches[i], pose, gaussian);
                    if (err >= upper) weights[i] = 0;
                    else if (err <= lower) weights[i] = 1;
                    else weights[i] = std::sqrt(threshold * mu * (mu + 1) / err) - mu;
                    binary &= std::abs(weights[i] - std::round(weights[i])) <= 1e-4;
                }
                // Match the original GNC implementation's restart from the SVD pose.
                pose = solveLM(matches, weights, start, gaussian);
                const double next_cost = weightedPoseCost(matches, weights, pose, gaussian);
                if (binary || std::abs(next_cost - cost) / std::max(cost, 1e-7) < 1e-5) break;
                cost = next_cost;
                mu *= 1.4;
            }
            return pose.matrix();
        }
    }

    Eigen::Matrix4d gncQuadricsSE3(const std::vector<QuadricFeature::Ptr> &src,
                                   const std::vector<QuadricFeature::Ptr> &tgt,
                                   clique_solver::Association &assoc, Eigen::Matrix4d initial) {
        std::vector<PoseMatch> matches;
        matches.reserve(assoc.rows());
        for (Eigen::Index i = 0; i < assoc.rows(); ++i) {
            const auto &source = *src[assoc(i, 0)];
            const auto &target = *tgt[assoc(i, 1)];
            if (source.type() != target.type()) continue;
            const bool plane = source.type() == FeatureType::Plane;
            matches.push_back({source.center(), target.center(), plane ? planeCovariance(source.sigma()) : source.sigma(),
                               plane ? planeCovariance(target.sigma()) : target.sigma()});
        }
        return solveGncTls(matches, initial, true);
    }

    Eigen::Matrix4d gncSE3(const Eigen::Matrix3Xd &src, const Eigen::Matrix3Xd &tgt, Eigen::Matrix4d initial) {
        assert(src.cols() == tgt.cols());
        std::vector<PoseMatch> matches;
        matches.reserve(src.cols());
        for (Eigen::Index i = 0; i < src.cols(); ++i)
            matches.push_back({src.col(i), tgt.col(i), Eigen::Matrix3d::Zero(), Eigen::Matrix3d::Identity()});
        return solveGncTls(matches, initial, false);
    }
}
