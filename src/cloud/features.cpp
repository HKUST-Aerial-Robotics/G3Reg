#include "cloud/features.h"
#include "cloud/kdtree.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <array>
#include <cmath>
#include <numeric>

namespace g3reg::cloud {
    PointCloud<Normal> estimateNormals(const PointCloud<PointXYZ>::ConstPtr &cloud, float radius) {
        KdTree<PointXYZ> tree;
        tree.setInputCloud(cloud);
        PointCloud<Normal> result;
        result.resize(cloud->size());
        #pragma omp parallel for schedule(dynamic, 64)
        for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(cloud->size()); ++i) {
            std::vector<int> neighbors;
            std::vector<float> distances;
            if (tree.radiusSearch((*cloud)[i], radius, neighbors, distances) < 3) continue;
            const Eigen::Vector3f center = (*cloud)[i].getVector3fMap();
            Eigen::Matrix3f covariance = Eigen::Matrix3f::Zero();
            Eigen::Vector3f sum = Eigen::Vector3f::Zero();
            for (int id : neighbors) {
                const Eigen::Vector3f delta = (*cloud)[id].getVector3fMap() - center;
                covariance.noalias() += delta * delta.transpose();
                sum += delta;
            }
            const Eigen::Vector3f mean = sum / neighbors.size();
            covariance = covariance / neighbors.size() - mean * mean.transpose();
            Eigen::Vector3f normal = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f>(covariance).eigenvectors().col(0);
            if (normal.dot(center) > 0) normal = -normal;
            result[i] = Normal(normal.x(), normal.y(), normal.z());
        }
        return result;
    }

    namespace {
        int bin(float value, float minimum, float range) {
            return std::clamp(static_cast<int>(std::floor(11 * (value - minimum) / range)), 0, 10);
        }

        void accumulatePair(const PointXYZ &p, const PointXYZ &q, Eigen::Vector3f u, Eigen::Vector3f n,
                            float weight, FPFHSignature33 &hist) {
            Eigen::Vector3f delta = q.getVector3fMap() - p.getVector3fMap();
            const float distance = delta.norm();
            if (!(distance > 0) || u.isZero() || n.isZero() || !u.allFinite() || !n.allFinite()) return;
            float phi = u.dot(delta) / distance;
            const float phi_other = n.dot(delta) / distance;
            if (std::abs(phi) < std::abs(phi_other)) {
                std::swap(u, n);
                delta = -delta;
                phi = -phi_other;
            }
            Eigen::Vector3f v = delta.cross(u);
            const float norm = v.norm();
            if (!(norm > 0)) return;
            v /= norm;
            const float theta = std::atan2(u.cross(v).dot(n), u.dot(n));
            constexpr float pi = 3.14159265358979323846f;
            hist.histogram[bin(theta, -pi, 2 * pi)] += weight;
            hist.histogram[11 + bin(v.dot(n), -1, 2)] += weight;
            hist.histogram[22 + bin(phi, -1, 2)] += weight;
        }
    }

    PointCloud<FPFHSignature33> computeFPFH(const PointCloud<PointXYZ>::ConstPtr &cloud,
                                            const PointCloud<Normal> &normals, float radius,
                                            const std::vector<int> *indices) {
        KdTree<PointXYZ> tree;
        tree.setInputCloud(cloud);
        std::vector<FPFHSignature33> spfh(cloud->size());
        #pragma omp parallel for schedule(dynamic, 64)
        for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(cloud->size()); ++i) {
            std::vector<int> neighbors;
            std::vector<float> distances;
            if (tree.radiusSearch((*cloud)[i], radius, neighbors, distances) < 2) continue;
            const float step = 100.0f / (neighbors.size() - 1);
            for (int id : neighbors) {
                if (id != i) accumulatePair((*cloud)[i], (*cloud)[id], normals[i].vector(), normals[id].vector(), step, spfh[i]);
            }
        }
        PointCloud<FPFHSignature33> result;
        result.resize(indices ? indices->size() : cloud->size());
        #pragma omp parallel for schedule(dynamic, 64)
        for (std::ptrdiff_t i = 0; i < static_cast<std::ptrdiff_t>(result.size()); ++i) {
            std::vector<int> neighbors;
            std::vector<float> distances;
            tree.radiusSearch((*cloud)[indices ? (*indices)[i] : i], radius, neighbors, distances);
            std::array<double, 3> sums{};
            auto &hist = result[i].histogram;
            for (std::size_t j = 0; j < neighbors.size(); ++j) {
                if (distances[j] == 0) continue;
                const float weight = 1.0f / distances[j];
                for (int b = 0; b < 33; ++b) {
                    const float value = weight * spfh[neighbors[j]].histogram[b];
                    hist[b] += value;
                    sums[b / 11] += value;
                }
            }
            for (int b = 0; b < 33; ++b)
                if (sums[b / 11] > 0) hist[b] *= 100.0 / sums[b / 11];
        }
        return result;
    }

    std::vector<int> issKeypoints(const PointCloud<PointXYZ>::ConstPtr &cloud, float resolution) {
        KdTree<PointXYZ> tree;
        tree.setInputCloud(cloud);
        std::vector<float> responses(cloud->size(), 0);
        std::vector<int> neighbors;
        std::vector<float> distances;
        for (std::size_t i = 0; i < cloud->size(); ++i) {
            if (tree.radiusSearch((*cloud)[i], 6 * resolution, neighbors, distances) < 4) continue;
            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            const Eigen::Vector3d center = (*cloud)[i].getVector3fMap().cast<double>();
            for (int id : neighbors) {
                const Eigen::Vector3d delta = (*cloud)[id].getVector3fMap().cast<double>() - center;
                covariance.noalias() += delta * delta.transpose();
            }
            const Eigen::Vector3d eigenvalues = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(covariance, Eigen::EigenvaluesOnly).eigenvalues();
            if (eigenvalues[0] > 0 && eigenvalues[0] < 0.975 * eigenvalues[1] && eigenvalues[1] < 0.975 * eigenvalues[2])
                responses[i] = eigenvalues[0];
        }
        std::vector<int> result;
        for (std::size_t i = 0; i < cloud->size(); ++i) {
            if (responses[i] <= 0 || tree.radiusSearch((*cloud)[i], 4 * resolution, neighbors, distances) < 4) continue;
            if (std::none_of(neighbors.begin(), neighbors.end(), [&](int id) { return responses[id] > responses[i]; }))
                result.push_back(i);
        }
        return result;
    }
}
