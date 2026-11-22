#include "cloud/filters.h"

#include <Eigen/Geometry>
#include <numeric>
#include <random>

namespace g3reg::cloud {
    std::vector<int> lineRansac(const PointCloud<PointXYZ> &cloud, float threshold, int max_iterations) {
        if (cloud.size() < 2) return {};
        std::mt19937 rng(12345);
        // Preserve the 31-bit samples used by the original line extractor.
        const auto draw = [&rng] { return rng() >> 1; };
        std::vector<int> sample(cloud.size()), best, inliers;
        std::iota(sample.begin(), sample.end(), 0);
        double required = max_iterations + 1;
        int evaluated = 0;
        for (int attempts = 0; attempts < 1000 && evaluated <= max_iterations && evaluated <= required; ++attempts) {
            std::swap(sample[0], sample[draw() % sample.size()]);
            std::swap(sample[1], sample[1 + draw() % (sample.size() - 1)]);
            const Eigen::Vector3f origin = cloud[sample[0]].getVector3fMap();
            Eigen::Vector3f direction = cloud[sample[1]].getVector3fMap() - origin;
            if (direction.cwiseAbs().maxCoeff() < Eigen::NumTraits<float>::dummy_precision()) continue;
            direction.normalize();
            ++evaluated;
            inliers.clear();
            for (std::size_t i = 0; i < cloud.size(); ++i) {
                if ((origin - cloud[i].getVector3fMap()).cross(direction).squaredNorm() < threshold * threshold)
                    inliers.push_back(i);
            }
            if (inliers.size() > best.size()) {
                best.swap(inliers);
                const double fraction = static_cast<double>(best.size()) / cloud.size();
                required = std::log(0.01) / std::log1p(-fraction * fraction);
            }
        }
        return best;
    }
}
