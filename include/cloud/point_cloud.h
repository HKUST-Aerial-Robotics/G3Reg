#pragma once

#include <Eigen/Core>
#include <memory>
#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace g3reg::cloud {
    struct PointXYZ {
        float x = 0, y = 0, z = 0;

        PointXYZ() = default;
        PointXYZ(float x, float y, float z) : x(x), y(y), z(z) {}
        Eigen::Map<Eigen::Vector3f> getVector3fMap() { return Eigen::Map<Eigen::Vector3f>(&x); }
        Eigen::Map<const Eigen::Vector3f> getVector3fMap() const { return Eigen::Map<const Eigen::Vector3f>(&x); }
    };
    struct PointXYZI : PointXYZ { float intensity = 0; };
    struct PointXYZL : PointXYZ { std::uint32_t label = 0; };
    struct PointXYZRGB : PointXYZ { std::uint8_t r = 0, g = 0, b = 0; };
    struct Normal {
        float normal_x = 0, normal_y = 0, normal_z = 0;
        Normal() = default;
        Normal(float x, float y, float z) : normal_x(x), normal_y(y), normal_z(z) {}
        Eigen::Vector3f vector() const { return {normal_x, normal_y, normal_z}; }
    };
    struct FPFHSignature33 {
        float histogram[33]{};
        static constexpr int descriptorSize() { return 33; }
    };
    struct Header {
        std::uint32_t seq = 0;
        std::uint64_t stamp = 0;
        std::string frame_id;
    };

    template<class Point>
    struct PointCloud {
        using Ptr = std::shared_ptr<PointCloud>;
        using ConstPtr = std::shared_ptr<const PointCloud>;
        std::vector<Point> points;
        Header header;
        std::uint32_t width = 0, height = 0;
        bool is_dense = true;

        auto begin() { return points.begin(); }
        auto end() { return points.end(); }
        auto begin() const { return points.begin(); }
        auto end() const { return points.end(); }
        auto size() const { return points.size(); }
        bool empty() const { return points.empty(); }
        Point &operator[](std::size_t i) { return points[i]; }
        const Point &operator[](std::size_t i) const { return points[i]; }
        Point &at(std::size_t i) { return points.at(i); }
        const Point &at(std::size_t i) const { return points.at(i); }
        void reserve(std::size_t n) { points.reserve(n); }
        void resize(std::size_t n) { points.resize(n); width = n; height = 1; }
        void clear() { points.clear(); width = height = 0; }
        void push_back(const Point &p) { points.push_back(p); width = size(); height = 1; }
        Ptr makeShared() const { return std::make_shared<PointCloud>(*this); }
        PointCloud &operator+=(const PointCloud &other) {
            points.insert(points.end(), other.begin(), other.end());
            width = size();
            height = 1;
            is_dense = is_dense && other.is_dense;
            return *this;
        }
    };

    struct PointIndices { std::vector<int> indices; Header header; };
    using PointIndicesPtr = std::shared_ptr<PointIndices>;
    struct Correspondence {
        int index_query = 0, index_match = 0;
        float distance = 0;
    };
    using Correspondences = std::vector<Correspondence>;
    using CorrespondencesPtr = std::shared_ptr<Correspondences>;

    template<class Source, class Target>
    void copyPointCloud(const PointCloud<Source> &src, PointCloud<Target> &dst) {
        if constexpr (std::is_same_v<Source, Target>) {
            dst = src;
        } else {
            dst.resize(src.size());
            dst.header = src.header;
            dst.width = src.width;
            dst.height = src.height;
            dst.is_dense = src.is_dense;
            for (std::size_t i = 0; i < src.size(); ++i)
                static_cast<PointXYZ &>(dst[i]) = static_cast<const PointXYZ &>(src[i]);
        }
    }

    template<class Point>
    void copyPointCloud(const PointCloud<Point> &src, const std::vector<int> &indices, PointCloud<Point> &dst) {
        PointCloud<Point> subset;
        subset.header = src.header;
        subset.is_dense = src.is_dense;
        subset.reserve(indices.size());
        for (int i : indices) subset.push_back(src[i]);
        dst = std::move(subset);
    }

    template<class Point, class Transform>
    void transformPointCloud(const PointCloud<Point> &src, PointCloud<Point> &dst, const Eigen::MatrixBase<Transform> &tf) {
        if (&src != &dst) dst = src;
        using Scalar = typename Transform::Scalar;
        for (auto &p : dst) {
            const Eigen::Matrix<Scalar, 3, 1> xyz = p.getVector3fMap().template cast<Scalar>();
            p.getVector3fMap() = (tf.template topLeftCorner<3, 3>() * xyz + tf.template topRightCorner<3, 1>()).template cast<float>();
        }
    }

    template<class Point, class Scalar>
    unsigned computeMeanAndCovarianceMatrix(const PointCloud<Point> &cloud, Eigen::Matrix<Scalar,3,3> &cov,
                                             Eigen::Matrix<Scalar,4,1> &centroid) {
        using Vec = Eigen::Matrix<Scalar,3,1>;
        Vec origin = Vec::Zero(), sum = Vec::Zero();
        cov.setZero();
        centroid.setZero();
        unsigned count = 0;
        for (const auto &p : cloud) {
            if (!p.getVector3fMap().allFinite()) continue;
            if (count == 0) origin = p.getVector3fMap().template cast<Scalar>();
            const Vec delta = p.getVector3fMap().template cast<Scalar>() - origin;
            sum += delta;
            cov.noalias() += delta * delta.transpose();
            ++count;
        }
        if (count) {
            const Vec mean = sum / count;
            cov = cov / count - mean * mean.transpose();
            centroid.template head<3>() = mean + origin;
            centroid[3] = 1;
        }
        return count;
    }
}
