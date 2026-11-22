#pragma once

#include "cloud/point_cloud.h"
#include <nanoflann/nanoflann.hpp>
#include <memory>

namespace g3reg::cloud {
    template<class Point>
    class KdTree {
        static constexpr bool histogram = std::is_same_v<Point, FPFHSignature33>;
        static constexpr int dimension = histogram ? 33 : 3;

        static const float *data(const Point &p) {
            if constexpr (histogram) return p.histogram;
            else return p.getVector3fMap().data();
        }

        struct Dataset {
            typename PointCloud<Point>::ConstPtr cloud;
            std::size_t kdtree_get_point_count() const { return cloud->size(); }
            float kdtree_get_pt(std::size_t i, int d) const { return data((*cloud)[i])[d]; }
            template<class Box> bool kdtree_get_bbox(Box &) const { return false; }
        };
        using Metric = nanoflann::L2_Simple_Adaptor<float, Dataset, float, int>;
        using Index = nanoflann::KDTreeSingleIndexAdaptor<Metric, Dataset, dimension, int>;
        Dataset dataset_;
        std::unique_ptr<Index> index_;

    public:
        using Ptr = std::shared_ptr<KdTree>;

        void setInputCloud(const typename PointCloud<Point>::ConstPtr &cloud) {
            index_.reset();
            dataset_.cloud = cloud;
            if (cloud && !cloud->empty()) index_ = std::make_unique<Index>(dimension, dataset_);
        }

        int nearestKSearch(const Point &query, int k, std::vector<int> &indices, std::vector<float> &distances) const {
            const auto limit = index_ && k > 0 ? std::min<std::size_t>(k, dataset_.cloud->size()) : 0;
            indices.resize(limit);
            distances.resize(limit);
            if (!limit) return 0;
            const auto count = index_->knnSearch(data(query), limit, indices.data(), distances.data());
            indices.resize(count);
            distances.resize(count);
            return count;
        }
        int nearestKSearch(const PointCloud<Point> &cloud, std::size_t i, int k,
                           std::vector<int> &indices, std::vector<float> &distances) const {
            return nearestKSearch(cloud[i], k, indices, distances);
        }
        int radiusSearch(const Point &query, float radius, std::vector<int> &indices, std::vector<float> &distances) const {
            std::vector<nanoflann::ResultItem<int, float>> neighbors;
            if (index_ && radius > 0) index_->radiusSearch(data(query), radius * radius, neighbors);
            indices.resize(neighbors.size());
            distances.resize(neighbors.size());
            for (std::size_t i = 0; i < neighbors.size(); ++i) {
                indices[i] = neighbors[i].first;
                distances[i] = neighbors[i].second;
            }
            return neighbors.size();
        }
    };
}
