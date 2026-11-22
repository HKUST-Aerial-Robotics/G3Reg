#pragma once

#include "cloud/kdtree.h"
#include <cmath>
#include <map>
#include <tuple>

namespace g3reg::cloud {
    template<class Point>
    void voxelGrid(const PointCloud<Point> &src, PointCloud<Point> &dst, float leaf) {
        struct Cell {
            Eigen::Vector3f sum = Eigen::Vector3f::Zero();
            int count = 0;
            Point fields;
        };
        std::map<std::tuple<int,int,int>, Cell> cells;
        const float scale = 1.0f / leaf;
        for (const auto &p : src) {
            if (!p.getVector3fMap().allFinite()) continue;
            auto &cell = cells[{static_cast<int>(std::floor(p.z * scale)),
                                static_cast<int>(std::floor(p.y * scale)),
                                static_cast<int>(std::floor(p.x * scale))}];
            if (cell.count == 0) cell.fields = p;
            else if constexpr (std::is_same_v<Point, PointXYZI>) cell.fields.intensity += p.intensity;
            cell.sum += p.getVector3fMap();
            ++cell.count;
        }
        PointCloud<Point> result;
        result.header = src.header;
        result.reserve(cells.size());
        for (auto &entry : cells) {
            auto &cell = entry.second;
            cell.fields.getVector3fMap() = cell.sum / cell.count;
            if constexpr (std::is_same_v<Point, PointXYZI>) cell.fields.intensity /= cell.count;
            result.push_back(cell.fields);
        }
        dst = std::move(result);
    }

    template<class Point>
    std::vector<PointIndices> euclideanClusters(const typename PointCloud<Point>::ConstPtr &cloud,
                                                float tolerance, std::size_t min_size) {
        KdTree<Point> tree;
        tree.setInputCloud(cloud);
        std::vector<bool> visited(cloud->size(), false);
        std::vector<PointIndices> result;
        std::vector<int> neighbors;
        std::vector<float> distances;
        for (std::size_t i = 0; i < cloud->size(); ++i) {
            if (visited[i]) continue;
            std::vector<int> cluster{static_cast<int>(i)};
            visited[i] = true;
            for (std::size_t j = 0; j < cluster.size(); ++j) {
                tree.radiusSearch((*cloud)[cluster[j]], tolerance, neighbors, distances);
                for (int n : neighbors) {
                    if (visited[n]) continue;
                    visited[n] = true;
                    cluster.push_back(n);
                }
            }
            if (cluster.size() >= min_size) {
                std::sort(cluster.begin(), cluster.end());
                result.push_back({std::move(cluster), cloud->header});
            }
        }
        std::sort(result.begin(), result.end(), [](const auto &a, const auto &b) {
            return a.indices.size() > b.indices.size();
        });
        return result;
    }

    std::vector<int> lineRansac(const PointCloud<PointXYZ> &cloud, float distance, int max_iterations);
}
