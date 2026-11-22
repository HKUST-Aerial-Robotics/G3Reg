#include <random>
#include "cloud_preview.h"
#include "cloud/pcd.h"
#include "utils/config.h"
#include <iostream>
#include <string>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include "datasets/datasets_init.h"
#include "back_end/reglib.h"
#include "global_definition/global_definition.h"
#include "cloud/point_cloud.h"
#include "robot_utils/file_manager.h"
#include "front_end/gem/ellipsoid.h"
#include "front_end/gem/lineplane_extractor.h"

using namespace std;
using namespace clique_solver;
using namespace g3reg;


template<typename PointT>
bool saveColoredCloud(typename g3reg::cloud::PointCloud<PointT>::Ptr source,
                    std::vector<std::vector<g3reg::QuadricFeature::Ptr>> &ellipsoids) {
    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZRGB>::Ptr colored_cloud(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZRGB>);
    for (int i = 0; i < source->size(); i++) {
        g3reg::cloud::PointXYZRGB point;
        point.x = source->points[i].x;
        point.y = source->points[i].y;
        point.z = source->points[i].z;
        point.r = 255;
        point.g = 180;
        point.b = 0;
        colored_cloud->push_back(point);
    }

    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZRGB>::Ptr quadric_cloud(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZRGB>);
    int id = 0;
    for (int type = 0; type < ellipsoids.size(); type++) {
        // line, plane, cluster
        for (int i = 0; i < ellipsoids[type].size(); i++) {
            auto &quadric = ellipsoids[type][i];
            std::mt19937 rng(std::random_device{}());
            std::uniform_int_distribution<int> dist(0, 255);
            int r = dist(rng), g = dist(rng), b = dist(rng);
            auto cloud = quadric->cloud();
            for (int j = 0; j < cloud->size(); j++) {
                g3reg::cloud::PointXYZRGB point;
                point.x = cloud->points[j].x;
                point.y = cloud->points[j].y;
                point.z = cloud->points[j].z;
                point.r = r;
                point.g = g;
                point.b = b;
                quadric_cloud->push_back(point);
            }
        }
    }

    std::string log_dir = g3reg::WORK_SPACE_PATH + "/Log/demo/";
    FileManager::CreateDirectory(log_dir);
    if (g3reg::cloud::io::savePCDFileASCII(log_dir + "source_colored.pcd", *colored_cloud) != 0 ||
        g3reg::cloud::io::savePCDFileASCII(log_dir + "quadric_colored.pcd", *quadric_cloud) != 0 ||
        !g3reg::demo::writePreview(log_dir + "preview.html", *colored_cloud, *quadric_cloud, "Source cloud", "GEM segments")) {
        LOG(ERROR) << "Could not write demo files to " << log_dir;
        return false;
    }
    LOG(INFO) << "Save colored cloud to " << log_dir;
    return true;
}

int main(int argc, char **argv) {
    if (argc < 3) {
        std::cout << "Usage: demo_seg config_file pcd1" << std::endl;
        return -1;
    }
    std::string config_path = config.project_path + "/" + argv[1];
    InitGLOG(config_path, argv);
    config.load_config(config_path, argv);
    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr source(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
    if (g3reg::cloud::io::loadPCDFile(std::string(argv[2]), *source) == -1) //* load the file
    {
        std::fprintf(stderr, "Couldn't read file source.pcd \n");
        return (-1);
    }

    g3reg::FeatureSet feature_set;
    g3reg::PLCExtractor plc_extractor;
    config.num_clusters = 1000;
    config.num_lines = 1000;
    config.num_planes = 1000;
    plc_extractor.ExtractFeature(source, feature_set.lines, feature_set.planes, feature_set.clusters);
    std::vector<std::vector<g3reg::QuadricFeature::Ptr>> src_ellipsoids;
    TransformToEllipsoid(feature_set, src_ellipsoids);

    return saveColoredCloud<g3reg::cloud::PointXYZ>(source, src_ellipsoids) ? 0 : 1;
}
