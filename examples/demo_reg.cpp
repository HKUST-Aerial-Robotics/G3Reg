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

using namespace std;
using namespace clique_solver;
using namespace g3reg;


int main(int argc, char **argv) {
    if (argc < 4) {
        std::cout << "Usage: demo_reg config_file pcd1 pcd2" << std::endl;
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
    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr target(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
    if (g3reg::cloud::io::loadPCDFile(std::string(argv[3]), *target) == -1) //* load the file
    {
        std::fprintf(stderr, "Couldn't read file target.pcd \n");
        return (-1);
    }

    FRGresult solution = g3reg::GlobalRegistration(source, target);
    Eigen::Matrix4d tf = solution.tf;

    std::string log_dir = g3reg::WORK_SPACE_PATH + "/Log/demo/";
    FileManager::CreateDirectory(log_dir);
    g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>::Ptr src_transformed(new g3reg::cloud::PointCloud<g3reg::cloud::PointXYZ>);
    g3reg::cloud::transformPointCloud(*source, *src_transformed, tf);
    if (g3reg::cloud::io::savePCDFileASCII(log_dir + "source_transformed.pcd", *src_transformed) != 0 ||
        g3reg::cloud::io::savePCDFileASCII(log_dir + "target.pcd", *target) != 0 ||
        !g3reg::demo::writePreview(log_dir + "preview.html", *src_transformed, *target, "Aligned source", "Target")) {
        LOG(ERROR) << "Could not write demo files to " << log_dir;
        return 1;
    }
    LOG(INFO) << "Estimated transformation:";
    LOG(INFO) << tf;


    return 0;
}
