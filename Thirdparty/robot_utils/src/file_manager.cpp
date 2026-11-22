/**
** Created by Zhijian QIAO.
** UAV Group, Hong Kong University of Science and Technology
** email: zqiaoac@connect.ust.hk
**/
#include "robot_utils/file_manager.h"
#include <filesystem>

using namespace std;

namespace FileManager{
    bool CreateFile(std::ofstream &ofs, std::string file_path) {
        ofs.close();
        std::filesystem::remove(file_path.c_str());

        ofs.open(file_path.c_str(), std::ios::out);
        if (!ofs) {
            std::cerr << "Cannot create file: " << file_path << std::endl;
            return false;
        }

        return true;
    }

    bool InitDirectory(std::string directory_path) {
        if (std::filesystem::is_directory(directory_path)) {
            std::filesystem::remove_all(directory_path);
        }

        return CreateDirectory(directory_path);
    }

    bool CreateDirectory(std::string directory_path) {
        if (!std::filesystem::is_directory(directory_path)) {
            std::filesystem::create_directory(directory_path);
        }

        if (!std::filesystem::is_directory(directory_path)) {
            std::cerr << "Cannot create directory: " << directory_path << std::endl;
            return false;
        }

        return true;
    }

    int CountFiles(std::string directory_path, std::string suffix){
        int count = 0;
        std::filesystem::path directory(directory_path);
        std::filesystem::directory_iterator end_iter;
        for (std::filesystem::directory_iterator iter(directory); iter != end_iter; iter++) {
            if (std::filesystem::is_regular_file(iter->status())) {
                if (iter->path().extension() == suffix) {
                    count++;
                }
            }
        }
        return count;
    }

    std::string JoinPath(std::string path1, std::string path2){
        std::filesystem::path p1(path1);
        std::filesystem::path p2(path2);
        std::filesystem::path p = p1 / p2;
        return p.string();
    }
}