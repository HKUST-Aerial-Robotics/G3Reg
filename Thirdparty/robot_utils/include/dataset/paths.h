#pragma once

#include <iomanip>
#include <sstream>
#include <string>

namespace robot_utils {
    inline std::string paddedIndex(int index, int width) {
        std::ostringstream stream;
        stream << std::internal << std::setfill('0') << std::setw(width) << index;
        return stream.str();
    }

    inline std::string kitti360DriveName(int sequence) {
        return "2013_05_28_drive_" + paddedIndex(sequence, 4) + "_sync";
    }
}
