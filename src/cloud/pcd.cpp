#include "cloud/pcd.h"

#include <array>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>

namespace g3reg::cloud::io {
    namespace {
        struct Field {
            std::string name;
            std::size_t bytes = 4, count = 1, offset = 0;
            char type = 'F';
        };

        bool decompress(const std::vector<unsigned char> &input, std::vector<unsigned char> &output) {
            std::size_t src = 0, dst = 0;
            while (src < input.size()) {
                unsigned control = input[src++];
                if (control < 32) {
                    const auto length = control + 1;
                    if (length > input.size() - src || length > output.size() - dst) return false;
                    std::memcpy(output.data() + dst, input.data() + src, length);
                    src += length;
                    dst += length;
                } else {
                    unsigned length = control >> 5;
                    unsigned distance = (control & 31) << 8;
                    if (length == 7) {
                        if (src == input.size()) return false;
                        length += input[src++];
                    }
                    if (src == input.size()) return false;
                    distance += input[src++] + 1;
                    length += 2;
                    if (distance > dst || length > output.size() - dst) return false;
                    while (length--) {
                        output[dst] = output[dst - distance];
                        ++dst;
                    }
                }
            }
            return dst == output.size();
        }

        template<class T>
        T readScalar(const unsigned char *bytes) {
            T value;
            std::memcpy(&value, bytes, sizeof(value));
            return value;
        }

        float coordinate(const unsigned char *data, const Field &field) {
            if (field.type == 'F') return field.bytes == 4 ? readScalar<float>(data) : readScalar<double>(data);
            std::uint64_t value = 0;
            std::memcpy(&value, data, field.bytes);
            if (field.type == 'I') {
                const auto bits = field.bytes * 8;
                if (bits < 64 && (value & (std::uint64_t(1) << (bits - 1)))) value |= (~std::uint64_t(0)) << bits;
                return static_cast<std::int64_t>(value);
            }
            return value;
        }

        template<class Point>
        int save(const std::string &name, const PointCloud<Point> &cloud) {
            std::ofstream stream(name);
            if (!stream) return -1;
            constexpr bool color = std::is_same_v<Point, PointXYZRGB>;
            stream << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z" << (color ? " rgb\n" : "\n")
                   << "SIZE 4 4 4" << (color ? " 4\n" : "\n")
                   << "TYPE F F F" << (color ? " F\n" : "\n")
                   << "COUNT 1 1 1" << (color ? " 1\n" : "\n")
                   << "WIDTH " << cloud.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "
                   << cloud.size() << "\nDATA ascii\n" << std::setprecision(9);
            for (const auto &p : cloud) {
                stream << p.x << ' ' << p.y << ' ' << p.z;
                if constexpr (color) {
                    std::uint32_t bits = (std::uint32_t(p.r) << 16) | (std::uint32_t(p.g) << 8) | p.b;
                    float packed;
                    std::memcpy(&packed, &bits, sizeof(packed));
                    stream << ' ' << packed;
                }
                stream << '\n';
            }
            stream.flush();
            return stream ? 0 : -1;
        }
    }

    int loadPCDFile(const std::string &name, PointCloud<PointXYZ> &cloud) {
        std::ifstream stream(name, std::ios::binary);
        if (!stream) return -1;
        std::vector<Field> fields;
        std::string line, format;
        std::size_t points = 0, width = 0, height = 1;
        while (std::getline(stream, line)) {
            std::istringstream row(line);
            std::string key;
            row >> key;
            if (key == "FIELDS" || key == "FIELD") {
                for (std::string field; row >> field;) fields.push_back({field});
            } else if (key == "SIZE") {
                for (auto &f : fields) if (!(row >> f.bytes)) return -1;
            } else if (key == "TYPE") {
                for (auto &f : fields) if (!(row >> f.type)) return -1;
            } else if (key == "COUNT") {
                for (auto &f : fields) if (!(row >> f.count)) return -1;
            } else if (key == "WIDTH") row >> width;
            else if (key == "HEIGHT") row >> height;
            else if (key == "POINTS") row >> points;
            else if (key == "DATA") { row >> format; break; }
        }
        constexpr auto limit = std::numeric_limits<std::uint32_t>::max();
        if (width > limit || !height || height > limit || (width && height > limit / width)) return -1;
        if (!points) points = width * height;
        if (points > limit || (width && width * height != points)) return -1;
        std::array<int, 3> axes{-1, -1, -1};
        std::size_t stride = 0;
        for (std::size_t i = 0; i < fields.size(); ++i) {
            auto &f = fields[i];
            if ((f.bytes != 1 && f.bytes != 2 && f.bytes != 4 && f.bytes != 8) ||
                (f.type == 'F' && f.bytes < 4) ||
                (f.type != 'F' && f.type != 'I' && f.type != 'U') ||
                !f.count || f.count > (limit - stride) / f.bytes) return -1;
            f.offset = stride;
            stride += f.bytes * f.count;
            for (int axis = 0; axis < 3; ++axis)
                if (f.name.size() == 1 && f.name[0] == "xyz"[axis]) axes[axis] = i;
        }
        if (axes[0] < 0 || axes[1] < 0 || axes[2] < 0 || points > limit / stride) return -1;

        PointCloud<PointXYZ> result;
        if (format == "ascii") {
            for (std::size_t i = 0; i < points; ++i) {
                PointXYZ p;
                for (std::size_t j = 0; j < fields.size(); ++j) {
                    for (std::size_t c = 0; c < fields[j].count; ++c) {
                        std::string token;
                        if (!(stream >> token)) return -1;
                        for (int axis = 0; c == 0 && axis < 3; ++axis) {
                            if (axes[axis] != static_cast<int>(j)) continue;
                            char *end = nullptr;
                            p.getVector3fMap()[axis] = std::strtof(token.c_str(), &end);
                            if (*end) return -1;
                        }
                    }
                }
                result.push_back(p);
            }
        } else if (format == "binary" || format == "binary_compressed") {
            const bool compressed = format == "binary_compressed";
            std::uint32_t encoded_size = 0, decoded_size = 0;
            if (compressed) {
                if (!stream.read(reinterpret_cast<char *>(&encoded_size), sizeof(encoded_size)) ||
                    !stream.read(reinterpret_cast<char *>(&decoded_size), sizeof(decoded_size)) ||
                    decoded_size != points * stride) return -1;
            }
            const auto payload = stream.tellg();
            stream.seekg(0, std::ios::end);
            const auto remaining = stream.tellg() - payload;
            const std::size_t expected = compressed ? encoded_size : points * stride;
            if (remaining < 0 || static_cast<std::uint64_t>(remaining) < expected) return -1;
            stream.seekg(payload);
            std::vector<unsigned char> bytes(points * stride);
            if (compressed) {
                std::vector<unsigned char> encoded(encoded_size);
                if (!stream.read(reinterpret_cast<char *>(encoded.data()), encoded.size()) ||
                    !decompress(encoded, bytes)) return -1;
            } else if (!stream.read(reinterpret_cast<char *>(bytes.data()), bytes.size())) return -1;
            result.resize(points);
            for (std::size_t i = 0; i < points; ++i) {
                for (int axis = 0; axis < 3; ++axis) {
                    const auto &f = fields[axes[axis]];
                    const auto offset = compressed ? points * f.offset + i * f.bytes * f.count : i * stride + f.offset;
                    result[i].getVector3fMap()[axis] = coordinate(bytes.data() + offset, f);
                }
            }
        } else return -1;
        result.width = width ? width : points;
        result.height = width ? height : 1;
        for (const auto &p : result) result.is_dense &= p.getVector3fMap().allFinite();
        cloud = std::move(result);
        return 0;
    }

    int savePCDFileASCII(const std::string &filename, const PointCloud<PointXYZ> &cloud) { return save(filename, cloud); }
    int savePCDFileASCII(const std::string &filename, const PointCloud<PointXYZRGB> &cloud) { return save(filename, cloud); }
}
