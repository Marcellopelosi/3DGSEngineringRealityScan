/**
 * @file realityscan_loader.cpp
 * @brief Implementation of RealityScan CSV + PLY format loader
 */

#include "realityscan_loader.h"

#include <fstream>
#include <sstream>
#include <cmath>
#include <algorithm>
#include <stdexcept>
#include <iostream>
#include <unordered_map>

// For image dimension detection (optional, uses stb_image if available)
#ifdef LICHTFELD_HAS_STB_IMAGE
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>
#endif

namespace lichtfeld {
namespace loader {

// ============================================================================
// Utility Functions
// ============================================================================

namespace utils {

std::array<std::array<double, 4>, 4> matrix_multiply_4x4(
    const std::array<std::array<double, 4>, 4>& a,
    const std::array<std::array<double, 4>, 4>& b
) {
    std::array<std::array<double, 4>, 4> result{};
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            result[i][j] = 0.0;
            for (int k = 0; k < 4; ++k) {
                result[i][j] += a[i][k] * b[k][j];
            }
        }
    }
    return result;
}

std::array<std::array<double, 4>, 4> matrix_inverse_4x4(
    const std::array<std::array<double, 4>, 4>& m
) {
    std::array<std::array<double, 4>, 4> inv{};

    double det;
    double m00 = m[0][0], m01 = m[0][1], m02 = m[0][2], m03 = m[0][3];
    double m10 = m[1][0], m11 = m[1][1], m12 = m[1][2], m13 = m[1][3];
    double m20 = m[2][0], m21 = m[2][1], m22 = m[2][2], m23 = m[2][3];
    double m30 = m[3][0], m31 = m[3][1], m32 = m[3][2], m33 = m[3][3];

    inv[0][0] = m11*m22*m33 - m11*m23*m32 - m21*m12*m33 + m21*m13*m32 + m31*m12*m23 - m31*m13*m22;
    inv[0][1] = -m01*m22*m33 + m01*m23*m32 + m21*m02*m33 - m21*m03*m32 - m31*m02*m23 + m31*m03*m22;
    inv[0][2] = m01*m12*m33 - m01*m13*m32 - m11*m02*m33 + m11*m03*m32 + m31*m02*m13 - m31*m03*m12;
    inv[0][3] = -m01*m12*m23 + m01*m13*m22 + m11*m02*m23 - m11*m03*m22 - m21*m02*m13 + m21*m03*m12;

    inv[1][0] = -m10*m22*m33 + m10*m23*m32 + m20*m12*m33 - m20*m13*m32 - m30*m12*m23 + m30*m13*m22;
    inv[1][1] = m00*m22*m33 - m00*m23*m32 - m20*m02*m33 + m20*m03*m32 + m30*m02*m23 - m30*m03*m22;
    inv[1][2] = -m00*m12*m33 + m00*m13*m32 + m10*m02*m33 - m10*m03*m32 - m30*m02*m13 + m30*m03*m12;
    inv[1][3] = m00*m12*m23 - m00*m13*m22 - m10*m02*m23 + m10*m03*m22 + m20*m02*m13 - m20*m03*m12;

    inv[2][0] = m10*m21*m33 - m10*m23*m31 - m20*m11*m33 + m20*m13*m31 + m30*m11*m23 - m30*m13*m21;
    inv[2][1] = -m00*m21*m33 + m00*m23*m31 + m20*m01*m33 - m20*m03*m31 - m30*m01*m23 + m30*m03*m21;
    inv[2][2] = m00*m11*m33 - m00*m13*m31 - m10*m01*m33 + m10*m03*m31 + m30*m01*m13 - m30*m03*m11;
    inv[2][3] = -m00*m11*m23 + m00*m13*m21 + m10*m01*m23 - m10*m03*m21 - m20*m01*m13 + m20*m03*m11;

    inv[3][0] = -m10*m21*m32 + m10*m22*m31 + m20*m11*m32 - m20*m12*m31 - m30*m11*m22 + m30*m12*m21;
    inv[3][1] = m00*m21*m32 - m00*m22*m31 - m20*m01*m32 + m20*m02*m31 + m30*m01*m22 - m30*m02*m21;
    inv[3][2] = -m00*m11*m32 + m00*m12*m31 + m10*m01*m32 - m10*m02*m31 - m30*m01*m12 + m30*m02*m11;
    inv[3][3] = m00*m11*m22 - m00*m12*m21 - m10*m01*m22 + m10*m02*m21 + m20*m01*m12 - m20*m02*m11;

    det = m00*inv[0][0] + m01*inv[1][0] + m02*inv[2][0] + m03*inv[3][0];

    if (std::abs(det) < 1e-10) {
        throw std::runtime_error("Matrix is not invertible");
    }

    det = 1.0 / det;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            inv[i][j] *= det;
        }
    }

    return inv;
}

} // namespace utils

// ============================================================================
// CSV Parsing Helpers
// ============================================================================

namespace {

std::vector<std::string> split_csv_line(const std::string& line, char delimiter) {
    std::vector<std::string> tokens;
    std::stringstream ss(line);
    std::string token;

    while (std::getline(ss, token, delimiter)) {
        // Trim whitespace
        size_t start = token.find_first_not_of(" \t\r\n");
        size_t end = token.find_last_not_of(" \t\r\n");
        if (start != std::string::npos) {
            token = token.substr(start, end - start + 1);
        } else {
            token.clear();
        }
        tokens.push_back(token);
    }
    return tokens;
}

double safe_parse_double(const std::string& str, double default_val = 0.0) {
    if (str.empty()) return default_val;
    try {
        return std::stod(str);
    } catch (...) {
        return default_val;
    }
}

std::string normalize_header(const std::string& header) {
    std::string result = header;
    // Remove leading '#' if present
    if (!result.empty() && result[0] == '#') {
        result = result.substr(1);
    }
    // Convert to lowercase
    std::transform(result.begin(), result.end(), result.begin(), ::tolower);
    return result;
}

} // anonymous namespace

// ============================================================================
// RealityScanLoader Implementation
// ============================================================================

RealityScanLoader::RealityScanLoader(const RealityScanLoaderConfig& config)
    : config_(config)
{
}

std::array<std::array<double, 3>, 3> RealityScanLoader::compute_rotation_matrix(
    double heading, double pitch, double roll
) const {
    // Convert to radians
    // Note: RealityCapture uses heading (yaw) with negative sign
    double h = utils::deg_to_rad(-heading);  // Yaw around Z
    double p = utils::deg_to_rad(pitch);      // Pitch around X
    double r = utils::deg_to_rad(roll);       // Roll around Y

    // Compute trig functions
    double ch = std::cos(h), sh = std::sin(h);
    double cp = std::cos(p), sp = std::sin(p);
    double cr = std::cos(r), sr = std::sin(r);

    // Rotation order: Z (heading) * X (pitch) * Y (roll)
    // This matches RealityCapture's convention
    std::array<std::array<double, 3>, 3> R{};

    R[0][0] = ch * cr + sh * sp * sr;
    R[0][1] = -ch * sr + sh * sp * cr;
    R[0][2] = sh * cp;

    R[1][0] = cp * sr;
    R[1][1] = cp * cr;
    R[1][2] = -sp;

    R[2][0] = -sh * cr + ch * sp * sr;
    R[2][1] = sh * sr + ch * sp * cr;
    R[2][2] = ch * cp;

    return R;
}

std::array<std::array<double, 4>, 4> RealityScanLoader::build_transform_matrix(
    const std::array<std::array<double, 3>, 3>& rotation,
    double x, double y, double z
) const {
    std::array<std::array<double, 4>, 4> T{};

    // Copy rotation part
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            T[i][j] = rotation[i][j];
        }
    }

    // Translation part
    T[0][3] = x;
    T[1][3] = y;
    T[2][3] = z;

    // Homogeneous coordinate
    T[3][0] = 0.0;
    T[3][1] = 0.0;
    T[3][2] = 0.0;
    T[3][3] = 1.0;

    return T;
}

void RealityScanLoader::compute_pixel_intrinsics(RealityScanCamera& camera) const {
    if (camera.width == 0 || camera.height == 0) {
        throw std::runtime_error("Image dimensions must be set before computing intrinsics");
    }

    // The scale is the maximum of width and height
    double scale = static_cast<double>(std::max(camera.width, camera.height));

    // Convert 35mm equivalent focal length to pixels
    // RealityScan uses 36mm as the reference (full frame sensor width)
    camera.intrinsics.fx = camera.intrinsics.focal_length_35mm * scale / 36.0;
    camera.intrinsics.fy = camera.intrinsics.fx;  // Assuming square pixels

    // Principal point: px, py are offsets from center in normalized coordinates
    // Convert to pixel coordinates
    camera.intrinsics.cx = camera.intrinsics.px * scale + camera.width / 2.0;
    camera.intrinsics.cy = camera.intrinsics.py * scale + camera.height / 2.0;
}

std::pair<uint32_t, uint32_t> RealityScanLoader::detect_image_dimensions(
    const std::filesystem::path& images_dir,
    const std::string& image_name
) const {
    std::filesystem::path image_path = images_dir / image_name;

    if (!std::filesystem::exists(image_path)) {
        // Try common variations
        std::vector<std::string> extensions = {".jpg", ".JPG", ".jpeg", ".JPEG", ".png", ".PNG"};
        std::filesystem::path base = image_path;
        base.replace_extension("");

        for (const auto& ext : extensions) {
            std::filesystem::path try_path = base;
            try_path.replace_extension(ext);
            if (std::filesystem::exists(try_path)) {
                image_path = try_path;
                break;
            }
        }
    }

    if (!std::filesystem::exists(image_path)) {
        throw std::runtime_error("Cannot find image: " + image_name);
    }

#ifdef LICHTFELD_HAS_STB_IMAGE
    int width, height, channels;
    if (stbi_info(image_path.string().c_str(), &width, &height, &channels)) {
        return {static_cast<uint32_t>(width), static_cast<uint32_t>(height)};
    }
#endif

    // Fallback: try to read image header manually for JPEG
    std::ifstream file(image_path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("Cannot open image: " + image_path.string());
    }

    // Check for JPEG
    uint8_t header[2];
    file.read(reinterpret_cast<char*>(header), 2);
    if (header[0] == 0xFF && header[1] == 0xD8) {
        // JPEG file - look for SOF marker
        while (file) {
            uint8_t marker[2];
            file.read(reinterpret_cast<char*>(marker), 2);
            if (marker[0] != 0xFF) continue;

            // SOF0, SOF1, SOF2 markers contain dimensions
            if (marker[1] >= 0xC0 && marker[1] <= 0xC2) {
                uint8_t len[2];
                file.read(reinterpret_cast<char*>(len), 2);
                uint8_t precision;
                file.read(reinterpret_cast<char*>(&precision), 1);
                uint8_t h[2], w[2];
                file.read(reinterpret_cast<char*>(h), 2);
                file.read(reinterpret_cast<char*>(w), 2);
                uint32_t height = (h[0] << 8) | h[1];
                uint32_t width = (w[0] << 8) | w[1];
                return {width, height};
            } else {
                // Skip this segment
                uint8_t len[2];
                file.read(reinterpret_cast<char*>(len), 2);
                uint16_t segment_len = (len[0] << 8) | len[1];
                file.seekg(segment_len - 2, std::ios::cur);
            }
        }
    }

    // Check for PNG
    file.seekg(0);
    uint8_t png_header[8];
    file.read(reinterpret_cast<char*>(png_header), 8);
    if (png_header[0] == 0x89 && png_header[1] == 'P' &&
        png_header[2] == 'N' && png_header[3] == 'G') {
        // Skip to IHDR chunk
        file.seekg(16);
        uint8_t w[4], h[4];
        file.read(reinterpret_cast<char*>(w), 4);
        file.read(reinterpret_cast<char*>(h), 4);
        uint32_t width = (w[0] << 24) | (w[1] << 16) | (w[2] << 8) | w[3];
        uint32_t height = (h[0] << 24) | (h[1] << 16) | (h[2] << 8) | h[3];
        return {width, height};
    }

    throw std::runtime_error("Cannot detect dimensions of: " + image_path.string());
}

RealityScanCamera RealityScanLoader::parse_csv_row(
    const std::vector<std::string>& headers,
    const std::vector<std::string>& values
) const {
    // Build header index map
    std::unordered_map<std::string, size_t> header_map;
    for (size_t i = 0; i < headers.size(); ++i) {
        header_map[normalize_header(headers[i])] = i;
    }

    auto get_value = [&](const std::string& key, double default_val = 0.0) -> double {
        auto it = header_map.find(key);
        if (it != header_map.end() && it->second < values.size()) {
            return safe_parse_double(values[it->second], default_val);
        }
        return default_val;
    };

    auto get_string = [&](const std::string& key) -> std::string {
        auto it = header_map.find(key);
        if (it != header_map.end() && it->second < values.size()) {
            return values[it->second];
        }
        return "";
    };

    RealityScanCamera camera;

    // Image name (with or without # prefix)
    camera.name = get_string("name");
    if (camera.name.empty()) {
        camera.name = get_string("#name");
    }

    // Intrinsics
    camera.intrinsics.focal_length_35mm = get_value("f");
    camera.intrinsics.px = get_value("px");
    camera.intrinsics.py = get_value("py");
    camera.intrinsics.k1 = get_value("k1");
    camera.intrinsics.k2 = get_value("k2");
    camera.intrinsics.k3 = get_value("k3");
    camera.intrinsics.k4 = get_value("k4");
    camera.intrinsics.t1 = get_value("t1");
    camera.intrinsics.t2 = get_value("t2");

    // Extrinsics
    camera.extrinsics.heading = get_value("heading");
    camera.extrinsics.pitch = get_value("pitch");
    camera.extrinsics.roll = get_value("roll");
    camera.extrinsics.x = get_value("x");
    camera.extrinsics.y = get_value("y");
    camera.extrinsics.alt = get_value("alt");

    // Image dimensions (if present in CSV, though typically not)
    camera.width = static_cast<uint32_t>(get_value("width", 0));
    camera.height = static_cast<uint32_t>(get_value("height", 0));

    return camera;
}

std::vector<RealityScanCamera> RealityScanLoader::parse_csv(
    const std::filesystem::path& csv_path
) {
    std::ifstream file(csv_path);
    if (!file) {
        throw std::runtime_error("Cannot open CSV file: " + csv_path.string());
    }

    std::vector<RealityScanCamera> cameras;
    std::vector<std::string> headers;
    std::string line;
    bool first_line = true;

    while (std::getline(file, line)) {
        // Skip empty lines
        if (line.empty() || line.find_first_not_of(" \t\r\n") == std::string::npos) {
            continue;
        }

        auto tokens = split_csv_line(line, config_.delimiter);

        if (first_line && config_.has_header) {
            headers = tokens;
            first_line = false;
            continue;
        }

        if (tokens.empty()) continue;

        try {
            RealityScanCamera camera = parse_csv_row(headers, tokens);

            // Compute rotation and transformation matrix
            auto rotation = compute_rotation_matrix(
                camera.extrinsics.heading,
                camera.extrinsics.pitch,
                camera.extrinsics.roll
            );

            // Apply coordinate system transformations
            double x = camera.extrinsics.x * config_.scene_scale;
            double y = camera.extrinsics.y * config_.scene_scale;
            double z = camera.extrinsics.alt * config_.scene_scale;

            if (config_.swap_y_z) {
                std::swap(y, z);
            }
            if (config_.flip_y) {
                y = -y;
            }

            camera.transform_matrix = build_transform_matrix(rotation, x, y, z);
            cameras.push_back(std::move(camera));
        } catch (const std::exception& e) {
            std::cerr << "Warning: Failed to parse CSV row: " << e.what() << std::endl;
        }
    }

    return cameras;
}

std::vector<RealityScanPoint> RealityScanLoader::parse_ply(
    const std::filesystem::path& ply_path
) {
    std::ifstream file(ply_path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("Cannot open PLY file: " + ply_path.string());
    }

    std::vector<RealityScanPoint> points;

    // Parse PLY header
    std::string line;
    bool is_binary = false;
    bool is_little_endian = true;
    size_t vertex_count = 0;

    std::vector<std::string> properties;
    bool in_vertex_element = false;

    while (std::getline(file, line)) {
        // Trim carriage return if present
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }

        std::istringstream iss(line);
        std::string keyword;
        iss >> keyword;

        if (keyword == "format") {
            std::string format_type;
            iss >> format_type;
            if (format_type == "binary_little_endian") {
                is_binary = true;
                is_little_endian = true;
            } else if (format_type == "binary_big_endian") {
                is_binary = true;
                is_little_endian = false;
            } else if (format_type == "ascii") {
                is_binary = false;
            }
        } else if (keyword == "element") {
            std::string element_type;
            iss >> element_type;
            if (element_type == "vertex") {
                iss >> vertex_count;
                in_vertex_element = true;
            } else {
                in_vertex_element = false;
            }
        } else if (keyword == "property" && in_vertex_element) {
            std::string prop_type, prop_name;
            iss >> prop_type >> prop_name;
            properties.push_back(prop_name);
        } else if (keyword == "end_header") {
            break;
        }
    }

    // Build property index map
    std::unordered_map<std::string, size_t> prop_map;
    for (size_t i = 0; i < properties.size(); ++i) {
        prop_map[properties[i]] = i;
    }

    // Check for required and optional properties
    bool has_x = prop_map.count("x") > 0;
    bool has_y = prop_map.count("y") > 0;
    bool has_z = prop_map.count("z") > 0;
    bool has_red = prop_map.count("red") > 0;
    bool has_green = prop_map.count("green") > 0;
    bool has_blue = prop_map.count("blue") > 0;
    bool has_nx = prop_map.count("nx") > 0;
    bool has_ny = prop_map.count("ny") > 0;
    bool has_nz = prop_map.count("nz") > 0;

    if (!has_x || !has_y || !has_z) {
        throw std::runtime_error("PLY file must have x, y, z vertex properties");
    }

    points.reserve(vertex_count);
    size_t max_points = config_.max_points > 0 ? config_.max_points : vertex_count;

    if (is_binary) {
        // Binary PLY parsing
        // Assuming float for coordinates and uchar for colors
        size_t bytes_per_vertex = properties.size() * 4; // Simplified assumption

        for (size_t i = 0; i < vertex_count && points.size() < max_points; ++i) {
            std::vector<float> values(properties.size());
            file.read(reinterpret_cast<char*>(values.data()), properties.size() * sizeof(float));

            RealityScanPoint point;
            point.x = values[prop_map["x"]];
            point.y = values[prop_map["y"]];
            point.z = values[prop_map["z"]];

            // Apply transformations
            point.x *= static_cast<float>(config_.scene_scale);
            point.y *= static_cast<float>(config_.scene_scale);
            point.z *= static_cast<float>(config_.scene_scale);

            if (config_.swap_y_z) {
                std::swap(point.y, point.z);
            }
            if (config_.flip_y) {
                point.y = -point.y;
            }

            if (has_red && has_green && has_blue) {
                // Colors might be stored as floats [0,1] or as bytes [0,255]
                float r = values[prop_map["red"]];
                float g = values[prop_map["green"]];
                float b = values[prop_map["blue"]];
                if (r <= 1.0f && g <= 1.0f && b <= 1.0f) {
                    point.r = static_cast<uint8_t>(r * 255);
                    point.g = static_cast<uint8_t>(g * 255);
                    point.b = static_cast<uint8_t>(b * 255);
                } else {
                    point.r = static_cast<uint8_t>(std::min(r, 255.0f));
                    point.g = static_cast<uint8_t>(std::min(g, 255.0f));
                    point.b = static_cast<uint8_t>(std::min(b, 255.0f));
                }
                point.has_color = true;
            } else {
                point.r = point.g = point.b = 255;
                point.has_color = false;
            }

            if (has_nx && has_ny && has_nz) {
                point.nx = values[prop_map["nx"]];
                point.ny = values[prop_map["ny"]];
                point.nz = values[prop_map["nz"]];
                point.has_normal = true;
            } else {
                point.nx = point.ny = point.nz = 0.0f;
                point.has_normal = false;
            }

            points.push_back(point);
        }
    } else {
        // ASCII PLY parsing
        for (size_t i = 0; i < vertex_count && points.size() < max_points; ++i) {
            if (!std::getline(file, line)) break;

            std::istringstream iss(line);
            std::vector<double> values;
            double val;
            while (iss >> val) {
                values.push_back(val);
            }

            if (values.size() < properties.size()) continue;

            RealityScanPoint point;
            point.x = static_cast<float>(values[prop_map["x"]] * config_.scene_scale);
            point.y = static_cast<float>(values[prop_map["y"]] * config_.scene_scale);
            point.z = static_cast<float>(values[prop_map["z"]] * config_.scene_scale);

            if (config_.swap_y_z) {
                std::swap(point.y, point.z);
            }
            if (config_.flip_y) {
                point.y = -point.y;
            }

            if (has_red && has_green && has_blue) {
                point.r = static_cast<uint8_t>(std::min(values[prop_map["red"]], 255.0));
                point.g = static_cast<uint8_t>(std::min(values[prop_map["green"]], 255.0));
                point.b = static_cast<uint8_t>(std::min(values[prop_map["blue"]], 255.0));
                point.has_color = true;
            } else {
                point.r = point.g = point.b = 255;
                point.has_color = false;
            }

            if (has_nx && has_ny && has_nz) {
                point.nx = static_cast<float>(values[prop_map["nx"]]);
                point.ny = static_cast<float>(values[prop_map["ny"]]);
                point.nz = static_cast<float>(values[prop_map["nz"]]);
                point.has_normal = true;
            } else {
                point.nx = point.ny = point.nz = 0.0f;
                point.has_normal = false;
            }

            points.push_back(point);
        }
    }

    return points;
}

RealityScanDataset RealityScanLoader::load(
    const std::filesystem::path& csv_path,
    const std::filesystem::path& ply_path,
    const std::filesystem::path& images_dir
) {
    RealityScanDataset dataset;
    dataset.csv_path = csv_path;
    dataset.ply_path = ply_path;

    // Determine images directory
    if (!images_dir.empty()) {
        dataset.images_directory = images_dir;
    } else {
        dataset.images_directory = csv_path.parent_path();
    }

    // Parse CSV
    dataset.cameras = parse_csv(csv_path);

    if (dataset.cameras.empty()) {
        throw std::runtime_error("No cameras found in CSV file");
    }

    // Detect or set image dimensions
    if (config_.auto_detect_dimensions && config_.image_width == 0) {
        try {
            auto [w, h] = detect_image_dimensions(
                dataset.images_directory,
                dataset.cameras[0].name
            );
            config_.image_width = w;
            config_.image_height = h;
        } catch (const std::exception& e) {
            std::cerr << "Warning: Could not auto-detect image dimensions: " << e.what() << std::endl;
        }
    }

    // Set image dimensions and compute pixel intrinsics
    for (auto& camera : dataset.cameras) {
        if (camera.width == 0) camera.width = config_.image_width;
        if (camera.height == 0) camera.height = config_.image_height;

        if (camera.width > 0 && camera.height > 0) {
            compute_pixel_intrinsics(camera);
        }
    }

    // Parse PLY if provided
    if (!ply_path.empty() && config_.load_point_cloud) {
        if (std::filesystem::exists(ply_path)) {
            dataset.points = parse_ply(ply_path);
        } else {
            std::cerr << "Warning: PLY file not found: " << ply_path << std::endl;
        }
    }

    return dataset;
}

RealityScanDataset RealityScanLoader::load_from_directory(
    const std::filesystem::path& directory
) {
    auto csv_file = find_csv_file(directory);
    if (!csv_file) {
        throw std::runtime_error("No CSV file found in directory: " + directory.string());
    }

    auto ply_file = find_ply_file(directory);

    return load(*csv_file, ply_file.value_or(""), directory);
}

bool RealityScanLoader::is_realityscan_directory(const std::filesystem::path& directory) {
    return find_csv_file(directory).has_value();
}

std::optional<std::filesystem::path> RealityScanLoader::find_csv_file(
    const std::filesystem::path& directory
) {
    if (!std::filesystem::exists(directory) || !std::filesystem::is_directory(directory)) {
        return std::nullopt;
    }

    // Look for common RealityScan CSV file patterns
    std::vector<std::string> patterns = {
        "cameras.csv", "camera_params.csv", "registration.csv",
        "camera_parameters.csv", "internal_external.csv"
    };

    // First, try common patterns
    for (const auto& pattern : patterns) {
        auto path = directory / pattern;
        if (std::filesystem::exists(path)) {
            return path;
        }
    }

    // Then, look for any CSV file
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == ".csv") {
            // Quick check if it looks like a RealityScan camera file
            std::ifstream file(entry.path());
            std::string first_line;
            if (std::getline(file, first_line)) {
                // Check for characteristic column names
                if (first_line.find("heading") != std::string::npos ||
                    first_line.find("#name") != std::string::npos ||
                    (first_line.find("f") != std::string::npos &&
                     first_line.find("px") != std::string::npos)) {
                    return entry.path();
                }
            }
        }
    }

    return std::nullopt;
}

std::optional<std::filesystem::path> RealityScanLoader::find_ply_file(
    const std::filesystem::path& directory
) {
    if (!std::filesystem::exists(directory) || !std::filesystem::is_directory(directory)) {
        return std::nullopt;
    }

    // Look for common point cloud file patterns
    std::vector<std::string> patterns = {
        "points.ply", "pointcloud.ply", "point_cloud.ply",
        "sparse.ply", "sparse_points.ply", "reconstruction.ply"
    };

    // First, try common patterns
    for (const auto& pattern : patterns) {
        auto path = directory / pattern;
        if (std::filesystem::exists(path)) {
            return path;
        }
    }

    // Then, look for any PLY file
    for (const auto& entry : std::filesystem::directory_iterator(directory)) {
        if (entry.is_regular_file() && entry.path().extension() == ".ply") {
            return entry.path();
        }
    }

    return std::nullopt;
}

} // namespace loader
} // namespace lichtfeld
