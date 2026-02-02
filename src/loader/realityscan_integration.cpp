/**
 * @file realityscan_integration.cpp
 * @brief Implementation of RealityScan to LichtFeld-Studio integration
 */

#include "realityscan_integration.h"

#include <fstream>
#include <iomanip>
#include <limits>
#include <algorithm>
#include <stdexcept>
#include <iostream>

namespace lichtfeld {
namespace loader {

namespace detail {

LichtFeldCamera convert_camera(
    const RealityScanCamera& rs_camera,
    uint32_t id,
    CameraModel model,
    const std::filesystem::path& images_dir
) {
    LichtFeldCamera camera;
    camera.id = id;
    camera.model = model;
    camera.width = rs_camera.width;
    camera.height = rs_camera.height;

    // Intrinsics
    camera.fx = rs_camera.intrinsics.fx;
    camera.fy = rs_camera.intrinsics.fy;
    camera.cx = rs_camera.intrinsics.cx;
    camera.cy = rs_camera.intrinsics.cy;

    // Distortion (only for OPENCV model)
    if (model == CameraModel::OPENCV) {
        camera.k1 = rs_camera.intrinsics.k1;
        camera.k2 = rs_camera.intrinsics.k2;
        camera.p1 = rs_camera.intrinsics.t1;  // t1 -> p1
        camera.p2 = rs_camera.intrinsics.t2;  // t2 -> p2
    } else {
        camera.k1 = camera.k2 = camera.p1 = camera.p2 = 0.0;
    }

    // Transform (camera-to-world)
    camera.transform = rs_camera.transform_matrix;

    // Image path
    camera.image_path = (images_dir / rs_camera.name).string();

    return camera;
}

void compute_scene_bounds(LichtFeldScene& scene) {
    scene.aabb_min = {
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max(),
        std::numeric_limits<float>::max()
    };
    scene.aabb_max = {
        std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest(),
        std::numeric_limits<float>::lowest()
    };

    // Include camera positions
    for (const auto& camera : scene.cameras) {
        float x = static_cast<float>(camera.transform[0][3]);
        float y = static_cast<float>(camera.transform[1][3]);
        float z = static_cast<float>(camera.transform[2][3]);

        scene.aabb_min[0] = std::min(scene.aabb_min[0], x);
        scene.aabb_min[1] = std::min(scene.aabb_min[1], y);
        scene.aabb_min[2] = std::min(scene.aabb_min[2], z);

        scene.aabb_max[0] = std::max(scene.aabb_max[0], x);
        scene.aabb_max[1] = std::max(scene.aabb_max[1], y);
        scene.aabb_max[2] = std::max(scene.aabb_max[2], z);
    }

    // Include point cloud
    for (const auto& point : scene.points) {
        scene.aabb_min[0] = std::min(scene.aabb_min[0], point.x);
        scene.aabb_min[1] = std::min(scene.aabb_min[1], point.y);
        scene.aabb_min[2] = std::min(scene.aabb_min[2], point.z);

        scene.aabb_max[0] = std::max(scene.aabb_max[0], point.x);
        scene.aabb_max[1] = std::max(scene.aabb_max[1], point.y);
        scene.aabb_max[2] = std::max(scene.aabb_max[2], point.z);
    }
}

nlohmann::json build_transforms_json(
    const std::vector<RealityScanCamera>& cameras,
    const std::filesystem::path& images_dir,
    bool relative_paths
) {
    nlohmann::json transforms;

    if (cameras.empty()) {
        throw std::runtime_error("No cameras to export");
    }

    // Use first camera for shared intrinsics (can be overridden per-frame)
    const auto& first = cameras[0];

    // Global camera parameters (if all cameras share the same intrinsics)
    transforms["fl_x"] = first.intrinsics.fx;
    transforms["fl_y"] = first.intrinsics.fy;
    transforms["cx"] = first.intrinsics.cx;
    transforms["cy"] = first.intrinsics.cy;
    transforms["w"] = first.width;
    transforms["h"] = first.height;

    // Distortion parameters (OPENCV model)
    transforms["k1"] = first.intrinsics.k1;
    transforms["k2"] = first.intrinsics.k2;
    transforms["k3"] = first.intrinsics.k3;
    transforms["k4"] = first.intrinsics.k4;
    transforms["p1"] = first.intrinsics.t1;
    transforms["p2"] = first.intrinsics.t2;

    transforms["camera_model"] = "OPENCV";

    // Build frames array
    nlohmann::json frames = nlohmann::json::array();

    for (size_t i = 0; i < cameras.size(); ++i) {
        const auto& cam = cameras[i];

        nlohmann::json frame;

        // File path
        if (relative_paths) {
            frame["file_path"] = cam.name;
        } else {
            frame["file_path"] = (images_dir / cam.name).string();
        }

        // Transform matrix (4x4 row-major)
        nlohmann::json transform_matrix = nlohmann::json::array();
        for (int r = 0; r < 4; ++r) {
            nlohmann::json row = nlohmann::json::array();
            for (int c = 0; c < 4; ++c) {
                row.push_back(cam.transform_matrix[r][c]);
            }
            transform_matrix.push_back(row);
        }
        frame["transform_matrix"] = transform_matrix;

        // Per-frame intrinsics (if different from global)
        if (cam.intrinsics.fx != first.intrinsics.fx) {
            frame["fl_x"] = cam.intrinsics.fx;
            frame["fl_y"] = cam.intrinsics.fy;
        }
        if (cam.intrinsics.cx != first.intrinsics.cx) {
            frame["cx"] = cam.intrinsics.cx;
            frame["cy"] = cam.intrinsics.cy;
        }
        if (cam.width != first.width || cam.height != first.height) {
            frame["w"] = cam.width;
            frame["h"] = cam.height;
        }

        frames.push_back(frame);
    }

    transforms["frames"] = frames;

    return transforms;
}

} // namespace detail

LichtFeldScene convert_to_lichtfeld_scene(
    const RealityScanDataset& dataset,
    bool use_opencv_model
) {
    LichtFeldScene scene;
    scene.root_directory = dataset.images_directory;

    CameraModel model = use_opencv_model ? CameraModel::OPENCV : CameraModel::PINHOLE;

    // Convert cameras
    scene.cameras.reserve(dataset.cameras.size());
    for (size_t i = 0; i < dataset.cameras.size(); ++i) {
        scene.cameras.push_back(detail::convert_camera(
            dataset.cameras[i],
            static_cast<uint32_t>(i),
            model,
            dataset.images_directory
        ));
    }

    // Convert points
    scene.points.reserve(dataset.points.size());
    for (const auto& rs_point : dataset.points) {
        LichtFeldPoint point;
        point.x = rs_point.x;
        point.y = rs_point.y;
        point.z = rs_point.z;
        point.r = rs_point.r;
        point.g = rs_point.g;
        point.b = rs_point.b;
        scene.points.push_back(point);
    }

    // Compute bounds
    detail::compute_scene_bounds(scene);

    return scene;
}

void export_to_transforms_json(
    const RealityScanDataset& dataset,
    const std::filesystem::path& output_path,
    bool relative_image_paths
) {
    auto transforms = detail::build_transforms_json(
        dataset.cameras,
        dataset.images_directory,
        relative_image_paths
    );

    std::ofstream file(output_path);
    if (!file) {
        throw std::runtime_error("Cannot create output file: " + output_path.string());
    }

    file << std::setw(2) << transforms << std::endl;
}

void export_to_colmap(
    const RealityScanDataset& dataset,
    const std::filesystem::path& output_directory
) {
    // Create output directory structure
    auto sparse_dir = output_directory / "sparse" / "0";
    std::filesystem::create_directories(sparse_dir);

    // For simplicity, we'll create text format files
    // (LichtFeld-Studio can read both binary and text COLMAP formats)

    // cameras.txt
    {
        std::ofstream file(sparse_dir / "cameras.txt");
        file << "# Camera list with one line of data per camera:\n";
        file << "#   CAMERA_ID, MODEL, WIDTH, HEIGHT, PARAMS[]\n";
        file << "# Number of cameras: " << dataset.cameras.size() << "\n";

        // Use a single shared camera for simplicity
        if (!dataset.cameras.empty()) {
            const auto& cam = dataset.cameras[0];
            // OPENCV model: fx, fy, cx, cy, k1, k2, p1, p2
            file << "1 OPENCV " << cam.width << " " << cam.height << " "
                 << cam.intrinsics.fx << " " << cam.intrinsics.fy << " "
                 << cam.intrinsics.cx << " " << cam.intrinsics.cy << " "
                 << cam.intrinsics.k1 << " " << cam.intrinsics.k2 << " "
                 << cam.intrinsics.t1 << " " << cam.intrinsics.t2 << "\n";
        }
    }

    // images.txt
    {
        std::ofstream file(sparse_dir / "images.txt");
        file << "# Image list with two lines of data per image:\n";
        file << "#   IMAGE_ID, QW, QX, QY, QZ, TX, TY, TZ, CAMERA_ID, NAME\n";
        file << "#   POINTS2D[] as (X, Y, POINT3D_ID)\n";
        file << "# Number of images: " << dataset.cameras.size() << "\n";

        for (size_t i = 0; i < dataset.cameras.size(); ++i) {
            const auto& cam = dataset.cameras[i];

            // Convert rotation matrix to quaternion
            // From the transform matrix (camera-to-world), we need world-to-camera
            auto c2w = cam.transform_matrix;

            // Extract rotation matrix and transpose for world-to-camera
            double R[3][3];
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c) {
                    R[r][c] = c2w[r][c];
                }
            }

            // Transpose to get world-to-camera rotation
            std::swap(R[0][1], R[1][0]);
            std::swap(R[0][2], R[2][0]);
            std::swap(R[1][2], R[2][1]);

            // Convert rotation matrix to quaternion
            double trace = R[0][0] + R[1][1] + R[2][2];
            double qw, qx, qy, qz;

            if (trace > 0) {
                double s = 0.5 / std::sqrt(trace + 1.0);
                qw = 0.25 / s;
                qx = (R[2][1] - R[1][2]) * s;
                qy = (R[0][2] - R[2][0]) * s;
                qz = (R[1][0] - R[0][1]) * s;
            } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
                double s = 2.0 * std::sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]);
                qw = (R[2][1] - R[1][2]) / s;
                qx = 0.25 * s;
                qy = (R[0][1] + R[1][0]) / s;
                qz = (R[0][2] + R[2][0]) / s;
            } else if (R[1][1] > R[2][2]) {
                double s = 2.0 * std::sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]);
                qw = (R[0][2] - R[2][0]) / s;
                qx = (R[0][1] + R[1][0]) / s;
                qy = 0.25 * s;
                qz = (R[1][2] + R[2][1]) / s;
            } else {
                double s = 2.0 * std::sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]);
                qw = (R[1][0] - R[0][1]) / s;
                qx = (R[0][2] + R[2][0]) / s;
                qy = (R[1][2] + R[2][1]) / s;
                qz = 0.25 * s;
            }

            // Translation: t = -R * C where C is camera center
            double cx = c2w[0][3], cy = c2w[1][3], cz = c2w[2][3];
            double tx = -(R[0][0]*cx + R[0][1]*cy + R[0][2]*cz);
            double ty = -(R[1][0]*cx + R[1][1]*cy + R[1][2]*cz);
            double tz = -(R[2][0]*cx + R[2][1]*cy + R[2][2]*cz);

            file << (i + 1) << " " << qw << " " << qx << " " << qy << " " << qz << " "
                 << tx << " " << ty << " " << tz << " 1 " << cam.name << "\n";
            file << "\n";  // Empty line for POINTS2D
        }
    }

    // points3D.txt
    {
        std::ofstream file(sparse_dir / "points3D.txt");
        file << "# 3D point list with one line of data per point:\n";
        file << "#   POINT3D_ID, X, Y, Z, R, G, B, ERROR, TRACK[] as (IMAGE_ID, POINT2D_IDX)\n";
        file << "# Number of points: " << dataset.points.size() << "\n";

        for (size_t i = 0; i < dataset.points.size(); ++i) {
            const auto& pt = dataset.points[i];
            file << (i + 1) << " " << pt.x << " " << pt.y << " " << pt.z << " "
                 << static_cast<int>(pt.r) << " " << static_cast<int>(pt.g) << " "
                 << static_cast<int>(pt.b) << " 0\n";
        }
    }

    std::cout << "Exported COLMAP format to: " << sparse_dir << std::endl;
}

std::filesystem::path create_transforms_json(
    const std::filesystem::path& input_directory,
    const std::filesystem::path& output_path
) {
    RealityScanLoader loader;
    auto dataset = loader.load_from_directory(input_directory);

    std::filesystem::path out = output_path;
    if (out.empty()) {
        out = input_directory / "transforms.json";
    }

    export_to_transforms_json(dataset, out, true);

    return out;
}

LichtFeldScene load_scene_auto(const std::filesystem::path& path) {
    if (is_realityscan_format(path)) {
        RealityScanLoader loader;
        auto dataset = loader.load_from_directory(path);
        return convert_to_lichtfeld_scene(dataset);
    }

    if (is_transforms_format(path)) {
        // Load via transforms.json
        // This would call the existing transforms loader in LichtFeld-Studio
        throw std::runtime_error("transforms.json loading should use existing loader");
    }

    if (is_colmap_format(path)) {
        // Load via COLMAP
        // This would call the existing COLMAP loader in LichtFeld-Studio
        throw std::runtime_error("COLMAP loading should use existing loader");
    }

    throw std::runtime_error("Unknown dataset format at: " + path.string());
}

bool is_realityscan_format(const std::filesystem::path& path) {
    return RealityScanLoader::is_realityscan_directory(path);
}

bool is_transforms_format(const std::filesystem::path& path) {
    if (std::filesystem::is_regular_file(path)) {
        return path.filename() == "transforms.json";
    }
    return std::filesystem::exists(path / "transforms.json");
}

bool is_colmap_format(const std::filesystem::path& path) {
    // Check for sparse/0 directory with COLMAP files
    auto sparse = path / "sparse" / "0";
    return std::filesystem::exists(sparse / "cameras.bin") ||
           std::filesystem::exists(sparse / "cameras.txt");
}

} // namespace loader
} // namespace lichtfeld
