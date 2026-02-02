/**
 * @file realityscan_integration.h
 * @brief Integration of RealityScan loader with LichtFeld-Studio core structures
 *
 * This file provides functions to convert RealityScan data to LichtFeld-Studio's
 * internal data structures, enabling seamless integration with the existing
 * training and visualization pipelines.
 */

#ifndef REALITYSCAN_INTEGRATION_H
#define REALITYSCAN_INTEGRATION_H

#include "realityscan_loader.h"
#include <nlohmann/json.hpp>
#include <optional>
#include <memory>

namespace lichtfeld {
namespace loader {

// Forward declarations for LichtFeld-Studio types
// (These would be defined in core/scene.h in the actual LichtFeld-Studio codebase)

/**
 * @brief Camera model types supported by LichtFeld-Studio
 */
enum class CameraModel {
    SIMPLE_PINHOLE,  // fx = fy, no distortion
    PINHOLE,         // fx, fy, no distortion
    OPENCV,          // fx, fy, cx, cy, k1, k2, p1, p2
    OPENCV_FISHEYE,  // With fisheye distortion
    EQUIRECTANGULAR  // 360 panoramic
};

/**
 * @brief Internal camera representation for LichtFeld-Studio
 */
struct LichtFeldCamera {
    uint32_t id;
    CameraModel model;
    uint32_t width;
    uint32_t height;

    // Intrinsics
    double fx, fy;
    double cx, cy;
    double k1, k2, p1, p2;  // Distortion (for OPENCV model)

    // Extrinsics (4x4 camera-to-world transform)
    std::array<std::array<double, 4>, 4> transform;

    // Associated image
    std::string image_path;
};

/**
 * @brief Internal point representation for LichtFeld-Studio
 */
struct LichtFeldPoint {
    float x, y, z;
    uint8_t r, g, b;
};

/**
 * @brief Scene data structure for LichtFeld-Studio
 */
struct LichtFeldScene {
    std::vector<LichtFeldCamera> cameras;
    std::vector<LichtFeldPoint> points;
    std::filesystem::path root_directory;

    // Scene bounds
    std::array<float, 3> aabb_min;
    std::array<float, 3> aabb_max;

    bool is_valid() const {
        return !cameras.empty();
    }
};

/**
 * @brief Convert RealityScan dataset to LichtFeld-Studio scene
 *
 * @param dataset The loaded RealityScan dataset
 * @param use_opencv_model If true, use OPENCV camera model with distortion
 * @return LichtFeldScene The converted scene data
 */
LichtFeldScene convert_to_lichtfeld_scene(
    const RealityScanDataset& dataset,
    bool use_opencv_model = true
);

/**
 * @brief Export RealityScan data to transforms.json format
 *
 * Creates a transforms.json file compatible with NeRF/NerfStudio and
 * LichtFeld-Studio's transforms loader.
 *
 * @param dataset The RealityScan dataset
 * @param output_path Path for the output JSON file
 * @param relative_image_paths Use relative paths for images
 */
void export_to_transforms_json(
    const RealityScanDataset& dataset,
    const std::filesystem::path& output_path,
    bool relative_image_paths = true
);

/**
 * @brief Export RealityScan data to COLMAP format
 *
 * Creates COLMAP-compatible binary files (cameras.bin, images.bin, points3D.bin)
 * for use with tools that expect COLMAP format.
 *
 * @param dataset The RealityScan dataset
 * @param output_directory Directory for the COLMAP files
 */
void export_to_colmap(
    const RealityScanDataset& dataset,
    const std::filesystem::path& output_directory
);

/**
 * @brief Create a transforms.json from a RealityScan directory
 *
 * Convenience function that loads RealityScan data and exports to transforms.json
 * in a single operation.
 *
 * @param input_directory Directory containing CSV, PLY, and images
 * @param output_path Optional output path (default: input_directory/transforms.json)
 * @return Path to the created transforms.json
 */
std::filesystem::path create_transforms_json(
    const std::filesystem::path& input_directory,
    const std::filesystem::path& output_path = ""
);

/**
 * @brief High-level function to load any supported format
 *
 * Automatically detects the format (COLMAP, transforms.json, or RealityScan)
 * and loads the data.
 *
 * @param path Path to the dataset (directory or file)
 * @return LichtFeldScene The loaded scene
 */
LichtFeldScene load_scene_auto(const std::filesystem::path& path);

/**
 * @brief Check if a path contains RealityScan data
 */
bool is_realityscan_format(const std::filesystem::path& path);

/**
 * @brief Check if a path contains transforms.json
 */
bool is_transforms_format(const std::filesystem::path& path);

/**
 * @brief Check if a path contains COLMAP data
 */
bool is_colmap_format(const std::filesystem::path& path);

namespace detail {

/**
 * @brief Convert a single RealityScan camera to LichtFeld format
 */
LichtFeldCamera convert_camera(
    const RealityScanCamera& rs_camera,
    uint32_t id,
    CameraModel model,
    const std::filesystem::path& images_dir
);

/**
 * @brief Compute scene bounding box from cameras and points
 */
void compute_scene_bounds(LichtFeldScene& scene);

/**
 * @brief Build transforms.json structure from cameras
 */
nlohmann::json build_transforms_json(
    const std::vector<RealityScanCamera>& cameras,
    const std::filesystem::path& images_dir,
    bool relative_paths
);

} // namespace detail

} // namespace loader
} // namespace lichtfeld

#endif // REALITYSCAN_INTEGRATION_H
