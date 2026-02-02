/**
 * @file realityscan_loader.h
 * @brief RealityScan CSV + PLY format loader for LichtFeld-Studio
 *
 * This module provides support for loading camera parameters and point cloud
 * data exported from Epic Games' RealityScan/RealityCapture software.
 *
 * RealityScan exports consist of:
 * - A CSV file containing camera intrinsics and extrinsics (Internal/External camera parameters)
 * - A PLY file containing the sparse point cloud
 *
 * @author LichtFeld-Studio Contributors
 * @copyright MIT License
 */

#ifndef REALITYSCAN_LOADER_H
#define REALITYSCAN_LOADER_H

#include <string>
#include <vector>
#include <array>
#include <optional>
#include <filesystem>
#include <cstdint>

namespace lichtfeld {
namespace loader {

/**
 * @brief Camera intrinsic parameters from RealityScan
 */
struct RealityScanIntrinsics {
    double focal_length_35mm;  ///< Focal length in 35mm equivalent
    double px;                  ///< Principal point X offset from center
    double py;                  ///< Principal point Y offset from center
    double k1, k2, k3, k4;     ///< Radial distortion coefficients
    double t1, t2;             ///< Tangential distortion coefficients (p1, p2)

    // Computed values (require image dimensions)
    double fx;  ///< Focal length X in pixels
    double fy;  ///< Focal length Y in pixels
    double cx;  ///< Principal point X in pixels
    double cy;  ///< Principal point Y in pixels
};

/**
 * @brief Camera extrinsic parameters from RealityScan
 */
struct RealityScanExtrinsics {
    double heading;  ///< Yaw rotation around Z-axis (degrees)
    double pitch;    ///< Pitch rotation around X-axis (degrees)
    double roll;     ///< Roll rotation around Y-axis (degrees)
    double x, y, alt; ///< Camera position in world coordinates (alt = Z)
};

/**
 * @brief Complete camera data from a single CSV row
 */
struct RealityScanCamera {
    std::string name;                    ///< Image filename
    RealityScanIntrinsics intrinsics;
    RealityScanExtrinsics extrinsics;

    uint32_t width;   ///< Image width (must be provided separately)
    uint32_t height;  ///< Image height (must be provided separately)

    // Computed 4x4 transformation matrix (camera-to-world)
    std::array<std::array<double, 4>, 4> transform_matrix;
};

/**
 * @brief 3D point from PLY point cloud
 */
struct RealityScanPoint {
    float x, y, z;         ///< Position
    uint8_t r, g, b;       ///< Color (optional, default white)
    float nx, ny, nz;      ///< Normal (optional)
    bool has_color;
    bool has_normal;
};

/**
 * @brief Complete RealityScan dataset
 */
struct RealityScanDataset {
    std::vector<RealityScanCamera> cameras;
    std::vector<RealityScanPoint> points;
    std::filesystem::path images_directory;
    std::filesystem::path csv_path;
    std::filesystem::path ply_path;

    bool is_valid() const {
        return !cameras.empty();
    }
};

/**
 * @brief Configuration for loading RealityScan data
 */
struct RealityScanLoaderConfig {
    // Image dimensions (required since CSV doesn't contain them)
    uint32_t image_width = 0;
    uint32_t image_height = 0;
    bool auto_detect_dimensions = true;  ///< Try to detect from first image

    // CSV parsing options
    char delimiter = ',';
    bool has_header = true;

    // Coordinate system options
    bool flip_y = false;           ///< Flip Y axis for OpenGL compatibility
    bool swap_y_z = false;         ///< Swap Y and Z axes
    double scene_scale = 1.0;      ///< Scale factor for the scene

    // Point cloud options
    bool load_point_cloud = true;
    uint32_t max_points = 0;       ///< Maximum points to load (0 = all)
};

/**
 * @brief Main loader class for RealityScan CSV + PLY data
 */
class RealityScanLoader {
public:
    RealityScanLoader() = default;
    explicit RealityScanLoader(const RealityScanLoaderConfig& config);

    /**
     * @brief Load a RealityScan dataset from CSV and PLY files
     *
     * @param csv_path Path to the CSV file with camera parameters
     * @param ply_path Path to the PLY file with point cloud (optional)
     * @param images_dir Directory containing the images
     * @return RealityScanDataset The loaded dataset
     * @throws std::runtime_error if loading fails
     */
    RealityScanDataset load(
        const std::filesystem::path& csv_path,
        const std::filesystem::path& ply_path = "",
        const std::filesystem::path& images_dir = ""
    );

    /**
     * @brief Auto-detect and load from a directory
     *
     * Searches for CSV and PLY files in the given directory.
     *
     * @param directory Path to the dataset directory
     * @return RealityScanDataset The loaded dataset
     */
    RealityScanDataset load_from_directory(const std::filesystem::path& directory);

    /**
     * @brief Parse only the CSV file
     *
     * @param csv_path Path to the CSV file
     * @return std::vector<RealityScanCamera> List of camera parameters
     */
    std::vector<RealityScanCamera> parse_csv(const std::filesystem::path& csv_path);

    /**
     * @brief Parse only the PLY file
     *
     * @param ply_path Path to the PLY file
     * @return std::vector<RealityScanPoint> List of 3D points
     */
    std::vector<RealityScanPoint> parse_ply(const std::filesystem::path& ply_path);

    /**
     * @brief Get/set the loader configuration
     */
    RealityScanLoaderConfig& config() { return config_; }
    const RealityScanLoaderConfig& config() const { return config_; }

    /**
     * @brief Check if a directory contains valid RealityScan data
     */
    static bool is_realityscan_directory(const std::filesystem::path& directory);

    /**
     * @brief Find CSV file in a directory
     */
    static std::optional<std::filesystem::path> find_csv_file(
        const std::filesystem::path& directory
    );

    /**
     * @brief Find PLY file in a directory
     */
    static std::optional<std::filesystem::path> find_ply_file(
        const std::filesystem::path& directory
    );

private:
    RealityScanLoaderConfig config_;

    /**
     * @brief Compute rotation matrix from heading, pitch, roll
     */
    std::array<std::array<double, 3>, 3> compute_rotation_matrix(
        double heading, double pitch, double roll
    ) const;

    /**
     * @brief Build 4x4 transform matrix from rotation and translation
     */
    std::array<std::array<double, 4>, 4> build_transform_matrix(
        const std::array<std::array<double, 3>, 3>& rotation,
        double x, double y, double z
    ) const;

    /**
     * @brief Convert focal length from 35mm equivalent to pixels
     */
    void compute_pixel_intrinsics(RealityScanCamera& camera) const;

    /**
     * @brief Try to detect image dimensions from the first image file
     */
    std::pair<uint32_t, uint32_t> detect_image_dimensions(
        const std::filesystem::path& images_dir,
        const std::string& image_name
    ) const;

    /**
     * @brief Parse a single CSV row
     */
    RealityScanCamera parse_csv_row(
        const std::vector<std::string>& headers,
        const std::vector<std::string>& values
    ) const;
};

/**
 * @brief Utility functions for coordinate conversion
 */
namespace utils {

/**
 * @brief Convert degrees to radians
 */
constexpr double deg_to_rad(double degrees) {
    return degrees * 3.14159265358979323846 / 180.0;
}

/**
 * @brief Convert radians to degrees
 */
constexpr double rad_to_deg(double radians) {
    return radians * 180.0 / 3.14159265358979323846;
}

/**
 * @brief Convert 35mm equivalent focal length to pixels
 *
 * @param focal_35mm Focal length in 35mm equivalent
 * @param sensor_size Sensor dimension (width or height in pixels)
 * @param reference_size Reference size (36mm for width, 24mm for height in 35mm format)
 * @return Focal length in pixels
 */
inline double focal_35mm_to_pixels(double focal_35mm, double sensor_size, double reference_size = 36.0) {
    return focal_35mm * sensor_size / reference_size;
}

/**
 * @brief Matrix multiplication for 4x4 matrices
 */
std::array<std::array<double, 4>, 4> matrix_multiply_4x4(
    const std::array<std::array<double, 4>, 4>& a,
    const std::array<std::array<double, 4>, 4>& b
);

/**
 * @brief Invert a 4x4 transformation matrix
 */
std::array<std::array<double, 4>, 4> matrix_inverse_4x4(
    const std::array<std::array<double, 4>, 4>& m
);

} // namespace utils

} // namespace loader
} // namespace lichtfeld

#endif // REALITYSCAN_LOADER_H
