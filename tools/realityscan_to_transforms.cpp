/**
 * @file realityscan_to_transforms.cpp
 * @brief Standalone tool to convert RealityScan CSV+PLY to transforms.json
 *
 * This tool converts RealityScan/RealityCapture exported camera parameters
 * and point cloud data to the transforms.json format used by LichtFeld-Studio,
 * NeRF, and NerfStudio.
 *
 * Usage:
 *   realityscan_to_transforms <input_dir> [output_file] [options]
 *
 * Examples:
 *   realityscan_to_transforms ./my_scan
 *   realityscan_to_transforms ./my_scan ./my_scan/transforms.json
 *   realityscan_to_transforms ./my_scan --width 1920 --height 1080
 */

#include "loader/realityscan_loader.h"
#include "loader/realityscan_integration.h"

#include <iostream>
#include <string>
#include <cstring>

void print_usage(const char* program) {
    std::cout << "RealityScan to transforms.json Converter\n";
    std::cout << "=========================================\n\n";
    std::cout << "Usage: " << program << " <input_dir> [output_file] [options]\n\n";
    std::cout << "Arguments:\n";
    std::cout << "  input_dir     Directory containing CSV, PLY, and image files\n";
    std::cout << "  output_file   Output transforms.json path (default: input_dir/transforms.json)\n\n";
    std::cout << "Options:\n";
    std::cout << "  --csv <file>      Specify CSV file path explicitly\n";
    std::cout << "  --ply <file>      Specify PLY file path explicitly\n";
    std::cout << "  --width <px>      Image width in pixels (auto-detected if not specified)\n";
    std::cout << "  --height <px>     Image height in pixels (auto-detected if not specified)\n";
    std::cout << "  --scale <factor>  Scale factor for the scene (default: 1.0)\n";
    std::cout << "  --flip-y          Flip Y axis (for coordinate system conversion)\n";
    std::cout << "  --swap-yz         Swap Y and Z axes\n";
    std::cout << "  --colmap          Also export COLMAP format\n";
    std::cout << "  --absolute-paths  Use absolute image paths in output\n";
    std::cout << "  --help            Show this help message\n\n";
    std::cout << "Examples:\n";
    std::cout << "  " << program << " ./my_realityscan_export\n";
    std::cout << "  " << program << " ./scan --csv cameras.csv --ply points.ply\n";
    std::cout << "  " << program << " ./scan --width 4032 --height 3024\n";
}

int main(int argc, char* argv[]) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    // Parse arguments
    std::string input_dir;
    std::string output_file;
    std::string csv_file;
    std::string ply_file;
    uint32_t width = 0;
    uint32_t height = 0;
    double scale = 1.0;
    bool flip_y = false;
    bool swap_yz = false;
    bool export_colmap = false;
    bool relative_paths = true;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            return 0;
        } else if (arg == "--csv" && i + 1 < argc) {
            csv_file = argv[++i];
        } else if (arg == "--ply" && i + 1 < argc) {
            ply_file = argv[++i];
        } else if (arg == "--width" && i + 1 < argc) {
            width = static_cast<uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--height" && i + 1 < argc) {
            height = static_cast<uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--scale" && i + 1 < argc) {
            scale = std::stod(argv[++i]);
        } else if (arg == "--flip-y") {
            flip_y = true;
        } else if (arg == "--swap-yz") {
            swap_yz = true;
        } else if (arg == "--colmap") {
            export_colmap = true;
        } else if (arg == "--absolute-paths") {
            relative_paths = false;
        } else if (arg[0] != '-') {
            if (input_dir.empty()) {
                input_dir = arg;
            } else if (output_file.empty()) {
                output_file = arg;
            }
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            return 1;
        }
    }

    if (input_dir.empty()) {
        std::cerr << "Error: Input directory is required\n";
        print_usage(argv[0]);
        return 1;
    }

    // Configure loader
    lichtfeld::loader::RealityScanLoaderConfig config;
    config.image_width = width;
    config.image_height = height;
    config.auto_detect_dimensions = (width == 0);
    config.scene_scale = scale;
    config.flip_y = flip_y;
    config.swap_y_z = swap_yz;

    try {
        std::cout << "Loading RealityScan data from: " << input_dir << "\n";

        lichtfeld::loader::RealityScanLoader loader(config);
        lichtfeld::loader::RealityScanDataset dataset;

        // Load data
        if (!csv_file.empty()) {
            std::filesystem::path csv_path = csv_file;
            std::filesystem::path ply_path = ply_file;
            dataset = loader.load(csv_path, ply_path, input_dir);
        } else {
            dataset = loader.load_from_directory(input_dir);
        }

        std::cout << "Loaded " << dataset.cameras.size() << " cameras\n";
        std::cout << "Loaded " << dataset.points.size() << " points\n";

        if (!dataset.cameras.empty()) {
            const auto& cam = dataset.cameras[0];
            std::cout << "Image dimensions: " << cam.width << " x " << cam.height << "\n";
            std::cout << "Focal length (pixels): " << cam.intrinsics.fx << "\n";
        }

        // Determine output path
        std::filesystem::path out_path;
        if (output_file.empty()) {
            out_path = std::filesystem::path(input_dir) / "transforms.json";
        } else {
            out_path = output_file;
        }

        // Export transforms.json
        std::cout << "Writing transforms.json to: " << out_path << "\n";
        lichtfeld::loader::export_to_transforms_json(dataset, out_path, relative_paths);
        std::cout << "Successfully created transforms.json\n";

        // Optionally export COLMAP format
        if (export_colmap) {
            auto colmap_dir = std::filesystem::path(input_dir);
            std::cout << "Exporting COLMAP format to: " << colmap_dir << "\n";
            lichtfeld::loader::export_to_colmap(dataset, colmap_dir);
        }

        std::cout << "\nConversion complete!\n";
        std::cout << "You can now use this dataset with LichtFeld-Studio:\n";
        std::cout << "  lichtfeld-studio -d " << input_dir << "\n";

        return 0;

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
