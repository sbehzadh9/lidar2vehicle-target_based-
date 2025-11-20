#include <iostream>
#include <string>
#include <fstream>
#include <vector>
#include "opencv2/opencv.hpp"

// LiDAR and calibration includes
#include "lidar_pattern.h"
#include "pnp_solver.hpp"
#include "apriltag/corner_detect.hpp"
#include "libcbdetect/boards_from_corners.h"
#include "libcbdetect/config.h"
#include "libcbdetect/find_corners.h"
#include "libcbdetect/plot_boards.h"
#include "libcbdetect/plot_corners.h"

// JSON library for handling JSON data
#include <jsoncpp/json/json.h>

using namespace calibration::factory;
using namespace sensedrive;

int main(int argc, char **argv) {
    // Check if enough arguments are provided
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <pcd_directory> <config_file_path>" << std::endl;
        return 1;
    }

    // Get the directory for point cloud files and config file path from command-line arguments
    std::string pcds_dir = argv[1];
    std::string config_file_path = argv[2];
    bool front = true;

    int id = 0;
    // Load and detect boards from LiDAR point clouds
    LidarDetector lidar_detector(config_file_path ,id);  // Use the config file provided as an argument
    lidar_detector.STLidarDetection(pcds_dir, true, front);
    //lidar_detector.STLidarDetection(pcds_dir, false, front);

    LidarCalibPoints lidar_output = lidar_detector.GetLidarCalibPoints();
    std::vector<Point3D> lidar_output_pts = lidar_output.points;

    // File path for JSON data
    std::string json_file_path = "./mid_results/lidar_output.json";

    // Read existing JSON data from file
    Json::Value root;
    std::ifstream file_in(json_file_path, std::ifstream::binary);
    if (file_in.is_open()) {
        try {
            file_in >> root;
        } catch (const std::exception &e) {
            std::cerr << "Error reading JSON data: " << e.what() << std::endl;
            root = Json::Value(Json::arrayValue); // Initialize root as an array if reading fails
        }
        file_in.close();
    } else {
        root = Json::Value(Json::arrayValue); // Initialize root as an array if file does not exist
    }

    // Ensure root is an array
    if (!root.isArray()) {
        root = Json::Value(Json::arrayValue);
    }

    // Determine the next ID
    int next_id = 1;
    if (!root.empty()) {
        next_id = root[root.size() - 1]["id"].asInt() + 1;
    }

    // Create a JSON object to store the new LiDAR points with the new ID
    Json::Value new_entry;
    new_entry["id"] = next_id;
    Json::Value points(Json::arrayValue);

    for (const auto &point : lidar_output_pts) {
        Json::Value pt;
        pt["x"] = point.x;
        pt["y"] = point.y;
        pt["z"] = point.z;
        points.append(pt);
    }
    new_entry["lidar_points"] = points;

    // Append the new entry to the root JSON array
    root.append(new_entry);

    // Convert the JSON object to a string and write it to the file
    std::ofstream file_out(json_file_path, std::ofstream::binary);
    if (!file_out.is_open()) {
        // Try to create the file if it does not exist
        std::ofstream file_create(json_file_path);
        if (!file_create.is_open()) {
            std::cerr << "Unable to open or create file for writing." << std::endl;
            return 1;
        }
        file_create.close();

        // Now open the file again for writing
        file_out.open(json_file_path, std::ofstream::binary);
        if (!file_out.is_open()) {
            std::cerr << "Unable to open file for writing." << std::endl;
            return 1;
        }
    }

    Json::StreamWriterBuilder writer;
    file_out << Json::writeString(writer, root);
    file_out.close();

    std::cout << "JSON data written to " << json_file_path << std::endl;

    return 0;
}
