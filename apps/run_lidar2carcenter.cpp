#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <iomanip>
#include <iterator>
#include "lidar_pattern.h"
#include "pnp_solver.hpp"
#include "opencv2/opencv.hpp"
#include "json/json.h"
#include <Eigen/Dense>

using namespace Eigen;
using namespace calibration::factory;
using namespace std;

void computeRPY(const Eigen::Matrix3f& R, double& roll, double& pitch, double& yaw) {
    pitch = std::asin(-R(2, 0));
    if (std::abs(pitch - M_PI / 2) < 1e-6) {
        roll = 0;
        yaw = std::atan2(R(0, 1), R(1, 1));
    } else if (std::abs(pitch + M_PI / 2) < 1e-6) {
        roll = 0;
        yaw = -std::atan2(R(0, 1), R(1, 1));
    } else {
        roll = std::atan2(R(2, 1), R(2, 2));
        yaw = std::atan2(R(1, 0), R(0, 0));
    }
    roll *= 180.0 / M_PI;
    pitch *= 180.0 / M_PI;
    yaw *= 180.0 / M_PI;
}

double computeRMSE(const vector<vector<float>>& obj_pts, 
                   const vector<vector<float>>& lidar_pts,
                   const Eigen::Matrix3f& R, 
                   const Eigen::Vector3f& tvec) {
    double rmse = 0.0;
    for (size_t i = 0; i < obj_pts.size(); ++i) {
        Eigen::Vector3f lidar_point(lidar_pts[i][0], lidar_pts[i][1], lidar_pts[i][2]);
        Eigen::Vector3f obj_point(obj_pts[i][0], obj_pts[i][1], obj_pts[i][2]);
        Eigen::Vector3f transformed = R * lidar_point + tvec;
        rmse += (transformed - obj_point).squaredNorm();
    }
    return sqrt(rmse / obj_pts.size());
}

int main(int argc, char** argv) {
    if (argc != 2) {
        cerr << "Usage: ./main <pcds_dir>" << endl;
        return EXIT_FAILURE;
    }

    ifstream config_file("./config/parameters_l2v.json");
    if (!config_file.is_open()) {
        cerr << "Error opening config file" << endl;
        return EXIT_FAILURE;
    }

    Json::Value root;
    config_file >> root;

    // Load global parameters
    vector<float> rvec, tvec;
    for (const auto& val : root["rvec"]) rvec.push_back(val.asFloat());
    for (const auto& val : root["tvec"]) tvec.push_back(val.asFloat());


    vector<vector<float>> lidar_pts;
    vector<vector<float>> obj_pts;
    
    //vector<float> plane_equation;
    //std::vector<float> plane_equation_lidar_points;
    std::vector<std::vector<float>> plane_equation;
    std::vector<std::vector<float>> plane_equation_lidar_points;

    // Process each calibration board
    for (const auto& board : root["calibration_boards"]) {
        int board_id = board["id"].asInt();
        cout << "\nProcessing Board ID: " << board_id << endl;

        // Load board-specific data
        for (const auto& pt : board["obj_pts"]) {
            vector<float> obj_pt;
            for (const auto& val : pt) obj_pt.push_back(val.asFloat());
            obj_pts.push_back(obj_pt);
        }

        /*if (board.isMember("plane_equation")) {
            for (const auto& val : board["plane_equation"])
                plane_equation.push_back(val.asFloat());
        }
        */

        // Check if "plane_equation" exists in the JSON object
        if (board.isMember("plane_equation")) {
            // Create a temporary vector to store the current plane equation
            std::vector<float> temp;

            // Iterate over the elements of the "plane_equation" array
            for (const auto& val : board["plane_equation"]) {
                // Convert each Json::Value to float and add it to the temporary vector
                temp.push_back(val.asFloat());
            }

            // Add the temporary vector to the 2D vector
            plane_equation.push_back(temp);
        }

        // Initialize detector for current board
        LidarDetector detector("./config/parameters_l2v.json", board_id);
        detector.STLidarDetection(argv[1], true, true);

        // Collect LiDAR points
        for (const auto& pt : detector.GetLidarCalibPoints().points) {
            lidar_pts.push_back({pt.x, pt.y, pt.z});
        }

 
        std::vector<float> temp_lidar_points;
        temp_lidar_points = detector.GetBoardEquation().vals;
        plane_equation_lidar_points.push_back(temp_lidar_points);

        
    }


    // Check if the vector has any elements before accessing them
    if (!plane_equation.empty()) {
        std::cout << "--------------------------------------------------GT plane equation(s): \n";

        // Iterate over all inner vectors
        for (size_t i = 0; i < plane_equation.size(); ++i) {
            std::vector<float> inner_vector = plane_equation[i];

            std::cout << "Plane Equation " << i + 1 << ": ";
            // Iterate over all elements in the inner vector
            for (size_t j = 0; j < inner_vector.size(); ++j) {
                std::cout << inner_vector[j];
                if (j != inner_vector.size() - 1) {
                    std::cout << ", "; // Add a comma between elements
                }
            }
            std::cout << std::endl; // Newline after each plane equation
        }
    } else {
        std::cerr << "Error: Plane equation vector is empty! \n" << std::endl;
    }


    // Check if the vector has any elements before accessing them
    if (!plane_equation_lidar_points.empty()) {
        std::cout << "--------------------------------------------------Obtained plane equation(s): \n";

        // Iterate over all inner vectors
        for (size_t i = 0; i < plane_equation_lidar_points.size(); ++i) {
            const auto& inner_vector = plane_equation_lidar_points[i];

            std::cout << "Plane Equation " << i + 1 << ": ";
            // Iterate over all elements in the inner vector
            for (size_t j = 0; j < inner_vector.size(); ++j) {
                std::cout << inner_vector[j];
                if (j != inner_vector.size() - 1) {
                    std::cout << ", "; // Add a comma between elements
                }
            }
            std::cout << std::endl; // Newline after each plane equation
        }
    } else {
        std::cerr << "Error: Plane equation vector is empty! \n" << std::endl;
    }

    std::cout << "--------------------------------------------------obj_pts: \n";
    for (const auto& point : obj_pts) {
        std::cout << "(" 
                << point[0] << ", " 
                << point[1] << ", " 
                << point[2] 
                << ")" << std::endl;
    }
    std::cout << "-------------------------------------------------------------- \n";


    std::cout << "--------------------------------------------------lidar_pts: \n";
    for (const auto& point : lidar_pts) {
        std::cout << "(" 
                << point[0] << ", " 
                << point[1] << ", " 
                << point[2] 
                << ")" << std::endl;
    }
    std::cout << "-------------------------------------------------------------- \n";


    if (solveLidarPnP(obj_pts, lidar_pts, plane_equation_lidar_points, plane_equation, rvec, tvec)) {
            // Convert to rotation matrix
            float norm = sqrt(rvec[0]*rvec[0] + rvec[1]*rvec[1] + rvec[2]*rvec[2]);
            Eigen::AngleAxisf rotation(norm, Vector3f(rvec[0]/norm, rvec[1]/norm, rvec[2]/norm));
            Matrix3f R = rotation.matrix();

            // Calculate metrics
            double roll, pitch, yaw;
            computeRPY(R, roll, pitch, yaw);
            double rmse = computeRMSE(obj_pts, lidar_pts, R, Vector3f(tvec.data()));

            // Display results
            cout << "Optimized Parameters:\n";
            cout << "R: "; copy(rvec.begin(), rvec.end(), ostream_iterator<float>(cout, " "));
            cout << "\nT: "; copy(tvec.begin(), tvec.end(), ostream_iterator<float>(cout, " "));
            cout << "\nRMSE: " << rmse << "\nRPY: " 
                 << roll << "°, " << pitch << "°, " << yaw << "°\n";
                 
            
            // Print Roll, Pitch, and Yaw
            std::cout << "======================================" << std::endl;
            std::cout << "         Rotation (RPY) Angles        " << std::endl;
            std::cout << "======================================" << std::endl;
            std::cout << " Roll  (φ)  : " << std::fixed << std::setprecision(4) << roll << " degrees" << std::endl;
            std::cout << " Pitch (θ)  : " << std::fixed << std::setprecision(4) << pitch << " degrees" << std::endl;
            std::cout << " Yaw   (ψ)  : " << std::fixed << std::setprecision(4) << yaw << " degrees" << std::endl;
            std::cout << "======================================" << std::endl;
            
            // Print RMSE with a border
            std::cout << "======================================" << std::endl;
            std::cout << "       RMSE After Optimization        " << std::endl;
            std::cout << "======================================" << std::endl;
            std::cout << " RMSE: " << rmse << std::endl;
            std::cout << "======================================" << std::endl << std::endl;

        }        
    return EXIT_SUCCESS;
}