#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <iomanip>
#include <memory>
#include "lidar_pattern.h"
#include "pnp_solver.hpp"
#include "opencv2/opencv.hpp"
#include "json/json.h"
#include <Eigen/Dense>
#include <cmath>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// ROS2 includes
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace Eigen;
using namespace calibration::factory;
using namespace std;

class Lidar2CarCenterNode : public rclcpp::Node
{
public:
    Lidar2CarCenterNode() : Node("lidar2carcenter_calibration_node")
    {
        // Declare parameters
        this->declare_parameter<std::string>("pcds_dir", "");
        this->declare_parameter<std::string>("config_file", "./config/parameters_l2v.json");
        this->declare_parameter<bool>("publish_tf", true);
        this->declare_parameter<std::string>("parent_frame", "vehicle_frame");
        this->declare_parameter<std::string>("child_frame", "lidar_frame");
        
        // Get parameters
        pcds_dir_ = this->get_parameter("pcds_dir").as_string();
        config_file_path_ = this->get_parameter("config_file").as_string();
        publish_tf_ = this->get_parameter("publish_tf").as_bool();
        parent_frame_ = this->get_parameter("parent_frame").as_string();
        child_frame_ = this->get_parameter("child_frame").as_string();

        // Validate pcds_dir parameter
        if (pcds_dir_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Parameter 'pcds_dir' is required but not set!");
            RCLCPP_INFO(this->get_logger(), "Usage: ros2 run %s %s --ros-args -p pcds_dir:=<path_to_pcds>", 
                       this->get_name(), this->get_name());
            return;
        }

        // Initialize TF broadcaster if needed
        if (publish_tf_) {
            tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
        }

        // Run calibration
        runCalibration();
    }

private:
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

    void publishTransform(const std::vector<float>& rvec, const std::vector<float>& tvec) {
        if (!publish_tf_ || !tf_broadcaster_) {
            return;
        }

        geometry_msgs::msg::TransformStamped transform_stamped;
        transform_stamped.header.stamp = this->now();
        transform_stamped.header.frame_id = parent_frame_;
        transform_stamped.child_frame_id = child_frame_;

        // Convert rotation vector to quaternion
        float norm = sqrt(rvec[0]*rvec[0] + rvec[1]*rvec[1] + rvec[2]*rvec[2]);
        Eigen::Quaternionf quat;
        if (norm > 1e-6) {
            Eigen::AngleAxisf rotation(norm, Vector3f(rvec[0]/norm, rvec[1]/norm, rvec[2]/norm));
            quat = Eigen::Quaternionf(rotation.matrix());

            transform_stamped.transform.rotation.x = quat.x();
            transform_stamped.transform.rotation.y = quat.y();
            transform_stamped.transform.rotation.z = quat.z();
            transform_stamped.transform.rotation.w = quat.w();
        } else {
            quat = Eigen::Quaternionf::Identity();
            transform_stamped.transform.rotation.x = 0.0;
            transform_stamped.transform.rotation.y = 0.0;
            transform_stamped.transform.rotation.z = 0.0;
            transform_stamped.transform.rotation.w = 1.0;
        }

        // Set translation
        transform_stamped.transform.translation.x = tvec[0];
        transform_stamped.transform.translation.y = tvec[1];
        transform_stamped.transform.translation.z = tvec[2];

        tf_broadcaster_->sendTransform(transform_stamped);
        RCLCPP_INFO(this->get_logger(), "Published transform from '%s' to '%s'", 
                   parent_frame_.c_str(), child_frame_.c_str());
    }

    void runCalibration() {
        RCLCPP_INFO(this->get_logger(), "Starting LiDAR to Vehicle Center Calibration");
        RCLCPP_INFO(this->get_logger(), "PCDs directory: %s", pcds_dir_.c_str());
        RCLCPP_INFO(this->get_logger(), "Config file: %s", config_file_path_.c_str());

        ifstream config_file(config_file_path_);
        if (!config_file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Error opening config file: %s", config_file_path_.c_str());
            return;
        }

        Json::Value root;
        config_file >> root;

        // Load global parameters
        vector<float> rvec, tvec;
        for (const auto& val : root["rvec"]) rvec.push_back(val.asFloat());
        for (const auto& val : root["tvec"]) tvec.push_back(val.asFloat());

        vector<vector<float>> lidar_pts;
        vector<vector<float>> obj_pts;
        std::vector<std::vector<float>> plane_equation;
        std::vector<std::vector<float>> plane_equation_lidar_points;

        // Process each calibration board
        for (const auto& board : root["calibration_boards"]) {
            int board_id = board["id"].asInt();
            RCLCPP_INFO(this->get_logger(), "\nProcessing Board ID: %d", board_id);

            // Load board-specific data
            for (const auto& pt : board["obj_pts"]) {
                vector<float> obj_pt;
                for (const auto& val : pt) obj_pt.push_back(val.asFloat());
                obj_pts.push_back(obj_pt);
            }

            // Check if "plane_equation" exists in the JSON object
            if (board.isMember("plane_equation")) {
                std::vector<float> temp;
                for (const auto& val : board["plane_equation"]) {
                    temp.push_back(val.asFloat());
                }
                plane_equation.push_back(temp);
            }

            // Initialize detector for current board
            LidarDetector detector(config_file_path_, board_id);
            detector.STLidarDetection(pcds_dir_, true, true);

            // Collect LiDAR points
            for (const auto& pt : detector.GetLidarCalibPoints().points) {
                lidar_pts.push_back({pt.x, pt.y, pt.z});
            }

            std::vector<float> temp_lidar_points;
            temp_lidar_points = detector.GetBoardEquation().vals;
            plane_equation_lidar_points.push_back(temp_lidar_points);
        }

        // Display plane equations
        if (!plane_equation.empty()) {
            RCLCPP_INFO(this->get_logger(), "--------------------------------------------------GT plane equation(s):");
            for (size_t i = 0; i < plane_equation.size(); ++i) {
                std::ostringstream ss;
                ss << "Plane Equation " << i + 1 << ": ";
                for (size_t j = 0; j < plane_equation[i].size(); ++j) {
                    ss << plane_equation[i][j];
                    if (j != plane_equation[i].size() - 1) ss << ", ";
                }
                RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "Plane equation vector is empty!");
        }

        if (!plane_equation_lidar_points.empty()) {
            RCLCPP_INFO(this->get_logger(), "--------------------------------------------------Obtained plane equation(s):");
            for (size_t i = 0; i < plane_equation_lidar_points.size(); ++i) {
                std::ostringstream ss;
                ss << "Plane Equation " << i + 1 << ": ";
                for (size_t j = 0; j < plane_equation_lidar_points[i].size(); ++j) {
                    ss << plane_equation_lidar_points[i][j];
                    if (j != plane_equation_lidar_points[i].size() - 1) ss << ", ";
                }
                RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "Plane equation vector is empty!");
        }

        // Display points
        RCLCPP_INFO(this->get_logger(), "--------------------------------------------------obj_pts:");
        for (const auto& point : obj_pts) {
            RCLCPP_INFO(this->get_logger(), "(%.3f, %.3f, %.3f)", point[0], point[1], point[2]);
        }

        RCLCPP_INFO(this->get_logger(), "--------------------------------------------------lidar_pts:");
        for (const auto& point : lidar_pts) {
            RCLCPP_INFO(this->get_logger(), "(%.3f, %.3f, %.3f)", point[0], point[1], point[2]);
        }

        // Solve PnP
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
            RCLCPP_INFO(this->get_logger(), "\nOptimized Parameters:");
            RCLCPP_INFO(this->get_logger(), "R: [%.6f, %.6f, %.6f]", rvec[0], rvec[1], rvec[2]);
            RCLCPP_INFO(this->get_logger(), "T: [%.6f, %.6f, %.6f]", tvec[0], tvec[1], tvec[2]);
            RCLCPP_INFO(this->get_logger(), "RMSE: %.6f", rmse);
            RCLCPP_INFO(this->get_logger(), "RPY: %.4f°, %.4f°, %.4f°", roll, pitch, yaw);

            // Print formatted results
            RCLCPP_INFO(this->get_logger(), "======================================");
            RCLCPP_INFO(this->get_logger(), "         Rotation (RPY) Angles        ");
            RCLCPP_INFO(this->get_logger(), "======================================");
            RCLCPP_INFO(this->get_logger(), " Roll  (φ)  : %.4f degrees", roll);
            RCLCPP_INFO(this->get_logger(), " Pitch (θ)  : %.4f degrees", pitch);
            RCLCPP_INFO(this->get_logger(), " Yaw   (ψ)  : %.4f degrees", yaw);
            RCLCPP_INFO(this->get_logger(), "======================================");
            RCLCPP_INFO(this->get_logger(), "       RMSE After Optimization        ");
            RCLCPP_INFO(this->get_logger(), "======================================");
            RCLCPP_INFO(this->get_logger(), " RMSE: %.6f", rmse);
            RCLCPP_INFO(this->get_logger(), "======================================");

            // Publish transform if enabled
            if (publish_tf_) {
                publishTransform(rvec, tvec);
            }
        } else {
            RCLCPP_ERROR(this->get_logger(), "Calibration failed!");
        }
    }

    std::string pcds_dir_;
    std::string config_file_path_;
    bool publish_tf_;
    std::string parent_frame_;
    std::string child_frame_;
    std::unique_ptr<tf2_ros::StaticTransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Lidar2CarCenterNode>();
    
    // Keep node alive (for TF broadcaster if needed)
    if (node->count_subscribers("/tf") > 0 || true) {  // Always keep alive for static TF
        rclcpp::spin(node);
    }
    
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
