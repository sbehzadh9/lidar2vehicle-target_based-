#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/readers/sequential_reader.hpp>
#include <rosbag2_cpp/converter_interfaces/serialization_format_converter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <vector>
#include <set>
#include <string>
#include <sstream>
#include <map>

namespace fs = std::filesystem;

void ensureDirectoryExists(const std::string& path) {
    fs::path dir(path);
    if (!fs::exists(dir)) {
        fs::create_directories(dir);
    }
}

void processPointCloud(
    const std::shared_ptr<sensor_msgs::msg::PointCloud2> msg,
    const std::string& topic,
    int counter,
    const std::string& output_dir) {
    
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    std::string filename = output_dir + "/" + topic + "/" + topic + "_" + 
                          std::to_string(counter) + "_" +
                          std::to_string(msg->header.stamp.sec) + "." +
                          std::to_string(msg->header.stamp.nanosec) + ".pcd";
    pcl::io::savePCDFileASCII(filename, cloud);
}

std::string joinTopics(const std::set<std::string>& topics) {
    std::ostringstream oss;
    oss << "[";
    for (auto it = topics.begin(); it != topics.end(); ++it) {
        if (it != topics.begin()) {
            oss << ", ";
        }
        oss << *it;
    }
    oss << "]";
    return oss.str();
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <bag_file> <output_dir>\n";
        return 1;
    }

    std::string bag_file = argv[1];
    std::string output_dir = argv[2];
    std::set<std::string> pointcloud_topics;

    // Open bag file using ROS 2 rosbag2 API
    rosbag2_cpp::readers::SequentialReader reader;
    rosbag2_storage::StorageOptions storage_options;
    storage_options.uri = bag_file;
    storage_options.storage_id = "sqlite3";
    
    rosbag2_cpp::ConverterOptions converter_options;
    converter_options.input_serialization_format = "cdr";
    converter_options.output_serialization_format = "cdr";

    try {
        reader.open(storage_options, converter_options);
    } catch (const std::exception& e) {
        std::cerr << "Error opening bag file: " << e.what() << std::endl;
        return 1;
    }

    // Get all topics and find PointCloud2 topics
    auto topics_metadata = reader.get_all_topics_and_types();
    for (const auto& topic_metadata : topics_metadata) {
        if (topic_metadata.type == "sensor_msgs/msg/PointCloud2") {
            pointcloud_topics.insert(topic_metadata.name);
        }
    }

    std::cout << "PointCloud2 topics found:\n";
    for (const auto& topic : pointcloud_topics) {
        std::cout << "  - " << topic << "\n";
    }

    // Create output directories
    for (const auto& topic : pointcloud_topics) {
        std::string topic_name = topic;
        if (topic_name[0] == '/') {
            topic_name = topic_name.substr(1);
        }
        std::string dir_path = output_dir + "/" + topic_name;
        ensureDirectoryExists(dir_path);
    }

    // Process messages
    std::map<std::string, int> topic_counter;
    for (const auto& topic : pointcloud_topics) {
        topic_counter[topic] = 1;
    }

    int message_count = 0;
    rclcpp::Serialization<sensor_msgs::msg::PointCloud2> serialization;
    
    while (reader.has_next()) {
        auto bag_message = reader.read_next();
        
        if (pointcloud_topics.find(bag_message->topic_name) != pointcloud_topics.end()) {
            auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
            rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
            
            try {
                serialization.deserialize_message(&serialized_msg, msg.get());
                
                std::string topic_name = bag_message->topic_name;
                if (topic_name[0] == '/') {
                    topic_name = topic_name.substr(1);
                }
                
                processPointCloud(msg, topic_name, topic_counter[bag_message->topic_name], output_dir);
                topic_counter[bag_message->topic_name]++;
                message_count++;
                
                if (message_count > 10) {
                    break;
                }
            } catch (const std::exception& e) {
                std::cerr << "Error processing message: " << e.what() << std::endl;
            }
        }
    }

    std::cout << "Processed " << message_count << " point cloud messages.\n";

    rclcpp::shutdown();
    return 0;
}
