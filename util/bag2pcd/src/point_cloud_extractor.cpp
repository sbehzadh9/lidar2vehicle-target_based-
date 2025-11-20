#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <boost/filesystem.hpp>
#include <iostream>
#include <fstream>
#include <vector>
#include <set>
#include <string>
#include <sstream>
#include <map>

void ensureDirectoryExists(const std::string& path) {
    boost::filesystem::path dir(path);
    if (!boost::filesystem::exists(dir)) {
        boost::filesystem::create_directories(dir);
    }
}

void processPointCloud(const sensor_msgs::PointCloud2::ConstPtr& msg, const std::string& topic, int counter, const std::string& output_dir) {
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(*msg, cloud);

    std::string filename = output_dir + "/" + topic + "/" + topic + "_" + std::to_string(counter) + "_" +
                           std::to_string(msg->header.stamp.sec) + "." +
                           std::to_string(msg->header.stamp.nsec) + ".pcd";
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
    if (argc < 3) {
        std::cerr << "Usage: " << argv[0] << " <bag_file> <output_dir>\n";
        return 1;
    }

    std::string bag_file = argv[1];
    std::string output_dir = argv[2];
    std::set<std::string> pointcloud_topics;

    rosbag::Bag bag;
    bag.open(bag_file, rosbag::bagmode::Read);

    rosbag::View view(bag);
    for (const rosbag::MessageInstance& m : view) {
        if (m.getDataType() == "sensor_msgs/PointCloud2") {
            pointcloud_topics.insert(m.getTopic());
        }
    }

    std::cout << joinTopics(pointcloud_topics);

    for (const auto& topic : pointcloud_topics) {
        std::string dir_path = output_dir + "/" + topic.substr(1);
        ensureDirectoryExists(dir_path);
    }

    std::map<std::string, int> topic_counter;
    for (const auto& topic : pointcloud_topics) {
        topic_counter[topic] = 1;
    }

    rosbag::View view_filtered(bag, rosbag::TopicQuery(std::vector<std::string>(pointcloud_topics.begin(), pointcloud_topics.end())));
    int message_count = 0;

    for (const rosbag::MessageInstance& m : view_filtered) {
        sensor_msgs::PointCloud2::ConstPtr msg = m.instantiate<sensor_msgs::PointCloud2>();
        if (msg != nullptr) {
            std::string topic = m.getTopic();
            std::string topic_name = topic.substr(1);
            processPointCloud(msg, topic_name, topic_counter[topic], output_dir);
            topic_counter[topic]++;
            message_count++;
            if (message_count > 10) {
                break;
            }
        }
    }

    bag.close();
    return 0;
}
