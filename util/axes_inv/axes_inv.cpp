#include <boost/filesystem.hpp>
#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

namespace fs = boost::filesystem;

int main(int argc, char **argv)
{
    // Check if the correct number of arguments is provided
    if (argc !=  3) {
        std::cerr << "Usage: " << argv[0] << " <inputDir> <outputDir>\n";
        return  1;
    }

    // Define the input and output directories from command-line arguments
    fs::path inputDir(argv[1]);
    fs::path outputDir(argv[2]);

    // Ensure the output directory exists
    if (!fs::exists(outputDir)) {
        fs::create_directories(outputDir);
    }

    // Iterate over all files in the input directory
    for (fs::directory_entry const &entry : fs::directory_iterator(inputDir)) {
        // Check if the file has a .pcd extension
        if (entry.path().extension() == ".pcd") {
            // Load the point cloud data from the PCD file
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
            if (pcl::io::loadPCDFile<pcl::PointXYZI>(entry.path().string(), *cloud) == -1) {
                PCL_ERROR("Couldn't read the PCD file %s\n", entry.path().string().c_str());
                continue;
            }

            // Extract X, Y, Z, and intensity fields separately
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud_extracted(new pcl::PointCloud<pcl::PointXYZI>);
            for (const auto& point : *cloud) {
                pcl::PointXYZI new_point;
                new_point.x = point.z;
                new_point.y = -point.y;
                new_point.z = point.x;
                new_point.intensity = point.intensity;
                cloud_extracted->push_back(new_point);
            }

            // Save the extracted point cloud to a new PCD file in the output directory
            std::string outputFileName = outputDir.string() + "/" + entry.path().stem().string() + "_extracted.pcd";
            pcl::io::savePCDFileASCII(outputFileName, *cloud_extracted);
        }
    }

    return  0;
}

