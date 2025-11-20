#define PCL_NO_PRECOMPILE
#include "lidar_pattern.h"
#include <iostream>

using namespace calibration::factory;
int main(int argc, char **argv) {
  if (argc != 3) {
    std::cout << "error input!" << std::endl;
    return 0;
  }

  // LidarDetector lidar_detector;
  // lidar_detector.LidarDetection(argv[1],argv[2]);

  return 0;
}
