#define PCL_NO_PRECOMPILE
#include <eigen3/Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>


namespace calibration {
namespace factory {

struct Point3D
{
  float x,y,z;
};

struct LidarCalibPoints
{
  std::vector<Point3D> points;
};

struct LidarCalibEquation
{
  std::vector<float> vals;
};


class LidarDetector {
private:
  pcl::PointCloud<pcl::PointXYZ>::Ptr pc_;

  double passthrough_x_min_;
  double passthrough_x_max_;
  double angle_threshold_;
  double plane_threshold_;
  double gradient_threshold_;
  double plane_distance_inliers_;
  int rings_count_;
  // Add missing filtering parameters
  bool front_l;
  bool leftSide;
  double yThreshold;
  bool upper;
  double zThreshold;
  double id_board;

  // Board size parameters
  double Center_board_1_x;
  double Center_board_1_y;

  double Center_board_2_x;
  double Center_board_2_y;
  
  double Center_board_3_x;
  double Center_board_3_y;

  double Center_board_4_x;
  double Center_board_4_y;

  double Center_board_5_x;
  double Center_board_5_y;



  Eigen::Vector3f axis_;
  // //int rings_count_ = 64;
  LidarCalibPoints lidar_calib_points_;
  LidarCalibPoints board_calib_points_;
  LidarCalibEquation lidar_plane_equation;




  //void loadParametersFromJSON(const std::string& json_file);
  void loadParametersFromJSON(const std::string& json_file, int id);


public:
  LidarDetector(const std::string& json_file , int id);
  ~LidarDetector();
  void setPointCloud();
  void getDetectionResult();
  void HSLidarDetection(std::string pcds_dir);
  void STLidarDetection(std::string pcds_dir,bool first,bool front);
  LidarCalibPoints GetLidarCalibPoints();
  LidarCalibPoints GetBoardCalibPoints();
  LidarCalibEquation GetBoardEquation();


};

} // factory
} // calibration

