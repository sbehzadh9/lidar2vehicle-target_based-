/*
  lidar_pattern: Find the circle centers in the lidar cloud
*/
#define PCL_NO_PRECOMPILE
#include "lidar_pattern.h"
#include "velo2cam_utils.h"

#include <stdio.h>
#include <dirent.h>
#include <pcl/common/eigen.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/filters/passthrough.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/io/pcd_io.h>
#include <jsoncpp/json/json.h>



namespace calibration {
namespace factory {

void LidarDetector::loadParametersFromJSON(const std::string& json_file, int id) {
    // Open the file
    std::ifstream file(json_file);
    if (!file.is_open()) {
        throw std::runtime_error("Could not open JSON file: " + json_file);
    }

    // Read entire file into string first
    std::stringstream buffer;
    buffer << file.rdbuf();
    std::string content = buffer.str();
    file.close();
    Json::Value root2;
    Json::Reader reader;

    // Parse JSON from string
    if (!reader.parse(content, root2)) {
        throw std::runtime_error("Failed to parse JSON: " + reader.getFormattedErrorMessages());
    }

    id_board = id ;
    bool found = false;
    for (const auto& board2 : root2["calibration_boards"]) {
        if (!board2["obj_pts"].isNull() && board2["obj_pts"].isArray()) {
            std::cout << "Debug: obj_pts contains " << board2["obj_pts"].size() << " points" << std::endl;
        } else {
            std::cerr << "Error: obj_pts is missing or not an array!" << std::endl;
        }

        if (board2["id"].asInt() == id) {
            found = true;
            std::cout << "Found calibration board with ID: " << id << std::endl;

            // Assigning values safely with debug output
            passthrough_x_min_ = board2["passthrough_x_min"].asDouble();
            std::cout << "passthrough_x_min_: " << passthrough_x_min_ << std::endl;
            
            passthrough_x_max_ = board2["passthrough_x_max"].asDouble();
            std::cout << "passthrough_x_max_: " << passthrough_x_max_ << std::endl;
            
            angle_threshold_ = board2["angle_threshold"].asDouble();
            std::cout << "angle_threshold_: " << angle_threshold_ << std::endl;
            
            plane_threshold_ = board2["plane_threshold"].asDouble();
            std::cout << "plane_threshold_: " << plane_threshold_ << std::endl;
            
            gradient_threshold_ = board2["gradient_threshold"].asDouble();
            std::cout << "gradient_threshold_: " << gradient_threshold_ << std::endl;
            
            plane_distance_inliers_ = board2["plane_distance_inliers"].asDouble();
            std::cout << "plane_distance_inliers_: " << plane_distance_inliers_ << std::endl;
            
            rings_count_ = board2["rings_count_"].asInt();
            std::cout << "rings_count_: " << rings_count_ << std::endl;
            
            front_l = board2["front_l"].asBool();
            std::cout << "front_l: " << front_l << std::endl;
            
            leftSide = board2["leftSide"].asBool();
            std::cout << "leftSide: " << leftSide << std::endl;

            Center_board_1_x = board2["Center_board_1_x"].asDouble();
            std::cout << "Center_board_1_x: " << Center_board_1_x << std::endl;
            Center_board_1_y = board2["Center_board_1_y"].asDouble();
            std::cout << "Center_board_1_y: " << Center_board_1_y << std::endl;
          
            Center_board_2_x = board2["Center_board_2_x"].asDouble();
            std::cout << "Center_board_2_x: " << Center_board_2_x << std::endl;
            Center_board_2_y = board2["Center_board_2_y"].asDouble();
            std::cout << "Center_board_2_y: " << Center_board_2_y << std::endl;
            
            Center_board_3_x = board2["Center_board_3_x"].asDouble();
            std::cout << "Center_board_3_x: " << Center_board_3_x << std::endl;
            Center_board_3_y = board2["Center_board_3_y"].asDouble();
            std::cout << "Center_board_3_y: " << Center_board_3_y << std::endl;

            Center_board_4_x = board2["Center_board_4_x"].asDouble();
            std::cout << "Center_board_4_x: " << Center_board_4_x << std::endl;
            Center_board_4_y = board2["Center_board_4_y"].asDouble();
            std::cout << "Center_board_4_y: " << Center_board_4_y << std::endl;
          
            Center_board_5_x = board2["Center_board_5_x"].asDouble();
            std::cout << "Center_board_5_x: " << Center_board_5_x << std::endl;
            Center_board_5_y = board2["Center_board_5_y"].asDouble();
            std::cout << "front_l: " << front_l << std::endl;

          
            // Ensure yThreshold and zThreshold exist before reading
            if (!board2["yThreshold"].isNull()) {
                yThreshold = board2["yThreshold"].asDouble();
                // std::cout << "yThreshold: " << yThreshold << std::endl;
            } else {
                std::cerr << "Warning: yThreshold is missing from JSON. Setting default to 0.0" << std::endl;
                yThreshold = 0.0;
                // std::cout << "yThreshold: " << yThreshold << std::endl;
            }

            upper = board2["upper"].asBool();
            // std::cout << "upper: " << upper << std::endl;
            
            if (!board2["zThreshold"].isNull()) {
                zThreshold = board2["zThreshold"].asDouble();
                // std::cout << "zThreshold: " << zThreshold << std::endl;
            } else {
                std::cerr << "Warning: zThreshold is missing from JSON. Setting default to 0.0" << std::endl;
                zThreshold = 0.0;
                // std::cout << "zThreshold: " << zThreshold << std::endl;
            }

            break; // Exit loop once the correct board is found
        }
    }

    if (!found) {
        throw std::runtime_error("Calibration board with ID " + std::to_string(id) + " not found in JSON.");
    }
}

LidarDetector::LidarDetector(const std::string& json_file, int id) {
  axis_(0) = 0;
  axis_(1) = 1;
  axis_(2) = 0;

  loadParametersFromJSON(json_file , id);
}


LidarDetector::~LidarDetector() {}

LidarCalibPoints LidarDetector::GetLidarCalibPoints(){
  return lidar_calib_points_;
}



LidarCalibPoints LidarDetector::GetBoardCalibPoints(){
  return board_calib_points_;
}


// Function to return a plane equation
LidarCalibEquation LidarDetector::GetBoardEquation()
{
    return lidar_plane_equation;
}





void LidarDetector::STLidarDetection(std::string pcds_dir,bool first,bool front) {
  pcl::PointCloud<Velodyne::Point>::Ptr cloud(
      new pcl::PointCloud<Velodyne::Point>);
  pcl::PointCloud<Velodyne::Point>::Ptr temp_cloude(
      new pcl::PointCloud<Velodyne::Point>);
  std::string lidar_dir = pcds_dir;
  if (lidar_dir.rfind('/') != lidar_dir.size() - 1) {
        lidar_dir = lidar_dir + "/";
  }

  DIR *dir;
  if ((dir = opendir(lidar_dir.c_str())) == NULL) {
        std::cout<<"Open dir error !"<<std::endl;
        exit(1);
  }
  struct dirent *ptr;
  while ((ptr = readdir(dir)) != NULL) {
        if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0)
        {
            std::string pcd_path = pcds_dir+ptr->d_name;
            // std::cout<<"here is 1"<<std::endl;
            if (pcl::io::loadPCDFile<Velodyne::Point>(pcd_path, *temp_cloude) == -1) {
               std::cout << "Couldn't read file .pcd\n" << std::endl;
               exit(1);
             }
            *cloud+=*temp_cloude;
        }
  }

  Velodyne::addRange(*cloud,first);
  Velodyne::addTheta(*cloud);
  pcl::io::savePCDFileASCII("before_roi_filter.pcd", *cloud);

  roifilter(*cloud, front_l, leftSide, yThreshold, upper, zThreshold);


  if (id_board == 1){
  pcl::io::savePCDFileASCII("after_roi_filter_1.pcd", *cloud);  }
  else if (id_board == 2){
  pcl::io::savePCDFileASCII("after_roi_filter_2.pcd", *cloud);  }


  pcl::PointCloud<Velodyne::Point>::Ptr velocloud(
      new pcl::PointCloud<Velodyne::Point>),
      velo_filtered(new pcl::PointCloud<Velodyne::Point>),
      plane_cloud(new pcl::PointCloud<Velodyne::Point>),
      pattern_cloud(new pcl::PointCloud<Velodyne::Point>),
      edges_cloud(new pcl::PointCloud<Velodyne::Point>);

  // Range passthrough filter
  velocloud = cloud;
  velocloud->height=1;
  velocloud->width=velocloud->points.size();
  pcl::PassThrough<Velodyne::Point> pass2;
  pass2.setInputCloud(velocloud);
  pass2.setFilterFieldName("intensity");
  pass2.setFilterLimits(passthrough_x_min_, passthrough_x_max_);
  pass2.filter(*velo_filtered);

  pcl::io::savePCDFileASCII("test_filtered.pcd", *velo_filtered);

  // Plane segmentation
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

  pcl::SACSegmentation<Velodyne::Point> plane_segmentation;

  plane_segmentation.setModelType(pcl::SACMODEL_PARALLEL_PLANE);
  plane_segmentation.setDistanceThreshold(plane_threshold_);
  plane_segmentation.setMethodType(pcl::SAC_RANSAC);
  plane_segmentation.setAxis(Eigen::Vector3f(axis_[0], axis_[1], axis_[2]));
  plane_segmentation.setEpsAngle(angle_threshold_);
  plane_segmentation.setOptimizeCoefficients(true);
  plane_segmentation.setMaxIterations(1000);
  plane_segmentation.setInputCloud(velo_filtered);
  plane_segmentation.segment(*inliers, *coefficients);


  //coefficients stores the plane equation coefficients: ax+by+cz+d=0
  //inliers stores the indices of points that belong to the detected plane.
  float a_final=coefficients->values[0]/coefficients->values[3];
  float b_final=coefficients->values[1]/coefficients->values[3];
  float c_final=coefficients->values[2]/coefficients->values[3];
  std::cout<<"aaaaaaaaa"<<coefficients->values[0] <<std::endl;;
  std::cout<<"bbbbbbbbb"<<coefficients->values[1] <<std::endl;;
  std::cout<<"ccccccccc"<<coefficients->values[2] <<std::endl;;
  std::cout<<"ddddddddd"<<coefficients->values[3] <<std::endl;;
  
  std::cout<<"a_final"<<a_final<<std::endl;
  std::cout<<"b_final" <<b_final<<std::endl;
  std::cout<<"c_final"<<c_final<<std::endl;

  // Storing the calculated plane equation in lidar_plane_equation
  lidar_plane_equation.vals = {coefficients->values[0], 
                               coefficients->values[1], 
                               coefficients->values[2], 
                               coefficients->values[3]};  // Ax + By + Cz + D = 0

  std::cout << "==========Lidar Plane Equation: ============== ["
            << lidar_plane_equation.vals[0] << ", "
            << lidar_plane_equation.vals[1] << ", "
            << lidar_plane_equation.vals[2] << ", "
            << lidar_plane_equation.vals[3] << "]" 
            << std::endl;


  if (inliers->indices.size() == 0) {
    // Exit 1: plane not found

    std::cout
        << "[LiDAR] Could not estimate a planar model for the given dataset."
        << std::endl;
    ;
    return;
  }else{
    std::cout<<"indices.size()"<<inliers->indices.size()<<std::endl;
  }

//// Extracting the Plane Points///////////////////////////////////////////////////////////////////////////////////////
  pcl::ExtractIndices<Velodyne::Point> extract;
  extract.setInputCloud(velo_filtered);
  extract.setIndices(inliers);
  extract.filter(*plane_cloud);

  pcl::io::savePCDFileASCII("test_plane1.pcd", *plane_cloud);


  // Add all points from plane_cloud to board_calib_points_ ============================================================
  pcl::PointCloud<Velodyne::Point>::Ptr board_calib_points_(new pcl::PointCloud<Velodyne::Point>);
  for (const auto& point : *plane_cloud) {
      board_calib_points_->points.push_back(point);
  }


  // Added for making merged detected board with its detected circles
  pcl::PointCloud<Velodyne::Point>::Ptr board_cir(new pcl::PointCloud<Velodyne::Point>);
  for (const auto& point : *plane_cloud) {
      board_cir->points.push_back(point);
  }


////exporting edge data, and checking if a pattern of edges exists.////////////////////////
  std::ofstream outFile2;
  outFile2.open("edge_pts.csv",std::ios::ate);
  for (pcl::PointCloud<Velodyne::Point>::iterator pt = plane_cloud->points.begin(); pt < plane_cloud->points.end(); ++pt) {
      outFile2<<pt->x<<','<<pt->y<<','<<pt->z<<std::endl;
    }
  outFile2.close();

  edges_cloud=plane_cloud;

  // pcl::io::savePCDFileASCII("edges_cloud.pcd", *edges_cloud);

   if (edges_cloud->points.size() == 0) {
    // Exit 2: pattern edges not found
    std::cout << "[LiDAR] Could not detect pattern edges." << std::endl;
    return;
  }

  pcl::io::savePCDFileASCII("test_edges.pcd", *edges_cloud);

  // 沿yz方向旋转平面，使其与平面yz重合
  // Rotate the plane along the yz direction so that it coincides with the plane yz (making 3d to 2d plane)
  
  std::ofstream outFile1;
  outFile1.open("rotate_edge_pts.csv",std::ios::ate);
  
  pcl::PointCloud<Velodyne::Point>::Ptr plane_edges_cloud(new pcl::PointCloud<Velodyne::Point>);

	float theta_z=-atan(b_final/a_final);
	float theta_y=atan(c_final/a_final);
	Eigen::MatrixXf R_y(3,3),R_z(3,3);
	R_y<<cos(theta_y),0,sin(theta_y),
		0,1,0,
		-sin(theta_y),0,cos(theta_y);
	R_z<<cos(theta_z),-sin(theta_z),0,
		sin(theta_z),cos(theta_z),0,
		0,0,1;
	Eigen::MatrixXf R=R_y*R_z;
  float average_x=0.0;
  int cnt=0;
  float min_pt_x=99,max_pt_x=-99,min_pt_y=99,max_pt_y=-99;


  std::cout<<"max_pt_y: " << max_pt_y <<"  min_pt_y: "  <<min_pt_y <<"\n"  ;
  std::cout<<"max_pt_x: " << max_pt_x <<"  min_pt_x: "  <<min_pt_x <<"\n"  ;

	for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           edges_cloud->points.begin();
       pt < edges_cloud->points.end(); ++pt){
		Eigen::MatrixXf tmp(3,1);
		tmp<<pt->x,pt->y,pt->z;

		Eigen::MatrixXf changed=R*tmp;

    pt->x=changed(1,0);
		pt->y=changed(2,0);
		pt->z=0;
    //std::cout<<"pt->x: " << pt->x <<"min_pt_x: "  <<min_pt_x <<"\n"  ;
    //std::cout<<"pt->x: " << pt->x <<"max_pt_x: "  <<max_pt_x <<"\n"  ;

    //std::cout<<"pt->y: " << pt->y <<"min_pt_y: "  <<min_pt_y <<"\n"  ;
    //std::cout<<"pt->y: " << pt->y <<"max_pt_y: "  <<max_pt_y <<"\n"  ;
    
    
    // these conditions update the min_pt_x max_pt_x min_pt_y max_pt_y using edges_cloud (test_edges.pcd) After mkeing it 2d to XY
    if(pt->x<min_pt_x) min_pt_x=pt->x;
    if(pt->x>max_pt_x) max_pt_x=pt->x;
    if(pt->y<min_pt_y) min_pt_y=pt->y;
    if(pt->y>max_pt_y) max_pt_y=pt->y;
    average_x+=changed(0,0);
    cnt++;
    outFile1<<pt->x<<','<<pt->y<<','<<pt->z<<std::endl;
    plane_edges_cloud->points.push_back(*pt);
	}
  outFile1.close();
  average_x/=cnt;
  plane_edges_cloud->height=1;
  plane_edges_cloud->width=plane_edges_cloud->points.size();
  pcl::io::savePCDFileASCII("plane_edges_cloud.pcd", *plane_edges_cloud);
  
 //// top left  point of calibration baord (Rotated and 2D one) will considered as MAx and buttom right as minimum point //////////////////////////////////////
  std::cout<<"max_pt_y: " << max_pt_y <<"  min_pt_y: "  <<min_pt_y <<"\n"  ;
  std::cout<<"max_pt_x: " << max_pt_x <<"  min_pt_x: "  <<min_pt_x <<"\n"  ;

////Size of board is dynamic and after having corners (independent of board size) /////////////////////////////////////////////////////////////////
  std::vector< std::vector<bool> > pro_map(int(max_pt_y*200)-int(min_pt_y*200)+1,std::vector<bool>(int(max_pt_x*200)-int(min_pt_x*200)+1,false));
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
        plane_edges_cloud->points.begin();
    pt < plane_edges_cloud->points.end(); ++pt) {
      //std::cout<< "in lllllooooooooooooooooooooooopppppppppppppp\n";
      //std::cout<<"max_pt_y: " << max_pt_y <<"min_pt_y: "  <<min_pt_y <<"\n"  ;
      //std::cout<<"max_pt_x: " << max_pt_x <<"min_pt_x: "  <<min_pt_x <<"\n"  ;
      pro_map[int(pt->y*200)-int(min_pt_y*200)][int(pt->x*200)-int(min_pt_x*200)]=true;
    }
   // 200 * 200
   // [ 0  0  1  1  1  0  0 ]
   // [ 0  0  1  1  1  0  0 ]
   // [ 0  0  1  1  1  0  0 ]


  int max_cnt=0;
  int max_i = 0, max_j = 0;
  std::cout<<" ====================pro_map size:\n";
  std::cout<<pro_map.size()<<std::endl;
  std::cout<<pro_map[0].size()<<std::endl;
  for(int i=0;i+240<pro_map.size();i+=2){
    for(int j=0;j+240 <pro_map[0].size();j+=2){
      int cnt=0;
      for(int ii=i;ii-i<=240;ii+=2){
        for(int jj=j;jj-j<=240;jj+=2){
          if(pro_map[ii][jj]) cnt++;
        }
      }
      if(cnt>max_cnt){
        max_cnt=cnt;
        max_i=i;
        max_j=j;
      }
    }
  }
  std::cout<< " max_cnt: " << max_cnt <<"\n";
  std::cout<< " cnt: " << cnt <<"\n";

  std::cout<<"  max_i: " << max_i <<"  max_j: "  <<max_j <<"\n"  ;


  pcl::PointCloud<Velodyne::Point>::Ptr initial_centers(new pcl::PointCloud<Velodyne::Point>);
  Velodyne::Point center;
  //std::cout<<"initial:\n";

  center.x = average_x;
  center.y = float(max_j)/200+min_pt_x+Center_board_1_x;
  center.z = float(max_i)/200+min_pt_y+Center_board_1_y;
  std::cout<<"center.y: " << center.y <<"center.z: "  <<center.z <<"\n"  ;

  //std::cout<<center.y<<','<<center.z<<std::endl;
  initial_centers->push_back(center);
  center.y = float(max_j)/200+min_pt_x+Center_board_2_x;
  center.z = float(max_i)/200+min_pt_y+Center_board_2_y;
  std::cout<<"center.y: " << center.y <<"center.z: "  <<center.z <<"\n"  ;

  //std::cout<<center.y<<','<<center.z<<std::endl;
  initial_centers->push_back(center);
  center.y = float(max_j)/200+min_pt_x+Center_board_3_x;
  center.z = float(max_i)/200+min_pt_y+Center_board_3_y;
  std::cout<<"center.y: " << center.y <<"center.z: "  <<center.z <<"\n"  ;

  //std::cout<<center.y<<','<<center.z<<std::endl;
  initial_centers->push_back(center);
  center.y = float(max_j)/200+min_pt_x+Center_board_4_x;
  center.z = float(max_i)/200+min_pt_y+Center_board_4_y;
  std::cout<<"center.y: " << center.y <<"center.z: "  <<center.z <<"\n"  ;

  //std::cout<<center.y<<','<<center.z<<std::endl;
  initial_centers->push_back(center);
  center.y = float(max_j)/200+min_pt_x+Center_board_5_x;
  center.z = float(max_i)/200+min_pt_y+Center_board_5_y;
  std::cout<<"center.y: " << center.y <<"center.z: "  <<center.z <<"\n"  ;

  //std::cout<<center.y<<','<<center.z<<std::endl;
  initial_centers->push_back(center);

  // circle detection
  pcl::PointCloud<Velodyne::Point>::Ptr cloud_f(new pcl::PointCloud<Velodyne::Point>),
            centroid_candidates(new pcl::PointCloud<Velodyne::Point>);
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
        initial_centers->points.begin();
    pt < initial_centers->points.end(); ++pt){
      int initial_x=int(pt->y*200)-int(min_pt_x*200);
      int initial_y=int(pt->z*200)-int(min_pt_y*200);
      // std::cout<<"initial: "<<initial_x<<','<<initial_y<<std::endl;
      int min_cnt=9999;
      Velodyne::Point refined_center;
      int final_i,final_j;
      for(int i=initial_y-16;i<=initial_y+16;i++){
        for(int j=initial_x-16;j<=initial_x+16;j++){
          int cnt=0;
          for(int ii=i-17;ii<=i+17;ii++){
            for(int jj=j-17;jj<=j+17;jj++){
              if(pro_map[ii][jj]){
                if((ii-i)*(ii-i)+(jj-j)*(jj-j)<21*21)
                  cnt++;
              } 
            }
          }

          if(cnt<min_cnt){
            final_i=i;
            final_j=j;
            min_cnt=cnt;
            refined_center.x=average_x;
            refined_center.y=float(j)/200+min_pt_x;
            refined_center.z=float(i)/200+min_pt_y;
            std::cout<<"refined_center.y: " << refined_center.y <<"refined_center.z: "  <<refined_center.z <<"\n"  ;

          }
        }

      }

      centroid_candidates->push_back(refined_center);
    }

  //Adding corners of boards points 
 /*
  Velodyne::Point refined_center;
  refined_center.x=average_x;
  refined_center.y = float(min_pt_x);
  refined_center.z = float(min_pt_y);
  std::cout<<"corner min.y: " << refined_center.y <<"corner min.z: "  <<refined_center.z <<"\n"  ;
  centroid_candidates->push_back(refined_center);

  refined_center.x=average_x;
  refined_center.y = float(max_pt_x);
  refined_center.z = float(max_pt_y);
  std::cout<<"corner max.y: " << refined_center.y <<"corner max.z: "  <<refined_center.z <<"\n"  ;
  centroid_candidates->push_back(refined_center);

  refined_center.x=average_x;
  refined_center.y = float(min_pt_x);
  refined_center.z = float(max_pt_y);
  std::cout<<"corner max.y: " << refined_center.y <<"corner max.z: "  <<refined_center.z <<"\n"  ;
  centroid_candidates->push_back(refined_center);


  refined_center.x=average_x;
  refined_center.y = float(max_pt_x);
  refined_center.z = float(min_pt_y);
  std::cout<<"corner max.y: " << refined_center.y <<"corner max.z: "  <<refined_center.z <<"\n"  ;
  centroid_candidates->push_back(refined_center);

  */
  // // Transform the detected circle center back to the original circle center
   pcl::PointCloud<Velodyne::Point>::Ptr circle_cloud(new pcl::PointCloud<Velodyne::Point>);
  Eigen::MatrixXf R_inv=R.inverse();
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		Eigen::MatrixXf tmp(3,1);
		tmp<<pt->x,pt->y,pt->z;
		Eigen::MatrixXf changed=R_inv*tmp;
		pt->x=changed(0,0);
		pt->y=changed(1,0);
		pt->z=changed(2,0);

    circle_cloud->points.push_back(*pt);
	}


  circle_cloud->height=1;
  circle_cloud->width=circle_cloud->points.size();
  //  pcl::io::savePCDFileASCII("final_cloud.pcd", *plane_cloud+*circle_cloud);
  pcl::io::savePCDFileASCII("final_cloud.pcd", *circle_cloud);



  //if (first) {
  for (const auto& point : *circle_cloud) {
      board_cir->points.push_back(point);
  }
  if (id_board == 1){
  pcl::io::savePCDFileBinary("board_circle_cloud_1.pcd", *board_cir);
  }
  else if (id_board == 2){
  pcl::io::savePCDFileBinary("board_circle_cloud_2.pcd", *board_cir);
  }
  //pcl::io::savePCDFileBinary("circle_cloud1.pcd", *circle_cloud);


  // 找到aruco marker中心（四个）
  // Find the aruco marker center (four)
  float max_z=-99.0,min_z=99.0;
  Velodyne::Point marker0,marker1,marker2,marker3,marker4,marker5;
  Point3D tmp_marker;
  pcl::PointCloud<Velodyne::Point>::iterator pre_pt;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z>max_z){
      marker0=*pt;
      max_z=pt->z;
      pre_pt=pt;
    }
	}
  max_z=-99.0;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z>max_z && pt!=pre_pt){
      marker1=*pt;
      max_z=pt->z;
    }
	}
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z<min_z){
      marker2=*pt;
      min_z=pt->z;
      pre_pt=pt;
    }
	}
  min_z=99.0;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z<min_z && pt!=pre_pt){
      marker3=*pt;
      min_z=pt->z;
    }
	}
  tmp_marker.x=(marker0.x+marker1.x)/2;
  tmp_marker.y=(marker0.y+marker1.y)/2;
  tmp_marker.z=(marker0.z+marker1.z)/2;
  //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);
  if(front){
    if(marker0.y>marker1.y) marker4=marker0;
    else marker4=marker1;
    if(marker2.y>marker3.y) marker5=marker2;
    else marker5=marker3;
    tmp_marker.x=(marker4.x+marker5.x)/2;
    tmp_marker.y=(marker4.y+marker5.y)/2;
    tmp_marker.z=(marker4.z+marker5.z)/2;
    //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
    lidar_calib_points_.points.push_back(tmp_marker);
    if(marker0.y>marker1.y) marker4=marker1;
    else marker4=marker0;
    if(marker2.y>marker3.y) marker5=marker3;
    else marker5=marker2;
    tmp_marker.x=(marker4.x+marker5.x)/2;
    tmp_marker.y=(marker4.y+marker5.y)/2;
    tmp_marker.z=(marker4.z+marker5.z)/2;
    //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
    lidar_calib_points_.points.push_back(tmp_marker);
  }
  else{
    if(marker0.y>marker1.y) marker4=marker1;
    else marker4=marker0;
    if(marker2.y>marker3.y) marker5=marker3;
    else marker5=marker2;
    tmp_marker.x=(marker4.x+marker5.x)/2;
    tmp_marker.y=(marker4.y+marker5.y)/2;
    tmp_marker.z=(marker4.z+marker5.z)/2;
    //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
    lidar_calib_points_.points.push_back(tmp_marker);
    if(marker0.y>marker1.y) marker4=marker0;
    else marker4=marker1;
    if(marker2.y>marker3.y) marker5=marker2;
    else marker5=marker3;
    tmp_marker.x=(marker4.x+marker5.x)/2;
    tmp_marker.y=(marker4.y+marker5.y)/2;
    tmp_marker.z=(marker4.z+marker5.z)/2;
    //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
    lidar_calib_points_.points.push_back(tmp_marker);
  }
  tmp_marker.x=(marker2.x+marker3.x)/2;
  tmp_marker.y=(marker2.y+marker3.y)/2;
  tmp_marker.z=(marker2.z+marker3.z)/2;
  //std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);

}

void LidarDetector::HSLidarDetection(std::string pcds_dir) {
  pcl::PointCloud<Velodyne::Point>::Ptr cloud(
      new pcl::PointCloud<Velodyne::Point>);
  pcl::PointCloud<Velodyne::Point>::Ptr temp_cloude(
      new pcl::PointCloud<Velodyne::Point>);
  std::string lidar_dir = pcds_dir;
  if (lidar_dir.rfind('/') != lidar_dir.size() - 1) {
        lidar_dir = lidar_dir + "/";
  }

  DIR *dir;
  if ((dir = opendir(lidar_dir.c_str())) == NULL) {
        std::cout<<"Open dir error !"<<std::endl;
        exit(1);
  }
  struct dirent *ptr;
  while ((ptr = readdir(dir)) != NULL) {
        if (strcmp(ptr->d_name, ".") != 0 && strcmp(ptr->d_name, "..") != 0)
        {
            std::string pcd_path = pcds_dir+ptr->d_name;
            // std::cout<<"here is 1"<<std::endl;
            if (pcl::io::loadPCDFile<Velodyne::Point>(pcd_path, *temp_cloude) == -1) {
               std::cout << "Couldn't read file .pcd\n" << std::endl;
               exit(1);
             }
            *cloud+=*temp_cloude;
        }
  }
}
}
}
  /*
  Velodyne::addRange(*cloud,true);
  Velodyne::addTheta(*cloud);

  pcl::io::savePCDFileASCII("before_roi_filter.pcd", *cloud);
  roifilter(*cloud, front_l, leftSide, yThreshold, upper, zThreshold);

  pcl::io::savePCDFileASCII("after_roi_filter.pcd", *cloud);

  pcl::PointCloud<Velodyne::Point>::Ptr velocloud(
      new pcl::PointCloud<Velodyne::Point>),
      velo_filtered(new pcl::PointCloud<Velodyne::Point>),
      plane_cloud(new pcl::PointCloud<Velodyne::Point>),
      pattern_cloud(new pcl::PointCloud<Velodyne::Point>),
      edges_cloud(new pcl::PointCloud<Velodyne::Point>);

  // Range passthrough filter
  velocloud = cloud;
  velocloud->height=1;
  velocloud->width=velocloud->points.size();
  pcl::PassThrough<Velodyne::Point> pass2;
  pass2.setInputCloud(velocloud);
  pass2.setFilterFieldName("intensity");
  pass2.setFilterLimits(passthrough_x_min_, passthrough_x_max_);
  pass2.filter(*velo_filtered);

  pcl::io::savePCDFileASCII("test_filtered.pcd", *velo_filtered);

  // Plane segmentation
  pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr inliers(new pcl::PointIndices);

  pcl::SACSegmentation<Velodyne::Point> plane_segmentation;
  // pcl::SACSegmentation<pcl::PointXYZ> plane_segmentation;


  plane_segmentation.setModelType(pcl::SACMODEL_PARALLEL_PLANE);
  plane_segmentation.setDistanceThreshold(plane_threshold_);
  plane_segmentation.setMethodType(pcl::SAC_RANSAC);
  plane_segmentation.setAxis(Eigen::Vector3f(axis_[0], axis_[1], axis_[2]));
  plane_segmentation.setEpsAngle(angle_threshold_);
  plane_segmentation.setOptimizeCoefficients(true);
  plane_segmentation.setMaxIterations(1000);
  plane_segmentation.setInputCloud(velo_filtered);
  plane_segmentation.segment(*inliers, *coefficients);

  float a_final=coefficients->values[0]/coefficients->values[3];
  float b_final=coefficients->values[1]/coefficients->values[3];
  float c_final=coefficients->values[2]/coefficients->values[3];
  std::cout<<a_final<<std::endl;
  std::cout<<b_final<<std::endl;
  std::cout<<c_final<<std::endl;
  // return;

  if (inliers->indices.size() == 0) {
    // Exit 1: plane not found

    std::cout
        << "[LiDAR] Could not estimate a planar model for the given dataset."
        << std::endl;
    ;
    return;
  }

  pcl::ExtractIndices<Velodyne::Point> extract;
  extract.setInputCloud(velo_filtered);
  extract.setIndices(inliers);
  extract.filter(*plane_cloud);
  pcl::io::savePCDFileASCII("test_plane.pcd", *plane_cloud);

  std::vector< std::vector< std::vector<int> > > indexMap(rings_count_,std::vector< std::vector<int> >(1800));
  std::vector< std::vector<float> > lidarImage=Velodyne::generateLidarImage(*cloud,rings_count_,indexMap);

  std::vector< std::vector<float> > intensityImage(lidarImage.size(),std::vector<float>(lidarImage[0].size(),0.0));
  for(int i=0;i<lidarImage.size();i++){
    for(int k=0;k<indexMap[i][0].size();k++)
      cloud->points[indexMap[i][0][k]].intensity=0;
    for(int k=0;k<indexMap[i][lidarImage[i].size()-1].size();k++)
      cloud->points[indexMap[i][lidarImage[i].size()-1][k]].intensity=0;
    for(int j=1;j<lidarImage[i].size()-1;j++){
      for(int k=0;k<indexMap[i][j].size();k++)
        cloud->points[indexMap[i][j][k]].intensity = max(std::abs(lidarImage[i][j-1] - lidarImage[i][j]),
                                 std::abs(lidarImage[i][j+1] - lidarImage[i][j]));
    }
  }

  pcl::PointCloud<Velodyne::Point>::Ptr my_edges_cloud(new pcl::PointCloud<Velodyne::Point>);
  float my_THRESHOLD =
      gradient_threshold_; // 2 m between the pattern and the background
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           cloud->points.begin();
       pt < cloud->points.end(); ++pt) {
      if (pt->intensity > my_THRESHOLD) {
            my_edges_cloud->push_back(*pt);
      }
  }

  if (my_edges_cloud->points.size() == 0) {
    // Exit 2: pattern edges not found
    std::cout << "[LiDAR] Could not detect pattern edges." << std::endl;
    return;
  }

  pcl::io::savePCDFileASCII("my_test_edges.pcd", *my_edges_cloud);

  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
          plane_cloud->points.begin();
      pt < plane_cloud->points.end(); ++pt) {
        
    int pt_theta=int(pt->theta/(0.2*3.1415926/180));
    for (pcl::PointCloud<Velodyne::Point>::iterator pt1 =
          my_edges_cloud->points.begin();
      pt1 < my_edges_cloud->points.end(); ++pt1){

        int pt1_theta=int(pt1->theta/(0.2*3.1415926/180));
        if(pt->ring==pt1->ring){
          if(pt_theta==pt1_theta){
            // outFile2<<pt->x<<','<<pt->y<<','<<pt->z<<std::endl;
            edges_cloud->push_back(*pt);
            break;
          }
        }
      }
  }

   if (edges_cloud->points.size() == 0) {
    // Exit 2: pattern edges not found
    std::cout << "[LiDAR] Could not detect pattern edges." << std::endl;
    return;
  }

  pcl::io::savePCDFileASCII("test_edges.pcd", *edges_cloud);

  // 沿yz方向旋转平面，使其与平面yz重合
  pcl::PointCloud<Velodyne::Point>::Ptr plane_edges_cloud(new pcl::PointCloud<Velodyne::Point>);

	float theta_z=-atan(b_final/a_final);
	float theta_y=atan(c_final/a_final);
	Eigen::MatrixXf R_y(3,3),R_z(3,3);
	R_y<<cos(theta_y),0,sin(theta_y),
		0,1,0,
		-sin(theta_y),0,cos(theta_y);
	R_z<<cos(theta_z),-sin(theta_z),0,
		sin(theta_z),cos(theta_z),0,
		0,0,1;
	Eigen::MatrixXf R=R_y*R_z;
  float average_x=0.0;
  int cnt=0;
	for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           edges_cloud->points.begin();
       pt < edges_cloud->points.end(); ++pt){
		Eigen::MatrixXf tmp(3,1);
		tmp<<pt->x,pt->y,pt->z;

		Eigen::MatrixXf changed=R*tmp;
    // std::cout<<"changed:\n";
    // std::cout<<changed<<std::endl;
		pt->x=changed(1,0);
		pt->y=changed(2,0);
		pt->z=0;
    average_x+=changed(0,0);
    cnt++;
    // outFile1<<pt->x<<','<<pt->y<<','<<pt->z<<std::endl;

    plane_edges_cloud->points.push_back(*pt);

	}
  // outFile1.close();
  average_x/=cnt;
  plane_edges_cloud->height=1;
  plane_edges_cloud->width=plane_edges_cloud->points.size();
  pcl::io::savePCDFileASCII("plane_edges_cloud.pcd", *plane_edges_cloud);
  // RANSAC circle detection
  pcl::PointCloud<Velodyne::Point>::Ptr cloud_f(new pcl::PointCloud<Velodyne::Point>),
            centroid_candidates(new pcl::PointCloud<Velodyne::Point>);
  pcl::ModelCoefficients::Ptr coefficients3(new pcl::ModelCoefficients);
  pcl::PointIndices::Ptr inliers3(new pcl::PointIndices);
  
  std::cout<< "OOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOOO \n"; 
  pcl::SACSegmentation<Velodyne::Point> circle_segmentation;
  circle_segmentation.setModelType(pcl::SACMODEL_CIRCLE2D);
  circle_segmentation.setDistanceThreshold(0.02);
  circle_segmentation.setMethodType(pcl::SAC_RANSAC);
  circle_segmentation.setOptimizeCoefficients(true);
  circle_segmentation.setMaxIterations(1000);
  circle_segmentation.setRadiusLimits(
      0.21/2 - 0.02,
      0.21/2 + 0.02);

  pcl::ExtractIndices<Velodyne::Point> extract1;
  int circle_cnt=0;
  while (plane_edges_cloud->points.size() > 3) {
    circle_segmentation.setInputCloud(plane_edges_cloud);
    circle_segmentation.segment(*inliers3, *coefficients3);
    if (inliers3->indices.size() == 0) {
      circle_segmentation.setOptimizeCoefficients(false);

      circle_segmentation.setInputCloud(plane_edges_cloud);
      circle_segmentation.segment(*inliers3, *coefficients3);

      // Reset for next iteration
      circle_segmentation.setOptimizeCoefficients(true);
      if (inliers3->indices.size() == 0) {
        break;
      }
    }

    // Add center point to cloud
    Velodyne::Point center;
    center.x = average_x;
    center.y = *(coefficients3->values.begin());
    center.z = *(coefficients3->values.begin() + 1);
    // std::cout<<center.x<<' ';
    // std::cout<<center.y<<std::endl;

    centroid_candidates->push_back(center);

    // Remove inliers from pattern cloud to find next circle
    extract1.setInputCloud(plane_edges_cloud);
    extract1.setIndices(inliers3);
    extract1.setNegative(true);
    extract1.filter(*cloud_f);
    plane_edges_cloud.swap(cloud_f);
    circle_cnt++;
    if(circle_cnt==5) break;
  }

  // // 将检测到的圆心变换回原圆心
   pcl::PointCloud<Velodyne::Point>::Ptr circle_cloud(new pcl::PointCloud<Velodyne::Point>);
  Eigen::MatrixXf R_inv=R.inverse();
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		Eigen::MatrixXf tmp(3,1);
		tmp<<pt->x,pt->y,pt->z;
		Eigen::MatrixXf changed=R_inv*tmp;
		pt->x=changed(0,0);
		pt->y=changed(1,0);
		pt->z=changed(2,0);
    std::cout<<pt->x<<"    "<<pt->y<<"    "<<pt->z<<std::endl;
    // Point3D tmp_pt;
    // tmp_pt.x=pt->x;
    // tmp_pt.y=pt->y;
    // tmp_pt.z=pt->z;
    // lidar_calib_points_.points.push_back(tmp_pt);
    circle_cloud->points.push_back(*pt);
	}

  circle_cloud->height=1;
  circle_cloud->width=circle_cloud->points.size();
   pcl::io::savePCDFileASCII("final_cloud.pcd", *plane_cloud+*circle_cloud);
   pcl::io::savePCDFileASCII("circle_cloud.pcd", *circle_cloud);
  // 找到aruco marker中心（四个）
  float max_z=-99.0,min_z=99.0;
  Velodyne::Point marker0,marker1,marker2,marker3,marker4,marker5;
  Point3D tmp_marker;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z>max_z){
      marker0=*pt;
      max_z=pt->z;
    }
	}
  max_z=-99.0;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z>max_z && pt->z<marker0.z){
      marker1=*pt;
      max_z=pt->z;
    }
	}
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z<min_z){
      marker2=*pt;
      min_z=pt->z;
    }
	}
  min_z=99.0;
  for (pcl::PointCloud<Velodyne::Point>::iterator pt =
           centroid_candidates->points.begin();
       pt < centroid_candidates->points.end(); ++pt){
		if(pt->z<min_z && pt->z>marker2.z){
      marker3=*pt;
      min_z=pt->z;
    }
	}
  tmp_marker.x=(marker0.x+marker1.x)/2;
  tmp_marker.y=(marker0.y+marker1.y)/2;
  tmp_marker.z=(marker0.z+marker1.z)/2;
  std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);
  if(marker0.y>marker1.y) marker4=marker0;
  else marker4=marker1;
  if(marker2.y>marker3.y) marker5=marker2;
  else marker5=marker3;
  tmp_marker.x=(marker4.x+marker5.x)/2;
  tmp_marker.y=(marker4.y+marker5.y)/2;
  tmp_marker.z=(marker4.z+marker5.z)/2;
  std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);
  if(marker0.y>marker1.y) marker4=marker1;
  else marker4=marker0;
  if(marker2.y>marker3.y) marker5=marker3;
  else marker5=marker2;
  tmp_marker.x=(marker4.x+marker5.x)/2;
  tmp_marker.y=(marker4.y+marker5.y)/2;
  tmp_marker.z=(marker4.z+marker5.z)/2;
  std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);
  tmp_marker.x=(marker2.x+marker3.x)/2;
  tmp_marker.y=(marker2.y+marker3.y)/2;
  tmp_marker.z=(marker2.z+marker3.z)/2;
  std::cout<<tmp_marker.x<<','<<tmp_marker.y<<','<<tmp_marker.z<<std::endl;
  lidar_calib_points_.points.push_back(tmp_marker);


  // lidar_calib_points_
}

} // factory
} // calibration
*/