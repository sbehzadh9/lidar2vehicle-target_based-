#!/bin/bash

python3 bag2mp4.py

python3 saving_frames.py

# Read configuration from JSON file
config_file="./config.json"
output_dir=$(jq -r '.output_dir' "$config_file")
bag_file=$(jq -r '.bag_file' "$config_file")
lidar_topics=$(jq -r '.lidar_topics[]' "$config_file")
keep_duration=$(jq -r '.keep_duration' "$config_file")
final_path=$(jq -r '.final_path' "$config_file")

convert_to_pcd() {
    local bag_file="$1"
    local output_dir="$2"
    local folder_name="${bag_file%.*}"

    mkdir -p "$output_dir/$folder_name"
    
    # ROS 2 version - no need for rosmaster, direct executable call
    ros2 run point_cloud_extractor point_cloud_extractor "$bag_file" "$output_dir/$folder_name"
}

# Determine the full path to the specific bag file
full_bag_file="$bag_file"

# Ensure the output directory exists
mkdir -p "$output_dir"

# Process the bag file (ROS 2 bag extractor handles all topics internally)
convert_to_pcd "$full_bag_file" "$output_dir"

# Sleep for the specified duration
sleep "$keep_duration"

# Find the most recent PCD file and move it to the final path
latest_pcd_file=$(find "$output_dir" -type f -name "*.pcd" -print0 | xargs -0 ls -t | head -n 1)
if [ ! -z "$latest_pcd_file" ]; then
    echo "Moving the latest PCD file to final path..."
    mkdir -p "$final_path"
    mv "$latest_pcd_file" "$final_path/"
fi

# Remove all remaining PCD files
find "$output_dir" -type f -name "*.pcd" -delete


# Check if lidar sensor is hesai or innovation
lidar_sen="hesai"

if echo "$lidar_topics" | grep -q "$lidar_sen"; then
    echo "The pcd file of Heasi lidar moved in ./data/pcds/"
else
	python3 axis_fixing.py
    echo "lidar sensor is inno so the fixing axices launched"
	echo "The pcd file of inno lidar moved in ./data/pcds/"
fi



echo "Conversion and cleanup complete."



