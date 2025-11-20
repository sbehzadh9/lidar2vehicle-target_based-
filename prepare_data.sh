#!/bin/bash

python3 bag2mp4.py


python3 saving_frames.py

# Function to start ROS master if it's not running
start_ros_master() {
    if ! rostopic list > /dev/null 2>&1; then
        echo "Starting ROS master..."
        roscore > /dev/null 2>&1 &
        ROS_MASTER_PID=$!
        sleep 5  # Give it some time to start
    fi
}

# Function to stop the ROS master
stop_ros_master() {
    if [ ! -z "$ROS_MASTER_PID" ]; then
        echo "Stopping ROS master..."
        kill $ROS_MASTER_PID
    fi
}

# Read configuration from JSON file
config_file="./config.json"
output_dir=$(jq -r '.output_dir' "$config_file")
bag_file=$(jq -r '.bag_file' "$config_file")
lidar_topics=$(jq -r '.lidar_topics[]' "$config_file")
keep_duration=$(jq -r '.keep_duration' "$config_file")
final_path=$(jq -r '.final_path' "$config_file")

convert_to_pcd() {
    local bag_file="$1"
    local topic="$2"
    local output_dir="$3"
    local folder_name="${bag_file%.*}"

    mkdir -p "$output_dir/$folder_name/$topic"
    rosrun pcl_ros bag_to_pcd "$bag_file" "$topic" "$output_dir/$folder_name/$topic" 2> >(grep -v "Failed to contact master at [localhost:11311]. Retrying...")
}

# Start ROS master if necessary
start_ros_master

# Determine the full path to the specific bag file
full_bag_file="$bag_file"

# Ensure the output directory exists
mkdir -p "$output_dir"

# Process the specific bag file
for topic in $lidar_topics; do
    convert_to_pcd "$full_bag_file" "$topic" "$output_dir"
done

# Stop ROS master
stop_ros_master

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



