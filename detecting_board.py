import open3d as o3d
import numpy as np
import json
import os

# Function to check for existing files and create new ones sequentially
def get_next_json_filename(directory="config"):
    base_filename = "parameters_n"
    file_num = 1

    # Ensure directory exists
    if not os.path.exists(directory):
        os.makedirs(directory)

    while True:
        filename = f"{base_filename}{file_num}.json"
        file_path = os.path.join(directory, filename)
        if not os.path.exists(file_path):
            return file_path
        file_num += 1

# Function to create a new JSON file with base parameters
def create_base_json_file(file_path):
    base_data = {
        "passthrough_radius_left_min": 5.91,
        "passthrough_radius_left_max": 6.24,
        "angle_threshold": 0.55,
        "plane_threshold": 0.65,
        "gradient_threshold": 2.0,
        "plane_distance_inliers": 0.1,
        "rings_count_": 64
    }

    with open(file_path, 'w') as f:
        json.dump(base_data, f, indent=4)
    print(f"Created new file: {file_path}")

# Function to update JSON file with new passthrough radius values
def update_json_file(file_path, x1, x2):
    # Check if the file exists
    if not os.path.exists(file_path):
        # If the file doesn't exist, create it with base values
        create_base_json_file(file_path)

    # Now load the existing JSON file
    with open(file_path, 'r') as f:
        data = json.load(f)

    # Update the passthrough radius values
    data["passthrough_radius_left_min"] = x1
    data["passthrough_radius_left_max"] = x2

    # Write the updated data back to the JSON file
    with open(file_path, 'w') as f:
        json.dump(data, f, indent=4)

    print(f"Updated {file_path} with new passthrough radius values.")

# Load point cloud from file
def load_point_cloud(file_path):
    return o3d.io.read_point_cloud(file_path)

# Filter point cloud to exclude ground and focus on the calibration board
def filter_ground_and_board(cloud, min_x, max_x, min_y, max_y, ground_threshold):
    points = np.asarray(cloud.points)
    
    # Create a mask to filter by X, Y, and Z ranges
    mask = (points[:, 0] >= min_x) & (points[:, 0] <= max_x) & \
           (points[:, 1] >= min_y) & (points[:, 1] <= max_y) & \
           (points[:, 2] > ground_threshold)
    
    # Filter the points based on the mask
    filtered_points = points[mask]
    
    # Create a new point cloud for the filtered points
    filtered_cloud = o3d.geometry.PointCloud()
    filtered_cloud.points = o3d.utility.Vector3dVector(filtered_points)
    
    return filtered_cloud


# Segment a plane from the point cloud
def segment_plane(cloud):
    if len(cloud.points) < 10:
        raise ValueError("Not enough points for plane segmentation")
    plane_model, inliers = cloud.segment_plane(distance_threshold=0.01, ransac_n=3, num_iterations=1000)
    return cloud.select_by_index(inliers)

# Compute the bounding box of the point cloud
def compute_bounding_box(cloud):
    return cloud.get_axis_aligned_bounding_box()

# Find any .pcd file in the pcds/ subdirectory
def find_pcd_file_in_directory(directory):
    pcd_dir = os.path.join(directory, "pcds")
    if os.path.exists(pcd_dir):
        for filename in os.listdir(pcd_dir):
            if filename.endswith(".pcd"):
                return os.path.join(pcd_dir, filename)
    return None

def main():
    # Define directories to loop over
    base_dir = "data_calib_boards"
    sub_dirs = [f"data{i}" for i in range(1, 10)] 

    for sub_dir in sub_dirs:
        dir_path = os.path.join(base_dir, sub_dir)

        # Find any .pcd file in the pcds subdirectory
        point_cloud_path = find_pcd_file_in_directory(dir_path)

        if not point_cloud_path:
            print(f"No .pcd file found in directory {dir_path}/pcds, skipping.")
            continue

        print(f"Processing point cloud: {point_cloud_path}")

        # Load point cloud
        cloud = load_point_cloud(point_cloud_path)

        # Define the range for Y dimension (calibration board height)
        min_y, max_y = -4, 4
        min_x, max_x = 0, 14
        ground_threshold = -1.38

        # Filter point cloud
        cloud_filtered = filter_ground_and_board(cloud, min_x, max_x, min_y, max_y, ground_threshold)

        if len(cloud_filtered.points) < 10:
            print("Filtered point cloud has too few points for segmentation.")
            continue

        # Segment the plane
        try:
            plane_cloud = segment_plane(cloud_filtered)
        except ValueError as e:
            print(e)
            continue

        # Compute the bounding box
        bounding_box = compute_bounding_box(plane_cloud)
        dimensions = bounding_box.get_extent()

        # Check dimensions of detected object
        width, height = dimensions[1], dimensions[2]
        min_width, max_width = 0.75, 1.40
        min_height, max_height = 0.75, 1.40

        if min_width <= width <= max_width and min_height <= height <= max_height:
            print(f"The calibration board is within the expected size range.")
            print(f"The board is located from x1 = {bounding_box.min_bound[0]} to x2 = {bounding_box.max_bound[0]}")

            # Get the next available filename
            json_filename = get_next_json_filename()

            # If "parameters_n1.json" does not exist, create it with the base structure
            if json_filename.endswith("parameters_n1.json"):
                create_base_json_file(json_filename)

            # Update the JSON file with new passthrough radius values
            update_json_file(json_filename, bounding_box.min_bound[0], bounding_box.max_bound[0])

        else:
            print(f"The detected shape does not match the expected size range. Width is: {width} and Height is: {height}")

        # Visualize the results
        o3d.visualization.draw_geometries([cloud_filtered], window_name="Filtered Point Cloud")
        o3d.visualization.draw_geometries([plane_cloud], window_name="Plane Cloud")

if __name__ == "__main__":
    main()
