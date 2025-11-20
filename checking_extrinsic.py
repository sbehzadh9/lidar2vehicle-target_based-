import open3d as o3d  # For loading and manipulating point clouds with Open3D
import numpy as np
import cv2
import os
import fnmatch
import matplotlib.pyplot as plt

# Function to read extrinsic matrix from a text file
def read_extrinsic_matrix(file_path):
    try:
        with open(file_path, 'r') as f:
            next(f)  # Skip the first line ("extrinsic:")
            matrix = [list(map(float, line.split())) for line in f]
            return np.array(matrix)
    except FileNotFoundError:
        print("Error: File not found at {}".format(file_path))
        exit(1)
    except Exception as e:
        print("Error while reading the file: {}".format(e))
        exit(1)

# Function to color point cloud based on X-axis values in 5-meter intervals without repeating similar colors
def color_point_cloud_by_x(pcd):
    points = np.asarray(pcd.points)
    x_values = points[:, 0]  # Use X-axis values for coloring
    max_x, min_x = np.max(x_values), np.min(x_values)

    # Divide the X-axis into 5-meter segments
    num_segments = int(np.ceil((max_x - min_x) / 5))

    # Create a list of distinct, non-repeating colors (e.g., from matplotlib 'tab20' colormap or custom colors)
    cmap = plt.get_cmap('tab20')  # Get the colormap
    distinct_colors = cmap(np.linspace(0, 1, num_segments))[:, :3]  # Generate distinct colors and use only RGB

    # Initialize an empty array for colors
    colors = np.zeros((points.shape[0], 3))

    # Assign colors based on the segment in which each point falls
    for i in range(num_segments):
        segment_min_x = min_x + i * 5
        segment_max_x = segment_min_x + 5
        in_segment = np.logical_and(x_values >= segment_min_x, x_values < segment_max_x)
        colors[in_segment] = distinct_colors[i % len(distinct_colors)]  # Cycle through the color list

    pcd.colors = o3d.utility.Vector3dVector(colors)

# One-liner to get all PCD files
pcd_files = [f for f in os.listdir('./data_calib_boards/data1/pcds') if fnmatch.fnmatch(f, '*.pcd')]

# ---Load LiDAR Points from .pcd file using Open3D---
pcd_path = os.path.join('./data_calib_boards/data1/pcds', pcd_files[0])
if not os.path.exists(pcd_path):
    print("Error: LiDAR PCD file not found at {}".format(pcd_path))
    exit(1)

# Load PCD file using Open3D
pc = o3d.io.read_point_cloud(pcd_path)

# Color point cloud based on X-axis values in 5-meter intervals without repeating similar colors
color_point_cloud_by_x(pc)

# Convert the Open3D point cloud to a NumPy array
points = np.asarray(pc.points, dtype=np.float32)

# ---Read the extrinsic matrix from the text file---
extrinsic_file_path = './extrinsic_matrix.txt'  # Replace with the correct path
extrinsic = read_extrinsic_matrix(extrinsic_file_path)

# Convert LiDAR points to homogeneous coordinates (Nx4)
points_homogeneous = np.hstack((points, np.ones((points.shape[0], 1))))  # Shape: (N, 4)

# Transform LiDAR points to the camera frame
points_camera_frame = (extrinsic @ points_homogeneous.T).T  # Shape: (N, 4)

# Keep only points in front of the camera
points_camera_frame = points_camera_frame[points_camera_frame[:, 2] > 0]  # Filter by Z > 0
points_camera_frame = points_camera_frame[:, :3]  # Only keep X, Y, Z coordinates

# Convert to float32 to ensure compatibility with OpenCV functions
points_camera_frame = np.array(points_camera_frame, dtype=np.float32)

# ---Project 3D Points onto the 2D Image Plane---

# Intrinsic camera parameters (Replace with your actual calibration data)
intrinsic = np.array([
    [1214.605844606462, 0, 951.7681950180948],
    [ 0, 1202.670128500981, 534.8050313512994],
    [0, 0, 1]
])

# Distortion coefficients (Replace with your actual calibration data)
dist_coeffs = np.array([-0.395321126609089, 0.1927389956900682, 0.0007501581712165101, 0.0005784841321999181, -0.05160018146253521])

# ---Load the Distorted Image and Handle Projection---

# Load distorted image (Replace with your actual image path)
image_path = './data_calib_boards/data1/img/0.png'  # Replace with the correct path
distorted_image = cv2.imread(image_path)

if distorted_image is None:
    print("Error: Image file not found or could not be read at {}".format(image_path))
    exit(1)

# Compute new camera matrix for undistortion
new_intrinsic, roi = cv2.getOptimalNewCameraMatrix(intrinsic, dist_coeffs, distorted_image.shape[1::-1], 0)

# Undistort the image
img_data_undistorted = cv2.undistort(distorted_image, intrinsic, dist_coeffs, None, new_intrinsic)

# ---Visualize the Points on the Undistorted Image---

# Project points into 2D image space on the undistorted image
points_image_plane = np.dot(new_intrinsic, points_camera_frame.T).T
points_image_plane /= points_image_plane[:, 2][:, np.newaxis]  # Normalize by Z

# Get colors from the point cloud
colors = np.asarray(pc.colors)

# Draw projected points on the undistorted image
for i, point in enumerate(points_image_plane):
    x, y = int(point[0]), int(point[1])
    if 0 <= x < img_data_undistorted.shape[1] and 0 <= y < img_data_undistorted.shape[0]:
        color = tuple(int(c * 255) for c in colors[i])  # Convert from float [0, 1] to [0, 255]
        cv2.circle(img_data_undistorted, (x, y), radius=3, color=color, thickness=-1)

# ---Show and Save Results---

# Calculate new window size (80% of the original)
window_width = int(img_data_undistorted.shape[1] * 0.8)
window_height = int(img_data_undistorted.shape[0] * 0.8)

# Create a named window to apply the resizing
cv2.namedWindow('LiDAR Points on Undistorted Image', cv2.WINDOW_NORMAL)
cv2.resizeWindow('LiDAR Points on Undistorted Image', window_width, window_height)

# Display the undistorted image with projected points
cv2.imshow('LiDAR Points on Undistorted Image', img_data_undistorted)
cv2.waitKey(0)
cv2.destroyAllWindows()
