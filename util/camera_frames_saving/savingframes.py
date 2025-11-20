import cv2
import os

def save_frames_from_video(video_path, output_folder, frame_format='png'):
    # Create the output folder if it doesn't exist
    if not os.path.exists(output_folder):
        os.makedirs(output_folder)
    
    # Open the video file
    video = cv2.VideoCapture(video_path)
    
    # Check if video opened successfully
    if not video.isOpened():
        print "Error opening video file"
        return
    
    frame_count = 0
    while True:
        # Read the next frame
        ret, frame = video.read()
        
        # Break the loop if we've reached the end of the video
        if not ret:
            break
        
        # Save the frame as an image
        output_path = os.path.join(output_folder, 'frame_{:04d}.{}'.format(frame_count, frame_format))
        cv2.imwrite(output_path, frame)
        
        frame_count += 1
    
    # Release the video file
    video.release()
    print "Saved {} frames to {}".format(frame_count, output_folder)

# Example usage
video_path = 'Camera_4.mp4'
output_folder = 'Camera_4'
save_frames_from_video(video_path, output_folder)
