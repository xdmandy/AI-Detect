import sys
import cv2
import numpy as np
import OldTriangulation as tri
import time
from jetson_inference import detectNet
import jetson.utils
import nanocamera as nano



# Initialize Jetson inference network
net = detectNet("ssd-mobilenet-v2", threshold=0.5)
# Initialize nanoCamera for left and right cameras
fps = 60 # Increase FPS value
cap_right = nano.Camera(flip=2, width=640, height=480,
fps=fps)
cap_left = nano.Camera(device_id=1, flip=2, width=640,
height=480, fps=fps)
# Stereo camera parameters
B = 6 # Baseline [cm]
f = 2.6 # Focal length [mm]
alpha = 83 # Field of view in degrees
# Initialize FPS calculation
frame_count = 0
start_time = time.time()
fps_current = 0.0
def find_best_detection(detections,
    confidence_threshold=0.7):
    best_confidence = 0
    best_box = None
    for detection in detections:
        confidence = detection.Confidence
        if confidence > confidence_threshold and confidence > best_confidence:
            best_confidence = confidence
            # bbox = detection.ROI
            best_box = [detection.Left, detection.Top, detection.Right, detection.Bottom, detection.Center]
    return best_box
# Main loop
while True:
    frame_right = cap_right.read()
    frame_left = cap_left.read()
    if frame_right is None or frame_left is None:
        continue
# Calculate FPS
    # frame_count += 1
    # if frame_count % 10 == 0:
    #     elapsed_time = time.time() - start_time
    #     fps_current = frame_count / elapsed_time
    #     start_time = time.time()
    #     frame_count = 0

    # Convert frames to CUDA format for Jetson Inference
    img_right_cuda = jetson.utils.cudaFromNumpy(frame_right)
    img_left_cuda = jetson.utils.cudaFromNumpy(frame_left)

    # Perform object detection on the right image
    detections_right = net.Detect(img_right_cuda)
    detections_left = net.Detect(img_left_cuda)

    box_right = find_best_detection(detections_right)
    box_left = find_best_detection(detections_left)

    

    if box_right is not None and box_left is not None:
        # Calculate depth of object
        center_right = ((box_right[0] + box_right[2]) // 2,(box_right[1] + box_right[3]) // 2)
        center_left = ((box_left[0] + box_left[2]) // 2, (box_left[1] + box_left[3]) // 2) 
        depth = tri.find_depth(center_right, center_left, frame_right, frame_left, B, f, alpha)
        # Draw bounding boxes and information
        # cv2.rectangle(frame_right, (box_right[0], box_right[1]), (box_right[2], box_right[3]), (0, 255, 0), 2)
        # cv2.rectangle(frame_left, (box_left[0], box_left[1]), (box_left[2], box_left[3]), (0, 255, 0), 2)
        # cv2.putText(frame_right, f"Distance: {depth:.3f} cm", (200, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (124, 252, 0), 2)
        cv2.putText(frame_left, f"Distance: {depth:.3f} cm", (200, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (124, 252, 0), 2)
    else:
        depth = 0
        cv2.putText(frame_right, "TRACKING LOST", (75, 50),
        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.putText(frame_left, "TRACKING LOST", (75, 50),
        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
    # Display FPS
    # cv2.putText(frame_right, f"FPS: {fps_current:.1f}", (10,50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    # cv2.putText(frame_left, f"FPS: {fps_current:.1f}", (10,50), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    print(depth)
    # Show frames
    # cv2.imshow("frame right", frame_right)
    # cv2.imshow("frame left", frame_left)
    # Break loop on 'q' key press
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break
# Release resources
cap_right.release()
cap_left.release()
cv2.destroyAllWindows()