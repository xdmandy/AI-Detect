from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
import cv2
import numpy as np
import threading
import time
from pymavlink import mavutil

# Initialize Jetson Inference components
net = detectNet("ssd-mobilenet-v2", threshold=0.60)
camera = videoSource("csi://1")  # CSI camera input
display = videoOutput("display://0")  # Display output
font = cv2.FONT_HERSHEY_PLAIN

# Dictionary to track persons and cars with unique IDs
object_ids = {}
next_id = 1
selected_id = None
lock = threading.Lock()

def assign_id(detection, object_type):
    """Assign a unique ID to a detection based on its position and type (person or car)."""
    global next_id
    cx, cy = int(detection.Center[0]), int(detection.Center[1])

    # Match detections with existing IDs (threshold: 70 pixels)
    for oid, data in object_ids.items():
        px, py = data['center']
        if abs(cx - px) < 70 and abs(cy - py) < 70 and data['type'] == object_type:
            with lock:
                object_ids[oid]['center'] = (cx, cy)
                object_ids[oid]['size'] = detection.Width
            return oid

    # Assign a new ID if no match is found
    with lock:
        object_ids[next_id] = {'center': (cx, cy), 'size': detection.Width, 'type': object_type}
        next_id += 1
    return next_id - 1

def control_vehicle(cx, cy, width):
    """Align the selected object to the center."""
    frame_center_x, frame_center_y = 640, 360  # Assuming 1280x720 resolution

    # Calculate the error from the center
    error_x = cx - frame_center_x
    error_y = cy - frame_center_y

    # Set yaw and pitch adjustments based on the object's position
    yaw = "NONE"

    # Adjust yaw (rotation around vertical axis)
    if abs(error_x) > 50:  
        yaw = "CLOCKWISE" if error_x > 0 else "ANTICLOCKWISE " # Clockwise or anticlockwise

    # Adjust distance based on the object's size (width)
    pitch = 0
    print('width = ', width)
    if width < 400:
        pitch = 1 
    elif width > 600:
        pitch = -1  
    # Print alignment adjustments
    print(f"Yaw: {yaw}, Pitch: {pitch:.2f}")

def camera_thread():
    """Capture frames, perform detection, and update the display."""
    global selected_id

    while True:
        # Check if the display is still streaming
        if not display.IsStreaming():
            print("Display not streaming")
            break

        # Capture frame from camera
        img = camera.Capture()

        if img is None:  # Capture timeout
            continue

        detections = net.Detect(img)

        # Convert to NumPy for OpenCV drawing
        img_np = cudaToNumpy(img)

        for detection in detections:
            object_type = None
            if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
                object_type = 'person'
            elif detection.ClassID == 3:  # Assuming ClassID 3 corresponds to 'car'
                object_type = 'car'

            if object_type:
                obj_id = assign_id(detection, object_type)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
                text = f"ID: {obj_id}"
                cv2.putText(img_np, text, (cx, cy - 10), font, 2, (0, 255, 0), 2)

                # Highlight the selected ID with a bounding box
                with lock:
                    if selected_id == obj_id:
                        cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                      (int(detection.Right), int(detection.Bottom)),
                                      (0, 0, 255), 3)
                        control_vehicle(cx, cy, detection.Width)

        # Convert the processed NumPy image back to CUDA for display
        img = cudaFromNumpy(img_np)

        # Display the image with bounding boxes and IDs
        display.Render(img)
        display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))
        time.sleep(0.03)  # Adjust the sleep for smooth FPS

def input_thread():
    """Allow user to input ID to follow (person or car) without blocking the camera feed."""
    global selected_id

    while True:
        with lock:
            if len(object_ids) == 0:  # No detected objects
                time.sleep(1)
                continue

            print("\nAvailable IDs:")
            for oid, data in object_ids.items():
                print(f"ID: {oid} ({data['type']})")

        user_input = input("\nEnter the ID to follow: ").strip()

        try:
            # Update the selected ID
            with lock:
                selected_id = int(user_input)
                if selected_id in object_ids:
                    print(f"Selected ID {selected_id} to follow.")
                else:
                    print("Invalid ID. Try again.")
        except ValueError:
            print("Invalid input. Please enter a valid ID.")

# Start camera thread
camera_thread = threading.Thread(target=camera_thread)
camera_thread.daemon = True  # Allow the program to exit even if this thread is running
camera_thread.start()

# Start input thread
input_thread = threading.Thread(target=input_thread)
input_thread.daemon = True
input_thread.start()

# Main loop to keep the program running
while True:
    time.sleep(1)