from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
import cv2
import numpy as np
import threading
import time

# Initialize Jetson Inference components
net = detectNet("ssd-mobilenet-v2", threshold=0.70)
camera = videoSource("csi://0")  # CSI camera input
display = videoOutput("display://0")  # Display output
font = cv2.FONT_HERSHEY_PLAIN

# Dictionary to track persons with unique IDs
person_ids = {}
next_id = 1
selected_id = None

def assign_id(detection):
    """Assign a unique ID to a detection based on its position."""
    global next_id
    cx, cy = int(detection.Center[0]), int(detection.Center[1])

    # Match detections with existing IDs (threshold: 50 pixels)
    for pid, data in person_ids.items():
        px, py = data['center']
        if abs(cx - px) < 70 and abs(cy - py) < 70:
            person_ids[pid]['center'] = (cx, cy)
            return pid

    # Assign a new ID if no match is found
    person_ids[next_id] = {'center': (cx, cy), 'size': detection.Width}
    next_id += 1
    return next_id - 1


def camera_thread():
    """Capture frames, perform detection, and update the display."""
    global selected_id

    while display.IsStreaming():
        img = camera.Capture()

        if img is None:  # Capture timeout
            continue

        detections = net.Detect(img)

        # Convert to NumPy for OpenCV drawing
        img_np = cudaToNumpy(img)

        for detection in detections:
            if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
                person_id = assign_id(detection)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
    
                # Draw the ID on the image
                text = f"ID: {person_id}"
                cv2.putText(img_np, text, (cx, cy - 10), font, 2, (0, 255, 0), 2)

                # Highlight the selected ID with a bounding box
                if selected_id == person_id:
                    cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                  (int(detection.Right), int(detection.Bottom)),
                                  (0, 0, 255), 3)

        # Convert the processed NumPy image back to CUDA for display
        img = cudaFromNumpy(img_np)

        # Display the image with bounding boxes and IDs
        display.Render(img)
        display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))


def input_thread():
    """Allow user to input ID to follow."""
    global selected_id

    while True:
        if len(person_ids) == 0:  # No detected persons
            time.sleep(1)
            continue
       
        print("\nAvailable IDs:")
        for pid in person_ids.keys():
            print(f"ID: {pid}")
       
        user_input = input("\nEnter the ID to follow: ").strip()
       
        try:
            # Update the selected ID
            selected_id = int(user_input)
            if selected_id in person_ids:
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