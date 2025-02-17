import cv2
import numpy as np
from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy

# Load the pre-trained model
net = detectNet("ssd-mobilenet-v2", threshold=0.65)

# Set up the camera and display
camera = videoSource("csi://0", 1920, 1080)
display = videoOutput("display://0")
font = cv2.FONT_HERSHEY_PLAIN

# Initialize a counter and detection history storage
counter = 0
detection_history = []  # List to store previous detections for tracking

while display.IsStreaming():
    # Capture image
    img = camera.Capture()

    if img is None:  # capture timeout
        continue

    # Perform object detection
    detections = net.Detect(img)

    # Loop through detections
    for detection in detections:
        if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
            # Check if the person has been detected before (using detection history)
            detectionID = None
            for history in detection_history:
                # Calculate the distance between previous detection and current detection
                if abs(history['cx'] - (detection.Left + detection.Width / 2)) < 50 and \
                        abs(history['cy'] - (detection.Top + detection.Height / 2)) < 50:
                    detectionID = history
                    break

            # If no matching detection, assign a new detection ID
            if detectionID is None:
                detectionID = {
                    'ID': counter,  # Unique detection ID
                    'cx': int(detection.Left + detection.Width / 2),
                    'cy': int(detection.Top + detection.Height / 2),
                    'w': int(detection.Width),
                    'h': int(detection.Height),
                    'xold': 0,
                    'yold': 0
                }
                detection_history.append(detectionID)
                counter += 1  # Increment for a new detection ID

            # Update the detection details
            detectionID['cx'] = int(detection.Left + detection.Width / 2)
            detectionID['cy'] = int(detection.Top + detection.Height / 2)
            detectionID['w'] = int(detection.Width)
            detectionID['h'] = int(detection.Height)

            # Track movement and update ID if moved significantly
            if abs(detectionID['cx'] - detectionID['xold']) > 50 or abs(detectionID['cy'] - detectionID['yold']) > 50:
                counter += 1  # Increment detection ID when movement is significant

            # Store the previous position for future comparisons
            detectionID['xold'] = detectionID['cx']
            detectionID['yold'] = detectionID['cy']

            # Visualize the detection ID on the image
            img = cudaToNumpy(img)  # Convert from CUDA to NumPy for OpenCV
            cv2.putText(img, f"ID = {detectionID['ID']}", (detectionID['cx'], detectionID['cy']),
                        font, 1, (0, 0, 0), 2)  # Display the ID on the image
            img = cudaFromNumpy(img)  # Convert back to CUDA format

            # Debugging: Print detection details
            print(f"Detection ID: {detectionID['ID']}, ClassID: {detection.ClassID}, "
                  f"Position: ({detectionID['cx']}, {detectionID['cy']}), "
                  f"Width: {detectionID['w']}, Height: {detectionID['h']}")

    # Render the image to the display
    display.Render(img)

    # Set the status text showing the FPS
    display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))
