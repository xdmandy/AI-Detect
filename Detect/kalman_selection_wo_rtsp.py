from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
import cv2
import numpy as np
import threading
import time
from filterpy.kalman import KalmanFilter

# Initialize Jetson Inference components
net = detectNet("ssd-mobilenet-v2", threshold=0.60)
camera = videoSource("csi://1")  # CSI camera input
display = videoOutput("display://0")  # Display output
font = cv2.FONT_HERSHEY_PLAIN

# Object tracking and Kalman filter storage
object_trackers = {}  # {id: KalmanFilter}
object_ids = {}
next_id = 1
selected_id = None
lock = threading.Lock()

class KalmanTracker:
    def __init__(self, obj_id, initial_measurement):
        self.id = obj_id
        self.kf = KalmanFilter(dim_x=4, dim_z=2)
        self.kf.F = np.array([[1, 1, 0, 0],
                              [0, 1, 0, 0],
                              [0, 0, 1, 1],
                              [0, 0, 0, 1]])
        self.kf.H = np.array([[1, 0, 0, 0],
                              [0, 0, 1, 0]])
        self.kf.P *= 1000  # High uncertainty in initial state
        self.kf.R *= 5      # Measurement noise
        self.kf.Q *= 0.1    # Process noise

        # Initialize state with measurement
        self.kf.x = np.array([[initial_measurement[0]], [0], [initial_measurement[1]], [0]])

    def update(self, measurement):
        self.kf.predict()
        self.kf.update(measurement)
        return self.kf.x[0, 0], self.kf.x[2, 0]

def assign_id(detection, object_type):
    """Assign a unique ID to a detection based on its position and type."""
    global next_id
    cx, cy = int(detection.Center[0]), int(detection.Center[1])

    for oid, data in object_ids.items():
        px, py = data['center']
        if abs(cx - px) < 70 and abs(cy - py) < 70 and data['type'] == object_type:
            with lock:
                object_ids[oid]['center'] = (cx, cy)
                object_ids[oid]['size'] = detection.Width
            return oid

    with lock:
        object_ids[next_id] = {'center': (cx, cy), 'size': detection.Width, 'type': object_type}
        object_trackers[next_id] = KalmanTracker(next_id, (cx, cy))
        next_id += 1

    return next_id - 1

def camera_thread():
    """Capture frames, perform detection, and update the display."""
    global selected_id

    while True:
        if not display.IsStreaming():
            print("Display not streaming")
            break

        img = camera.Capture()
        if img is None:  
            continue

        detections = net.Detect(img)
        img_np = cudaToNumpy(img)

        for detection in detections:
            object_type = None
            if detection.ClassID == 1:  
                object_type = 'person'
            elif detection.ClassID == 3:  
                object_type = 'car'

            if object_type:
                obj_id = assign_id(detection, object_type)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])

                # Kalman Filter update
                if obj_id in object_trackers:
                    predicted_x, predicted_y = object_trackers[obj_id].update((cx, cy))
                else:
                    predicted_x, predicted_y = cx, cy  

                text = f"ID: {obj_id}"
                cv2.putText(img_np, text, (cx, cy - 10), font, 2, (0, 255, 0), 2)

                with lock:
                    if selected_id == obj_id:
                        cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                      (int(detection.Right), int(detection.Bottom)),
                                      (0, 0, 255), 3)

        img = cudaFromNumpy(img_np)
        display.Render(img)
        display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))
        time.sleep(0.03)

def input_thread():
    """Allow user to input ID to follow (person or car) without blocking the camera feed."""
    global selected_id

    while True:
        with lock:
            if len(object_ids) == 0:  
                time.sleep(1)
                continue

            print("\nAvailable IDs:")
            for oid, data in object_ids.items():
                print(f"ID: {oid} ({data['type']})")

        user_input = input("\nEnter the ID to follow: ").strip()

        try:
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
camera_thread.daemon = True
camera_thread.start()

# Start input thread
input_thread = threading.Thread(target=input_thread)
input_thread.daemon = True
input_thread.start()

while True:
    time.sleep(1)
