import jetson.inference
import jetson.utils
import Commands
import math
from pymavlink import mavutil

vehicle = mavutil.mavlink_connection('tcp:127.0.0.1:5762') # Connecting through SITL
# vehicle = mavutil.mavlink_connection('/dev/ttyACM0')  # Connecting through USB

class ObjectDetection:
    def __init__(self):        
            print("Initializing object detection")
            self.net = jetson.inference.detectNet("ssd-mobilenet-v2")
            self.camera = jetson.utils.videoSource("csi://0")
            self.width = 1280
            self.height = 720

    def process_frame(self):
        img = self.camera.Capture()
        if img is None:  # capture timeout
            print("Failed to capture frame")
            return None

        AttackEnabled = Commands.read_rc_channel_10()

        detections = self.net.Detect(img)

        # Process detections (e.g., check for faces or other objects)
        for detection in detections:
            if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
                # Get detection details
                cx = int(detection.Center[0])
                cy = int(detection.Center[1])
                w = int(detection.Width)
                h = int(detection.Height)
                print(w)

                # Control vehicle based on detection
                theta = 1.431
                sx, sy = 1280 / 2, 720 / 2
                errorx = sx - cx
                errory = sy - cy
                if errorx > 50:
                    print("Pan left - Yaw Counter-Clockwise")
                    Commands.condition_yaw(heading=5, rotation=-1)
                elif errorx < -50:
                    print("Pan right - Yaw Clockwise")
                    Commands.condition_yaw(heading=5, rotation=1)
                elif -50 < errorx and errorx < 50:
                    print("Correct position")
                    # if w < 80:
                    #     follow(vehicle)
                    #     print("approaching target")

                    if errory > 160:
                        print("Descending")
                        Commands.AltControl(vehicle, direction=-1)
                    elif errory < -160:
                        print("Ascending")
                        Commands.AltControl(vehicle, direction=1)
                    elif errory < 160 and errory > -160:
                        print ("Correct Altitude")

                        if not AttackEnabled and w < 80:
                            Commands.follow(vehicle)
                            print("approaching target")
                        elif AttackEnabled and w < 500:
                            Commands.follow(vehicle)
                        elif AttackEnabled and w > 500:
                            D = w/750
                            Fd= (math.sin(theta))*D
                            Dd= (math.cos(theta))*D
                            print("Attack target")
        return img

    def release(self):
        print("Releasing resources")