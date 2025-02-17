import cv2
import numpy as np
from pymavlink import mavutil
import time
import threading
# import gi
import matplotlib.pyplot as plt
# gi.require_version('Gst', '1.0')
# gi.require_version('GstRtspServer', '1.0')
# from gi.repository import Gst, GstRtspServer, GLib

# Initialize GStreamer
# def RTSP():
#     Gst.init(None)

#     class RTSPMediaFactory(GstRtspServer.RTSPMediaFactory):
#         def __init__(self):
#             super(RTSPMediaFactory, self).__init__()
#             print("RTSPMediaFactory initialized")

#         def do_create_element(self, url):
#             print("Creating pipeline for URL: ", url.get_request_uri())
#             pipeline = (
#                 "appsrc ! videoconvert ! x264enc tune=zerolatency bitrate=500 speed-preset=superfast ! rtph264pay name=pay0 pt=96"
#             )
#             print("Pipeline: ", pipeline)
#             return Gst.parse_launch(pipeline)

    # class RTSPServer:
    #     def __init__(self):
    #         self.server = GstRtspServer.RTSPServer()
    #         self.server.props.service = "8554"
    #         self.server.set_address("192.168.144.25")
    #         self.mounts = self.server.get_mount_points()
    #         self.factory = RTSPMediaFactory()
    #         self.factory.set_shared(True)
    #         self.mounts.add_factory("/main.264", self.factory)
    #         self.server.attach(None)
    #         print("RTSP server is running on rtsp://192.168.144.25:8554/main.264")

    #     def get_pipeline(self):
    #         return self.factory.get_element()

def condition_yaw(vehicle, heading, relative=True, rotation=1):
    is_relative = 1 if relative else 0
    print("Sending yaw command: heading={heading}, rotation={rotation}, is_relative={is_relative}")
    vehicle.mav.command_long_send(
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_CMD_CONDITION_YAW,
        0,
        heading,
        0,
        rotation,
        is_relative,
        0, 0, 0
    )

def follow(vehicle):
    forward_distance = 0.5
    print("Approaching Target")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        forward_distance,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )


def read_rc_channel_8(vehicle):
    global TrackingEnabled
    while True:
        try:
            vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 1, 1)
            message = vehicle.recv_match(type='RC_CHANNELS', blocking=True, timeout=1)
            if message:
                rc_channel_8 = message.chan4_raw
                if 1800 <= rc_channel_8 <= 2000:
                    print("RC channel 8 is high, tracking enabled.")
                    TrackingEnabled = True
                elif 1000 <= rc_channel_8 <= 1200:
                    print("RC channel 8 is low, tracking disabled.")
                    TrackingEnabled = False
                time.sleep(0.1)
        except Exception as e:
            print(f"Error: {e}")

def check_flight_mode(vehicle):
    global GuidedMode
    while True:
        try:
            vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_ALL, 1, 1)
            message = vehicle.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
            if message:
                if vehicle.flightmode == 'GUIDED':
                    GuidedMode = True
                    print("Flight mode is GUIDED, script will start.")
                else:
                    GuidedMode = False
                    print("Flight mode is not GUIDED, waiting...")
                time.sleep(1)
        except Exception as e:
            print(f"Error: {e}")

# def main():
global TrackingEnabled, GuidedMode

def Motor_PWM(vehicle):
    
    print("Motor_PWM")
    vehicle.servo_output_raw(
        vehicle.time_usec,
        0,
        0,
        0,
        0,
        1,
        0,
        1
        
    )

    # # Set up RTSP server
    # rtsp_server = RTSPServer()
    # rtsp_pipeline = rtsp_server.get_pipeline()

    # Initialize camera
    cam = cv2.VideoCapture(0)
    if not cam.isOpened():
        print("Error: Camera not found.")
        return

    # Connect to the vehicle
    # vehicle = mavutil.mavlink_connection('tcp:127.0.0.1:5762')
    vehicle = mavutil.mavlink_connection('/dev/ttyACM0') # Uncomment for USB connection
    vehicle.wait_heartbeat()

    # Start flight mode checking in a separate thread
    flight_mode_thread = threading.Thread(target=check_flight_mode, args=(vehicle,))
    flight_mode_thread.daemon = True
    flight_mode_thread.start()

    # Start RC channel reading in a separate thread
    rc_thread = threading.Thread(target=read_rc_channel_8, args=(vehicle,))
    rc_thread.daemon = True
    rc_thread.start()

    # Wait until the flight mode is GUIDED
    while not GuidedMode:
        print("Waiting for GUIDED mode...")
        time.sleep(1)

    #  RTSP stream pipeline setup
    # appsrc = rtsp_pipeline.get_by_name('appsrc0')
    # if not appsrc:
    #     print("Error: Could not get appsrc element from pipeline.")
    #     return

    while True:
        ret, frame = cam.read()
        if not ret:
            print("Error: Failed to capture image.")
            break

        sFrame = cv2.resize(frame, (1280, 720))
        gray = cv2.cvtColor(sFrame, cv2.COLOR_BGR2GRAY)

        # Detect bodies
        body_cascade = cv2.CascadeClassifier('FrontFace.xml')
        bodies = body_cascade.detectMultiScale(
            gray,
            scaleFactor=1.1,
            minNeighbors=5,
            minSize=(30, 30),
            flags=cv2.CASCADE_SCALE_IMAGE
        )


        # width
        cx, cy = 0, 0
        for (x, y, w, h) in bodies:
            cv2.rectangle(sFrame, (x, y), (x + w, y + h), (255, 0, 0), 2)
            cx, cy = int(x + w / 2), int(y + h / 2)
            cv2.line(sFrame, (cx, cy), (cx, 0), (0, 255, 255), 2)
            cv2.line(sFrame, (cx, cy), (cx, 720), (0, 255, 255), 2)
            cv2.line(sFrame, (cx, cy), (0, cy), (0, 255, 255), 2)
            cv2.line(sFrame, (cx, cy), (1280, cy), (0, 255, 255), 2)
            font = cv2.FONT_HERSHEY_PLAIN
            cv2.putText(sFrame, 'width: ' + str(w) + ' height' + str(h), (x, y), font, 2, (255, 0, 0), 2)
            print(w)
            break

        # UAV Movement
        if TrackingEnabled and cx != 0 and cy != 0:
            sx, sy = 1280 / 2, 720 / 2
            error = sx - cx
            area = w * h

            if error > 50:
                print("Pan left")
                condition_yaw(vehicle, heading=5, rotation=-1)
            elif error < -50:
                print("Pan right")
                condition_yaw(vehicle, heading=5, rotation=1)
            else:
                print("Correct position")
                if w < 200:
                    follow(vehicle)
                else:
                    pass

        x=np.array[Motor_PWM]
        y=np.array[w]
        z=np.arange(len(x,y))
        plt.grid(True)
        plt.plot(x,y)
        plt.xlabel('PWM')
        plt.ylabel('Width')
        plt.show()


        # # Convert the frame to GstBuffer
        # frame_gst = Gst.Buffer.new_wrapped(frame.tobytes(), len(frame.tobytes()), 0)
        # appsrc.emit('push-buffer', frame_gst)

        # # Show the frame
        # cv2.imshow('sFrame', sFrame)
        # cv2.moveWindow('sFrame', 0, 0)

        # if cv2.waitKey(1) & 0xFF == ord('q'):
        #     print('Quitting')
        #     break

        # Check if flight mode is still GUIDED
        if not GuidedMode:
            print("Flight mode changed from GUIDED, stopping script.")
            break

    cam.release()
    cv2.destroyAllWindows()

vehicle = mavutil.mavlink_connection('/dev/ttyACM0') 
Motor_PWM(vehicle)
