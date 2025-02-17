import cv2
import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')
from gi.repository import Gst, GstRtspServer, GObject, GLib
# from jetson_inference import detectNet
# from jetson_utils import videoSource, videoOutput
import jetson.inference
import jetson.utils
import sys
from pymavlink import mavutil
import time
import numpy as np
import serial
import math

# Connect to the vehicle
# vehicle = mavutil.mavlink_connection('tcp:127.0.0.1:5762') # Connecting through SITL
vehicle = mavutil.mavlink_connection('/dev/ttyACM0')  # Connecting through USB

# AttackEnabled = False
TrackingEnabled = False

class ObjectDetection:
    def __init__(self):        
        print("Initializing object detection")
        self.net = jetson.inference.detectNet("ssd-mobilenet-v2", threshold=0.5)
        # self.camera = jetson.utils.videoSource("csi://0", argv=['--input-flip=rotate-180'])
        self.camera = jetson.utils.videoSource("csi://0")  # Modify as needed
        # self.camera = jetson.utils.videoSource("/dev/video1")
        # self.width = int(self.net.GetWidth())
        self.width = 1280
        # self.height = int(self.net.GetHeight())
        self.height = 720
        print(f"Camera initialized with resolution {self.width}x{self.height}")

    def process_frame(self):
        img = self.camera.Capture()
        if img is None:  # capture timeout
            print("Failed to capture frame")
            return None

        detections = self.net.Detect(img)

        # Process detections (e.g., check for faces or other objects)
        for detection in detections:
            if detection.ClassID == 0:  # Assuming ClassID 1 corresponds to 'person'
                # Get detection details
                cx = int(detection.Center[0])
                cy = int(detection.Center[1])
                w = int(detection.Width)
                h = int(detection.Height)
                print(w)
                # Draw bounding box and center lines
                # cv2.rectangle(img, (cx - w // 2, cy - h // 2), (cx + w // 2, cy + h // 2), (255, 0, 0), 2)
                # cv2.line(img, (cx, cy), (cx, 0), (0, 255, 255), 2)
                # cv2.line(img, (cx, cy), (cx, 720), (0, 255, 255), 2)
                # cv2.line(img, (cx, cy), (0, cy), (0, 255, 255), 2)
                # cv2.line(img, (cx, cy), (1280, cy), (0, 255, 255), 2)

                # Control vehicle based on detection
                sx, sy = 1280 / 2, 720 / 2
                errorx = sx - cx
                errory = sy - cy

                benchy= 160
                # if AttackEnabled:
                #     benchy=50
            
                theta= 72
                # change the theta value.
        

                if errorx > 50:
                    print("Pan left - Yaw Counter-Clockwise")
                    condition_yaw(heading=5, rotation=-1)
                elif errorx < -50:
                    print("Pan right - Yaw Clockwise")
                    condition_yaw(heading=5, rotation=1)
                else:
                    print("Correct position")
                    if errory > benchy:
                        print("Desecending")
                        AltControl(vehicle, direction=-1)
                    elif errory < -benchy:
                        print("Ascending")      
                        AltControl(vehicle, direction=1)
                    else:
                        print("correct Altitude")
                    if  w < 80:
                        follow(vehicle)
                        print("approaching target")
                        # not AttackEnabled and
                    # elif AttackEnabled and w < 500:
                    #     follow(vehicle)
                    #     print("approaching target to attack")
                    # elif AttackEnabled and w > 500:
                    #     D = w/750
                    #     Fd= (math.sin(theta))*D
                    #     Dd= (math.cos(theta))*D
                    #     Attack(vehicle, Fd, Dd)
                    #     print("Attack target")




        return img

    def release(self):
        print("Releasing resources")

class RTSPMediaFactory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, object_detector):
        super(RTSPMediaFactory, self).__init__()
        self.object_detector = object_detector
        self.number_frames = 0
        self.fps = 30  # Frames per second
        print("RTSPMediaFactory initialized")

    def do_create_element(self, url):
        print(f"Creating pipeline for URL: {url.get_request_uri()}")
        pipeline = (
            "appsrc name=source is-live=true block=true format=3 do-timestamp=true ! videoconvert ! "
            "video/x-raw,format=I420 ! x264enc tune=zerolatency bitrate=500 speed-preset=superfast ! "
            "rtph264pay name=pay0 pt=96"
        )
        print(f"Pipeline: {pipeline}")
        return Gst.parse_launch(pipeline)

    def do_configure(self, rtsp_media):
        self.appsrc = rtsp_media.get_element().get_child_by_name("source")
        self.appsrc.connect("need-data", self.on_need_data)
        self.appsrc.set_property("caps", Gst.Caps.from_string(f"video/x-raw,format=BGR,width={self.object_detector.width},height={self.object_detector.height},framerate={self.fps}/1"))
        print("Configured appsrc with caps")

    def on_need_data(self, src, length):
        frame = self.object_detector.process_frame()
        if frame is None:
            print("No frame received")
            return

        # Create a NumPy array with the correct shape and dtype
        frame_np = np.empty((self.object_detector.height, self.object_detector.width, 3), dtype=np.uint8)

        # Copy the data from the cudaImage to the NumPy array
        frame_np[:] = frame  # Copy the cudaImage directly to the NumPy array

        # Create a GStreamer buffer from the numpy array
        buf = Gst.Buffer.new_allocate(None, frame_np.nbytes, None)
        buf.fill(0, frame_np.tobytes())

        timestamp = self.number_frames * Gst.SECOND // self.fps
        buf.pts = timestamp
        buf.dts = timestamp
        buf.duration = Gst.SECOND // self.fps

        retval = src.emit('push-buffer', buf)
        if retval != Gst.FlowReturn.OK:
            print(f'Error pushing buffer: {retval}')

        self.number_frames += 1



class RTSPServer:
    def __init__(self):
        Gst.init(None)
        self.object_detector = ObjectDetection()
        print("Initializing RTSP server")
        self.server = GstRtspServer.RTSPServer()
        self.server.props.service = "8554"
        self.server.set_address("192.168.144.126")
        self.mounts = self.server.get_mount_points()
        factory = RTSPMediaFactory(self.object_detector)
        factory.set_shared(True)
        self.mounts.add_factory("/main.264", factory)
        self.server.attach(None)
        print("RTSP server is running on rtsp://192.168.144.126:8554/main.264")

def condition_yaw(heading, relative=True, rotation=1):
    is_relative = 1 if relative else 0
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

def AltControl(vehicle, direction):
    Vertical_distance = 0.5

    print("Approaching Target")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        0,
        0,
        (direction* Vertical_distance),
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )

def Attack(vehicle, Fd, Dd):


    print("Approaching Target")
    vehicle.mav.set_position_target_local_ned_send(
        0,
        vehicle.target_system,
        vehicle.target_component,
        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
        0b0000111111110000,
        Fd,
        0,
        -Dd,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0
    )
                                                                                                
                                                                                            

def follow(vehicle):
    forward_distance = 2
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
        0,
        0,
        0
    )

def read_rc_channel_8():
    global TrackingEnabled
    TrackingEnabled = False
    while not TrackingEnabled:
        try:
            vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 1, 1)
            message = vehicle.recv_match(type='RC_CHANNELS', blocking=True, timeout=1)
            if message:
                rc_channel_8 = message.chan8_raw
                if 1800 <= rc_channel_8 <= 2000:
                    print("RC channel 8 is high, tracking enabled.")
                    TrackingEnabled = True
                    break
                elif 1000 <= rc_channel_8 <= 1200:
                    print("RC channel 8 is low, tracking disabled.")
                    TrackingEnabled = False
                time.sleep(0.1)
        except Exception as e:
            print(f"Error: {e}")

# def read_rc_channel_10():
#     global AttackEnabled
#     AttackEnabled = False
#     while not TrackingEnabled:
#         try:
#             vehicle.mav.request_data_stream_send(vehicle.target_system, vehicle.target_component, mavutil.mavlink.MAV_DATA_STREAM_RC_CHANNELS, 1, 1)
#             message = vehicle.recv_match(type='RC_CHANNELS', blocking=True, timeout=1)
#             if message:
#                 rc_channel_10 = message.chan10_raw
#                 if 1800 <= rc_channel_10 <= 2000:
#                     print("RC channel 10 is high, attack enabled.")
#                     AttackEnabled = True
#                     break
#                 elif 1000 <= rc_channel_10 <= 1200:
#                     # print("RC channel 10 is low, attack disabled.")
#                     AttackEnabled = False
#                 time.sleep(0.1)
#         except Exception as e:
#             print(f"Error: {e}")

if __name__ == "__main__":
    read_rc_channel_8()
    server = RTSPServer()
    loop = GLib.MainLoop()
    print("Starting GLib MainLoop")
    try:
        loop.run()
    except KeyboardInterrupt:
        print("Shutting down RTSP server")
        server.object_detector.release()
        sys.exit()
