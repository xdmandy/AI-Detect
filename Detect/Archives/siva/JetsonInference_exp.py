import cv2
import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')
from gi.repository import Gst, GstRtspServer, GObject, GLib
from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
import jetson.inference
import jetson.utils
import sys
from pymavlink import mavutil
import time
import numpy as np
import serial
import Triangulation


# Connect to the vehicle
vehicle = mavutil.mavlink_connection('/dev/ttyACM0')  # Connecting through USB

TrackingEnabled = False

class ObjectDetection:
    def __init__(self):        
        print("Initializing object detection")
        self.net = jetson.inference.detectNet("ssd-mobilenet-v2", threshold=0.5)
        self.RightCamera = videoSource("csi://0")
        self.LeftCamera = videoSource("csi://1")
        self.width = 1280
        self.height = 720
        print(f"Camera initialized with resolution {self.width}x{self.height}")

    def process_frame(self):
        RightFrame = self.RightCamera.Capture()
        LeftFrame = self.LeftCamera.Capture()

        if RightFrame is None or LeftFrame is None:
            return None

        RightDetections = self.net.Detect(RightFrame)

        RightCenter = LeftCenter = None

        lw = rw = 0

        for rightdetection in RightDetections:
            if rightdetection.ClassID == 1:
                RightCenter = rightdetection.Center
                rw = rightdetection.Width
                rh = rightdetection.Height

        LeftDetections = self.net.Detect(LeftFrame)

        for leftdetection in LeftDetections:
            if leftdetection.ClassID == 1:
                LeftCenter = leftdetection.Center
                lw = leftdetection.Width
                lh = leftdetection.Height
    
        print("Left Width = ", lw, " & Right Width = ", rw)

        if RightCenter is not None and LeftCenter is not None:
            ForwardDistance, DownwardDistance, RightWidth, FieldOfView, FocalLengthPixel, disparity = Triangulation.Depth(LeftCenter, RightCenter, LeftFrame, RightFrame, Baseline = 60, FieldOfView = 73)
            print(f"\rDepth of Target = {ForwardDistance:.2f} mm", end="")
            RightFrame = cudaToNumpy(RightFrame)
            
            font = cv2.FONT_HERSHEY_PLAIN
            # cv2.putText(RightFrame, str(int(ForwardDistance)), (int(RightCenter[0])+2, int(RightCenter[0]-2)), font, 2, (0,255,255), 1)
            cv2.putText(RightFrame, "FieldOfView = " + str(FieldOfView), (20, 60), font, 2, (0,0,0), 2)
            cv2.putText(RightFrame, "FocalLengthPixel = " + str(FocalLengthPixel), (20, 100), font, 2, (0,0,0), 2)
            cv2.putText(RightFrame, "disparity = " + str(disparity), (20, 140), font, 2, (0,0,0), 2)
            cv2.putText(RightFrame, "Distance = " + str(ForwardDistance/1000), (20, 180), font, 2, (0,0,0), 2)
            cv2.circle(RightFrame, tuple(map(int, RightCenter)), 5, (0, 255, 255), -1)

            RightFrame = cudaToNumpy(RightFrame)
            # LeftFrame = cudaToNumpy(LeftFrame)
            

            print("\rNForward Distance = ", ForwardDistance, end="")
        else:
            print("\rNo valid detections", end="")
            
        return RightFrame
    
    
        


    def release(self):
        print("Releasing resources")

class RTSPMediaFactory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, object_detector):
        super(RTSPMediaFactory, self).__init__()
        self.object_detector = object_detector
        self.number_frames = 0
        self.fps = 25  # Frames per second
        print("RTSPMediaFactory initialized")

    def do_create_element(self, url):
        print(f"Creating pipeline for URL: {url.get_request_uri()}")
        pipeline = (
            " nvarguscamerasrc ! video/x-raw(memory:NVMM), width=1280, height=720, format=NV12 ! nvvidconv ! omxh264enc ! matroskamux ! filesink location=video_output.mkv"
        )
        print(f"Pipeline: {pipeline}")  
        return Gst.parse_launch(pipeline)

    def do_configure(self, rtsp_media):
        self.nvarguscamerasrc = rtsp_media.get_element().get_child_by_name("source")
        self.nvarguscamerasrc.connect("need-data", self.on_need_data)
        # self.nvarguscamerasrc.set_property("caps", Gst.Caps.from_string(f"video/x-raw,format=RGB,width={self.object_detector.width},height={self.object_detector.height},framerate={self.fps}/1"))
        # print("Configured nvarguscamerasrc with caps")
        self.nvarguscamerasrc.set_property(Gst.Caps.from_string(f"video/x-raw,format=RGB,width={self.object_detector.width},height={self.object_detector.height},framerate={self.fps}/1"))
        print("Configured nvarguscamerasrc")



    def on_need_data(self, src, length):
        frame = self.object_detector.process_frame()
        if frame is None:
            print("No frame received")
            return

        # Create a NumPy array with the correct shape and dtype
        frame_np = np.empty((self.object_detector.height, self.object_detector.width, 3), dtype=np.uint8)
        # frame_np = np.empty((1232, 1640, 3), dtype=np.uint8)

        # Copy the data from the cudaImage to the NumPy array
        frame_np[:] = frame  # Copy the cudaImage directly to the NumPy array
        # process_frame = np.hstack("process_frame")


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
        self.server.set_address("192.168.144.25")
        self.mounts = self.server.get_mount_points()
        factory = RTSPMediaFactory(self.object_detector)
        factory.set_shared(True)
        self.mounts.add_factory("/main.264", factory)
        self.server.attach(None)
        print("RTSP server is running on rtsp://192.168.144.25:8554/main.264")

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

