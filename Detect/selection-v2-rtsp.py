import cv2
import threading
import time
import gi
import sys
gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')
from gi.repository import Gst, GstRtspServer, GObject, GLib
from jetson_inference import detectNet
from jetson_utils import videoSource, cudaDrawRect, cudaFont
from pymavlink import mavutil
import numpy as np

# Initialize vehicle connection
vehicle = mavutil.mavlink_connection('/dev/ttyACM0')  # Modify this as needed

# Global variables
TrackingEnabled = False
selected_id = None
detected_ids = []  # Keeps track of currently detected IDs


class ObjectDetection:
    def __init__(self):
        print("Initializing object detection...")
        self.net = detectNet("ssd-mobilenet-v2", threshold=0.5)
        self.camera = videoSource("csi://0")  # Modify as needed
        self.font = cudaFont()  # Initialize font for text overlays
        self.width = 1280
        self.height = 720

    def process_frame(self):
        global detected_ids, selected_id
        img = self.camera.Capture()
        if img is None:
            return None

        detections = self.net.Detect(img)
        detected_ids = []  # Reset detected IDs

        for detection in detections:
            if detection.ClassID in [1, 3]:  # ClassID 1 = Person, 3 = Car
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
                w, h = int(detection.Width), int(detection.Height)

                # Add detected ID to the list
                detected_ids.append(detection.InstanceID)

                # Define bounding box coordinates
                top_left = (int(detection.Left), int(detection.Top))
                bottom_right = (int(detection.Right), int(detection.Bottom))

                # Draw the bounding box
                cudaDrawRect(img, top_left, bottom_right, (255, 0, 0, 200))  # Red color with transparency

                # Add object ID and details as overlay text
                label = f"ID: {detection.InstanceID}, Class: {self.net.GetClassDesc(detection.ClassID)}"
                self.font.OverlayText(
                    img, img.width, img.height, label, top_left[0], top_left[1] - 10, (255, 255, 255, 255), (0, 0, 0, 200)
                )

                # Highlight the selected ID
                if detection.InstanceID == selected_id:
                    self.control_vehicle(cx, cy, w)

        return img

    def control_vehicle(self, cx, cy, w):
        """
        Align and follow the selected ID based on its bounding box position and size.
        """
        screen_center_x = self.width // 2
        yaw_error = screen_center_x - cx

        # Determine yaw direction
        if yaw_error > 50:
            print("Yaw Left: Turning counter-clockwise")
            self.condition_yaw(5, rotation=-1)
        elif yaw_error < -50:
            print("Yaw Right: Turning clockwise")
            self.condition_yaw(5, rotation=1)
        else:
            print("Yaw Centered")

        # Determine forward/backward movement
        if w < 100:  # Too far
            print("Moving forward to approach target")
            self.move_forward(2)
        elif w > 200:  # Too close
            print("Moving backward to maintain distance")
            self.move_forward(-2)
        else:
            print("Maintaining position")

    def condition_yaw(self, heading, rotation=1, relative=True):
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

    def move_forward(self, distance):
        vehicle.mav.set_position_target_local_ned_send(
            0,
            vehicle.target_system,
            vehicle.target_component,
            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
            0b0000111111110000,
            distance,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0
        )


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


class RTSPMediaFactory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, object_detector):
        super().__init__()
        self.object_detector = object_detector
        self.number_frames = 0
        self.fps = 30

    def do_create_element(self, url):
        pipeline = (
            "appsrc name=source is-live=true block=true format=3 do-timestamp=true ! videoconvert ! "
            "video/x-raw,format=I420 ! x264enc tune=zerolatency bitrate=500 speed-preset=superfast ! "
            "rtph264pay name=pay0 pt=96"
        )
        return Gst.parse_launch(pipeline)

    def do_configure(self, rtsp_media):
        self.appsrc = rtsp_media.get_element().get_child_by_name("source")
        self.appsrc.connect("need-data", self.on_need_data)

    def on_need_data(self, src, length):
        frame = self.object_detector.process_frame()
        if frame is None:
            return
        # Additional GStreamer buffer logic can go here


def id_selection_thread():
    """
    Continuously allows the user to select an ID to follow.
    """
    global selected_id, detected_ids
    while True:
        print(f"Currently detected IDs: {detected_ids}")
        try:
            input_id = int(input("Enter the ID to follow (or -1 to stop): "))
            if input_id == -1:
                selected_id = None
                print("Stopped tracking.")
            elif input_id in detected_ids:
                selected_id = input_id
                print(f"Selected ID: {selected_id} for tracking.")
            else:
                print(f"ID {input_id} is not currently detected.")
        except ValueError:
            print("Invalid input. Please enter a valid integer ID.")


if __name__ == "__main__":
    # Start the ID selection thread
    threading.Thread(target=id_selection_thread, daemon=True).start()

    # Start the RTSP server
    server = RTSPServer()
    loop = GLib.MainLoop()
    try:
        loop.run()
    except KeyboardInterrupt:
        print("Shutting down RTSP server")
        sys.exit()
