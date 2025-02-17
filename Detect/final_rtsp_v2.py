import cv2
import gi
import time
import numpy as np
from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
from gi.repository import Gst, GstRtspServer, GObject, GLib
from pymavlink import mavutil
import jetson.inference
import jetson.utils
import sys
import threading
import sys
from pymavlink import mavutil
import time
import numpy as np
import serial

gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')

# Vehicle connection for tracking
vehicle = mavutil.mavlink_connection('/dev/ttyACM0')

TrackingEnabled = False

class ObjectDetection:
    def __init__(self):
        print("Initializing object detection")
        self.net = jetson.inference.detectNet("ssd-mobilenet-v2", threshold=0.80)
        self.camera = jetson.utils.videoSource("csi://0")
        self.width = 1280
        self.height = 720
        self.selected_id = None
        self.object_ids = {}  # Dictionary to track object IDs
        self.next_id = 1
        print(f"Camera initialized with resolution {self.width}x{self.height}")

    def assign_id(self, detection):
        """Assign or update ID for a detected object."""
        cx, cy = int(detection.Center[0]), int(detection.Center[1])
        for oid, data in self.object_ids.items():
            ox, oy = data['center']
            if abs(cx - ox) < 80 and abs(cy - oy) < 80:  # Match existing ID
                self.object_ids[oid]['center'] = (cx, cy)
                return oid

        # Assign new ID
        self.object_ids[self.next_id] = {'center': (cx, cy), 'size': detection.Width}
        self.next_id += 1
        return self.next_id - 1

    def process_frame(self):
        img = self.camera.Capture()
        if img is None:
            print("Failed to capture frame")
            return None

        detections = self.net.Detect(img)
        img_np = cudaToNumpy(img)

        for detection in detections:
            if detection.ClassID in [1, 3]:  # 1: Person, 3: Car
                obj_id = self.assign_id(detection)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
                text = f"ID: {obj_id}"
                cv2.putText(img_np, text, (cx, cy - 10), cv2.FONT_HERSHEY_PLAIN, 2, (0, 255, 0), 2)

                if self.selected_id == obj_id:  # Highlight the selected object
                    cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                  (int(detection.Right), int(detection.Bottom)),
                                  (0, 0, 255), 3)
                    # Implement tracking actions
                    self.control_vehicle(cx, cy, detection.Width)

        return cudaFromNumpy(img_np)

    def control_vehicle(self, cx, cy, width):
        sx, sy = self.width // 2, self.height // 2
        error_x = sx - cx

        if abs(error_x) > 50:
            if error_x > 0:
                print("Pan left - Yaw Counter-Clockwise")
                condition_yaw(heading=5, rotation=-1)
            else:
                print("Pan right - Yaw Clockwise")
                condition_yaw(heading=5, rotation=1)
        else:
            print("Correct position")
            if width < 80:
                print("Approaching target")
                follow(vehicle)

    def release(self):
        print("Releasing resources")

class InputHandler(threading.Thread):
    def __init__(self, object_detector):
        super().__init__()
        self.object_detector = object_detector

    def run(self):
        while True:
            print("\nAvailable Object IDs:")
            for oid in self.object_detector.object_ids.keys():
                print(f"Object ID: {oid}")

            user_input = input("\nEnter the ID to follow (or '0' to deselect, 'exit' to quit): ").strip()
            if user_input == 'exit':
                break

            try:
                user_input = int(user_input)
                if user_input == 0:  # Deselect any selected ID
                    self.object_detector.selected_id = None
                    print("Deselected all objects.")
                elif user_input in self.object_detector.object_ids:
                    self.object_detector.selected_id = user_input
                    print(f"Selected Object ID {user_input} to follow.")
                else:
                    print("Invalid ID. Try again.")
            except ValueError:
                print("Invalid input. Please enter a valid ID.")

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
        self.appsrc.set_property("caps", Gst.Caps.from_string(f"video/x-raw,format=RGB,width={self.object_detector.width},height={self.object_detector.height},framerate={self.fps}/1"))

    def on_need_data(self, src, length):
        frame = self.object_detector.process_frame()
        if frame is None:
            return

        frame_np = np.empty((self.object_detector.height, self.object_detector.width, 3), dtype=np.uint8)
        frame_np[:] = frame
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
        print("Initializing RTSP server...")
        self.server = GstRtspServer.RTSPServer()
        self.server.props.service = "8554"
        self.server.set_address("0.0.0.0")  # Bind to all interfaces
        print("Setting up RTSP mounts...")
        self.mounts = self.server.get_mount_points()
        factory = RTSPMediaFactory(self.object_detector)
        factory.set_shared(True)
        self.mounts.add_factory("/main.264", factory)
        self.server.attach(None)
        print("RTSP server is running on rtsp://0.0.0.0:8554/main.264")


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

if __name__ == "__main__":
    server = RTSPServer()

    input_handler = InputHandler(server.object_detector)
    input_handler.daemon = True
    input_handler.start()

    loop = GLib.MainLoop()
    try:
        loop.run()
    except KeyboardInterrupt:
        print("Shutting down RTSP server")
        server.object_detector.release()
        sys.exit()