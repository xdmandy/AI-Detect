import threading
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
import serial
import sys

gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')

# Vehicle connection for tracking
vehicle = mavutil.mavlink_connection('/dev/ttyACM0')

TrackingEnabled = False

class ObjectDetection:
    def __init__(self):
        print("Initializing object detection")
        self.net = jetson.inference.detectNet("ssd-mobilenet-v2", threshold=0.5)
        self.camera = jetson.utils.videoSource("csi://0")
        self.width = 1280
        self.height = 720
        self.selected_id = None
        self.person_ids = {}  # IDs for people
        self.car_ids = {}  # IDs for cars
        self.next_person_id = 1
        self.next_car_id = 100  # Start car IDs from 100 to differentiate from people
        print(f"Camera initialized with resolution {self.width}x{self.height}")

    def assign_id(self, detection):
        """Assign or update ID for a detected object (person or car)."""
        cx, cy = int(detection.Center[0]), int(detection.Center[1])

        if detection.ClassID == 1:  # Person class
            for pid, data in self.person_ids.items():
                px, py = data['center']
                if abs(cx - px) < 80 and abs(cy - py) < 80:
                    self.person_ids[pid]['center'] = (cx, cy)
                    return pid
            self.person_ids[self.next_person_id] = {'center': (cx, cy), 'size': detection.Width}
            self.next_person_id += 1
            return self.next_person_id - 1

        elif detection.ClassID == 3:  # Car class
            for cid, data in self.car_ids.items():
                cx, cy = data['center']
                if abs(cx - cx) < 80 and abs(cy - cy) < 80:
                    self.car_ids[cid]['center'] = (cx, cy)
                    return cid
            self.car_ids[self.next_car_id] = {'center': (cx, cy), 'size': detection.Width}
            self.next_car_id += 1
            return self.next_car_id - 1

        return None

    def process_frame(self):
        img = self.camera.Capture()
        if img is None:
            print("Failed to capture frame")
            return None

        detections = self.net.Detect(img)
        img_np = cudaToNumpy(img)

        for detection in detections:
            if detection.ClassID == 1:  # Person
                person_id = self.assign_id(detection)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
                text = f"ID: {person_id}"
                cv2.putText(img_np, text, (cx, cy - 10), cv2.FONT_HERSHEY_PLAIN, 2, (0, 255, 0), 2)

                if self.selected_id == person_id:
                    cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                  (int(detection.Right), int(detection.Bottom)),
                                  (0, 0, 255), 3)

            elif detection.ClassID == 3:  # Car
                car_id = self.assign_id(detection)
                cx, cy = int(detection.Center[0]), int(detection.Center[1])
                text = f"ID: {car_id}"
                cv2.putText(img_np, text, (cx, cy - 10), cv2.FONT_HERSHEY_PLAIN, 2, (0, 0, 255), 2)

                if self.selected_id == car_id:
                    cv2.rectangle(img_np, (int(detection.Left), int(detection.Top)),
                                  (int(detection.Right), int(detection.Bottom)),
                                  (0, 255, 0), 3)

        return cudaFromNumpy(img_np)

    def release(self):
        print("Releasing resources")

class InputHandler(threading.Thread):
    def __init__(self, object_detector):
        super().__init__()
        self.object_detector = object_detector
        self.selected_id = None

    def run(self):
        while True:
            print("\nAvailable People IDs:")
            for pid in self.object_detector.person_ids.keys():
                print(f"Person ID: {pid}")
            
            print("\nAvailable Car IDs:")
            for cid in self.object_detector.car_ids.keys():
                print(f"Car ID: {cid}")

            user_input = input("\nEnter the ID to follow (or 'exit' to quit): ").strip()
            if user_input == 'exit':
                break

            try:
                user_input = int(user_input)
                if user_input in self.object_detector.person_ids:
                    self.selected_id = user_input
                    self.object_detector.selected_id = self.selected_id
                    print(f"Selected Person ID {self.selected_id} to follow.")
                elif user_input in self.object_detector.car_ids:
                    self.selected_id = user_input
                    self.object_detector.selected_id = self.selected_id
                    print(f"Selected Car ID {self.selected_id} to follow.")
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
        self.server = GstRtspServer.RTSPServer()
        self.server.props.service = "8554"
        self.server.set_address("192.168.144.25")
        self.mounts = self.server.get_mount_points()
        factory = RTSPMediaFactory(self.object_detector)
        factory.set_shared(True)
        self.mounts.add_factory("/main.264", factory)
        self.server.attach(None)

class ConditionYaw:
    def __init__(self):
        self.vehicle = vehicle

    def condition_yaw(self, heading, relative=True, rotation=1):
        is_relative = 1 if relative else 0
        self.vehicle.mav.command_long_send(
            self.vehicle.target_system,
            self.vehicle.target_component,
            mavutil.mavlink.MAV_CMD_CONDITION_YAW,
            0,
            heading,
            0,
            rotation,
            is_relative,
            0, 0, 0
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
