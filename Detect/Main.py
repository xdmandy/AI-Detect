import gi
gi.require_version('Gst', '1.0')
gi.require_version('GstRtspServer', '1.0')
from gi.repository import Gst, GstRtspServer, GObject, GLib
import numpy as np
import Commands
import Detection
import sys

class RTSPMediaFactory(GstRtspServer.RTSPMediaFactory):
    def __init__(self, object_detector):
        super(RTSPMediaFactory, self).__init__()
        self.object_detector = object_detector
        self.number_frames = 0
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
        self.object_detector = Detection.ObjectDetection()
        print("Initializing RTSP server")
        self.server = GstRtspServer.RTSPServer()
        self.server.props.service = "8554"
        self.server.set_address("192.168.144.126")
        self.mounts = self.server.get_mount_points()
        factory = RTSPMediaFactory(self.object_detector)
        factory.set_shared(True)
        self.mounts.add_factory("/main.264", factory)
        self.server.attach(None)
        print("RTSP server is running on rtsp://192.168.144.25:8554/main.264")


if __name__ == "__main__":
    Commands.read_rc_channel_8()
    server = RTSPServer()
    loop = GLib.MainLoop()
    print("Starting GLib MainLoop")
    try:
        loop.run()
    except KeyboardInterrupt:
        print("Shutting down RTSP server")
        server.object_detector.release()
        sys.exit()