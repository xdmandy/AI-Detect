from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, gstCamera

net = detectNet("ssd-mobilenet-v2", threshold=0.5)
# camera = gstCamera("csi://0")
camera = videoSource("csi://0", 1920, 1080)      # '/dev/video0' for V4L2
# camera = videoSource("csi://0", argv=['--input-flip=rotate-180'])
display = videoOutput("display://0") # 'my_video.mp4' for file

while display.IsStreaming():
    img = camera.Capture()

    if img is None: # capture timeout
        continue

    detections = net.Detect(img)
    
    for detection in detections:
            if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
                # Get detection details
                cx = int(detection.Center[0])
                cy = int(detection.Center[1])
                w = int(detection.Width)
                h = int(detection.Height)
                print(w)

    display.Render(img)
    display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))


print(camera.GetOptions())
