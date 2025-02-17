import jetson_utils

camera = jetson_utils.videoSource("csi://0")
display = jetson_utils.videoOutput("display://0")

while display.IsStreaming():
    img = camera.Capture()

    if img is None: # capture timeout
        continue

    display.Render(img)
