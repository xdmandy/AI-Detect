from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, gstCamera, cudaFromNumpy, cudaToNumpy
import cv2

net = detectNet("ssd-mobilenet-v2", threshold=0.85)
# camera = gstCamera("csi://0")
camera = videoSource("csi://0", 1920, 1080)      # '/dev/video0' for V4L2
# camera = videoSource("csi://0", argv=['--input-flip=rotate-180'])
display = videoOutput("display://0") # 'my_video.mp4' for file
# counter = 0
font = cv2.FONT_HERSHEY_PLAIN
# xold = 0
# yold = 0
distinctDetection = 0

while display.IsStreaming():
    img = camera.Capture()

    if img is None: # capture timeout
        continue

    detections = net.Detect(img)
    counter = 0

    for detection in detections:
        # distinctobject = 1
        # for i in len(detections):
        #     distinctobject += 1

        if detection.ClassID == 1:  # Assuming ClassID 1 corresponds to 'person'
            
            detectionID = counter

            if distinctDetection is not len(detections):
                detectionID.xold = 0
                detectionID.yold = 0
            
            img = cudaToNumpy(img)
            
            # Get detection details
            detectionID.cx = int(detection.Center[0])
            detectionID.cy = int(detection.Center[1])
            detectionID.w = int(detection.Width)
            detectionID.h = int(detection.Height)
            # print(w)
            # print(detectionID)
            if(abs(detectionID.cx-detectionID.xold) < 50 and abs(detectionID.cy-detectionID.yold)< 50):
                detectionID = detectionID
            else:
                detectionID += 1 

            detectionID.xold = detectionID.cx
            detectionID.yold = detectionID.cy

            counter += 1
            cv2.putText(img, "ID = " + str(detectionID), (detection.cx, detection.cy), font, 2, (0,0,0), 2)
            img = cudaFromNumpy(img)

        distinctDetection = len(detections)
        


        
    
    display.Render(img)
    display.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))


print(camera.GetOptions())
