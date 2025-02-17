from jetson_inference import detectNet
from jetson_utils import videoSource, videoOutput, cudaFromNumpy, cudaToNumpy
import Triangulation
import cv2

net = detectNet("ssd-mobilenet-v2")

RightCamera = videoSource("csi://0")
LeftCamera = videoSource("csi://1")

RightDisplay = videoOutput("display://0")
LeftDisplay = videoOutput("display://0")


while True:
    RightFrame = RightCamera.Capture()
    LeftFrame = LeftCamera.Capture()

    if RightFrame is None or LeftFrame is None:
        continue

    RightDetections = net.Detect(RightFrame)

    RightCenter = LeftCenter = None

    lw = rw = 0

    for rightdetection in RightDetections:
        if rightdetection.ClassID == 1:
            RightCenter = rightdetection.Center
            rw = rightdetection.Width
            rh = rightdetection.Height

    LeftDetections = net.Detect(LeftFrame)

    for leftdetection in LeftDetections:
         if leftdetection.ClassID == 1:
            LeftCenter = leftdetection.Center
            lw = leftdetection.Width
            lh = leftdetection.Height
 
    # print("Left Width = ", lw, " & Right Width = ", rw)

    if RightCenter is not None and LeftCenter is not None:
        ForwardDistance, DownwardDistance, RightWidth, FieldOfView, FocalLengthPixel, disparity = Triangulation.Depth(LeftCenter, RightCenter, LeftFrame, RightFrame, Baseline = 60, FieldOfView = 73)
        # print(f"\rDepth of Target = {ForwardDistance:.2f} mm", end="")
        RightFrame = cudaToNumpy(RightFrame)
        
        font = cv2.FONT_HERSHEY_PLAIN
        # cv2.putText(RightFrame, str(int(ForwardDistance)), (int(RightCenter[0])+2, int(RightCenter[0]-2)), font, 2, (0,255,255), 1)
        cv2.putText(RightFrame, "FieldOfView = " + str(FieldOfView), (20, 60), font, 2, (0,0,0), 2)
        cv2.putText(RightFrame, "FocalLengthPixel = " + str(FocalLengthPixel), (20, 100), font, 2, (0,0,0), 2)
        cv2.putText(RightFrame, "disparity = " + str(disparity), (20, 140), font, 2, (0,0,0), 2)
        cv2.putText(RightFrame, "Distance = " + str(ForwardDistance), (20, 180), font, 2, (0,0,0), 2)
        cv2.circle(RightFrame, tuple(map(int, RightCenter)), 5, (0, 255, 255), -1)

        RightFrame = cudaFromNumpy(RightFrame)
    else:
        print("\rNo valid detections", end="")

    RightDisplay.Render(RightFrame)
    # LeftDisplay.Render(LeftFrame)
    RightDisplay.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))
    # LeftDisplay.SetStatus("Object Detection | Network {:.0f} FPS".format(net.GetNetworkFPS()))