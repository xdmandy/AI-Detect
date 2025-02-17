import math

def Depth(LeftCenter, RightCenter, LeftFrame, RightFrame, Baseline, FieldOfView):
    _, RightWidth, _ = RightFrame.shape
    _, LeftWidth, _ = LeftFrame.shape

    if RightWidth == LeftWidth:
        FocalLengthPixel = (RightWidth/ 0.5)/math.tan(FieldOfView * 0.5 * math.pi / 180)
    else:
        print("Left & Right Camera are not working with same resolution")
        return None
    
    LeftCenterX = LeftCenter[0]
    RightCenterX = RightCenter[0]
    LeftCenterY = LeftCenter[1]
    disparity = int(LeftCenterX - RightCenterX)

    if disparity == 0:
        print("Disparity is zero, cannot calculate Depth")
        return None
    
    ForwardDistance = (Baseline * FocalLengthPixel) / disparity
    DownwardDistance = (LeftCenterY * ForwardDistance) / FocalLengthPixel
    return abs(ForwardDistance), abs(DownwardDistance), RightWidth, FieldOfView, FocalLengthPixel, disparity
