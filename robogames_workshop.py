import cv2
import numpy as np
cam = cv2.VideoCapture(0)

frame_width = int(cam.get(cv2.CAP_PROP_FRAME_WIDTH))
frame_height = int(cam.get(cv2.CAP_PROP_FRAME_HEIGHT))

# Define the codec and create VideoWriter object
# fourcc = cv2.VideoWriter_fourcc(*'mp4v')
# out = cv2.VideoWriter('output.mp4', fourcc, 20.0, (frame_width, frame_height))

while True:
    ret, frame = cam.read()
    # Write the frame to the output file
    # out.write(frame)
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    lower_blue = np.array([110, 50, 50])
    upper_blue = np.array([130, 255, 255])
    
    lower_red = np.array([0, 50, 50])
    upper_red = np.array([5, 255, 255])

    mask_blue = cv2.inRange(hsv, lower_blue, upper_blue)
    mask_red_1 = cv2.inRange(hsv, lower_red, upper_red)

    lower_red = np.array([175, 50, 50])
    upper_red = np.array([180, 255, 255])
    mask_red_2 = cv2.inRange(hsv, lower_red, upper_red)
    
    res_blue = cv2.bitwise_and(frame, frame, mask = mask_blue)
    res_red = cv2.bitwise_and(frame, frame, mask = mask_red_1 + mask_red_2)
    
    # cv2.rectangle(frame, (100, 100), (200, 200), (255, 0, 0), 1)
    cv2.imshow('Camera_Blue', res_blue)
    cv2.imshow('Camera_Red', res_red)
    
    # Press 'q' to exit the loop
    if cv2.waitKey(1) == ord(' '):
        break

print(frame.shape)

# 480 entries in frame. each one has 640 entries.

cam.release()
cv2.destroyAllWindows()
