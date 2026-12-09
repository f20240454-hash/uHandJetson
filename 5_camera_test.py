# 5_camera_test.py - opens the camera and shows the live picture
# Run: python 5_camera_test.py      (press q in the window to quit)
import cv2

CAM = 0   # try 1 or 2 if 0 doesn't open

cap = cv2.VideoCapture(CAM, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
if not cap.isOpened():
    raise SystemExit(f"Camera {CAM} didn't open. Run: ls /dev/video*  and try another number.")

print("Camera open. Press q in the window to quit.")
while True:
    ok, frame = cap.read()
    if not ok:
        print("No frame from camera"); break
    cv2.imshow("camera", cv2.flip(frame, 1))
    if cv2.waitKey(1) & 0xFF == ord("q"):
        break
cap.release()
cv2.destroyAllWindows()
