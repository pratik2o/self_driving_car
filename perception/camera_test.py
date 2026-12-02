import cv2
import sys
import time
import os

def main():
    # 0 is usually the built-in webcam. Change to 1, 2, etc., if you have multiple cameras.
    camera_source = 0

    # Initialize the video capture object
    cap = cv2.VideoCapture(camera_source)

    # Check if the camera opened successfully
    if not cap.isOpened():
        print("Error: Could not open the video feed.")
        return

    # Grab a test frame to confirm the camera works
    ret, frame = cap.read()
    if not ret:
        print("Error: Camera opened but can't receive frames.")
        cap.release()
        return

    h, w = frame.shape[:2]
    print(f"✅ Camera working! Resolution: {w}x{h}")

    # Save a snapshot as proof
    output_dir = os.path.dirname(os.path.abspath(__file__))
    snapshot_path = os.path.join(output_dir, "snapshot.jpg")
    cv2.imwrite(snapshot_path, frame)
    print(f"📸 Snapshot saved to: {snapshot_path}")

    # If a display is available, show the live feed; otherwise just confirm and exit
    if os.environ.get("DISPLAY"):
        print("Live video feed started. Press 'q' on your keyboard to exit.")
        cv2.imshow('Live Video Feed', frame)
        while True:
            ret, frame = cap.read()
            if not ret:
                print("Error: Can't receive frame.")
                break
            cv2.imshow('Live Video Feed', frame)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                break
        cv2.destroyAllWindows()
    else:
        print("No display detected (headless/SSH mode) — skipping live preview.")
        print("To capture more frames, re-run the script. Your camera is good to go!")

    cap.release()

if __name__ == "__main__":
    main()
