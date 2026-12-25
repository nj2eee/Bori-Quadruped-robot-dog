# Bori Live on macOS

The preview uses AVFoundation to select the external HP Webcam 1300 by name. It sends grayscale images through an in-memory pipe to a local OpenCV process. The app displays 640 × 480 video with amber cross edges and cyan path boundaries. Close the window or press Command-Q to stop. BoriLive.status contains the latest status text only.

From the repository root on a Mac with Swift and Python 3.14, run

```bash
python3.14 -m venv .venv/hp-mac
.venv/hp-mac/bin/python -m pip install numpy opencv-python-headless
bash tools/hp_mac/build.sh
open 'Bori Live.app'
```

Keep the app in the project root. Disconnect the webcam from VM passthrough and allow camera access to Bori Live. Hold the camera level in roll, face the path straight on and center several treads. Three distinct cross edges persisting for three processed frames trigger POSSIBLE STAIRS. Shelves, stripes and shadows may look like stairs. Border lines indicate a candidate corridor only. The desktop preview has no IMU, calibrated slope measurement or robot control.

Click **Turn detection off** or press **D** with Bori Live focused to keep the HP video running and stop passing images to OpenCV. Click again or press **D** to resume with a fresh edge history. Detection starts on at launch. This control affects only the Mac preview. It never changes ROS movement limits, IMU feedback or hazard stops.
