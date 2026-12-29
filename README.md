![SmartDrive — Driving behaviour scoring prototype](assets/images/smartdrive.svg)

<div align="center">

<a href="assets/videos/SmartDrive_Video.mp4">
<img src="https://img.shields.io/badge/WATCH_PROJECT_DEMO-6D28D9?style=for-the-badge&logo=youtube&logoColor=white" alt="Watch Project Demo">
</a>

</div>


**Should every hard stop cost the driver points?** SmartDrive gives a laptop up to three seconds to check the camera feed before an ESP32 applies a braking penalty. If enough qualifying detections appear in front of the camera, the controller logs the event and waives the penalty.

The ESP32 also measures acceleration, turns and clearance at a stop. It serves a live dashboard with a provisional **0–100 trip score**. Speed and travel distance come from the IMU alone. The thresholds are for a small-scale prototype, and the score has no road-safety or insurance validation.

[Controller](firmware/SmartDrive_ESP32/SmartDrive_ESP32.ino) · [Vision](computer_vision/SmartDrive_PythonVision.py) · [Dashboard source](dashboard/SmartDrive_Dashboard.html) · [Camera firmware](firmware/SmartDrive_ESP32S3/SmartDrive_ESP32S3.ino)

## How the components connect

```mermaid
flowchart TD
    A["MPU6050"] -->|I2C| C["ESP32 controller"]
    B["HC-SR04"] -->|Echo pulse| C
    C -->|Page and status| D["Browser dashboard"]
    C -->|Pending event ID| E["Laptop running YOLOv8n"]
    F["Local or virtual camera"] -->|OpenCV| E
    E -->|Verdict with event ID| C
    G["Optional ESP32-S3 camera"] -->|MJPEG on port 81| H["Stream viewer"]
```

The supplied Python client accepts an integer camera index. To use the S3 stream for inference, first expose it as a virtual camera or adapt the capture code to accept a URL. A webcam works without the S3 board.

## From a brake event to a verdict

1. The controller samples motion at 100 Hz. Three qualifying samples while moving trigger a pending brake event.
2. Python polls `/api/status` about every 150 ms. A new `pend.id` starts a review of the previous 2 seconds and up to 1.2 seconds after detection, subject to the remaining deadline.
3. YOLOv8n uses image size 640 and confidence threshold 0.45. A person, bike, selected vehicle or animal counts if the box centre falls within the middle 60% of the image and its height reaches 10% of the frame.
4. Three qualifying boxes across the window trigger a waiver. Multiple boxes in one frame can count. This heuristic cannot establish why the driver braked.
5. Python sends the ID and decision to `/api/verdict`. A negative verdict or timeout applies the penalty. A mismatched or stale ID returns HTTP 409. Python records decisions in the local file `brake_verdicts.csv`.

## Scoring

These are the nominal deductions before repeat and distance weighting.

- **Braking** · Deceleration above 2.8 m/s² costs 4 points, or 8 at 4.5 m/s² and above, unless waived.
- **Acceleration** · Above 2.5 m/s² costs 3 points, or 6 at 4.0 m/s² and above.
- **Sharp turns** · A turn of at least 30° with three consecutive samples at or above 60°/s costs 5 points. A peak of at least 120°/s at confirmation costs 8. Left and right are counted separately.
- **Estimated overspeed** · Above 80 cm/s for 100 consecutive samples costs 3 points.
- **Stop clearance** · Less than 5 cm costs 5 points. Less than 3 cm costs 8. The ultrasonic check runs after movement ends.

For each event type, the first penalty counts at 100%, the second at 70% and subsequent ones at 50%. Up to 10 m, the full weighted sum is deducted. Beyond 10 m, the deduction is multiplied by 10 divided by estimated distance in metres. The result is clamped to 0–100.

**Example** · Two ordinary acceleration events over 20 m give a deduction of (3 + 3 × 0.7) × 10 / 20 = 2.55. The dashboard rounds 97.45 to **97**. A trip ends after 60 seconds of stillness.

## Hardware and setup

### 1. Connect the controller

- **MPU6050** · SDA to GPIO 21, SCL to GPIO 22, address `0x68`. The default mounting assumes chip +X points forward.
- **HC-SR04** · TRIG to GPIO 25. Route ECHO through a voltage divider to GPIO 26. Keep a common ground.
- **Optional ESP32-S3 camera** · Check the pin definitions against your module. The sketch uses an ESP32-S3-EYE style mapping.

### 2. Configure Wi-Fi and upload

Install the ESP32 board support package in Arduino IDE. From the project root in PowerShell, create local settings for the boards you use. Skip the second command if using only a webcam.

```powershell
Copy-Item .\firmware\SmartDrive_ESP32\secrets.example.h .\firmware\SmartDrive_ESP32\secrets.h
Copy-Item .\firmware\SmartDrive_ESP32S3\secrets.example.h .\firmware\SmartDrive_ESP32S3\secrets.h
```

Edit each local `secrets.h` with your Wi-Fi details. Keep the example headers unchanged. Use a trusted local network shared by the boards and laptop. The HTTP endpoints have no authentication.

Open each corresponding sketch, select the matching board and port, then upload. Keep the controller stationary for the initial 300 calibration samples. Read each IP address in Serial Monitor at **115200 baud**.

### 3. Open the dashboard

Visit `http://<controller-ip>/` in a browser. Check `http://<controller-ip>/api/status` for sensor and calibration state. The controller serves the HTML embedded in its sketch. Opening the HTML file directly cannot load live data because it fetches a relative API path. Keep the embedded HTML in sync when editing the standalone copy.

For a separate S3 preview, visit `http://<camera-ip>:81/stream`.

### 4. Start the vision client

Run these commands from the repository root on Windows. The first model load may download `yolov8n.pt`.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe .\computer_vision\SmartDrive_PythonVision.py --find-camera
```

Replace the sample camera index and controller IP below with your own. Use the main ESP32 address for `--esp`.

```powershell
.\.venv\Scripts\python.exe .\computer_vision\SmartDrive_PythonVision.py --camera 0 --esp http://192.168.1.10
```

Press **q** in the video window to quit. If verdicts time out, check camera availability, model startup and the controller status endpoint before testing again.

## Next improvements

Add direct MJPEG input, compare estimated speed with wheel measurements and evaluate false waivers using labelled recordings.
