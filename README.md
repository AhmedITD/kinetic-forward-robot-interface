## Hand → Panda + ESP32 + MPU6050 (IMU)

This project:
- Tracks your **hand** with MediaPipe.
- Maps it to simple joint angles.
- Drives a **Franka Panda** simulation (PyBullet).
- Optionally uses an **ESP32 + MPU6050** IMU to control the Panda **wrist** joints for smoother/more stable motion.

### What you get
- **Camera window**: hand landmarks + end-effector text.
- **PyBullet window**: Panda arm follows your hand.
- **IMU (optional)**: ESP32+MPU6050 controls Panda wrist joints (4–6).

### Files
- **App**: `main.py`
- **Panda sim**: `panda_simulation.py`
- **ESP32 firmware**: `esp32_mpu6050/esp32_mpu6050.ino`
- **IMU serial reader**: `imu_receiver.py`

### ESP32 + MPU6050 wiring
Typical wiring (check your board labels):
- **MPU6050 VCC** → 3.3V (most MPU6050 breakout boards work on 3.3V; some accept 5V but 3.3V is safest for ESP32)
- **MPU6050 GND** → GND
- **MPU6050 SDA** → ESP32 SDA (often GPIO 21)
- **MPU6050 SCL** → ESP32 SCL (often GPIO 22)

If your breakout has these pins, leave them as-is:
- **AD0**: LOW (address `0x68`)
- **INT**: not used

### Install (Windows) — recommended setup
This project runs best using **Miniforge (Conda)** on Windows because `pybullet` often fails to install via `pip`.

#### 1) Install Miniforge
If you don’t have it yet:

```powershell
winget install -e --id CondaForge.Miniforge3 --source winget
```

Close and reopen PowerShell after installation.

#### 2) Create the `panda311` environment
This installs a prebuilt `pybullet` and other dependencies.

```powershell
& "$env:USERPROFILE\miniforge3\Scripts\conda.exe" create -y -n panda311 -c conda-forge python=3.11 pybullet opencv numpy scikit-learn pip
```

#### 3) Install MediaPipe (via pip inside conda env)
`mediapipe` is installed with pip inside the conda env:

```powershell
& "$env:USERPROFILE\miniforge3\Scripts\conda.exe" run -n panda311 python -m pip install mediapipe
```

### Flash the ESP32
#### Arduino IDE steps
- Install **Arduino IDE**
- Install ESP32 boards (Arduino IDE → Boards Manager → search **ESP32** → install **esp32 by Espressif Systems**)
- Open `esp32_mpu6050/esp32_mpu6050.ino`
- Select:
  - **Board**: your ESP32 board
  - **Port**: the COM port for your ESP32
- Upload

#### Verify output
Open Serial Monitor at **115200**. You should see lines like:

```json
{"type":"imu","ms":1234,"ax":...,"ay":...,"az":...,"gx":...,"gy":...,"gz":...}
```

### Find the ESP32 COM port (Windows)
Option A:
- Device Manager → **Ports (COM & LPT)** → look for your ESP32 (example: `COM5`)

Option B (PowerShell):

```powershell
[System.IO.Ports.SerialPort]::GetPortNames()
```

### Run (no IMU)
From PowerShell:

```powershell
cd C:\Users\ASUS\Desktop\project
& "$env:USERPROFILE\miniforge3\Scripts\conda.exe" run -n panda311 python main.py
```

### Enable IMU input
Install `pyserial`, set the COM port, then run.

```powershell
cd C:\Users\ASUS\Desktop\project
& "$env:USERPROFILE\miniforge3\Scripts\conda.exe" run -n panda311 python -m pip install pyserial
$env:IMU_PORT="COM5"
& "$env:USERPROFILE\miniforge3\Scripts\conda.exe" run -n panda311 python main.py
```

Press `q` to quit.

### Troubleshooting
- **Camera shows “Can’t read from camera”**
  - Close other apps using the webcam (Windows Camera, Discord, browser tabs, etc.)
  - Try a different USB port / reconnect the camera
- **IMU doesn’t show in the overlay**
  - Make sure `IMU_PORT` matches your ESP32 COM port
  - Confirm Serial Monitor shows JSON lines at 115200
  - Ensure SDA/SCL wiring is correct and the MPU6050 has power
- **Panda window opens then closes immediately**
  - That usually means the camera loop exited. Fix the camera first, then rerun.

### Notes / calibration
- The IMU mapping is a **basic** roll/pitch/yaw estimate. If your axes feel “swapped” or reversed, tell me your physical mounting orientation of the MPU6050 and I’ll adjust the axis mapping.

