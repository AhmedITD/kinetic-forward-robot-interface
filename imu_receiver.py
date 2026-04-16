from __future__ import annotations

import json
import math
import threading
import time
from dataclasses import dataclass


@dataclass
class ImuOrientation:
    # radians
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    updated_at_s: float = 0.0


class ImuReceiver:
    """
    Reads newline-delimited JSON from an ESP32+MPU6050 over serial.

    Expected messages:
      {"type":"imu","ms":123,"ax":...,"ay":...,"az":...,"gx":...,"gy":...,"gz":...}

    Provides a lightweight complementary filter to compute roll/pitch/yaw.
    """

    def __init__(self, port: str, baud: int = 115200, alpha: float = 0.98):
        self.port = port
        self.baud = baud
        self.alpha = float(alpha)

        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._lock = threading.Lock()
        self._ori = ImuOrientation()

        self._last_t: float | None = None

    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(target=self._run, name="ImuReceiver", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        self._thread = None

    def get_orientation(self) -> ImuOrientation:
        with self._lock:
            return ImuOrientation(
                roll=self._ori.roll,
                pitch=self._ori.pitch,
                yaw=self._ori.yaw,
                updated_at_s=self._ori.updated_at_s,
            )

    def _run(self):
        try:
            import serial  # type: ignore
        except Exception as e:  # noqa: BLE001
            raise RuntimeError("pyserial is required. Install with: pip install pyserial") from e

        try:
            ser = serial.Serial(self.port, self.baud, timeout=0.25)
        except Exception:
            return

        with ser:
            while not self._stop.is_set():
                try:
                    line = ser.readline()
                    if not line:
                        continue
                    msg = json.loads(line.decode("utf-8", errors="ignore").strip())
                except Exception:
                    continue

                if msg.get("type") != "imu":
                    continue

                ax = float(msg.get("ax", 0.0))
                ay = float(msg.get("ay", 0.0))
                az = float(msg.get("az", 0.0))
                gx = float(msg.get("gx", 0.0))
                gy = float(msg.get("gy", 0.0))
                gz = float(msg.get("gz", 0.0))

                # MPU6050 defaults: accel in LSB/g (16384 at +/-2g), gyro in LSB/(deg/s) (131 at +/-250dps)
                ax_g = ax / 16384.0
                ay_g = ay / 16384.0
                az_g = az / 16384.0

                gx_dps = gx / 131.0
                gy_dps = gy / 131.0
                gz_dps = gz / 131.0

                now = time.time()
                if self._last_t is None:
                    self._last_t = now
                    continue
                dt = now - self._last_t
                self._last_t = now

                # Accel-only roll/pitch
                # roll: rotation around X axis, pitch: around Y axis (using right-handed approximation)
                accel_roll = math.atan2(ay_g, az_g if abs(az_g) > 1e-8 else 1e-8)
                accel_pitch = math.atan2(-ax_g, math.sqrt(ay_g * ay_g + az_g * az_g))

                with self._lock:
                    # Integrate gyro (deg/s -> rad/s)
                    self._ori.roll += math.radians(gx_dps) * dt
                    self._ori.pitch += math.radians(gy_dps) * dt
                    self._ori.yaw += math.radians(gz_dps) * dt

                    # Complementary correction with accelerometer
                    a = self.alpha
                    self._ori.roll = a * self._ori.roll + (1.0 - a) * accel_roll
                    self._ori.pitch = a * self._ori.pitch + (1.0 - a) * accel_pitch
                    self._ori.updated_at_s = now

