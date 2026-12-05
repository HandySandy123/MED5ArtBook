"""
Stream a phone camera (IP Webcam app on Android) to an Arduino Uno + ILI9225.

Install once:   pip install opencv-python pyserial numpy
Run:            python stream_to_uno.py

1. On the phone, install "IP Webcam", tap "Start server", note the address
   it shows (e.g. http://192.168.1.50:8080). Phone and PC must be on the same Wi-Fi.
2. Set PHONE_URL and SERIAL_PORT below.
3. Press q in the preview window to quit.

A background thread keeps reading the phone stream the whole time and holds
only the newest frame. That stops the phone from dropping the connection when
the Arduino is slower than the camera, and it keeps the picture current.
"""

import sys
import threading
import time

import cv2
import numpy as np
import serial

PHONE_URL = "http://10.0.0.91:8080/video"   # change to your phone's address
SERIAL_PORT = "COM5"                            # change to your Uno's port
BAUD = 500000                                   # must match the sketch

W, H = 88, 110          # must match the sketch (screen is 176x220, shown 2x)
HEADER = 0xA5


class LatestFrame:
    """Reads the camera in the background and keeps only the newest frame."""

    def __init__(self, url):
        self.url = url
        self.cap = cv2.VideoCapture(url)
        if not self.cap.isOpened():
            sys.exit("Could not open the phone stream. Check PHONE_URL and Wi-Fi.")
        self.frame = None
        self.count = 0
        self.lock = threading.Lock()
        self.running = True
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.running:
            ok, f = self.cap.read()
            if not ok:
                print("Camera stream interrupted, reconnecting...")
                self.cap.release()
                time.sleep(1.0)
                self.cap = cv2.VideoCapture(self.url)
                continue
            with self.lock:
                self.frame = f
                self.count += 1

    def get(self):
        with self.lock:
            return self.frame, self.count

    def stop(self):
        self.running = False


def to_rgb565_bytes(frame_bgr):
    """Center-crop to 4:5 portrait, resize, convert to big-endian RGB565 rows."""
    h, w = frame_bgr.shape[:2]
    target_ratio = W / H
    if w / h > target_ratio:                 # too wide: crop sides
        new_w = int(h * target_ratio)
        x0 = (w - new_w) // 2
        frame_bgr = frame_bgr[:, x0:x0 + new_w]
    else:                                    # too tall: crop top/bottom
        new_h = int(w / target_ratio)
        y0 = (h - new_h) // 2
        frame_bgr = frame_bgr[y0:y0 + new_h, :]

    small = cv2.resize(frame_bgr, (W, H), interpolation=cv2.INTER_AREA)
    rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB).astype(np.uint16)
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    c = ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
    hi = (c >> 8).astype(np.uint8)
    lo = (c & 0xFF).astype(np.uint8)
    out = np.empty((H, W * 2), dtype=np.uint8)
    out[:, 0::2] = hi
    out[:, 1::2] = lo
    return small, out


def wait_for(ser, char, timeout):
    end = time.time() + timeout
    while time.time() < end:
        if ser.read(1) == char:
            return True
    return False


def main():
    camera = LatestFrame(PHONE_URL)

    ser = serial.Serial(SERIAL_PORT, BAUD, timeout=0.5)
    time.sleep(2.0)                      # Uno resets when the port opens
    if not wait_for(ser, b"R", 5):
        print("No 'R' from the Uno; continuing anyway.")
    ser.reset_input_buffer()

    sent, t0 = 0, time.time()
    last_count = -1
    last_new = time.time()

    while True:
        frame, count = camera.get()
        if frame is None or count == last_count:
            if time.time() - last_new > 5:
                print("No new frames from the phone for 5 seconds.")
                last_new = time.time()
            time.sleep(0.005)
            if cv2.waitKey(1) & 0xFF == ord("q"):
                break
            continue
        last_count = count
        last_new = time.time()

        preview, rows = to_rgb565_bytes(frame)
        complete = True
        for y in range(H):
            ser.write(bytes([HEADER, y]) + rows[y].tobytes())
            if not wait_for(ser, b"K", 1.0):
                print(f"Timeout waiting for the Uno at row {y}")
                ser.reset_input_buffer()
                complete = False
                break

        if complete:
            sent += 1
            print(f"frame {sent} sent (camera frame {count}), "
                  f"{sent / (time.time() - t0):.2f} fps")

        cv2.imshow("sent to Arduino (q to quit)", cv2.resize(preview, (W * 3, H * 3)))
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

    camera.stop()
    ser.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
