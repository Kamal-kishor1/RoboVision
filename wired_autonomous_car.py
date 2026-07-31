"""
WIRELESS AUTONOMOUS CAR - BLUETOOTH VERSION
Laptop → Bluetooth → Arduino
No USB cable needed!
"""

import serial
import serial.tools.list_ports
import numpy as np
import time
import cv2
from ultralytics import YOLO
import threading

# ============ YOLO MODEL ============
print("Loading YOLOv8...")
model = YOLO('yolov8n.pt')
print(" YOLO loaded!")

# ============ WEBCAM ============
print("Initializing webcam...")
cap = cv2.VideoCapture(0)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
print(" Webcam ready!")


# ============ BLUETOOTH CONNECTION ============
def find_bluetooth_arduino():
    """Find Bluetooth HC-05/HC-06 module"""
    ports = serial.tools.list_ports.comports()

    print("\n Available ports:")
    for i, port in enumerate(ports):
        print(f"  [{i}] {port.device} - {port.description}")
        # HC-05 usually shows as "HC-05" or "Bluetooth"
        if 'HC-05' in port.description or 'Bluetooth' in port.description:
            print(f"     Detected HC-05!")
            return port.device

    if ports:
        choice = input(f"\nSelect Bluetooth port [0-{len(ports) - 1}]: ")
        return ports[int(choice)].device

    return None


print("\n Searching for Bluetooth module...")
bt_port = find_bluetooth_arduino()

arduino = None
if bt_port:
    try:
        # Bluetooth usually at 9600 or 38400 baud
        arduino = serial.Serial(bt_port, 9600, timeout=0.1)
        time.sleep(5)
        print(f" Bluetooth connected on {bt_port}")
    except Exception as e:
        print(f" Connection failed: {e}")
        print("\n Try pairing Bluetooth first:")
        print("   Windows: Settings → Bluetooth → Add device")
        print("   Mac: System Preferences → Bluetooth")
        print("   Default PIN: 1234 or 0000")
        arduino = None
else:
    print(" No Bluetooth detected. Running in simulation.")

# ============ YOLO CLASSES ============
class_names = {
    0: 'person', 2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck',
    15: 'cat', 16: 'dog', 39: 'bottle', 41: 'cup', 56: 'chair',
    57: 'couch', 60: 'dining table'
}

AVOIDANCE_CLASSES = [0, 2, 3, 5, 7, 15, 16, 39, 41, 56, 57, 60]
CONFIDENCE_THRESHOLD = 0.5

# ============ GLOBALS ============
MANUAL_MODE = False
last_command = "S"
last_detected = "None"
fps = 0
frame_count = 0
last_fps_time = time.time()
detection_count = 0
decision_state = "idle"
decision_start_time = 0

# ============ ULTRASONIC THREAD ============
ultrasonic_running = True
ultrasonic_dist = 0


def ultrasonic_reader():
    global ultrasonic_dist, ultrasonic_running
    while ultrasonic_running:
        if arduino:
            try:
                arduino.write(b'U')
                time.sleep(0.03)
                if arduino.in_waiting:
                    resp = arduino.readline().decode().strip()
                    if resp.startswith('DIST:'):
                        ultrasonic_dist = int(resp.split(':')[1])
            except:
                pass
        time.sleep(0.1)


# ============ DETECTION ============
def detect_objects(frame):
    global detection_count, last_detected

    results = model(frame, stream=True, verbose=False)
    detections = []
    obstacle = False
    position = "none"
    closest = None
    max_area = 0

    h, w = frame.shape[:2]

    for r in results:
        for box in r.boxes:
            x1, y1, x2, y2 = map(int, box.xyxy[0])
            conf = float(box.conf[0])
            cls = int(box.cls[0])

            if conf < CONFIDENCE_THRESHOLD:
                continue

            area = (x2 - x1) * (y2 - y1)
            center_x = (x1 + x2) // 2

            det = {
                'bbox': (x1, y1, x2, y2),
                'conf': conf,
                'cls': cls,
                'name': class_names.get(cls, 'unknown'),
                'area': area
            }
            detections.append(det)

            if cls in AVOIDANCE_CLASSES:
                obstacle = True
                detection_count += 1

                if area > max_area:
                    max_area = area
                    closest = det
                    last_detected = det['name']

                    if center_x < w // 3:
                        position = "left"
                    elif center_x > 2 * w // 3:
                        position = "right"
                    else:
                        position = "center"

    return detections, obstacle, position, closest


# ============ COMMAND ============
def send_command(cmd):
    global last_command
    if arduino:
        try:
            arduino.write(cmd.encode())
            last_command = cmd
            time.sleep(0.01)
        except Exception as e:
            print(f"BT Error: {e}")
    else:
        last_command = cmd


# ============ DECISION ============
def make_decision(obstacle, position, closest):
    global decision_state, decision_start_time

    if MANUAL_MODE:
        return "MANUAL"

    t = time.time()

    if decision_state == "backing":
        if t - decision_start_time > 0.3:
            send_command('R')
            decision_state = "turning"
            decision_start_time = t
        return " BACKING"

    elif decision_state == "turning":
        if t - decision_start_time > 0.4:
            decision_state = "idle"
        return " TURNING"

    elif decision_state == "idle":
        if ultrasonic_dist > 0 and ultrasonic_dist < 18:
            send_command('S')
            send_command('B')
            decision_state = "backing"
            decision_start_time = t
            return " EMERGENCY"

        if obstacle and closest:
            if closest['area'] > 15000:
                send_command('S')
                send_command('B')
                decision_state = "backing"
                decision_start_time = t
                return f" AVOID {closest['name']}"
            elif closest['area'] > 8000:
                send_command('R' if position == "left" else 'L')
                return f" TURN"
            else:
                send_command('R' if position == "left" else 'L')
                return " SLIGHT TURN"
        else:
            send_command('F')
            return " FORWARD"

    return "IDLE"


# ============ DISPLAY ============
def draw_overlay(frame, dets, status):
    global fps, last_detected, ultrasonic_dist, MANUAL_MODE, last_command

    disp = frame.copy()
    h, w = disp.shape[:2]

    # Draw detections
    for det in dets:
        x1, y1, x2, y2 = det['bbox']
        color = (0, 0, 255) if det['cls'] in AVOIDANCE_CLASSES else (0, 255, 0)
        cv2.rectangle(disp, (x1, y1), (x2, y2), color, 2)
        label = f"{det['name']} {det['conf']:.2f}"
        cv2.putText(disp, label, (x1, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    # Info overlay
    cv2.rectangle(disp, (0, 0), (w, 100), (0, 0, 0), -1)

    mode_txt = "MANUAL" if MANUAL_MODE else "AUTO"
    mode_col = (0, 165, 255) if MANUAL_MODE else (0, 255, 0)
    cv2.putText(disp, f"MODE: {mode_txt}", (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, mode_col, 2)
    cv2.putText(disp, f"CMD: {last_command}", (10, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    cv2.putText(disp, f"OBJ: {last_detected}", (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

    if arduino:
        cv2.putText(disp, f"DIST: {ultrasonic_dist}cm", (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)

    cv2.putText(disp, f"FPS: {fps:.0f}", (w - 100, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.putText(disp, f"DETS: {len(dets)}", (w - 100, 45), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(disp, f"BT: {'ON' if arduino else 'OFF'}", (w - 100, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (0, 255, 0) if arduino else (0, 0, 255), 1)

    cv2.putText(disp, status, (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    return disp


# ============ MANUAL CONTROLS ============
def handle_manual(key):
    if key == ord('w'):
        send_command('F')
    elif key == ord('s'):
        send_command('S')
    elif key == ord('a'):
        send_command('L')
    elif key == ord('d'):
        send_command('R')
    elif key == ord('x'):
        send_command('B')
    elif key == ord('c'):
        send_command('C')


# ============ MAIN ============
def main():
    global frame_count, fps, last_fps_time, MANUAL_MODE, ultrasonic_running

    print("\n" + "=" * 60)
    print(" " * 10 + " BLUETOOTH WIRELESS CAR ")
    print("=" * 60)
    print(f"Connection: {' Bluetooth' if arduino else ' Simulation'}")
    print("=" * 60)
    print("\nControls:")
    print("  [m] MANUAL | [n] AUTO | [q] QUIT")
    print("  w/a/s/d - Move | x - Back | c - Center")
    print("=" * 60 + "\n")

    if arduino:
        threading.Thread(target=ultrasonic_reader, daemon=True).start()
        send_command('C')
        time.sleep(0.5)

    counter = 0
    status = "Starting..."

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                break

            frame_count += 1
            counter += 1

            dets, obs, pos, closest = detect_objects(frame)

            if not MANUAL_MODE and counter % 2 == 0:
                status = make_decision(obs, pos, closest)
            else:
                status = "MANUAL MODE" if MANUAL_MODE else status

            disp = draw_overlay(frame, dets, status)

            t = time.time()
            if t - last_fps_time > 1.0:
                fps = frame_count / (t - last_fps_time)
                frame_count = 0
                last_fps_time = t

            cv2.imshow('Bluetooth Wireless Car', disp)

            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break
            elif key == ord('m'):
                MANUAL_MODE = True
                send_command('S')
            elif key == ord('n'):
                MANUAL_MODE = False
            elif MANUAL_MODE:
                handle_manual(key)

    except KeyboardInterrupt:
        print("\n\nStopping...")
    finally:
        ultrasonic_running = False
        if arduino:
            send_command('S')
            send_command('C')
        cap.release()
        cv2.destroyAllWindows()
        if arduino:
            arduino.close()
        print("\n Stopped\n")


if __name__ == "__main__":
    main()