"""
USB SERIAL YOLO AUTONOMOUS CAR - LAPTOP VERSION (COM20 FIX)
Simple USB cable connection: Laptop → Arduino
No Bluetooth, no Raspberry Pi needed!

Requirements:
- USB cable (Laptop to Arduino)
- USB Webcam (or built-in camera)
- YOLO model (yolov8n.pt)
"""

import serial
import serial.tools.list_ports
import numpy as np
import time
import cv2
from ultralytics import YOLO
import threading

# ============ YOLO MODEL ============
print("Loading YOLOv8 model...")
try:
    model = YOLO('yolov8n.pt')
    print("✓ YOLO model loaded!")
except:
    print("Downloading YOLOv8 model...")
    model = YOLO('yolov8n.pt')
    print("✓ YOLO model downloaded and loaded!")

# ============ WEBCAM ============
print("\nInitializing webcam...")
cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print(" ERROR: Cannot open webcam!")
    print("\nTroubleshooting:")
    print("   Check if webcam is connected")
    print("   Try different camera index:")
    print("     cap = cv2.VideoCapture(1)  # External webcam")
    print("   Check if another app is using the camera")
    exit()

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
print("✓ Webcam ready!")


# ============ ARDUINO USB AUTO-DETECTION (IMPROVED) ============
def find_arduino_port():
    """Automatically find Arduino USB port - IMPROVED VERSION"""
    ports = serial.tools.list_ports.comports()

    print("\n Searching for Arduino...")

    # PRIORITY 1: Check COM20 specifically (YOUR ARDUINO PORT)
    for port in ports:
        if 'COM20' in port.device:
            print(f"  ✓ Found Arduino on: {port.device} - {port.description}")
            return port.device

    # PRIORITY 2: Try common Arduino identifiers
    for port in ports:
        if any(keyword in port.description.upper() for keyword in
               ['ARDUINO', 'CH340', 'USB-SERIAL', 'UART']):
            print(f"  ✓ Found: {port.device} - {port.description}")
            return port.device

    # If not auto-detected, show all ports
    print("\n⚠ Arduino not auto-detected. Available ports:")
    if ports:
        for i, port in enumerate(ports):
            print(f"  [{i}] {port.device} - {port.description}")

        try:
            choice = input(f"\nSelect port [0-{len(ports) - 1}] or Enter to skip: ")
            if choice.strip():
                return ports[int(choice)].device
        except:
            pass

    return None


# ============ FORCE COM20 (MANUAL OVERRIDE) ============
# If auto-detection fails, force COM20
print("\n" + "=" * 70)
print("ARDUINO PORT CONFIGURATION")
print("=" * 70)
arduino_port = find_arduino_port()

if not arduino_port:
    print("\n Auto-detection failed. Trying COM20 (manual override)...")
    arduino_port = 'COM20'
    print(f"✓ Using: {arduino_port}")

# ============ CONNECT TO ARDUINO ============
arduino = None
if arduino_port:
    try:
        print(f"\n Connecting to {arduino_port}...")

        # IMPORTANT: Close Arduino IDE Serial Monitor first!
        arduino = serial.Serial(arduino_port, 9600, timeout=0.1)
        time.sleep(2)  # Wait for Arduino reset

        # Clear any startup messages
        time.sleep(0.5)
        arduino.flushInput()

        # Test connection
        arduino.write(b'P')
        time.sleep(0.1)
        if arduino.in_waiting:
            response = arduino.readline().decode().strip()
            if 'PONG' in response or 'READY' in response:
                print(f"✓ Arduino connected on {arduino_port}")
                print("✓ Connection verified!")
            else:
                print(f"✓ Arduino connected on {arduino_port}")
        else:
            print(f"✓ Arduino connected on {arduino_port}")
            print("  (No response - but connection OK)")

    except serial.SerialException as e:
        print(f" Connection failed: {e}")
        print("\n TROUBLESHOOTING:")
        print("   1. Close Arduino IDE Serial Monitor")
        print("   2. Close Arduino IDE completely")
        print("   3. Unplug and replug Arduino USB cable")
        print("   4. Check if another program is using the port")
        print("   5. Try running this script as Administrator")
        arduino = None
    except Exception as e:
        print(f" Connection failed: {e}")
        arduino = None
else:
    print("\n⚠ Running in SIMULATION mode (no Arduino)")
    print("  YOLO detection will work, but no motor control")

# ============ YOLO CLASSES ============
class_names = {
    0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 4: 'airplane', 5: 'bus',
    6: 'train', 7: 'truck', 8: 'boat', 15: 'cat', 16: 'dog', 39: 'bottle',
    41: 'cup', 56: 'chair', 57: 'couch', 60: 'dining table'
}

# Objects to avoid
OBSTACLE_CLASSES = {
    0: 'person', 2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck',
    15: 'cat', 16: 'dog', 39: 'bottle', 41: 'cup',
    56: 'chair', 57: 'couch', 60: 'dining table'
}

AVOIDANCE_CLASSES = list(OBSTACLE_CLASSES.keys())
CONFIDENCE_THRESHOLD = 0.5

# ============ GLOBALS ============
MANUAL_MODE = False
last_command = "S"
last_detected = "None"
last_conf = 0.0
current_speed = "NORMAL"
servo_angle = 90

detection_count = 0
frame_count = 0
fps = 0
last_fps_time = time.time()
start_time = time.time()

ultrasonic_running = True
ultrasonic_dist = 0

decision_state = "idle"
decision_start = 0


# ============ ULTRASONIC THREAD ============
def ultrasonic_reader():
    global ultrasonic_dist, ultrasonic_running
    while ultrasonic_running:
        if arduino:
            try:
                arduino.write(b'U')
                time.sleep(0.05)
                if arduino.in_waiting:
                    resp = arduino.readline().decode().strip()
                    if resp.startswith('DIST:'):
                        ultrasonic_dist = int(resp.split(':')[1])
            except:
                pass
        time.sleep(0.15)


# ============ DETECTION ============
def detect_objects(frame):
    global detection_count, last_detected, last_conf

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
                    last_conf = conf

                    if center_x < w // 3:
                        position = "left"
                    elif center_x > 2 * w // 3:
                        position = "right"
                    else:
                        position = "center"

    return detections, obstacle, position, closest


# ============ COMMAND ============
def send_command(cmd):
    global last_command, servo_angle

    if arduino:
        try:
            arduino.write(cmd.encode())
            last_command = cmd

            # Track servo
            if cmd == 'C':
                servo_angle = 90
            elif cmd == '<':
                servo_angle = max(0, servo_angle - 15)
            elif cmd == '>':
                servo_angle = min(180, servo_angle + 15)
            elif cmd == 'H':
                servo_angle = 0
            elif cmd == 'M':
                servo_angle = 180

            time.sleep(0.01)
        except Exception as e:
            print(f"Serial error: {e}")
    else:
        last_command = cmd


# ============ DECISION ============
def make_decision(obstacle, position, closest):
    global decision_state, decision_start

    if MANUAL_MODE:
        return "MANUAL MODE"

    t = time.time()

    if decision_state == "backing":
        if t - decision_start > 0.3:
            send_command('R')
            decision_state = "turning"
            decision_start = t
        return "⬅ BACKING"

    elif decision_state == "turning":
        if t - decision_start > 0.4:
            decision_state = "idle"
        return "↻ TURNING"

    elif decision_state == "idle":
        # Emergency ultrasonic
        if ultrasonic_dist > 0 and ultrasonic_dist < 18:
            send_command('S')
            send_command('B')
            decision_state = "backing"
            decision_start = t
            return f" EMERGENCY {ultrasonic_dist}cm"

        # YOLO avoidance
        if obstacle and closest:
            if closest['area'] > 15000:
                send_command('S')
                send_command('B')
                decision_state = "backing"
                decision_start = t
                return f" AVOID {closest['name']}"
            elif closest['area'] > 8000:
                cmd = 'R' if position == "left" else 'L'
                send_command(cmd)
                return f" TURN {position.upper()}"
            else:
                cmd = 'R' if position == "left" else 'L'
                send_command(cmd)
                return " SLIGHT TURN"
        else:
            send_command('F')
            return "⬆ FORWARD"

    return "IDLE"


# ============ DISPLAY ============
def draw_overlay(frame, dets, status):
    global fps, last_detected, last_conf, ultrasonic_dist
    global MANUAL_MODE, last_command, servo_angle, current_speed

    disp = frame.copy()
    h, w = disp.shape[:2]

    # Draw detections
    for det in dets:
        x1, y1, x2, y2 = det['bbox']
        color = (0, 0, 255) if det['cls'] in AVOIDANCE_CLASSES else (0, 255, 0)
        cv2.rectangle(disp, (x1, y1), (x2, y2), color, 2)

        label = f"{det['name']} {det['conf']:.2f}"
        (lw, lh), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(disp, (x1, y1 - lh - 4), (x1 + lw, y1), color, -1)
        cv2.putText(disp, label, (x1, y1 - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Info overlay
    cv2.rectangle(disp, (0, 0), (w, 130), (0, 0, 0), -1)

    mode_txt = "MANUAL" if MANUAL_MODE else "AUTO"
    mode_col = (0, 165, 255) if MANUAL_MODE else (0, 255, 0)
    cv2.putText(disp, f"MODE: {mode_txt}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, mode_col, 2)

    cmd_col = (0, 255, 0) if last_command == 'F' else (255, 255, 0) if last_command in 'LR' else (0, 0, 255)
    cv2.putText(disp, f"CMD: {last_command}", (10, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, cmd_col, 1)

    if last_detected != "None":
        cv2.putText(disp, f"OBJ: {last_detected} ({last_conf:.2f})", (10, 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

    if arduino:
        dist_col = (0, 255, 0) if ultrasonic_dist > 30 else (0, 165, 255) if ultrasonic_dist > 18 else (0, 0, 255)
        cv2.putText(disp, f"DIST: {ultrasonic_dist}cm", (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, dist_col, 1)
    else:
        cv2.putText(disp, "DIST: N/A (No Arduino)", (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)

    # Right side
    cv2.putText(disp, f"FPS: {fps:.0f}", (w - 110, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.putText(disp, f"DET: {len(dets)}", (w - 110, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(disp, f"CAM: {servo_angle}°", (w - 110, 75),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    cv2.putText(disp, f"SPD: {current_speed}", (w - 110, 100),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Connection status
    conn_txt = "USB" if arduino else "SIM"
    conn_col = (0, 255, 0) if arduino else (0, 0, 255)
    cv2.putText(disp, conn_txt, (w - 110, 125),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, conn_col, 2)

    # Status
    cv2.putText(disp, status[:40], (10, h - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    # Emergency indicator
    if ultrasonic_dist > 0 and ultrasonic_dist < 18:
        if int(time.time() * 3) % 2 == 0:
            cv2.rectangle(disp, (0, 130), (w - 1, h - 1), (0, 0, 255), 4)
            cv2.putText(disp, "!! EMERGENCY !!", (w // 2 - 90, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    return disp


# ============ MANUAL CONTROLS ============
def handle_manual(key):
    global current_speed

    if key == ord('w'):
        send_command('F')
        print("[MANUAL] Forward")
    elif key == ord('s'):
        send_command('S')
        print("[MANUAL] Stop")
    elif key == ord('a'):
        send_command('L')
        print("[MANUAL] Left")
    elif key == ord('d'):
        send_command('R')
        print("[MANUAL] Right")
    elif key == ord('x'):
        send_command('B')
        print("[MANUAL] Backward")
    elif key == ord('1'):
        send_command('Y')
        current_speed = "SLOW"
        print("[MANUAL] Speed: SLOW")
    elif key == ord('2'):
        send_command('N')
        current_speed = "NORMAL"
        print("[MANUAL] Speed: NORMAL")
    elif key == ord('3'):
        send_command('X')
        current_speed = "FAST"
        print("[MANUAL] Speed: FAST")
    elif key == ord('c'):
        send_command('C')
        print("[MANUAL] Camera center")
    elif key == ord(','):
        send_command('<')
        print(f"[MANUAL] Camera left → {servo_angle}°")
    elif key == ord('.'):
        send_command('>')
        print(f"[MANUAL] Camera right → {servo_angle}°")
    elif key == ord('h'):
        send_command('H')
        print("[MANUAL] Camera home (0°)")
    elif key == ord('k'):
        send_command('M')
        print("[MANUAL] Camera max (180°)")


# ============ MAIN ============
def main():
    global frame_count, fps, last_fps_time, MANUAL_MODE, ultrasonic_running

    print("\n" + "=" * 70)
    print(" " * 15 + " USB SERIAL AUTONOMOUS CAR ")
    print("=" * 70)
    print("Setup:")
    print(f"  {'✓' if arduino else '⚠'} Arduino: {arduino_port if arduino else 'Not connected'}")
    print("  ✓ Webcam: Ready")
    print("  ✓ YOLO: Loaded")
    print("=" * 70)
    print(f"\nAvoiding {len(AVOIDANCE_CLASSES)} object classes")
    print("=" * 70)
    print("\n CONTROLS:")
    print("  [m] MANUAL | [n] AUTO | [q] QUIT")
    print("\n  Manual Mode:")
    print("    w/a/s/d/x - Movement (x=backward)")
    print("    1/2/3 - Speed (Slow/Normal/Fast)")
    print("    c/,/./h/k - Camera (Center/Left/Right/Home/Max)")
    print("=" * 70 + "\n")

    if arduino:
        threading.Thread(target=ultrasonic_reader, daemon=True).start()
        send_command('C')
        time.sleep(0.5)
        print("[INFO] Ultrasonic thread started")

    print("\n[START] System running...\n")

    counter = 0
    status = "Starting..."

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print(" Frame capture failed")
                break

            frame_count += 1
            counter += 1

            # Detection
            dets, obs, pos, closest = detect_objects(frame)

            # Decision
            if not MANUAL_MODE and counter % 2 == 0:
                status = make_decision(obs, pos, closest)
            else:
                status = "MANUAL MODE" if MANUAL_MODE else status

            # Display
            disp = draw_overlay(frame, dets, status)

            # FPS
            t = time.time()
            if t - last_fps_time > 1.0:
                fps = frame_count / (t - last_fps_time)
                frame_count = 0
                last_fps_time = t

            cv2.imshow('USB Serial Autonomous Car', disp)

            # Keyboard
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break
            elif key == ord('m'):
                MANUAL_MODE = True
                send_command('S')
                print("\n[MODE]  MANUAL")
            elif key == ord('n'):
                MANUAL_MODE = False
                print("\n[MODE]  AUTO")
            elif MANUAL_MODE:
                handle_manual(key)

    except KeyboardInterrupt:
        print("\n\n[INFO] Keyboard interrupt")
    except Exception as e:
        print(f"\n[ERROR] {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\n[SHUTDOWN] Stopping...")
        ultrasonic_running = False
        time.sleep(0.2)

        if arduino:
            send_command('S')
            send_command('C')
            time.sleep(0.3)

        runtime = int(time.time() - start_time)
        print(f"\nStats:")
        print(f"  Runtime: {runtime}s")
        print(f"  FPS: {fps:.1f}")
        print(f"  Detections: {detection_count}")

        cap.release()
        cv2.destroyAllWindows()
        if arduino:
            arduino.close()

        print("\n System stopped\n")


if __name__ == "__main__":
    main()