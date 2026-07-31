"""
USB SERIAL YOLO AUTONOMOUS CAR - FINAL VERSION
 Real-time object detection with YOLO
 Intelligent obstacle avoidance (AUTO mode)
 Manual control override
 10Hz ultrasonic background polling
 18cm emergency stop (hardware + software)
 Smooth servo motion
 30 FPS camera operation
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
    exit()

cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)
print("✓ Webcam ready!")


# ============ ARDUINO CONNECTION ============
def find_arduino_port():
    """Find Arduino on COM20 or auto-detect"""
    ports = serial.tools.list_ports.comports()
    print("\n Searching for Arduino...")

    # Priority: COM20
    for port in ports:
        if 'COM29' in port.device:
            print(f"  ✓ Found: {port.device}")
            return port.device

    # Fallback: Auto-detect
    for port in ports:
        if any(kw in port.description.upper() for kw in ['ARDUINO', 'CH340', 'USB-SERIAL']):
            print(f"  ✓ Found: {port.device}")
            return port.device

    return None


arduino_port = find_arduino_port()
arduino = None

if arduino_port:
    try:
        print(f" Connecting to {arduino_port}...")
        arduino = serial.Serial(arduino_port, 9600, timeout=0.1)
        time.sleep(2)
        arduino.flushInput()

        # Test connection
        arduino.write(b'P')
        time.sleep(0.1)
        print(f"✓ Arduino connected on {arduino_port}")
    except Exception as e:
        print(f" Connection failed: {e}")
        print(" Close Arduino IDE Serial Monitor and try again")
        arduino = None

# ============ DETECTION CLASSES ============
# All COCO classes for display
class_names = {
    0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 5: 'bus',
    7: 'truck', 15: 'cat', 16: 'dog', 39: 'bottle', 41: 'cup',
    56: 'chair', 57: 'couch', 60: 'dining table'
}

# Objects that trigger avoidance behavior
AVOIDANCE_CLASSES = {
    0: 'person',
    2: 'car',
    3: 'motorcycle',
    5: 'bus',
    7: 'truck',
    15: 'cat',
    16: 'dog',
    39: 'bottle',
    41: 'cup',
    56: 'chair',
    57: 'couch',
    60: 'dining table'
}

CONFIDENCE_THRESHOLD = 0.5

# ============ GLOBAL STATE ============
MANUAL_MODE = False
AUTO_MODE = True  # Default mode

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
ultrasonic_dist = 999

# Decision state machine
decision_state = "idle"
decision_start = 0
avoidance_timer = 0


# ============ ULTRASONIC BACKGROUND THREAD (10Hz) ============
def ultrasonic_reader():
    """Background thread: reads distance @ 10Hz"""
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
        time.sleep(0.1)  # 10Hz polling


# ============ YOLO DETECTION WITH AVOIDANCE ============
def detect_and_classify(frame):
    """
    Detect objects and classify as obstacles
    Returns: (all_detections, obstacle_detected, obstacle_position, closest_obstacle)
    """
    global detection_count, last_detected, last_conf

    results = model(frame, stream=True, verbose=False)
    all_detections = []
    obstacle_detected = False
    obstacle_position = "none"
    closest_obstacle = None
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

            detection = {
                'bbox': (x1, y1, x2, y2),
                'conf': conf,
                'cls': cls,
                'name': class_names.get(cls, f'class_{cls}'),
                'area': area,
                'center_x': center_x
            }
            all_detections.append(detection)

            # Check if this is an avoidance class
            if cls in AVOIDANCE_CLASSES:
                obstacle_detected = True
                detection_count += 1

                # Find closest (largest area) obstacle
                if area > max_area:
                    max_area = area
                    closest_obstacle = detection
                    last_detected = detection['name']
                    last_conf = conf

                    # Determine position relative to camera
                    if center_x < w // 3:
                        obstacle_position = "left"
                    elif center_x > 2 * w // 3:
                        obstacle_position = "right"
                    else:
                        obstacle_position = "center"

    return all_detections, obstacle_detected, obstacle_position, closest_obstacle


# ============ COMMAND SENDING ============
def send_command(cmd):
    """Send command to Arduino with servo tracking"""
    global last_command, servo_angle

    if arduino:
        try:
            arduino.write(cmd.encode())
            last_command = cmd

            # Track servo position for display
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


# ============ INTELLIGENT AVOIDANCE DECISION ============
def make_avoidance_decision(obstacle_detected, obstacle_position, closest_obstacle):
    """
    Intelligent obstacle avoidance with state machine
    - Emergency: ultrasonic < 18cm
    - Large obstacle (area > 15000): Stop and backup
    - Medium obstacle (area > 8000): Sharp turn
    - Small obstacle (area < 8000): Slight turn
    - No obstacle: Move forward
    """
    global decision_state, decision_start, avoidance_timer

    if MANUAL_MODE:
        return "MANUAL MODE"

    current_time = time.time()

    # ============ STATE: BACKING UP ============
    if decision_state == "backing":
        if current_time - decision_start > 0.5:  # Backup for 500ms
            send_command('S')  # Stop first
            time.sleep(0.1)

            # Decide turn direction based on obstacle position
            if obstacle_position == "left":
                send_command('R')  # Turn right if obstacle on left
            elif obstacle_position == "right":
                send_command('L')  # Turn left if obstacle on right
            else:
                send_command('R')  # Default: turn right

            decision_state = "turning"
            decision_start = current_time
        return f"⬅ BACKING UP"

    # ============ STATE: TURNING ============
    elif decision_state == "turning":
        if current_time - decision_start > 0.6:  # Turn for 600ms
            send_command('S')
            decision_state = "idle"
        return f"↻ TURNING AWAY"

    # ============ STATE: IDLE (DECISION MAKING) ============
    elif decision_state == "idle":

        #  PRIORITY 1: Ultrasonic Emergency (< 18cm)
        if ultrasonic_dist > 0 and ultrasonic_dist < 18:
            send_command('S')
            time.sleep(0.05)
            send_command('B')
            decision_state = "backing"
            decision_start = current_time
            return f" EMERGENCY STOP {ultrasonic_dist}cm"

        #  PRIORITY 2: Large Obstacle Detected (YOLO)
        if obstacle_detected and closest_obstacle:
            area = closest_obstacle['area']

            # Very close: Stop and backup
            if area > 15000:
                send_command('S')
                time.sleep(0.05)
                send_command('B')
                decision_state = "backing"
                decision_start = current_time
                return f" AVOID {closest_obstacle['name']} (CLOSE)"

            # Medium distance: Sharp turn
            elif area > 8000:
                if obstacle_position == "left":
                    send_command('R')
                    return f"↪ TURN RIGHT (obstacle left)"
                elif obstacle_position == "right":
                    send_command('L')
                    return f"↩ TURN LEFT (obstacle right)"
                else:
                    send_command('R')
                    return f"↪ TURN RIGHT (obstacle center)"

            # Far distance: Slight turn
            else:
                if obstacle_position == "left":
                    send_command('R')
                    return f"⤴ SLIGHT RIGHT"
                elif obstacle_position == "right":
                    send_command('L')
                    return f"⤵ SLIGHT LEFT"
                else:
                    send_command('F')
                    return f"⬆ FORWARD (far obstacle)"

        #  PRIORITY 3: No obstacles - Move forward
        else:
            send_command('F')
            return "⬆ FORWARD (clear)"

    return "IDLE"


# ============ VISUAL OVERLAY ============
def draw_overlay(frame, detections, status):
    """Draw detection boxes and info overlay"""
    global fps, last_detected, last_conf, ultrasonic_dist
    global MANUAL_MODE, AUTO_MODE, last_command, servo_angle, current_speed

    display = frame.copy()
    h, w = display.shape[:2]

    # Draw detection boxes
    for det in detections:
        x1, y1, x2, y2 = det['bbox']

        # Red for avoidance classes, green for others
        is_obstacle = det['cls'] in AVOIDANCE_CLASSES
        color = (0, 0, 255) if is_obstacle else (0, 255, 0)
        thickness = 3 if is_obstacle else 2

        cv2.rectangle(display, (x1, y1), (x2, y2), color, thickness)

        # Label
        label = f"{det['name']} {det['conf']:.2f}"
        if is_obstacle:
            label += " [AVOID]"

        (lw, lh), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(display, (x1, y1 - lh - 4), (x1 + lw, y1), color, -1)
        cv2.putText(display, label, (x1, y1 - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Info panel (top)
    cv2.rectangle(display, (0, 0), (w, 130), (0, 0, 0), -1)

    # Mode
    if MANUAL_MODE:
        mode_txt = "MANUAL"
        mode_col = (0, 165, 255)
    else:
        mode_txt = "AUTO"
        mode_col = (0, 255, 0)

    cv2.putText(display, f"MODE: {mode_txt}", (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, mode_col, 2)

    # Last command
    cmd_col = (0, 255, 0) if last_command == 'F' else \
        (255, 255, 0) if last_command in 'LR' else \
            (0, 0, 255)
    cv2.putText(display, f"CMD: {last_command}", (10, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, cmd_col, 1)

    # Last detected obstacle
    if last_detected != "None":
        cv2.putText(display, f"OBSTACLE: {last_detected} ({last_conf:.2f})", (10, 75),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2)

    # Ultrasonic distance
    if arduino:
        dist_col = (0, 255, 0) if ultrasonic_dist > 30 else \
            (255, 165, 0) if ultrasonic_dist > 18 else \
                (0, 0, 255)
        cv2.putText(display, f"DIST: {ultrasonic_dist}cm", (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, dist_col, 1)
    else:
        cv2.putText(display, "DIST: N/A", (10, 100),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (128, 128, 128), 1)

    # Right side info
    cv2.putText(display, f"FPS: {fps:.0f}", (w - 110, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.putText(display, f"DETECT: {len(detections)}", (w - 130, 50),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(display, f"SERVO: {servo_angle}°", (w - 130, 75),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    cv2.putText(display, f"SPEED: {current_speed}", (w - 140, 100),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Connection status
    conn = "USB" if arduino else "SIM"
    conn_col = (0, 255, 0) if arduino else (0, 0, 255)
    cv2.putText(display, conn, (w - 110, 125),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, conn_col, 2)

    # Status message (bottom)
    cv2.putText(display, status[:50], (10, h - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    # Emergency warning (flashing)
    if ultrasonic_dist > 0 and ultrasonic_dist < 18:
        if int(time.time() * 3) % 2 == 0:
            cv2.rectangle(display, (0, 130), (w - 1, h - 1), (0, 0, 255), 4)
            cv2.putText(display, "!! EMERGENCY !!", (w // 2 - 100, h // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)

    return display


# ============ MANUAL CONTROLS ============
def handle_manual_control(key):
    """Handle keyboard input for manual mode"""
    global current_speed, MANUAL_MODE, AUTO_MODE

    if key == ord('w'):
        send_command('F')
        print("[MANUAL] ⬆ Forward")
    elif key == ord('s'):
        send_command('S')
        print("[MANUAL] ⏹ Stop")
    elif key == ord('a'):
        send_command('L')
        print("[MANUAL] ⬅ Left")
    elif key == ord('d'):
        send_command('R')
        print("[MANUAL] ➡ Right")
    elif key == ord('x'):
        send_command('B')
        print("[MANUAL] ⬇ Backward")

    # Speed control
    elif key == ord('1'):
        send_command('Y')
        current_speed = "SLOW"
        print("[MANUAL]  Speed: SLOW")
    elif key == ord('2'):
        send_command('N')
        current_speed = "NORMAL"
        print("[MANUAL]  Speed: NORMAL")
    elif key == ord('3'):
        send_command('X')
        current_speed = "FAST"
        print("[MANUAL]  Speed: FAST")

    # Camera control
    elif key == ord('c'):
        send_command('C')
        print(f"[MANUAL]  Camera center (90°)")
    elif key == ord(','):
        send_command('<')
        print(f"[MANUAL]  Camera left ({servo_angle}°)")
    elif key == ord('.'):
        send_command('>')
        print(f"[MANUAL]  Camera right ({servo_angle}°)")
    elif key == ord('h'):
        send_command('H')
        print(f"[MANUAL]  Camera home (0°)")
    elif key == ord('k'):
        send_command('M')
        print(f"[MANUAL]  Camera max (180°)")


# ============ MAIN LOOP ============
def main():
    global frame_count, fps, last_fps_time, MANUAL_MODE, AUTO_MODE
    global ultrasonic_running, decision_state

    print("\n" + "=" * 70)
    print(" " * 15 + " USB AUTONOMOUS CAR - FINAL ")
    print("=" * 70)
    print("Status:")
    print(f"  {'✓' if arduino else '⚠'} Arduino: {arduino_port if arduino else 'Not connected'}")
    print("  ✓ Webcam: Ready")
    print("  ✓ YOLO: Loaded")
    print(f"  ✓ Avoidance Classes: {len(AVOIDANCE_CLASSES)}")
    print("=" * 70)
    print("\n CONTROLS:")
    print("  [n] AUTO MODE | [m] MANUAL MODE | [q] QUIT")
    print("\n  Manual Controls:")
    print("    Movement: w/a/s/d/x (forward/left/stop/right/backward)")
    print("    Speed: 1/2/3 (slow/normal/fast)")
    print("    Camera: c/,/./h/k (center/left/right/home/max)")
    print("=" * 70 + "\n")

    # Start ultrasonic thread
    if arduino:
        threading.Thread(target=ultrasonic_reader, daemon=True).start()
        send_command('C')  # Center camera
        time.sleep(0.5)
        print("[INFO] ✓ Ultrasonic thread started (10Hz)")

    print("\n[START]  System running...\n")

    frame_counter = 0
    status = "Initializing..."

    try:
        while True:
            ret, frame = cap.read()
            if not ret:
                print(" Frame capture failed")
                break

            frame_count += 1
            frame_counter += 1

            # YOLO detection
            detections, obstacle_detected, obstacle_pos, closest = detect_and_classify(frame)

            # Decision making (AUTO mode only)
            if AUTO_MODE and not MANUAL_MODE:
                if frame_counter % 2 == 0:  # Decision every 2 frames (15Hz @ 30 FPS)
                    status = make_avoidance_decision(obstacle_detected, obstacle_pos, closest)
            else:
                status = "MANUAL MODE - Use WASDX keys"

            # Draw overlay
            display = draw_overlay(frame, detections, status)

            # Calculate FPS
            current_time = time.time()
            if current_time - last_fps_time > 1.0:
                fps = frame_count / (current_time - last_fps_time)
                frame_count = 0
                last_fps_time = current_time

            # Show window
            cv2.imshow('USB Autonomous Car', display)

            # Keyboard input
            key = cv2.waitKey(1) & 0xFF

            if key == ord('q'):
                break
            elif key == ord('n'):
                AUTO_MODE = True
                MANUAL_MODE = False
                decision_state = "idle"
                print("\n[MODE]  AUTO MODE ACTIVATED")
            elif key == ord('m'):
                MANUAL_MODE = True
                AUTO_MODE = False
                send_command('S')  # Stop when switching to manual
                decision_state = "idle"
                print("\n[MODE]  MANUAL MODE ACTIVATED")
            elif MANUAL_MODE:
                handle_manual_control(key)

    except KeyboardInterrupt:
        print("\n\n[INFO]  Keyboard interrupt")
    except Exception as e:
        print(f"\n[ERROR]  {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\n[SHUTDOWN]  Stopping system...")
        ultrasonic_running = False
        time.sleep(0.2)

        if arduino:
            send_command('S')  # Stop motors
            send_command('C')  # Center camera
            time.sleep(0.3)
            arduino.close()

        runtime = int(time.time() - start_time)
        print(f"\n Final Statistics:")
        print(f"  Runtime: {runtime}s")
        print(f"  Avg FPS: {fps:.1f}")
        print(f"  Total Detections: {detection_count}")

        cap.release()
        cv2.destroyAllWindows()
        print("\n✓ System stopped safely\n")


if __name__ == "__main__":
    main()