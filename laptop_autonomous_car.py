"""
YOLO AUTONOMOUS CAR - LAPTOP VERSION
Camera: USB Webcam (built-in or external)
Arduino: Connected via USB
Features:
- YOLOv8 real-time object detection
- Automatic obstacle avoidance
- Manual control with keyboard
- Smooth servo control
- 25-30 FPS performance
"""

import serial
import serial.tools.list_ports
import numpy as np
import time
import cv2
from ultralytics import YOLO
import threading

# ============ YOLO MODEL INITIALIZATION ============
print("Loading YOLOv8 model...")
try:
    # Try to load from current directory first
    model = YOLO('yolov8n.pt')
    print(" YOLO model loaded!")
except:
    print("Downloading YOLOv8 model (first time only)...")
    model = YOLO('yolov8n.pt')  # Will auto-download
    print(" YOLO model loaded!")

# ============ WEBCAM INITIALIZATION ============
print("\nInitializing webcam...")
cap = cv2.VideoCapture(0)  # 0 = default webcam

# Set resolution (adjust if needed)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
cap.set(cv2.CAP_PROP_FPS, 30)

if not cap.isOpened():
    print(" ERROR: Cannot open webcam!")
    print("Try changing camera index:")
    print("  cap = cv2.VideoCapture(0)  # Built-in webcam")
    print("  cap = cv2.VideoCapture(1)  # External USB webcam")
    exit()

print(" Webcam ready!")


# ============ ARDUINO AUTO-DETECTION ============
def find_arduino():
    """Automatically find Arduino port"""
    ports = serial.tools.list_ports.comports()

    for port in ports:
        # Check for Arduino keywords
        if 'Arduino' in port.description or 'CH340' in port.description or 'USB-SERIAL' in port.description:
            return port.device

    # If not found, list all available ports
    print("\n Arduino not auto-detected. Available ports:")
    for i, port in enumerate(ports):
        print(f"  [{i}] {port.device} - {port.description}")

    if ports:
        choice = input(f"\nEnter port number [0-{len(ports) - 1}] or press Enter to skip: ")
        if choice.strip():
            return ports[int(choice)].device

    return None


print("\nSearching for Arduino...")
arduino_port = find_arduino()

arduino = None
if arduino_port:
    try:
        arduino = serial.Serial(arduino_port, 9600, timeout=0.1)
        time.sleep(2)
        print(f" Arduino connected on {arduino_port}")
    except Exception as e:
        print(f" Failed to connect: {e}")
        arduino = None
else:
    print(" Running in simulation mode (no Arduino)")

# ============ YOLO CLASS NAMES ============
class_names = {
    0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 4: 'airplane', 5: 'bus', 6: 'train',
    7: 'truck', 8: 'boat', 9: 'traffic light', 10: 'fire hydrant', 11: 'stop sign',
    12: 'parking meter', 13: 'bench', 14: 'bird', 15: 'cat', 16: 'dog', 17: 'horse', 18: 'sheep',
    19: 'cow', 20: 'elephant', 21: 'bear', 22: 'zebra', 23: 'giraffe', 24: 'backpack',
    25: 'umbrella', 26: 'handbag', 27: 'tie', 28: 'suitcase', 29: 'frisbee', 30: 'skis',
    31: 'snowboard', 32: 'sports ball', 33: 'kite', 34: 'baseball bat', 35: 'baseball glove',
    36: 'skateboard', 37: 'surfboard', 38: 'tennis racket', 39: 'bottle', 40: 'wine glass',
    41: 'cup', 42: 'fork', 43: 'knife', 44: 'spoon', 45: 'bowl', 46: 'banana', 47: 'apple',
    48: 'sandwich', 49: 'orange', 50: 'broccoli', 51: 'carrot', 52: 'hot dog', 53: 'pizza',
    54: 'donut', 55: 'cake', 56: 'chair', 57: 'couch', 58: 'potted plant', 59: 'bed',
    60: 'dining table', 61: 'toilet', 62: 'tv', 63: 'laptop', 64: 'mouse', 65: 'remote',
    66: 'keyboard', 67: 'cell phone', 68: 'microwave', 69: 'oven', 70: 'toaster', 71: 'sink',
    72: 'refrigerator', 73: 'book', 74: 'clock', 75: 'vase', 76: 'scissors', 77: 'teddy bear',
    78: 'hair drier', 79: 'toothbrush'
}

# ============ OBSTACLE CLASSES (Objects to avoid) ============
OBSTACLE_CLASSES = {
    0: 'person',  # Avoid people
    2: 'car',  # Avoid cars
    3: 'motorcycle',
    5: 'bus',
    7: 'truck',
    15: 'cat',  # Avoid pets
    16: 'dog',
    56: 'chair',  # Avoid furniture
    57: 'couch',
    60: 'dining table',
    41: 'cup',  # Avoid small objects
    39: 'bottle'
}

AVOIDANCE_CLASSES = list(OBSTACLE_CLASSES.keys())

# ============ GLOBAL VARIABLES ============
MANUAL_MODE = False
last_command = "S"
last_detected_class = "None"
last_detected_conf = 0.0
current_speed_level = "NORMAL"
servo_angle_display = 90

detection_count = 0
frame_count = 0
fps = 0
last_fps_time = time.time()
start_time = time.time()

# Confidence threshold
CONFIDENCE_THRESHOLD = 0.5

# Threading
ultrasonic_thread_running = True
ultrasonic_distance_cache = 0

# Decision timing
decision_state = "idle"
decision_start_time = 0


def ultrasonic_reader_thread():
    """Background thread for continuous ultrasonic reading"""
    global ultrasonic_distance_cache, ultrasonic_thread_running

    while ultrasonic_thread_running:
        if arduino:
            try:
                arduino.write(b'U')
                time.sleep(0.03)
                if arduino.in_waiting:
                    response = arduino.readline().decode().strip()
                    if response.startswith('DIST:'):
                        ultrasonic_distance_cache = int(response.split(':')[1])
            except:
                pass
        time.sleep(0.1)


def detect_objects_yolo(frame):
    """YOLO object detection"""
    global detection_count, last_detected_class, last_detected_conf

    # Run YOLO detection
    results = model(frame, stream=True, verbose=False)

    detections = []
    obstacle_detected = False
    obstacle_position = "none"
    closest_obstacle = None
    largest_area = 0

    height, width = frame.shape[:2]

    for r in results:
        boxes = r.boxes
        for box in boxes:
            x1, y1, x2, y2 = box.xyxy[0]
            x1, y1, x2, y2 = int(x1), int(y1), int(x2), int(y2)

            conf = float(box.conf[0])
            cls_id = int(box.cls[0])

            if conf < CONFIDENCE_THRESHOLD:
                continue

            box_center_x = (x1 + x2) // 2
            box_center_y = (y1 + y2) // 2
            box_area = (x2 - x1) * (y2 - y1)

            detection = {
                'bbox': (x1, y1, x2, y2),
                'center': (box_center_x, box_center_y),
                'conf': conf,
                'cls_id': cls_id,
                'cls_name': class_names.get(cls_id, 'unknown'),
                'area': box_area
            }
            detections.append(detection)

            if cls_id in AVOIDANCE_CLASSES:
                obstacle_detected = True
                detection_count += 1

                if box_area > largest_area:
                    largest_area = box_area
                    closest_obstacle = detection
                    last_detected_class = class_names.get(cls_id, 'unknown')
                    last_detected_conf = conf

                    if box_center_x < width // 3:
                        obstacle_position = "left"
                    elif box_center_x > 2 * width // 3:
                        obstacle_position = "right"
                    else:
                        obstacle_position = "center"

    return detections, obstacle_detected, obstacle_position, closest_obstacle


def send_command(command):
    """Send command to Arduino"""
    global last_command, servo_angle_display

    if arduino:
        try:
            arduino.write(command.encode())
            last_command = command

            if command == 'C':
                servo_angle_display = 90
            elif command == '<':
                servo_angle_display = max(0, servo_angle_display - 15)
            elif command == '>':
                servo_angle_display = min(180, servo_angle_display + 15)
            elif command == 'H':
                servo_angle_display = 0
            elif command == 'M':
                servo_angle_display = 180

            time.sleep(0.01)

        except Exception as e:
            print(f"Serial error: {e}")
    else:
        # Simulation mode - just update variables
        last_command = command
        print(f"[SIM] Command: {command}")


def smart_servo_look(obstacle_position):
    """Smart camera positioning"""
    if obstacle_position == "left":
        send_command('>')
    elif obstacle_position == "right":
        send_command('<')
    elif obstacle_position == "center":
        send_command('C')


def make_decision_nonblocking(obstacle_detected, obstacle_position, closest_obstacle):
    """Non-blocking decision-making"""
    global decision_state, decision_start_time, last_detected_class

    if MANUAL_MODE:
        decision_state = "idle"
        return "MANUAL MODE"

    current_time = time.time()
    ultrasonic_dist = ultrasonic_distance_cache

    if decision_state == "backing":
        if current_time - decision_start_time > 0.3:
            send_command('R')
            decision_state = "turning"
            decision_start_time = current_time
        return f" BACKING ({last_detected_class})"

    elif decision_state == "turning":
        if current_time - decision_start_time > 0.4:
            decision_state = "idle"
        return f" TURNING (avoiding {last_detected_class})"

    elif decision_state == "idle":

        if ultrasonic_dist > 0 and ultrasonic_dist < 18:
            send_command('S')
            send_command('B')
            decision_state = "backing"
            decision_start_time = current_time
            send_command('C')
            return f" EMERGENCY - {ultrasonic_dist}cm"

        if obstacle_detected and closest_obstacle:
            smart_servo_look(obstacle_position)

            obj_name = closest_obstacle['cls_name']
            obj_conf = closest_obstacle['conf']

            if closest_obstacle['area'] > 15000:
                send_command('S')
                send_command('B')
                decision_state = "backing"
                decision_start_time = current_time
                return f" AVOID {obj_name} ({obj_conf:.2f}) - CLOSE"

            elif closest_obstacle['area'] > 8000:
                if obstacle_position == "left":
                    send_command('R')
                elif obstacle_position == "right":
                    send_command('L')
                else:
                    send_command('R')
                return f" TURN away from {obj_name} ({obj_conf:.2f})"

            else:
                if obstacle_position == "left":
                    send_command('R')
                elif obstacle_position == "right":
                    send_command('L')
                return f" SLIGHT TURN (detected {obj_name})"

        else:
            send_command('F')
            return " FORWARD - PATH CLEAR"

    return "IDLE"


def draw_detections_overlay(frame, detections, status_text):
    """Draw YOLO detections and info overlay"""
    global fps, current_speed_level, MANUAL_MODE
    global ultrasonic_distance_cache, servo_angle_display, decision_state
    global last_detected_class, last_detected_conf

    display = frame.copy()
    height, width = display.shape[:2]

    # Draw YOLO detections
    for det in detections:
        x1, y1, x2, y2 = det['bbox']
        conf = det['conf']
        cls_name = det['cls_name']
        cls_id = det['cls_id']

        color = (0, 0, 255) if cls_id in AVOIDANCE_CLASSES else (0, 255, 0)

        cv2.rectangle(display, (x1, y1), (x2, y2), color, 2)

        label = f"{cls_name} {conf:.2f}"
        label_size, _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(display, (x1, y1 - label_size[1] - 4),
                      (x1 + label_size[0], y1), color, -1)
        cv2.putText(display, label, (x1, y1 - 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)

    # Info overlay
    cv2.rectangle(display, (0, 0), (width, 120), (0, 0, 0), -1)

    mode_text = "MANUAL" if MANUAL_MODE else "AUTO"
    mode_color = (0, 165, 255) if MANUAL_MODE else (0, 255, 0)
    cv2.putText(display, f"MODE: {mode_text}", (10, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, mode_color, 2)

    cmd_color = (0, 255, 0) if last_command == 'F' else (255, 255, 0) if last_command in ['L', 'R'] else (0, 0, 255)
    cv2.putText(display, f"CMD: {last_command}", (10, 45),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, cmd_color, 1)

    if last_detected_class != "None":
        cv2.putText(display, f"DETECTED: {last_detected_class} ({last_detected_conf:.2f})",
                    (10, 70), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

    if arduino:
        cv2.putText(display, f"DIST: {ultrasonic_distance_cache}cm",
                    (10, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    cv2.putText(display, f"FPS: {fps:.0f}", (width - 100, 20),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    cv2.putText(display, f"DETECTIONS: {len(detections)}", (width - 180, 45),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    cv2.putText(display, status_text, (10, height - 10),
                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)

    if ultrasonic_distance_cache > 0 and ultrasonic_distance_cache < 18:
        if int(time.time() * 3) % 2 == 0:
            cv2.rectangle(display, (0, 120), (width - 1, height - 1), (0, 0, 255), 3)
            cv2.putText(display, "!! EMERGENCY !!", (width // 2 - 80, height // 2),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)

    return display


def handle_manual_controls(key):
    """Handle manual mode controls"""
    global current_speed_level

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
    elif key == ord('1'):
        send_command('Y')
        current_speed_level = "SLOW"
    elif key == ord('2'):
        send_command('N')
        current_speed_level = "NORMAL"
    elif key == ord('3'):
        send_command('X')
        current_speed_level = "FAST"
    elif key == ord('c'):
        send_command('C')
    elif key == ord(','):
        send_command('<')
    elif key == ord('.'):
        send_command('>')
    elif key == ord('h'):
        send_command('H')
    elif key == ord('k'):
        send_command('M')


def main():
    """Main loop"""
    global frame_count, MANUAL_MODE, fps, last_fps_time, ultrasonic_thread_running

    print("\n" + "=" * 70)
    print(" " * 15 + " LAPTOP-BASED AUTONOMOUS CAR ")
    print("=" * 70)
    print("Setup:")
    print("  ✓ YOLOv8 object detection")
    print("  ✓ USB Webcam")
    print(f"  {'✓' if arduino else '⚠'} Arduino connected" if arduino else "   No Arduino (simulation mode)")
    print("=" * 70)
    print(f"\nAvoiding {len(AVOIDANCE_CLASSES)} classes:")
    for cls_id in list(OBSTACLE_CLASSES.keys())[:6]:
        print(f"  • {OBSTACLE_CLASSES[cls_id]}")
    print("=" * 70)
    print("\n CONTROLS:")
    print("  [m] - MANUAL mode  |  [n] - AUTO mode  |  [q] - QUIT")
    print("\n  Manual Mode:")
    print("    w/a/s/d - Move  |  x - Backward")
    print("    1/2/3 - Speed   |  c/,/. - Camera")
    print("=" * 70 + "\n")

    if arduino:
        ultrasonic_thread = threading.Thread(target=ultrasonic_reader_thread, daemon=True)
        ultrasonic_thread.start()
        send_command('C')
        time.sleep(0.5)

    process_counter = 0
    status = "Initializing..."

    try:
        print("[START] System running...\n")

        while True:
            ret, frame = cap.read()
            if not ret:
                print(" Failed to capture frame")
                break

            frame_count += 1
            process_counter += 1

            # YOLO detection
            detections, obstacle_detected, obstacle_position, closest_obstacle = detect_objects_yolo(frame)

            # Decision-making
            if not MANUAL_MODE:
                if process_counter % 2 == 0:
                    status = make_decision_nonblocking(obstacle_detected, obstacle_position, closest_obstacle)
            else:
                status = "MANUAL MODE - USER CONTROL"

            # Draw overlay
            display_frame = draw_detections_overlay(frame, detections, status)

            # FPS
            current_time = time.time()
            if current_time - last_fps_time > 1.0:
                fps = frame_count / (current_time - last_fps_time)
                frame_count = 0
                last_fps_time = current_time

            # Display
            cv2.imshow('YOLO Autonomous Car - Laptop', display_frame)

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
                handle_manual_controls(key)
            elif key == ord('c') and not MANUAL_MODE:
                send_command('C')

    except KeyboardInterrupt:
        print("\n\n[INFO] Keyboard interrupt")
    except Exception as e:
        print(f"\n[ERROR] {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("\n[SHUTDOWN] Stopping...")
        ultrasonic_thread_running = False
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

        print("\n[INFO] System stopped\n")


if __name__ == "__main__":
    main()