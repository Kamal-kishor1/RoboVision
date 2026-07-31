# RoboVision: YOLO-Powered Autonomous Car

![Front View of RoboVision](./Images/robo_5.jpeg)

## Project Overview
RoboVision is an intelligent, autonomous vehicle system designed for a 4th-year, 7th-semester engineering project. The system offers highly flexible deployment, utilizing either a **laptop or an on-board Raspberry Pi 4** to perform heavy computational tasks—specifically running the YOLOv8 object detection model—while communicating with an Arduino to execute physical hardware commands[cite: 8]. The vehicle is capable of real-time object detection, intelligent obstacle avoidance, and manual override controls, operating seamlessly over a USB serial connection, wirelessly via Bluetooth, or fully autonomously on the edge using the Raspberry Pi and a Pi Camera module[cite: 9, 10, 12].

---

## Hardware Prototype Gallery

The physical build of the RoboVision car incorporates a custom acrylic chassis housing the microcontrollers, motor drivers, sensors, an articulating camera mount, and the dual-compute setup (Arduino + Raspberry Pi).

![Top-Down View](./Images/robo_1.jpeg)
*Top-down view displaying the Arduino UNO, Raspberry Pi 4, L298N motor driver, and power distribution.*

![Side Profile](./Images/robo_2.jpeg)
*Side profile highlighting the 4-wheel drive system, chassis layout, and main power switch.*

![Front Angle View](./Images/robo_3.jpeg)
![Front Angle View 2](./Images/robo_4.jpeg)
*Front angles showcasing the HC-SR04 ultrasonic sensor and the servo-mounted Raspberry Pi Camera module for dynamic field-of-view adjustments.*

---

## Key Features
*   **Edge Computing & Flexible Processing:** Run the computer vision stack off-board using a Laptop, or fully on-board using the Raspberry Pi 4 for a completely untethered autonomous experience.
*   **Real-Time Object Detection:** Utilizes the YOLOv8n model via a USB webcam or Raspberry Pi Camera to detect and classify objects in real-time[cite: 8, 9].
*   **Intelligent Obstacle Avoidance:** The system evaluates the bounding box area of detected objects to make dynamic driving decisions, such as slight turns for distant objects, sharp turns for medium-distance objects, and backing up for close obstacles[cite: 9].
*   **Hardware Safety Override:** An independent 10Hz background polling thread monitors an ultrasonic sensor, triggering an immediate emergency stop and backup maneuver if an obstacle is detected within 18cm[cite: 9, 13].
*   **Smooth Camera Panning:** Features non-blocking, smooth servo motion (1° steps every 15ms) to pan the camera left, right, or center without interrupting motor control[cite: 13].
*   **Multiple Communication Modes:** Supports direct Laptop/Pi-to-Arduino communication via USB cable or wireless operation using an HC-05/HC-06 Bluetooth module[cite: 12, 15].
*   **Selective Avoidance:** The autonomous logic is programmed to specifically avoid 12 classes of obstacles, including people, cars, pets, and furniture, while ignoring safe objects[cite: 12].

---

## Hardware Architecture & Wiring

The vehicle's hardware is managed by an Arduino, which receives string commands from the Python backend (hosted on the Laptop or Raspberry Pi) to drive the motors and servo[cite: 13, 14].

| Component | Arduino Pin (USB Config) | Arduino Pin (Bluetooth Config) |
| :--- | :--- | :--- |
| **L298N ENA (Left Speed)** | Pin 5 (PWM)[cite: 13] | Pin 5 (PWM)[cite: 15] |
| **L298N IN1 & IN2 (Left Dir)** | Pins 8 & 9[cite: 13] | Pins 8 & 9[cite: 15] |
| **L298N ENB (Right Speed)** | Pin 6 (PWM)[cite: 13] | Pin 6 (PWM)[cite: 15] |
| **L298N IN3 & IN4 (Right Dir)**| Pins 10 & 11[cite: 13] | Pins 10 & 11[cite: 15] |
| **HC-SR04 TRIG** | Pin 12[cite: 13] | Pin 2[cite: 15] |
| **HC-SR04 ECHO** | Pin 13[cite: 13] | Pin 3[cite: 15] |
| **Camera Servo Signal** | Pin 4[cite: 13] | Pin 4[cite: 15] |
| **HC-05 Bluetooth (TX/RX)** | N/A (Uses USB)[cite: 14] | Pins 0 (RX) & 1 (TX)[cite: 15] |
| **Raspberry Pi 4** | Connected to Arduino via USB | N/A |
| **Raspberry Pi Camera** | Connected to Pi via CSI Ribbon | N/A |

---

## Software Stack
*   **Computer Vision:** Python, OpenCV (`cv2`), and Ultralytics YOLOv8 running on Linux (Laptop) or Raspberry Pi OS[cite: 8].
*   **Communication:** `pyserial` for establishing the serial interface between the host computer (Laptop/Pi) and the microcontroller[cite: 8, 10].
*   **Firmware:** C++ (Arduino IDE) utilizing the standard `<Servo.h>` library[cite: 13].

---

## Keyboard Controls (Manual Mode)
The system can be toggled into a Manual Mode for direct user control over the vehicle[cite: 8]. 
*   **Mode Toggles:** Press **[m]** for Manual Mode, **[n]** for Auto Mode, and **[q]** to Quit[cite: 8].
*   **Movement:** **[w]** (Forward), **[a]** (Left), **[s]** (Stop), **[d]** (Right), and **[x]** (Backward)[cite: 8].
*   **Speed Levels:** **[1]** (Slow - 150 PWM), **[2]** (Normal - 200 PWM), and **[3]** (Fast - 255 PWM)[cite: 8, 14].
*   **Camera Servo:** **[c]** (Center to 90°), **[,]** (Pan Left), **[.]** (Pan Right), **[h]** (Home to 0°), and **[k]** (Max to 180°)[cite: 8, 14].

---

## Testing & Deployment Workflow

To ensure the hardware is functioning correctly before letting the YOLO AI take full control, follow a phased testing approach:

1.  **Component Verification:** First test all the components separately (e.g., motor drivers, ultrasonic sensor, servo) to ensure proper wiring and functionality. Then use the gateway and sensor code to check the project communication.
2.  **Dependency Installation:** Ensure you have the required Python libraries installed on your Laptop or Raspberry Pi by running `pip install opencv-python ultralytics pyserial` in your terminal.
3.  **Model Download:** The script will automatically download the `yolov8n.pt` weights on its first run if they are not present in the directory[cite: 8].
4.  **Launch USB/Pi Version:** Flash the USB Arduino code (`usb_arduino.ino` or `usb_update_arduino.ino`), connect your Laptop or Raspberry Pi via USB, and run the Python script (`usb_updated_code.py` or `laptop_autonomous_car.py`)[cite: 8, 9, 11, 14]. *If using the Pi, you can SSH into it and run the script headlessly or via VNC.*
5.  **Launch Bluetooth Version (Optional):** Remove the HC-05 module's RX/TX pins, flash the Bluetooth Arduino code (`autonomous_bluetooth.ino`), reconnect the pins, pair the module to your laptop, and run the Python Bluetooth script (`wired_autonomous_car.py`)[cite: 10, 15].
