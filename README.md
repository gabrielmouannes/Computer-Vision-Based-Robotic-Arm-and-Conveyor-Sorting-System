# 🤖 Computer Vision-Based Robotic Arm & Conveyor Sorting System

![Python](https://img.shields.io/badge/Python-3776AB?style=flat&logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-5C3EE8?style=flat&logo=opencv&logoColor=white)
![Raspberry Pi](https://img.shields.io/badge/Raspberry_Pi_5-A22846?style=flat&logo=raspberrypi&logoColor=white)
![SolidWorks](https://img.shields.io/badge/SolidWorks-E31837?style=flat)
![3D Printing](https://img.shields.io/badge/Manufacturing-3D_Printing-orange)

## 📌 Project Overview

An autonomous sorting system integrating **computer vision, robotics, embedded systems, and mechanical design**.

A Raspberry Pi 5 processes camera images in real time to detect, classify, and locate objects on a conveyor. A servo-driven robotic arm automatically picks and sorts the objects according to their color.

The system was designed, manufactured, programmed, and experimentally tested as part of **Mechatronics System Design I at the Lebanese American University (LAU)**.

---


<p align="center">
  <img src="https://raw.githubusercontent.com/gabrielmouannes/gabrielmouannes/main/robotic-sorting-demo.gif" width="650" alt="Robotic Sorting Demonstration">
</p>


## ⚙️ Mechanical Design

All custom mechanical components were designed in **SolidWorks and 3D-printed in PLA**.

### Conveyor

- Custom 24 cm conveyor frame with integrated motor housing.
- Driven roller with a D-shaped bore matching the motor shaft.
- Idler roller with integrated bearing seats.
- Custom shafts and 8 × 16 × 5 mm ball bearings.
- Black rubber belt providing friction and visual contrast.
- N20 12 V geared DC motor.

A crowned roller profile was introduced during testing to resolve lateral belt drifting.

### Robotic Arm

The arm incorporates four MG90S servo-actuated mechanisms: base, shoulder, elbow, and gripper.

The robotic arm's mechanical design was based on the following open-source model, adapted for integration into our sorting system:

**Reference:** [Robotic Arm with a Base for Components – Printables](https://www.printables.com/model/1596575-robotic-arm-with-a-base-for-components)

The mechanical assembly includes:

- Fixed base and rotating turret.
- Arm links and servo mounting structures.
- Gripper support plate.
- Meshed gears and gripping fingers.
- Electronics enclosures.

The geared gripper uses a single servo to open and close both fingers symmetrically.

The referenced model served as the basis for the robotic arm only. The conveyor design, computer vision algorithms, control software, electronics integration, and overall system synchronization were developed as part of our project.

---

## 🔌 Hardware & Electronics

| Component | Function |
|---|---|
| Raspberry Pi 5 | Central controller |
| Raspberry Pi Camera | Computer vision and position feedback |
| 4 × MG90S servos | Robotic arm actuation |
| N20 12 V DC motor | Conveyor actuation |
| L298N | Motor direction and PWM speed control |
| External 5 V and 12 V supplies | Actuator power |

The Raspberry Pi handles image processing, decision-making, motor control, and system synchronization without requiring an additional microcontroller.

---

## 🏗️ System Architecture

```mermaid
flowchart TD
    A[Camera] --> B[Raspberry Pi 5]
    B --> C[OpenCV Processing]
    C --> D[Color and Position Detection]
    D --> E[Control Logic]
    E --> F[L298N Motor Driver]
    E --> G[Servo Control]
    F --> H[Conveyor]
    G --> I[Robotic Arm]
    H -->|Visual Feedback| A
    I -->|Software Feedback| E
    I --> J[Sorted Objects]
```

---

## 👁️ Computer Vision

The vision pipeline was implemented using **Python, OpenCV, NumPy, and Picamera2**.

1. Capture and preprocess camera frames.
2. Convert images to HSV color space.
3. Identify the conveyor using dark-region segmentation and convex hull detection.
4. Segment red, green, and blue objects using HSV masks.
5. Apply morphological operations and geometric contour filtering.
6. Reject objects outside the conveyor.
7. Calculate object centroids using image moments.

$$
c_x = \frac{M_{10}}{M_{00}}
$$

The camera provides object presence, classification, and position feedback, eliminating the need for additional proximity sensors.

---

## 🔄 Operating Principle

The conveyor transports detected objects toward a calibrated picking window.

Once an object's centroid enters the window, the conveyor stops. After three consecutive stable detections, the robotic arm executes the picking sequence.

```mermaid
flowchart TD
    A[Detect Object] --> B[Advance Conveyor]
    B --> C{Object in Pick Window?}
    C -->|No| B
    C -->|Yes| D[Stop Conveyor]
    D --> E[Validate Detection]
    E --> F[Pick Object]
    F --> G[Place According to Color]
    G --> H[Release Object]
    H --> I[Return Arm]
    I --> A
```

### Color-Based Sorting

| Color | Base Placement Angle |
|---|---:|
| Red | 100° |
| Green | 150° |
| Blue | 180° |

### Motion Control

Cosine interpolation generates smooth, speed-limited servo trajectories, providing gradual acceleration and deceleration.

$$
k(t)=\frac{1-\cos(\pi t)}{2}
$$

$$
\theta(t)=\theta_i+(\theta_f-\theta_i)k(t)
$$

### System Synchronization

Python multithreading coordinates computer vision, conveyor operation, robotic arm movements, and live monitoring.

The `arm_busy` event prevents conveyor movement during picking and placement. It is cleared after the commanded release, allowing the next object to advance while the arm returns to its initial position.

---

## 💻 Software Implementation

| Function | Purpose |
|---|---|
| `find_belt()` | Conveyor segmentation |
| `check_brick()` | Geometric object validation |
| `detect()` | Color classification and localization |
| `camera_loop()` | Vision processing and conveyor control |
| `move_to()` | Smooth servo motion |
| `arm_loop()` | Autonomous pick-and-place sequence |
| `Handler` | Live browser-based monitoring |

An integrated HTTP server streams the annotated camera feed, object contours, centroids, segmentation masks, and conveyor status.

---

## 🛠️ Engineering Challenges

- **Belt drifting:** Resolved using a crowned roller.
- **False detections:** Reduced through geometric filtering and conveyor segmentation.
- **Positioning inconsistency:** Addressed using image moments instead of proximity sensors.
- **Servo jitter:** Mitigated through reduced processing load and speed-limited motion.
- **Sequential delays:** Reduced by overlapping conveyor operation with arm return.

---

## 📂 Source Code & Documentation

- [Python Source Code](full_arm_2.py)
- [Full Technical Report](technical-report.pdf)

The report includes detailed CAD illustrations, electrical connections, design evaluations, control algorithms, engineering diagrams, and experimental analysis.

---

## 🎥 Hardware Demonstration

A demonstration video of the physical prototype performing real-time object detection, conveyor positioning, robotic manipulation, and autonomous color-based sorting is uploaded directly to this repository.

**[Watch Hardware Demonstration](hardware-demo.mp4)**

---

**Developed as a team project at the Lebanese American University (LAU) — Fall 2026.**
