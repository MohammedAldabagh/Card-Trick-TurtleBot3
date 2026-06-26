# TurtleBot3 Card Orientation Detection ("Magic Trick")

A markerless computer-vision system that lets a **TurtleBot3 Burger** running **ROS 2 Humble**
autonomously work out **which one of five playing cards a human secretly rotated 180°** — using
only the robot's onboard camera and wheel encoders. No GPS, no map, no markers on the cards.

> **Course:** Autonomous Systems · Master of Digital Technologies · Ostfalia University of Applied Sciences
> **Group 16**

🎥 **Demo:** see [`card_trick_demo.mp4`](card_trick_demo.mp4) in this repository.
📄 **Full technical report:** [`Documentation.pdf`](Documentation.pdf).

---

## How the trick works

The robot performs the whole routine on its own; the only human action is rotating one card.

1. **Pass 1 — Memorise.** The robot drives along the line of five cards. At each card it turns
   90° to face it, photographs it, turns back, and advances to the next card.
2. **Wait — Human intervention.** The robot stops and waits. The operator rotates **one** card
   180° and presses **ENTER**.
3. **Turn around.** The robot rotates 180° in place and stabilises.
4. **Pass 2 — Re-check.** It drives back along the line, photographing every card again.
5. **Decide.** It compares the before/after image of each card and announces which one moved.

The cards are standard playing cards (~18 cm × 11.5 cm) laid flat on a dark, near-black floor for
strong contrast. Card spacing and start distance are tunable parameters.

---

## Why it's interesting

Detecting *what changed* in a scene without GPS, a map, or markers is a core problem in
autonomous robotics. This project solves a constrained instance of it on cheap embedded hardware:

- **End-to-end autonomy** — both passes run with no human input beyond the single secret rotation.
- **Sub-degree turning** — a two-stage turn controller holds every 90°/180° turn to within ~1°,
  which keeps the perspective warps clean.
- **Robust card detection** — HSV white masking + a brightness sanity check + a "lowest contour
  wins" rule reliably finds white cards on a dark floor and ignores walls/reflections.
- **Perspective correction** — every card is flattened to a head-on view before comparison.
- **Lighting-invariant matching** — zero-mean Normalized Cross-Correlation (NCC) compares card
  *structure*, not brightness, so shadows don't fool it.
- **Graceful failure handling** — garbage/missing detections are excluded, and a sanity rule still
  recovers the answer when a single card fails to be captured.
- **Build-free** — the whole solution is one Python file you run with `python3`; no `colcon` build.

---

## Repository contents

| File | Description |
|------|-------------|
| `card_trick.py` | The complete solution — a single ROS 2 node (17 functions) implementing navigation, card detection, and rotation comparison. All tunable parameters are grouped at the top. |
| `Documentation.pdf` | Full technical documentation: architecture, methodology, testing, limitations, future work. |
| `card_trick_demo.mp4` | Compressed video of the robot performing the trick. |

---

## How it works (pipeline)

**Navigation (no SLAM, odometry only)**
- *Linear motion:* dead-reckoning at 0.08 m/s, stopping when odometry reports the target distance.
- *Turning:* two-speed yaw control — 0.50 rad/s when far from target, slowing to 0.15 rad/s within
  15°, stopping within 1°. This avoids the overshoot of a simple on/off controller.

**Card detection**
1. Discard the top 50% of each frame (cards are always on the floor, in the lower half).
2. Convert BGR → HSV and mask white pixels (`V ≥ 160`, `S ≤ 60`).
3. Morphological close (5×5) to seal gaps, then filter contours by area and aspect ratio.
4. Pick the **lowest** surviving contour (the floor card is always below walls/reflections), with a
   mean-brightness check to reject dark false positives.
5. Compute a homography from the four corners and warp the card to a flat **200×300** image.
6. Crop the central pip region (where a rotation is most visible) and discard blurry corner numbers.

**Rotation decision**
- Compare each card's Pass 1 vs Pass 2 centre crop with zero-mean **NCC** (chosen over MSE for its
  robustness to lighting changes between passes).
- Unchanged cards score near 1.0; the rotated card has the **lowest** NCC.
- A second NCC against a synthetically flipped Pass 1 image acts as a sanity check — if both scores
  fall below 0.3 the detection is treated as corrupt and excluded.

---

## Requirements

| Software | Version |
|----------|---------|
| Ubuntu Linux | 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Python | 3.10+ |
| OpenCV | 4.x |
| cv_bridge | standard |

**Hardware:** TurtleBot3 Burger, Raspberry Pi camera (forward-facing), Dynamixel motors with
encoders, and an external Ubuntu host PC running the ROS 2 node. The robot is on `ROS_DOMAIN_ID=77`.

---

## Running it

Make sure the TurtleBot3 is powered and on the local network, then open five terminals.

**Terminal 1 — Robot bringup**
```bash
export ROS_DOMAIN_ID=77
export TURTLEBOT3_MODEL=burger
source /opt/ros/humble/setup.bash
ros2 launch turtlebot3_bringup robot.launch.py
```

**Terminal 2 — Camera**
```bash
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
ros2 run camera_ros camera_node
```

**Terminal 3 — NV21 → BGR converter**
```bash
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
python3 nv21_converter.py
```

**Terminal 4 — Live camera feed (optional)**
```bash
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
ros2 run web_video_server web_video_server
# Browser: http://<ROBOT_IP>:8080/stream?topic=/camera/image_bgr&type=mjpeg
```

**Terminal 5 — Run the trick**
```bash
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
python3 card_trick.py
```

When the robot stops and prompts you, rotate one card 180° and press **ENTER**. After the return
pass it prints which card was rotated. Per-card debug images (HSV mask, warped card, centre crop)
are written to `/tmp/` on the host for inspection.

### Tuning

All parameters live at the top of `card_trick.py`, including:

- `NUM_CARDS`, `CARD_SPACING`, `START_END_DISTANCE` — layout geometry
- `LINEAR_SPEED`, `ANGULAR_SPEED`, `ANGULAR_SLOW`, `ANGLE_TOLERANCE` — motion control
- `WHITE_VALUE_MIN`, `WHITE_SATURATION_MAX`, contour area/aspect bounds — detection thresholds
- `BAD_DETECTION_THRESHOLD` — NCC cutoff for rejecting corrupt detections

---

## Known limitations

- **Odometry drift.** Open-loop encoder error accumulates across the five-card run; by Card 5 the
  robot can be a few centimetres off.
- **Symmetric cards.** A rotationally symmetric card (e.g. the 10 of Diamonds) looks identical
  after a 180° turn — no image method can detect a rotation that produces no visible change.
- **Fixed layout.** The robot expects exactly five cards at fixed spacing.
- **Glare.** Severe reflections or other bright white objects can occasionally cause a false match.
- **Fixed settle delay.** A 3 s pause after each move avoids motion blur but slows the run.

## Future work

- Closed-loop visual servoing (PID on the card centroid) to cancel odometry drift.
- ORB/SIFT feature matching for greater perspective/scale resilience.
- IMU + wheel-odometry fusion via an EKF for better turning precision.
- Optional ArUco ground-truth markers for automated quantitative testing.
- Revisiting the prototyped YOLOv8 (ONNX) detector with a properly annotated dataset.

---

## Authors — Group 16

- Hamzah Tareq Abdulkhaleq Al Aghbari
- Mohammed Aldabagh *(code maintainer)*
- Mohammed Arbaaz Khan
- Rohan Singh

*Ostfalia University of Applied Sciences — Master of Digital Technologies, Autonomous Systems.*
