<div align="center">

# Vision Based Object Orientation Detection for Mobile Robots
### The "Magic Trick"

*A markerless computer-vision routine on a TurtleBot3 Burger — ROS 2 Humble · OpenCV · odometry-only navigation*

</div>

---

A **TurtleBot3 Burger** running **ROS 2 Humble** autonomously works out **which one of five playing
cards a human secretly rotated 180°** — using only its onboard camera and wheel encoders. No GPS,
no map, no SLAM, and no markers on the cards.

### 🎬 Demo

https://github.com/user-attachments/assets/e034288f-440a-49fb-b5c0-af9ba5ba68d0

*The full two-pass routine: the robot photographs all five cards, waits for the secret rotation,
turns around, re-photographs them, and announces which card moved.*

---

## 📋 Table of Contents

- [How the Trick Works](#-how-the-trick-works)
- [Why It's Interesting](#-why-its-interesting)
- [System Architecture](#-system-architecture)
- [The Pipeline](#-the-pipeline)
- [The Pipeline in Action](#-the-pipeline-in-action)
- [Software Reference](#-software-reference)
- [Requirements](#-requirements)
- [Running It](#-running-it)
- [Configuration & Tuning](#-configuration--tuning)
- [Testing & Validation](#-testing--validation)
- [Known Limitations](#-known-limitations)
- [Future Work](#-future-work)
- [Author](#-author)

---

## 🎩 How the Trick Works

The robot performs the whole routine on its own; the only human action is rotating one card. Its
behaviour is a five-phase finite state machine:

1. **Pass 1 — Memorise.** The robot drives along the line of five cards. At each card it turns 90°
   to face it, photographs it, turns back, and advances to the next card.
2. **Wait — Human intervention.** The robot stops and waits. The operator rotates **one** card 180°
   and presses **ENTER**.
3. **Turn around.** The robot rotates 180° in place and stabilises.
4. **Pass 2 — Re-check.** It drives back along the line, photographing every card again.
5. **Decide.** It compares the before/after image of each card and announces which one moved.

The cards are standard playing cards (~18 cm × 11.5 cm) laid flat on a dark, near-black floor for
strong contrast. Card spacing and start distance are tunable parameters.

---

## 💡 Why It's Interesting

Detecting *what changed* in a scene without GPS, a map, or markers is a core problem in autonomous
robotics. This project solves a constrained instance of it on cheap embedded hardware:

- **End-to-end autonomy** — both passes run with no human input beyond the single secret rotation.
- **Sub-degree turning** — a two-stage turn controller holds every 90°/180° turn to within ~1°,
  which keeps the perspective warps clean.
- **Robust card detection** — HSV white masking + a brightness sanity check + a "lowest contour
  wins" rule reliably finds white cards on a dark floor and ignores walls and reflections.
- **Perspective correction** — every card is flattened to a head-on view before comparison.
- **Lighting-invariant matching** — zero-mean Normalized Cross-Correlation (NCC) compares card
  *structure*, not brightness, so moving shadows don't fool it.
- **Graceful failure handling** — garbage or missing detections are excluded, and a sanity rule
  still recovers the answer when a single card fails to be captured.
- **Build-free** — the whole solution is one Python file you run with `python3`; no `colcon` build.

---

## 🧭 System Architecture

The system is layered: hardware abstraction, ROS 2 middleware, and a single application-layer node.
The node runs asynchronously — receiving state from the `/odom` and `/camera/image_bgr` topics
while publishing velocity commands to `/cmd_vel`.

```
                   ┌────────────────────────────────┐
                   │         Human Operator         │
                   │   (rotates one card · ENTER)   │
                   └────────────────┬───────────────┘
                                    │ press ENTER
┌───────────────────────────────────┴────────────────────────────────────┐
│                     card_trick_robot  (ROS 2 node)                     │
│                                                                        │
│  ┌──────────────────┐    ┌──────────────────┐    ┌──────────────────┐  │
│  │    Navigation    │    │  Card Detection  │    │Rotation Decision │  │
│  │ odometry + turns │    │HSV · warp · crop │    │  zero-mean NCC   │  │
│  └──────────────────┘    └──────────────────┘    └──────────────────┘  │
│           │                       │                       │            │
└───────────┬───────────────────────┬───────────────────────┬────────────┘
            │                       │                       │
        /cmd_vel            /camera/image_bgr             /odom
            ▼                       ▼                       ▼
      ┌────────────┐          ┌────────────┐          ┌────────────┐
      │   Motors   │          │   Camera   │          │  Encoders  │
      │  (Twist)   │          │  (Image)   │          │ (Odometry) │
      └────────────┘          └────────────┘          └────────────┘
                            TurtleBot3 Burger
```

**ROS 2 interface**

| Topic | Type | Direction | Purpose |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | publish | drive and turn the robot |
| `/camera/image_bgr` | `sensor_msgs/Image` | subscribe | camera frames (BGR) for detection |
| `/odom` | `nav_msgs/Odometry` | subscribe | wheel-odometry pose for navigation |

---

## 🔄 The Pipeline

### Navigation (odometry only, no SLAM)

- **Linear motion** — dead-reckoning at 0.08 m/s, stopping when odometry reports the target
  distance travelled.
- **Turning** — a two-speed yaw controller: 0.50 rad/s when far from the target, slowing to
  0.15 rad/s within 15°, and stopping within 1°. This avoids the overshoot of a simple on/off
  controller, and the sub-degree accuracy is what keeps the perspective warps clean.

### Card Detection

1. Discard the top 50% of each frame — cards are always on the floor, in the lower half. This
   removes walls and background clutter before any processing.
2. Convert BGR → HSV and mask white pixels (`V ≥ 160`, `S ≤ 60`), reliably separating the white
   cards from the dark floor.
3. Morphological close (5×5) to seal gaps, then filter contours by area (500–120,000 px) and
   aspect ratio (0.25–0.97) to reject reflections and noise.
4. Pick the **lowest** surviving contour — the floor card is always below walls and ceiling
   reflections — with a mean-brightness check to reject dark false positives.
5. Compute a homography from the four corners and warp the card to a flat **200 × 300** image.
6. Crop the central pip region (15% left/right, 10% top/bottom), discarding the blurry corner
   numbers and focusing on where a rotation is most visible.

### Rotation Decision

- Compare each card's Pass 1 vs Pass 2 centre crop with zero-mean **NCC**. MSE was considered but
  rejected — it is sensitive to lighting changes between passes (e.g. shadows cast as the robot
  moves); NCC compares structure, not brightness.
- Unchanged cards score near 1.0; the rotated card produces the **lowest** NCC across all five.
- A second NCC against a synthetically 180°-flipped Pass 1 image acts as a sanity check — if both
  scores fall below 0.3, the detection is treated as corrupt and excluded.
- A recovery rule handles the edge case where a single card failed to be captured: if the best
  NCC is still high (> 0.75) and exactly one card was skipped, the skipped card is reported as the
  rotated one.

---

## 🔬 The Pipeline in Action

These are the actual debug images saved by the robot during a real run — every stage of the
pipeline for **Card 5** — an Ace of Spades — which was the card rotated 180°. They show exactly
why the system flagged this card and not the other four.

### Step 1 — HSV Detection

The binary masks produced by the HSV filter. White pixels passed the filter (`V ≥ 160`, `S ≤ 60`);
everything black was rejected. The card stands out clearly as a bright region in the lower half.

<table>
<tr>
  <th align="center" width="50%">Pass 1 mask</th>
  <th align="center" width="50%">Pass 2 mask</th>
</tr>
<tr>
  <td align="center"><img src="images/step1_mask_pass1.png" width="400" alt="HSV mask, pass 1"></td>
  <td align="center"><img src="images/step1_mask_pass2.png" width="400" alt="HSV mask, pass 2"></td>
</tr>
</table>

Both masks cleanly isolate the card. The small white fragment on the right edge of the Pass 1 mask
is a reflection — the contour filters reject it because it is too small and its aspect ratio does
not match a card.

### Step 2 — Perspective-Corrected Cards

The four detected corners are used to compute a homography that flattens the card into a standard
**200 × 300** rectangle. The difference is immediately visible.

<table>
<tr>
  <th align="center" width="50%">Pass 1 — upside down</th>
  <th align="center" width="50%">Pass 2 — right way up</th>
</tr>
<tr>
  <td align="center"><img src="images/step2_warped_pass1.png" width="220" alt="Warped card, pass 1"></td>
  <td align="center"><img src="images/step2_warped_pass2.png" width="220" alt="Warped card, pass 2"></td>
</tr>
</table>

The Ace of Spades symbol points downward in Pass 1 and upward in Pass 2. Both images come out the
same physical size regardless of how far away the robot was when it took each photo.

### Step 3 — Centre Crops

The outer 15% left/right and 10% top/bottom is cropped away, removing the blurry corner numbers.
What remains is the central pip area — the part that changes most visibly under a 180° rotation.
These **140 × 240** crops are what the NCC comparison actually receives.

<table>
<tr>
  <th align="center" width="50%">Centre crop — Pass 1</th>
  <th align="center" width="50%">Centre crop — Pass 2</th>
</tr>
<tr>
  <td align="center"><img src="images/step3_crop_pass1.png" width="190" alt="Centre crop, pass 1"></td>
  <td align="center"><img src="images/step3_crop_pass2.png" width="190" alt="Centre crop, pass 2"></td>
</tr>
</table>

### Step 4 — The NCC Score

NCC subtracts the mean brightness of each crop, multiplies them pixel by pixel, and sums the
result. For the four untouched cards the pip layout is essentially identical in both passes, so
the pixels align and the score comes out close to **+1.0**.

For the rotated card, the spade points down in one crop and up in the other. After zero-meaning,
the dark spade region in one image coincides with the bright background in the other — these
opposing patterns multiply to negative numbers, pulling the sum well below the scores of the
untouched cards. It therefore has the **lowest NCC score across all five pairs**, and the system
correctly identifies it as the rotated one.

---

## 🧩 Software Reference

The solution is two scripts: `card_trick.py` (seventeen functions — all detection and navigation
logic) and `nv21_converter.py` (three functions — camera format conversion).

**Image processing**

| Function | What it does |
|---|---|
| `order_corners(pts)` | Sorts four detected corners into a fixed order so every card is flattened the same way |
| `warp_card(image, corners)` | Perspective-warps the angled card into a flat, head-on rectangle |
| `crop_center(img)` | Keeps the central pip region and discards the edges, where a rotation shows up |
| `compute_ncc(img1, img2)` | Measures how alike two card images are, ignoring brightness differences |
| `detect_and_warp_card(frame, …)` | Finds the white card on the dark floor and returns a clean flattened image |
| `compare_passes(p1, p2)` | Lines up the before/after images of every card and decides which was turned |

**Robot node — `CardTrickRobot`**

| Method | What it does |
|---|---|
| `__init__()` | Starts the node and wires up the camera, odometry and velocity channels |
| `_image_cb(msg)` | Keeps the most recent camera frame ready to use |
| `_odom_cb(msg)` | Tracks the robot's position and heading from wheel odometry |
| `_stop()` | Halts the robot immediately |
| `_spin(n)` | Briefly processes incoming messages so the robot's state stays current |
| `_wrap(a)` | Keeps any angle within −180°…+180° so the turning maths never breaks |
| `move_forward(dist_m)` | Drives a precise distance forward or back using odometry |
| `turn(deg)` | Turns by an exact angle — fast first, slowing near the target for accuracy |
| `capture()` | Waits for the camera to settle after moving, then grabs one fresh, blur-free frame |
| `run()` | Conducts the whole routine: Pass 1, the wait, the turnaround, Pass 2, and the result |
| `main()` | Boots the system, runs the robot, and shuts down cleanly — even if interrupted |

**Camera format converter — `nv21_converter.py`**

| Function | What it does |
|---|---|
| `__init__()` | Starts the converter node, publishes on `/camera/image_bgr`, subscribes to `/camera/image_raw` |
| `_cb(msg)` | Reshapes each raw NV21 frame, converts it to BGR with OpenCV, and republishes it |
| `main()` | Initialises ROS 2, starts the converter node, and keeps it running until Ctrl+C |

---

## 🛠 Requirements

| Software | Version |
|---|---|
| Ubuntu Linux | 22.04 LTS |
| ROS 2 | Humble Hawksbill |
| Python | 3.10+ |
| OpenCV | 4.x |
| cv_bridge | standard |

**Hardware:** TurtleBot3 Burger, Raspberry Pi camera (forward-facing), Dynamixel motors with
encoders, and an external Ubuntu host PC running the ROS 2 node. The robot is on `ROS_DOMAIN_ID=77`.

### Dependencies

The two scripts in this repository need no build step, but they do rely on the standard TurtleBot3
stack being present. Install it from apt:

```bash
sudo apt install ros-humble-turtlebot3 ros-humble-turtlebot3-msgs ros-humble-dynamixel-sdk \
                 ros-humble-cv-bridge ros-humble-camera-ros ros-humble-web-video-server
```

Or, to build the TurtleBot3 packages from source instead:

```bash
mkdir -p ~/turtlebot3_ws/src && cd ~/turtlebot3_ws/src
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3.git
git clone -b humble https://github.com/ROBOTIS-GIT/turtlebot3_msgs.git
git clone -b humble https://github.com/ROBOTIS-GIT/DynamixelSDK.git
cd ~/turtlebot3_ws && colcon build --symlink-install
source install/setup.bash
```

> These are unmodified upstream packages, so they are intentionally not vendored into this
> repository — install them once and they serve every TurtleBot3 project on the machine.

---

## ▶️ Running It

Make sure the TurtleBot3 is powered and on the local network, then open five terminals. Each one
exports the domain ID and sources ROS 2 first.

```bash
# common to every terminal
export ROS_DOMAIN_ID=77
source /opt/ros/humble/setup.bash
```

**Terminal 1 — Robot bringup**
```bash
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_bringup robot.launch.py
```

**Terminal 2 — Camera**
```bash
ros2 run camera_ros camera_node
```

**Terminal 3 — NV21 → BGR converter** (converts the Pi camera's raw NV21 stream on
`/camera/image_raw` into the BGR image the detector reads on `/camera/image_bgr`)
```bash
python3 nv21_converter.py
```

**Terminal 4 — Live camera feed** (optional)
```bash
ros2 run web_video_server web_video_server
# Browser: http://<ROBOT_IP>:8080/stream?topic=/camera/image_bgr&type=mjpeg
```

**Terminal 5 — Run the trick**
```bash
python3 card_trick.py
```

When the robot stops and prompts you, rotate one card 180° and press **ENTER**. After the return
pass it prints which card was rotated. Per-card debug images (HSV mask, warped card, centre crop)
are written to `/tmp/` on the host for inspection.

---

## ⚙️ Configuration & Tuning

All parameters live at the top of `card_trick.py`:

| Parameter | Default | Meaning |
|---|---|---|
| `NUM_CARDS` | `5` | number of cards in the line |
| `CARD_SPACING` | `0.30` m | distance between adjacent cards |
| `START_END_DISTANCE` | `0.30` m | distance before card 1 and after card 5 |
| `LINEAR_SPEED` | `0.08` m/s | forward driving speed |
| `ANGULAR_SPEED` / `ANGULAR_SLOW` | `0.5` / `0.15` rad/s | fast turn speed and slow-approach speed |
| `SLOWDOWN_ANGLE` | `15°` | switch to slow turning within this of the target |
| `ANGLE_TOLERANCE` | `1°` | stop turning within this of the target |
| `SETTLE_TIME` | `3.0` s | pause after each move to avoid motion blur |
| `ROI_TOP_FRACTION` | `0.50` | fraction of the frame discarded from the top |
| `WHITE_VALUE_MIN` / `WHITE_SATURATION_MAX` | `160` / `60` | HSV white-mask thresholds |
| `CARD_AREA_MIN` / `CARD_AREA_MAX` | `500` / `120000` | contour area bounds (px) |
| `CARD_ASPECT_MIN` / `CARD_ASPECT_MAX` | `0.25` / `0.97` | contour aspect-ratio bounds |
| `CARD_MEAN_BRIGHTNESS_MIN` | `140` | reject detected regions darker than this |
| `WARP_WIDTH` / `WARP_HEIGHT` | `200` / `300` | flattened card size (px) |
| `BAD_DETECTION_THRESHOLD` | `0.3` | NCC cutoff below which a detection is treated as corrupt |

---

## 🧪 Testing & Validation

The full two-pass sequence was run **five times in total, each time with a different card rotated.
In every run the system correctly identified the rotated card.** Beyond that, the pipeline was
tested against the following scenarios to characterise its boundaries:

| Test Scenario | Expected Outcome | Result |
|---|---|---|
| Nominal operation (standard lighting, asymmetric cards) | Accurate identification of the rotated card | ✅ Pass — lowest NCC correctly matched the manipulated card |
| Lighting variance (uneven lighting / shadows) | NCC ignores brightness gradients and evaluates structure | ✅ Pass — zero-mean NCC rejected shadow interference |
| Positional drift (robot stops slightly misaligned) | Permissive contour logic finds the card; warp flattens it | ✅ Pass — centroid extraction stayed stable under moderate drift |
| Rotationally symmetric card (e.g. 10 of Diamonds) | No detectable structural difference after rotation | ⚠️ Known limit (correctly predicted) — symmetry yields a near-identical structure; a property of the cards, not the pipeline |

---

## 🧱 Known Limitations

- **Odometry drift.** Open-loop encoder error accumulates across the five-card run; by Card 5 the
  robot can be a few centimetres off, which in severe cases pushes a card out of the detection region.
- **Symmetric cards.** A rotationally symmetric card (e.g. the 10 of Diamonds) looks identical
  after a 180° turn — no image method can detect a rotation that produces no visible change.
- **Fixed layout.** The robot expects exactly five cards at fixed spacing.
- **Glare.** Severe reflections or other bright white objects can occasionally cause a false match.
- **Fixed settle delay.** A 3 s pause after each move avoids motion blur but slows the run.

---

## 🚀 Future Work

- Closed-loop visual servoing (PID on the card centroid) to cancel odometry drift before capture.
- ORB/SIFT feature matching for greater resilience to perspective and scale changes.
- IMU + wheel-odometry fusion via an Extended Kalman Filter for better turning precision.
- Optional ArUco ground-truth markers purely for automated quantitative testing.
- Revisiting a learned (YOLOv8/ONNX) detector with a properly annotated dataset to complement the
  classical pipeline.

---

## 👤 Author

**Mohammed Aldabagh**

Ostfalia University of Applied Sciences — Master of Digital Technologies, Autonomous Systems.
