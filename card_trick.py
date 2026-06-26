#!/usr/bin/env python3
"""
card_trick.py
=============
TurtleBot3 Card Orientation Detection — ROS 2 Humble

Course     : Autonomous Systems
Program    : Master of Digital Technologies
University : Ostfalia University of Applied Sciences

Group 16:
  - Hamzah Tareq Abdulkhaleq Al Aghbari
  - Mohammed Aldabagh
  - Mohammed Arbaaz Khan
  - Rohan Singh

  Maintainer: Mohammed Aldabagh

How to run:
  Terminal 1 — Robot bringup:
    export ROS_DOMAIN_ID=77
    export TURTLEBOT3_MODEL=burger
    source /opt/ros/humble/setup.bash
    ros2 launch turtlebot3_bringup robot.launch.py

  Terminal 2 — Camera:
    export ROS_DOMAIN_ID=77
    source /opt/ros/humble/setup.bash
    ros2 run camera_ros camera_node

  Terminal 3 — NV21 to BGR converter:
    export ROS_DOMAIN_ID=77
    source /opt/ros/humble/setup.bash
    python3 nv21_converter.py

  Terminal 4 — Live camera feed (optional):
    export ROS_DOMAIN_ID=77
    source /opt/ros/humble/setup.bash
    ros2 run web_video_server web_video_server
    Browser: http://<ROBOT_IP>:8080/stream?topic=/camera/image_bgr&type=mjpeg

  Terminal 5 — Run this script:
    export ROS_DOMAIN_ID=77
    source /opt/ros/humble/setup.bash
    python3 card_trick.py
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

import cv2
import numpy as np
import math
import time
import os


# =============================================================================
#  TUNABLE PARAMETERS
# =============================================================================

NUM_CARDS          = 5
CARD_SPACING       = 0.30   # metres between cards
START_END_DISTANCE = 0.30   # metres before card 1 and after card 5

LINEAR_SPEED   = 0.08   # m/s
ANGULAR_SPEED  = 0.5    # rad/s fast turn
ANGULAR_SLOW   = 0.15   # rad/s slow approach near target
SLOWDOWN_ANGLE = 15.0   # degrees — switch to slow within this of target
ANGLE_TOLERANCE= 1.0    # degrees — stop within this of target

SETTLE_TIME = 3.0       # seconds to wait after stopping before capture

IMAGE_TOPIC = '/camera/image_bgr'

# Search the bottom 50% of the frame.
# Reduced from 0.65 so that cards appearing higher (when robot is further)
# are still found. The lowest-centroid selection still rejects walls.
ROI_TOP_FRACTION = 0.50

# HSV white detection
WHITE_VALUE_MIN      = 160
WHITE_SATURATION_MAX = 60

# Contour filters — intentionally permissive to handle slight distance variation
CARD_AREA_MIN   = 500      # was 1500 — allow smaller/further cards
CARD_AREA_MAX   = 120000
CARD_ASPECT_MIN = 0.25     # was 0.35 — allow slightly distorted shapes
CARD_ASPECT_MAX = 0.97

# Minimum contour area as fraction of ROI — reduced so drift doesn't kill us
CARD_MIN_ROI_FRACTION = 0.015   # was 0.04

# Reject detected regions that are too dark
CARD_MEAN_BRIGHTNESS_MIN = 140   # was 150 — slightly more permissive

# Warp output size
WARP_WIDTH  = 200
WARP_HEIGHT = 300

# Center pip region crop — ignores blurry corner numbers
CENTER_CROP_LEFT   = 0.15
CENTER_CROP_RIGHT  = 0.15
CENTER_CROP_TOP    = 0.10
CENTER_CROP_BOTTOM = 0.10

# Bad detection filter: if max(|NCC_orig|, |NCC_flip|) < this → bad crop
BAD_DETECTION_THRESHOLD = 0.3

DEBUG_IMAGE_DIR = '/tmp/'

# =============================================================================


# =============================================================================
#  IMAGE PROCESSING
# =============================================================================

def order_corners(pts):
    """Sort 4 corners: [top-left, top-right, bottom-right, bottom-left]."""
    pts = pts.reshape(4, 2)
    ordered = np.zeros((4, 2), dtype=np.float32)
    s = pts.sum(axis=1)
    ordered[0] = pts[np.argmin(s)]
    ordered[2] = pts[np.argmax(s)]
    d = np.diff(pts, axis=1)
    ordered[1] = pts[np.argmin(d)]
    ordered[3] = pts[np.argmax(d)]
    return ordered


def warp_card(image, corners):
    """Perspective-warp card to flat rectangle."""
    dst = np.array([
        [0,              0              ],
        [WARP_WIDTH - 1, 0              ],
        [WARP_WIDTH - 1, WARP_HEIGHT - 1],
        [0,              WARP_HEIGHT - 1],
    ], dtype=np.float32)
    M = cv2.getPerspectiveTransform(corners, dst)
    return cv2.warpPerspective(image, M, (WARP_WIDTH, WARP_HEIGHT))


def crop_center(img):
    """
    Crop the center pip region of the warped card.
    Playing cards change only in the center — corner numbers add noise.
    """
    h, w = img.shape[:2]
    y1 = int(h * CENTER_CROP_TOP)
    y2 = int(h * (1.0 - CENTER_CROP_BOTTOM))
    x1 = int(w * CENTER_CROP_LEFT)
    x2 = int(w * (1.0 - CENTER_CROP_RIGHT))
    return img[y1:y2, x1:x2]


def compute_ncc(img1, img2):
    """
    Normalized Cross-Correlation — range [-1, 1].
    ~1.0 = very similar. ~0.0 = unrelated.
    Robust to brightness differences between passes.
    """
    g1 = cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY).astype(np.float32)
    g2 = cv2.cvtColor(img2, cv2.COLOR_BGR2GRAY).astype(np.float32)
    g1 -= g1.mean()
    g2 -= g2.mean()
    denom = math.sqrt((g1 ** 2).sum() * (g2 ** 2).sum())
    if denom < 1e-6:
        return 0.0
    return float((g1 * g2).sum() / denom)


def detect_and_warp_card(frame, card_num, pass_num):
    """
    Detect the white card and return a flat warped image.

    Key logic:
      - Search bottom 50% of frame (ROI_TOP_FRACTION=0.50)
      - HSV white mask isolates card pixels
      - Permissive contour filters handle distance variation from drift
      - LOWEST contour picked — card on floor, always below walls
      - Brightness check rejects dark false positives
    """
    full_h, _ = frame.shape[:2]

    roi_y    = int(full_h * ROI_TOP_FRACTION)
    roi      = frame[roi_y:, :]
    roi_area = roi.shape[0] * roi.shape[1]

    # HSV white mask
    hsv   = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    lower = np.array([0,   0,                    WHITE_VALUE_MIN     ], dtype=np.uint8)
    upper = np.array([180, WHITE_SATURATION_MAX, 255                 ], dtype=np.uint8)
    mask  = cv2.inRange(hsv, lower, upper)

    # Save mask for debugging
    cv2.imwrite(
        os.path.join(DEBUG_IMAGE_DIR, f'mask_pass{pass_num}_{card_num}.png'), mask)

    # Close gaps
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    contours, _ = cv2.findContours(
        closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

    best_cnt = None
    best_cy  = -1     # highest Y = lowest on screen = floor card

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if not (CARD_AREA_MIN <= area <= CARD_AREA_MAX):
            continue

        rect = cv2.minAreaRect(cnt)
        w, h = rect[1]
        if w == 0 or h == 0:
            continue
        aspect = min(w, h) / max(w, h)
        if not (CARD_ASPECT_MIN <= aspect <= CARD_ASPECT_MAX):
            continue

        # Reject tiny partial crops relative to ROI
        if area < roi_area * CARD_MIN_ROI_FRACTION:
            continue

        # Pick lowest (floor-level) contour
        M_cnt = cv2.moments(cnt)
        if M_cnt['m00'] == 0:
            continue
        cy = M_cnt['m01'] / M_cnt['m00']

        if cy > best_cy:
            best_cy  = cy
            best_cnt = cnt

    if best_cnt is None:
        print('    [!] No card found — card may be out of frame or too far')
        return None

    # Brightness check
    gray  = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
    cmask = np.zeros(gray.shape, dtype=np.uint8)
    cv2.drawContours(cmask, [best_cnt], -1, 255, -1)
    bright = cv2.mean(gray, mask=cmask)[0]
    if bright < CARD_MEAN_BRIGHTNESS_MIN:
        print(f'    [!] Too dark (mean={bright:.0f}) — rejected')
        return None

    # Exactly 4 corners via boxPoints
    rect    = cv2.minAreaRect(best_cnt)
    corners = cv2.boxPoints(rect).astype(np.float32)
    corners[:, 1] += roi_y    # shift back to full frame coords
    corners = order_corners(corners)

    warped = warp_card(frame, corners)

    # Save full warp and center crop for inspection
    cv2.imwrite(
        os.path.join(DEBUG_IMAGE_DIR, f'card_pass{pass_num}_{card_num}.png'), warped)
    cv2.imwrite(
        os.path.join(DEBUG_IMAGE_DIR, f'center_pass{pass_num}_{card_num}.png'),
        crop_center(warped))

    print(f'    [debug] cy={best_cy:.0f}  bright={bright:.0f}')
    return warped


def compare_passes(pass1_images, pass2_images):
    """
    Find the rotated card using LOWEST NCC_orig strategy.

    Unchanged cards look similar in both passes → NCC_orig near 1.0.
    The rotated card looks different → NCC_orig is clearly the lowest.
    Bad detections (both NCC values near zero) are excluded.
    """
    ncc_data = []
    skipped  = []

    for i in range(NUM_CARDS):
        card_num = i + 1
        img1, img2 = pass1_images[i], pass2_images[i]

        if img1 is None or img2 is None:
            print(f'  [Card {card_num}] SKIPPED — missing image')
            skipped.append(card_num)
            continue

        c1      = crop_center(img1)
        c2      = crop_center(img2)
        c1_flip = crop_center(cv2.rotate(img1, cv2.ROTATE_180))

        ncc_orig = compute_ncc(c1,      c2)
        ncc_flip = compute_ncc(c1_flip, c2)

        print(f'  [Card {card_num}]  '
              f'NCC orig={ncc_orig:+.3f}  '
              f'NCC flip={ncc_flip:+.3f}')

        ncc_data.append((card_num, ncc_orig, ncc_flip))

    # Exclude bad detections — both NCC values near zero = garbage image
    valid = [
        (n, o, f) for n, o, f in ncc_data
        if max(abs(o), abs(f)) > BAD_DETECTION_THRESHOLD
    ]
    excluded = [n for n, o, f in ncc_data
                if max(abs(o), abs(f)) <= BAD_DETECTION_THRESHOLD]

    if excluded:
        print(f'\n  [Note] Excluded bad detections: cards {excluded}')

    print()

    # ── Decision ──────────────────────────────────────────────────────────────
    if not valid and not skipped:
        print('  [Error] No valid card data!')
        return -1

    if not valid and len(skipped) == 1:
        print(f'  [Note] Only card {skipped[0]} was skipped — must be rotated')
        return skipped[0]

    if not valid:
        print(f'  [Warning] No valid detections — guessing: {skipped[0]}')
        return skipped[0] if skipped else -1

    # The rotated card has the LOWEST NCC_orig (most different from pass 1)
    best = min(valid, key=lambda x: x[1])
    card_num, ncc_orig, ncc_flip = best

    print(f'  Most changed: Card {card_num} (NCC orig={ncc_orig:+.3f}) ← rotated')

    # Sanity: if winner still has high NCC (>0.75) but a card was skipped,
    # the skipped card is more likely the rotated one
    if ncc_orig > 0.75 and len(skipped) == 1:
        print(f'  [Note] NCC_orig={ncc_orig:.3f} is high — '
              f'skipped card {skipped[0]} more likely rotated')
        return skipped[0]

    return card_num


# =============================================================================
#  ROS 2 ROBOT NODE
# =============================================================================

class CardTrickRobot(Node):

    def __init__(self):
        super().__init__('card_trick_robot')

        self.bridge        = CvBridge()
        self.latest_frame  = None
        self.frame_updated = False
        self.x = self.y = self.yaw = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Image,    IMAGE_TOPIC, self._image_cb, 10)
        self.create_subscription(Odometry, '/odom',     self._odom_cb,  10)

        print('[Robot] Initialised. Waiting 2 s...')
        time.sleep(2.0)
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.1)
        print('[Robot] Ready.\n')

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _image_cb(self, msg):
        try:
            self.latest_frame  = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            self.frame_updated = True
        except Exception as e:
            self.get_logger().warn(f'Image error: {e}')

    def _odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q    = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(siny, cosy)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _spin(self, n=5):
        for _ in range(n):
            rclpy.spin_once(self, timeout_sec=0.05)

    @staticmethod
    def _wrap(a):
        while a >  math.pi: a -= 2 * math.pi
        while a < -math.pi: a += 2 * math.pi
        return a

    # ── Motion ────────────────────────────────────────────────────────────────

    def move_forward(self, dist_m):
        """Move by dist_m metres using odometry feedback."""
        direction = 1 if dist_m >= 0 else -1
        print(f'  >> Moving {dist_m * 100:.0f} cm...')
        self._spin()
        sx, sy = self.x, self.y
        twist = Twist()
        twist.linear.x = LINEAR_SPEED * direction
        while rclpy.ok():
            self._spin()
            if math.hypot(self.x - sx, self.y - sy) >= abs(dist_m):
                break
            self.cmd_pub.publish(twist)
        self._stop()
        time.sleep(0.5)

    def turn(self, deg):
        """
        Two-phase turn: fast then slow near target.
        Positive = LEFT, Negative = RIGHT.
        """
        direction = 1 if deg > 0 else -1
        label     = 'LEFT' if deg > 0 else 'RIGHT'
        print(f'  >> Turning {abs(deg):.0f}° {label}...')
        self._spin()
        target      = self._wrap(self.yaw + math.radians(deg))
        slow_thresh = math.radians(SLOWDOWN_ANGLE)
        stop_thresh = math.radians(ANGLE_TOLERANCE)

        twist = Twist()
        while rclpy.ok():
            self._spin()
            remaining = abs(self._wrap(target - self.yaw))
            if remaining < stop_thresh:
                break
            elif remaining < slow_thresh:
                twist.angular.z = ANGULAR_SLOW * direction
            else:
                twist.angular.z = ANGULAR_SPEED * direction
            self.cmd_pub.publish(twist)

        self._stop()
        err = math.degrees(self._wrap(target - self.yaw))
        print(f'     yaw error: {err:+.2f}°')
        time.sleep(0.5)

    def capture(self):
        """
        Spin throughout settle to flush stale mid-turn frames,
        then wait for a genuinely fresh post-stop frame.
        """
        print(f'  >> Settling ({SETTLE_TIME}s, flushing)...')
        end_time = time.time() + SETTLE_TIME
        while time.time() < end_time:
            rclpy.spin_once(self, timeout_sec=0.05)

        self.frame_updated = False
        timeout = time.time() + 5.0
        while not self.frame_updated and time.time() < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not self.frame_updated:
            print('  [!] WARNING: no fresh frame!')
        return self.latest_frame

    # ── Main sequence ─────────────────────────────────────────────────────────

    def run(self):
        print('=' * 60)
        print('   CARD TRICK — TurtleBot3 ROS 2')
        print('=' * 60)
        print(f'  Cards          : {NUM_CARDS}')
        print(f'  Card spacing   : {CARD_SPACING * 100:.0f} cm')
        print(f'  Start/end dist : {START_END_DISTANCE * 100:.0f} cm')
        print(f'  Linear speed   : {LINEAR_SPEED} m/s')
        print(f'  Turn speeds    : {ANGULAR_SPEED}/{ANGULAR_SLOW} rad/s')
        print(f'  Angle tol      : {ANGLE_TOLERANCE}°')
        print(f'  Settle time    : {SETTLE_TIME} s')
        print(f'  ROI top cut    : {ROI_TOP_FRACTION*100:.0f}%')
        print(f'  Center crop    : '
              f'{CENTER_CROP_TOP*100:.0f}%T '
              f'{CENTER_CROP_BOTTOM*100:.0f}%B '
              f'{CENTER_CROP_LEFT*100:.0f}%L '
              f'{CENTER_CROP_RIGHT*100:.0f}%R')
        print(f'  Bad detect thr : {BAD_DETECTION_THRESHOLD}')
        print(f'  Debug dir      : {DEBUG_IMAGE_DIR}')
        print('=' * 60 + '\n')

        # ── PASS 1 ────────────────────────────────────────────────────────────
        print('=== PASS 1 — Reading cards ===\n')
        pass1_images = []
        self.move_forward(START_END_DISTANCE)

        for i in range(NUM_CARDS):
            card_num = i + 1
            print(f'[Card {card_num}]')
            self.turn(-90)                        # face RIGHT
            frame  = self.capture()
            warped = detect_and_warp_card(frame, card_num, 1) \
                     if frame is not None else None
            pass1_images.append(warped)
            print(f'  [Card {card_num}] {"captured ✓" if warped is not None else "FAILED ✗"}')
            self.turn(90)                         # face forward
            if i < NUM_CARDS - 1:
                self.move_forward(CARD_SPACING)

        self.move_forward(START_END_DISTANCE)

        # ── WAIT ──────────────────────────────────────────────────────────────
        print('\n' + '-' * 60)
        print('  Robot stopped.')
        print('  Rotate ONE card 180°, then press ENTER...')
        print('-' * 60)
        input()

        # ── TURN 180° ─────────────────────────────────────────────────────────
        print('\nTurning 180°...')
        self.turn(180)
        print('Done.\n')

        # ── PASS 2 ────────────────────────────────────────────────────────────
        print('=== PASS 2 — Checking cards ===\n')
        pass2_keyed = []
        self.move_forward(START_END_DISTANCE)

        for i in range(NUM_CARDS):
            card_num = NUM_CARDS - i              # 5 → 4 → 3 → 2 → 1
            print(f'[Card {card_num}] (pass 2)')
            self.turn(90)                         # face LEFT
            frame  = self.capture()
            warped = detect_and_warp_card(frame, card_num, 2) \
                     if frame is not None else None
            pass2_keyed.append((card_num, warped))
            print(f'  [Card {card_num}] {"captured ✓" if warped is not None else "FAILED ✗"}')
            self.turn(-90)                        # face forward
            if i < NUM_CARDS - 1:
                self.move_forward(CARD_SPACING)

        self.move_forward(START_END_DISTANCE)

        # Re-sort pass 2 to card order 1→5
        pass2_keyed.sort(key=lambda x: x[0])
        pass2_images = [img for _, img in pass2_keyed]

        # ── COMPARE ───────────────────────────────────────────────────────────
        print('\n=== COMPARISON ===\n')
        rotated_card = compare_passes(pass1_images, pass2_images)

        # ── OUTPUT ────────────────────────────────────────────────────────────
        print('\n' + '=' * 60)
        if rotated_card > 0:
            print(f'  >>> RESULT: Card {rotated_card} was rotated 180° <<<')
        else:
            print('  >>> RESULT: Could not determine rotated card <<<')
        print('=' * 60)
        print(f'\n  Debug → {DEBUG_IMAGE_DIR}')
        print('  card_passN_M.png    full warped card')
        print('  center_passN_M.png  center crop for comparison')
        print('  mask_passN_M.png    HSV white detection mask\n')


# =============================================================================

def main():
    rclpy.init()
    robot = CardTrickRobot()
    try:
        robot.run()
    except KeyboardInterrupt:
        print('\n[Stopped by user]')
    finally:
        robot._stop()
        robot.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
