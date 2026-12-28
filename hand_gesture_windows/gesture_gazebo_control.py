"""
Hand Gesture Control for ROS 2 + Gazebo (my_robot)
Runs on Windows using Python 3.13 (OpenCV + MediaPipe Tasks API).
Automatically connects to WSL2 (Ubuntu-24.04) my_robot_nav gesture_bridge.py via stdin pipe
(no IP address, no port, no firewall issues!).

Gestures (LEFT or RIGHT hand — counts 4 fingers excluding thumb):
  4 fingers open (Khula haath)  -> F : FORWARD
  3 fingers up (Idx+Mid+Ring)   -> B : BACKWARD
  1 finger up  (Sirf Index)     -> L : LEFT
  2 fingers up (Index+Middle)   -> R : RIGHT
  0 fingers    (Mutthi / Fist)  -> S : STOP
  No hand visible               -> S : STOP
  Press 'q' to quit.
"""
import argparse
import subprocess
import time
from pathlib import Path

import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

WSL_DISTRO = "Ubuntu-24.04"
LOCAL_MODEL = Path(__file__).with_name("hand_landmarker.task")
FALLBACK_MODEL = Path.home() / "hand_landmarker.task"

CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4),
    (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12),
    (9, 13), (13, 14), (14, 15), (15, 16),
    (13, 17), (17, 18), (18, 19), (19, 20),
    (0, 17),
]

LABELS_DRIVE = {
    "F": ("FORWARD", (0, 220, 0)),
    "B": ("BACKWARD", (0, 165, 255)),
    "L": ("LEFT", (255, 200, 0)),
    "R": ("RIGHT", (255, 120, 0)),
    "S": ("STOP", (0, 0, 255)),
    "N": ("NO HAND (STOP)", (160, 160, 160)),
}

LABELS_NAV2 = {
    "F": ("HOME (0, 0)", (0, 220, 0)),
    "B": ("ZONE C (SE)", (0, 165, 255)),
    "L": ("ZONE A (NW)", (255, 200, 0)),
    "R": ("ZONE B (EAST)", (255, 120, 0)),
    "S": ("CANCEL GOAL", (0, 0, 255)),
    "N": ("NO HAND (KEEP GOING)", (160, 160, 160)),
}


def detect_command(points):
    # Index, Middle, Ring, Pinky (works with left OR right hand!)
    tips = [8, 12, 16, 20]
    joints = [6, 10, 14, 18]
    up = [points[t].y < points[j].y for t, j in zip(tips, joints)]
    count = sum(up)

    if count == 4:
        return "F", count, up
    if count == 3:
        return "B", count, up
    if count == 2:
        return "R", count, up
    if count == 1:
        return "L", count, up
    return "S", count, up


def find_model_path() -> Path:
    if LOCAL_MODEL.exists():
        return LOCAL_MODEL
    if FALLBACK_MODEL.exists():
        return FALLBACK_MODEL
    raise FileNotFoundError(
        f"Model file nahi mili: {LOCAL_MODEL} ya {FALLBACK_MODEL}\n"
        "hand_landmarker.task ko hand_gesture_windows/ ya home folder me rakho."
    )


def start_wsl_bridge(mode: str):
    print(f"Connecting to WSL2 my_robot_nav gesture_bridge (mode={mode})...", flush=True)
    cmd = (
        "source /opt/ros/jazzy/setup.bash && "
        "source ~/ros2_ws/install/setup.bash && "
        f"ros2 run my_robot_nav gesture_bridge.py --ros-args -p mode:={mode} -p use_sim_time:=true"
    )
    proc = subprocess.Popen(
        ["wsl", "-d", WSL_DISTRO, "--", "bash", "-c", cmd],
        stdin=subprocess.PIPE,
        text=True,
        bufsize=1,
    )
    return proc


def send_cmd(proc, cmd: str):
    if proc.poll() is None and proc.stdin is not None:
        proc.stdin.write(f"{cmd}\n")
        proc.stdin.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        choices=("drive", "nav2"),
        default="drive",
        help="drive: TwistStamped /cmd_vel | nav2: NavigateToPose waypoints",
    )
    args = parser.parse_args()
    mode = args.mode
    labels = LABELS_NAV2 if mode == "nav2" else LABELS_DRIVE

    model_path = find_model_path()
    print(f"Using model: {model_path}", flush=True)

    bridge = start_wsl_bridge(mode)

    options = vision.HandLandmarkerOptions(
        base_options=python.BaseOptions(model_asset_path=str(model_path)),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_tracking_confidence=0.6,
    )

    cap = cv2.VideoCapture(0)
    if not cap.isOpened():
        send_cmd(bridge, "Q")
        bridge.wait(timeout=5)
        raise RuntimeError("Webcam nahi khul raha! Camera permission/connection check karo.")

    last_cmd = None
    last_sent = 0.0
    start_time = time.monotonic()

    print("Camera started! Show your hand. Press 'q' to quit.", flush=True)

    try:
        with vision.HandLandmarker.create_from_options(options) as detector:
            while True:
                ok, frame = cap.read()
                if not ok:
                    print("Webcam frame read fail.", flush=True)
                    break

                frame = cv2.flip(frame, 1)
                h, w, _ = frame.shape
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

                ts_ms = int((time.monotonic() - start_time) * 1000)
                result = detector.detect_for_video(mp_image, ts_ms)

                cmd = "N"
                finger_count = 0
                up_state = [False, False, False, False]

                if result.hand_landmarks:
                    pts = result.hand_landmarks[0]
                    cmd, finger_count, up_state = detect_command(pts)

                    px_pts = [(int(p.x * w), int(p.y * h)) for p in pts]
                    for a, b in CONNECTIONS:
                        cv2.line(frame, px_pts[a], px_pts[b], (0, 255, 0), 2)
                    for x, y in px_pts:
                        cv2.circle(frame, (x, y), 4, (0, 0, 255), -1)

                now = time.monotonic()
                if cmd != last_cmd or (now - last_sent) >= 0.15:
                    send_cmd(bridge, cmd)
                    last_cmd = cmd
                    last_sent = now

                label, color = labels[cmd]
                flags = (
                    f"I:{int(up_state[0])} M:{int(up_state[1])} "
                    f"R:{int(up_state[2])} P:{int(up_state[3])}"
                )
                legend = (
                    "4=HOME 3=SE 2=EAST 1=NW 0=CANCEL"
                    if mode == "nav2"
                    else "4=FWD  3=BACK  1=LEFT  2=RIGHT  0=STOP"
                )
                cv2.rectangle(frame, (10, 10), (490, 132), (20, 20, 20), -1)
                cv2.putText(
                    frame, f"{label} [{cmd}]  (fingers: {finger_count})",
                    (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 0.82, color, 2,
                )
                cv2.putText(
                    frame, f"{flags}   (Thumb ignored)",
                    (20, 80), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 1,
                )
                cv2.putText(
                    frame, f"Mode: {mode.upper()}  |  q = quit",
                    (20, 102), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (220, 220, 220), 1,
                )
                cv2.putText(
                    frame, legend,
                    (20, 124), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (180, 255, 180), 1,
                )

                cv2.imshow("Gazebo Hand Gesture Control (my_robot)", frame)
                if cv2.waitKey(1) & 0xFF == ord("q"):
                    break
    finally:
        try:
            if mode == "drive":
                send_cmd(bridge, "S")
                time.sleep(0.05)
            send_cmd(bridge, "Q")
            bridge.wait(timeout=5)
        except Exception:
            bridge.kill()
        cap.release()
        cv2.destroyAllWindows()
        print("Closed cleanly.", flush=True)


if __name__ == "__main__":
    main()
